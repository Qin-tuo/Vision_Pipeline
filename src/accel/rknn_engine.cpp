#include "accel/rknn_engine.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <fstream>
#include <iostream>
#include <time.h>

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

rknn_core_mask toCoreMask(NpuCoreMode mode) {
    switch (mode) {
        case NpuCoreMode::kCore0:  return RKNN_NPU_CORE_0;
        case NpuCoreMode::kCore1:  return RKNN_NPU_CORE_1;
        case NpuCoreMode::kCore01: return RKNN_NPU_CORE_0_1;
        case NpuCoreMode::kAuto:
        default:                   return RKNN_NPU_CORE_AUTO;
    }
}

const char* coreModeName(NpuCoreMode mode) {
    switch (mode) {
        case NpuCoreMode::kCore0:  return "0";
        case NpuCoreMode::kCore1:  return "1";
        case NpuCoreMode::kCore01: return "01";
        case NpuCoreMode::kAuto:
        default:                   return "auto";
    }
}

const char* modelKindName(ModelKind k) {
    switch (k) {
        case ModelKind::kClassifier: return "classifier";
        case ModelKind::kYoloV8:     return "yolov8";
        default:                     return "unknown";
    }
}

static constexpr const char* kCocoNames[80] = {
    "person", "bicycle", "car", "motorcycle", "airplane", "bus", "train", "truck",
    "boat", "traffic light", "fire hydrant", "stop sign", "parking meter", "bench",
    "bird", "cat", "dog", "horse", "sheep", "cow", "elephant", "bear", "zebra",
    "giraffe", "backpack", "umbrella", "handbag", "tie", "suitcase", "frisbee",
    "skis", "snowboard", "sports ball", "kite", "baseball bat", "baseball glove",
    "skateboard", "surfboard", "tennis racket", "bottle", "wine glass", "cup",
    "fork", "knife", "spoon", "bowl", "banana", "apple", "sandwich", "orange",
    "broccoli", "carrot", "hot dog", "pizza", "donut", "cake", "chair", "couch",
    "potted plant", "bed", "dining table", "toilet", "tv", "laptop", "mouse",
    "remote", "keyboard", "cell phone", "microwave", "oven", "toaster", "sink",
    "refrigerator", "book", "clock", "vase", "scissors", "teddy bear", "hair drier",
    "toothbrush"
};

float computeIoU(const DetectionBox& a, const DetectionBox& b) {
    float ix1 = std::max(a.x1, b.x1);
    float iy1 = std::max(a.y1, b.y1);
    float ix2 = std::min(a.x2, b.x2);
    float iy2 = std::min(a.y2, b.y2);
    float iw = std::max(0.0f, ix2 - ix1);
    float ih = std::max(0.0f, iy2 - iy1);
    float inter = iw * ih;
    if (inter <= 0.0f) {
        return 0.0f;
    }
    float area_a = std::max(0.0f, a.x2 - a.x1) * std::max(0.0f, a.y2 - a.y1);
    float area_b = std::max(0.0f, b.x2 - b.x1) * std::max(0.0f, b.y2 - b.y1);
    float uni = area_a + area_b - inter;
    return (uni > 0.0f) ? (inter / uni) : 0.0f;
}

inline int8_t quantizeF32ToI8(float f32, int32_t zp, float scale) {
    if (scale <= 0.0f) {
        return -128;
    }
    int32_t val = static_cast<int32_t>((f32 / scale) + static_cast<float>(zp));
    val = std::clamp<int32_t>(val, -128, 127);
    return static_cast<int8_t>(val);
}

inline float dequantizeI8ToF32(int8_t q, int32_t zp, float scale) {
    return (static_cast<float>(q) - static_cast<float>(zp)) * scale;
}

void applyClassAwareNms(std::vector<DetectionBox>& candidates, float nms_threshold,
                        InferResult& out) {
    std::sort(candidates.begin(), candidates.end(),
              [](const DetectionBox& a, const DetectionBox& b) { return a.score > b.score; });

    out.boxes.reserve(std::min<size_t>(32, candidates.size()));
    std::vector<bool> suppressed(candidates.size(), false);
    for (size_t i = 0; i < candidates.size() && out.boxes.size() < 32; ++i) {
        if (suppressed[i]) {
            continue;
        }
        out.boxes.push_back(candidates[i]);
        for (size_t j = i + 1; j < candidates.size(); ++j) {
            if (suppressed[j] || candidates[j].class_id != candidates[i].class_id) {
                continue;
            }
            if (computeIoU(candidates[i], candidates[j]) > nms_threshold) {
                suppressed[j] = true;
            }
        }
    }

    if (!out.boxes.empty()) {
        out.top_label = out.boxes[0].label;
        out.top_score = out.boxes[0].score;
    } else {
        out.top_label = "NONE";
        out.top_score = 0.0f;
    }
}

void computeDfl4(const float* raw, int dfl_len, float out_dist[4]) {
    float exp_t[32];
    for (int side = 0; side < 4; ++side) {
        const float* base = raw + side * dfl_len;
        float max_v = base[0];
        for (int k = 1; k < dfl_len; ++k) {
            if (base[k] > max_v) max_v = base[k];
        }
        float exp_sum = 0.0f;
        for (int k = 0; k < dfl_len; ++k) {
            exp_t[k] = std::exp(base[k] - max_v);
            exp_sum += exp_t[k];
        }
        float acc = 0.0f;
        if (exp_sum > 0.0f) {
            for (int k = 0; k < dfl_len; ++k) {
                acc += (exp_t[k] / exp_sum) * static_cast<float>(k);
            }
        }
        out_dist[side] = acc;
    }
}

}  // namespace

const char* RknnEngine::cocoClassName(int class_id) {
    if (class_id >= 0 && class_id < 80) {
        return kCocoNames[class_id];
    }
    return "obj";
}

RknnEngine::RknnEngine(Config cfg) : cfg_(std::move(cfg)) {}

RknnEngine::~RknnEngine() {
    cleanup();
}

bool RknnEngine::init() {
    cleanup();

    std::ifstream ifs(cfg_.model_path, std::ios::binary | std::ios::ate);
    if (!ifs.is_open()) {
        std::cerr << "[RKNN] Failed to open model: " << cfg_.model_path << "\n";
        return false;
    }
    std::streamsize sz = ifs.tellg();
    if (sz <= 0) {
        std::cerr << "[RKNN] Empty model file: " << cfg_.model_path << "\n";
        return false;
    }
    model_data_.resize(static_cast<size_t>(sz));
    ifs.seekg(0, std::ios::beg);
    if (!ifs.read(reinterpret_cast<char*>(model_data_.data()), sz)) {
        std::cerr << "[RKNN] Failed to read model bytes\n";
        cleanup();
        return false;
    }

    int ret = rknn_init(&ctx_, model_data_.data(), static_cast<uint32_t>(model_data_.size()), 0, nullptr);
    if (ret < 0) {
        std::cerr << "[RKNN] rknn_init failed: ret=" << ret << "\n";
        cleanup();
        return false;
    }

    ret = rknn_set_core_mask(ctx_, toCoreMask(cfg_.core_mode));
    if (ret < 0) {
        std::cerr << "[RKNN] rknn_set_core_mask(" << coreModeName(cfg_.core_mode)
                  << ") failed: ret=" << ret << "\n";
        cleanup();
        return false;
    }

    rknn_sdk_version ver{};
    if (rknn_query(ctx_, RKNN_QUERY_SDK_VERSION, &ver, sizeof(ver)) == RKNN_SUCC) {
        std::cout << "[RKNN] API=" << ver.api_version << " DRV=" << ver.drv_version
                  << " core=" << coreModeName(cfg_.core_mode) << "\n";
    }

    ret = rknn_query(ctx_, RKNN_QUERY_IN_OUT_NUM, &io_num_, sizeof(io_num_));
    if (ret != RKNN_SUCC || io_num_.n_input < 1 || io_num_.n_output < 1) {
        std::cerr << "[RKNN] RKNN_QUERY_IN_OUT_NUM failed: ret=" << ret << "\n";
        cleanup();
        return false;
    }

    std::memset(&input_attr_, 0, sizeof(input_attr_));
    input_attr_.index = 0;
    ret = rknn_query(ctx_, RKNN_QUERY_INPUT_ATTR, &input_attr_, sizeof(input_attr_));
    if (ret != RKNN_SUCC) {
        std::cerr << "[RKNN] RKNN_QUERY_INPUT_ATTR failed: ret=" << ret << "\n";
        cleanup();
        return false;
    }

    if (input_attr_.fmt == RKNN_TENSOR_NCHW) {
        in_c_ = input_attr_.dims[1];
        in_h_ = input_attr_.dims[2];
        in_w_ = input_attr_.dims[3];
    } else {
        in_h_ = input_attr_.dims[1];
        in_w_ = input_attr_.dims[2];
        in_c_ = input_attr_.dims[3];
    }
    if (in_w_ == 0 || in_h_ == 0 || in_c_ != 3) {
        std::cerr << "[RKNN] Unsupported input shape: " << in_w_ << "x" << in_h_ << "x" << in_c_ << "\n";
        cleanup();
        return false;
    }

    output_attrs_.resize(io_num_.n_output);
    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        std::memset(&output_attrs_[i], 0, sizeof(rknn_tensor_attr));
        output_attrs_[i].index = i;
        ret = rknn_query(ctx_, RKNN_QUERY_OUTPUT_ATTR, &output_attrs_[i], sizeof(rknn_tensor_attr));
        if (ret != RKNN_SUCC) {
            std::cerr << "[RKNN] RKNN_QUERY_OUTPUT_ATTR(" << i << ") failed: ret=" << ret << "\n";
            cleanup();
            return false;
        }
    }

    // 分配零拷贝输入 DMA-BUF：RGA 直接写入 RGB888 数据，NPU 直接读取
    const uint32_t in_bytes = in_w_ * in_h_ * in_c_;
    input_mem_ = rknn_create_mem(ctx_, in_bytes);
    if (!input_mem_ || input_mem_->fd < 0) {
        std::cerr << "[RKNN] rknn_create_mem(" << in_bytes << ") failed\n";
        cleanup();
        return false;
    }

    input_attr_.type = RKNN_TENSOR_UINT8;
    input_attr_.fmt = RKNN_TENSOR_NHWC;
    input_attr_.pass_through = 0;
    ret = rknn_set_io_mem(ctx_, input_mem_, &input_attr_);
    if (ret != RKNN_SUCC) {
        std::cerr << "[RKNN] rknn_set_io_mem(input) failed: ret=" << ret << "\n";
        cleanup();
        return false;
    }

    if ((io_num_.n_output == 6 || io_num_.n_output == 9) &&
        output_attrs_[0].n_dims == 4 &&
        (output_attrs_[0].dims[1] % 4 == 0) &&
        (output_attrs_[0].dims[1] / 4) >= 1 &&
        (output_attrs_[0].dims[1] / 4) <= 32 &&
        output_attrs_[1].n_dims == 4) {
        model_kind_ = ModelKind::kYoloV8;
    } else if (io_num_.n_output == 1 && output_attrs_[0].n_elems >= 2 &&
               output_attrs_[0].n_elems <= 10000) {
        model_kind_ = ModelKind::kClassifier;
    } else {
        model_kind_ = ModelKind::kUnknown;
    }

    use_native_int8_outputs_ = false;
    prealloc_out_bufs_.clear();
    if (model_kind_ == ModelKind::kYoloV8) {
        bool all_i8 = true;
        for (const auto& oa : output_attrs_) {
            if (oa.type != RKNN_TENSOR_INT8 ||
                oa.qnt_type != RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC ||
                oa.size == 0) {
                all_i8 = false;
                break;
            }
        }
        if (all_i8) {
            use_native_int8_outputs_ = true;
            prealloc_out_bufs_.resize(io_num_.n_output);
            for (uint32_t i = 0; i < io_num_.n_output; ++i) {
                prealloc_out_bufs_[i].resize(output_attrs_[i].size);
            }
        }
    }

    std::cout << "[RKNN] Loaded " << cfg_.model_path
              << " input=" << in_w_ << "x" << in_h_ << "x" << in_c_
              << " in_dmabuf_fd=" << input_mem_->fd
              << " outputs=" << io_num_.n_output
              << " mode=" << modelKindName(model_kind_)
              << " out_mode=" << (use_native_int8_outputs_ ? "int8_prealloc" : "fp32")
              << " conf=" << cfg_.conf_threshold
              << " nms=" << cfg_.nms_threshold << "\n";
    return true;
}

void RknnEngine::decodeYoloV8(const std::vector<rknn_output>& outputs,
                              const LetterboxMeta& lb, InferResult& out) const {
    const int output_per_branch = static_cast<int>(io_num_.n_output / 3);
    const int dfl_len = static_cast<int>(output_attrs_[0].dims[1] / 4);
    if (dfl_len < 1 || dfl_len > 32 || lb.scale <= 0.0f) {
        return;
    }

    std::vector<DetectionBox> candidates;
    candidates.reserve(64);
    float dfl_raw[4 * 32];
    float dist[4];

    for (int b = 0; b < 3; ++b) {
        const int box_idx = b * output_per_branch;
        const int score_idx = box_idx + 1;
        const int sum_idx = (output_per_branch == 3) ? (box_idx + 2) : -1;

        const auto& ba = output_attrs_[box_idx];
        const auto& sa = output_attrs_[score_idx];
        const int grid_h = static_cast<int>(ba.dims[2]);
        const int grid_w = static_cast<int>(ba.dims[3]);
        const int num_cls = static_cast<int>(sa.dims[1]);
        if (grid_h <= 0 || grid_w <= 0 || num_cls <= 0) {
            continue;
        }
        const int grid_len = grid_h * grid_w;
        const float stride = static_cast<float>(in_h_) / static_cast<float>(grid_h);

        const auto* box_ptr = static_cast<const float*>(outputs[box_idx].buf);
        const auto* score_ptr = static_cast<const float*>(outputs[score_idx].buf);
        const float* sum_ptr = (sum_idx >= 0)
                                   ? static_cast<const float*>(outputs[sum_idx].buf)
                                   : nullptr;
        if (!box_ptr || !score_ptr) {
            continue;
        }

        for (int i = 0; i < grid_h; ++i) {
            for (int j = 0; j < grid_w; ++j) {
                const int offset = i * grid_w + j;
                if (sum_ptr && sum_ptr[offset] < cfg_.conf_threshold) {
                    continue;
                }

                float max_score = cfg_.conf_threshold;
                int max_cls = -1;
                for (int c = 0; c < num_cls; ++c) {
                    float s = score_ptr[c * grid_len + offset];
                    if (s >= max_score) {
                        max_score = s;
                        max_cls = c;
                    }
                }
                if (max_cls < 0) {
                    continue;
                }

                for (int k = 0; k < dfl_len * 4; ++k) {
                    dfl_raw[k] = box_ptr[k * grid_len + offset];
                }
                computeDfl4(dfl_raw, dfl_len, dist);

                float x1 = (-dist[0] + static_cast<float>(j) + 0.5f) * stride;
                float y1 = (-dist[1] + static_cast<float>(i) + 0.5f) * stride;
                float x2 = (dist[2] + static_cast<float>(j) + 0.5f) * stride;
                float y2 = (dist[3] + static_cast<float>(i) + 0.5f) * stride;

                float ox1 = std::clamp((x1 - static_cast<float>(lb.pad_x)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_w));
                float oy1 = std::clamp((y1 - static_cast<float>(lb.pad_y)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_h));
                float ox2 = std::clamp((x2 - static_cast<float>(lb.pad_x)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_w));
                float oy2 = std::clamp((y2 - static_cast<float>(lb.pad_y)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_h));
                if ((ox2 - ox1) < 2.0f || (oy2 - oy1) < 2.0f) {
                    continue;
                }

                DetectionBox det;
                det.x1 = ox1;
                det.y1 = oy1;
                det.x2 = ox2;
                det.y2 = oy2;
                det.score = max_score;
                det.class_id = max_cls;
                det.label = cocoClassName(max_cls);
                candidates.push_back(std::move(det));
            }
        }
    }

    applyClassAwareNms(candidates, cfg_.nms_threshold, out);
}

void RknnEngine::decodeYoloV8Int8(const std::vector<rknn_output>& outputs,
                                  const LetterboxMeta& lb, InferResult& out) const {
    const int output_per_branch = static_cast<int>(io_num_.n_output / 3);
    const int dfl_len = static_cast<int>(output_attrs_[0].dims[1] / 4);
    if (dfl_len < 1 || dfl_len > 32 || lb.scale <= 0.0f) {
        return;
    }

    std::vector<DetectionBox> candidates;
    candidates.reserve(64);
    float dfl_raw[4 * 32];
    float dist[4];

    for (int b = 0; b < 3; ++b) {
        const int box_idx = b * output_per_branch;
        const int score_idx = box_idx + 1;
        const int sum_idx = (output_per_branch == 3) ? (box_idx + 2) : -1;

        const auto& ba = output_attrs_[box_idx];
        const auto& sa = output_attrs_[score_idx];
        const int grid_h = static_cast<int>(ba.dims[2]);
        const int grid_w = static_cast<int>(ba.dims[3]);
        const int num_cls = static_cast<int>(sa.dims[1]);
        if (grid_h <= 0 || grid_w <= 0 || num_cls <= 0) {
            continue;
        }
        const int grid_len = grid_h * grid_w;
        const float stride = static_cast<float>(in_h_) / static_cast<float>(grid_h);

        const int8_t score_thres_i8 = quantizeF32ToI8(cfg_.conf_threshold, sa.zp, sa.scale);
        const int8_t sum_thres_i8 =
            (sum_idx >= 0) ? quantizeF32ToI8(cfg_.conf_threshold,
                                             output_attrs_[sum_idx].zp,
                                             output_attrs_[sum_idx].scale)
                           : -128;

        const auto* box_ptr = static_cast<const int8_t*>(outputs[box_idx].buf);
        const auto* score_ptr = static_cast<const int8_t*>(outputs[score_idx].buf);
        const int8_t* sum_ptr = (sum_idx >= 0)
                                    ? static_cast<const int8_t*>(outputs[sum_idx].buf)
                                    : nullptr;
        if (!box_ptr || !score_ptr) {
            continue;
        }

        for (int i = 0; i < grid_h; ++i) {
            for (int j = 0; j < grid_w; ++j) {
                const int offset = i * grid_w + j;
                // 仅读 1 字节 score_sum 跳过 ~99% 背景网格，避免触碰类别/框张量
                if (sum_ptr && sum_ptr[offset] < sum_thres_i8) {
                    continue;
                }

                int8_t max_score_i8 = score_thres_i8;
                int max_cls = -1;
                for (int c = 0; c < num_cls; ++c) {
                    int8_t s = score_ptr[c * grid_len + offset];
                    if (s >= score_thres_i8 && (max_cls < 0 || s > max_score_i8)) {
                        max_score_i8 = s;
                        max_cls = c;
                    }
                }
                if (max_cls < 0) {
                    continue;
                }

                const float score = dequantizeI8ToF32(max_score_i8, sa.zp, sa.scale);
                if (score < cfg_.conf_threshold) {
                    continue;
                }

                for (int k = 0; k < dfl_len * 4; ++k) {
                    dfl_raw[k] = dequantizeI8ToF32(box_ptr[k * grid_len + offset],
                                                   ba.zp, ba.scale);
                }
                computeDfl4(dfl_raw, dfl_len, dist);

                float x1 = (-dist[0] + static_cast<float>(j) + 0.5f) * stride;
                float y1 = (-dist[1] + static_cast<float>(i) + 0.5f) * stride;
                float x2 = (dist[2] + static_cast<float>(j) + 0.5f) * stride;
                float y2 = (dist[3] + static_cast<float>(i) + 0.5f) * stride;

                float ox1 = std::clamp((x1 - static_cast<float>(lb.pad_x)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_w));
                float oy1 = std::clamp((y1 - static_cast<float>(lb.pad_y)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_h));
                float ox2 = std::clamp((x2 - static_cast<float>(lb.pad_x)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_w));
                float oy2 = std::clamp((y2 - static_cast<float>(lb.pad_y)) / lb.scale,
                                       0.0f, static_cast<float>(lb.src_h));
                if ((ox2 - ox1) < 2.0f || (oy2 - oy1) < 2.0f) {
                    continue;
                }

                DetectionBox det;
                det.x1 = ox1;
                det.y1 = oy1;
                det.x2 = ox2;
                det.y2 = oy2;
                det.score = score;
                det.class_id = max_cls;
                det.label = cocoClassName(max_cls);
                candidates.push_back(std::move(det));
            }
        }
    }

    applyClassAwareNms(candidates, cfg_.nms_threshold, out);
}

bool RknnEngine::infer(uint32_t cam_id, uint64_t generation, uint64_t sequence, uint64_t pts_ns,
                       const LetterboxMeta& lb, uint32_t rga_us, InferResult& out) {
    if (ctx_ == 0 || !input_mem_) {
        return false;
    }

    const uint64_t t0 = monotonicNowNs();
    int ret = rknn_run(ctx_, nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "[RKNN] rknn_run failed: ret=" << ret << "\n";
        return false;
    }

    std::vector<rknn_output> outputs(io_num_.n_output);
    for (uint32_t i = 0; i < io_num_.n_output; ++i) {
        outputs[i].index = i;
        if (use_native_int8_outputs_) {
            outputs[i].want_float = 0;
            outputs[i].is_prealloc = 1;
            outputs[i].buf = prealloc_out_bufs_[i].data();
            outputs[i].size = static_cast<uint32_t>(prealloc_out_bufs_[i].size());
        } else {
            outputs[i].want_float = 1;
            outputs[i].is_prealloc = 0;
        }
    }
    ret = rknn_outputs_get(ctx_, io_num_.n_output, outputs.data(), nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "[RKNN] rknn_outputs_get failed: ret=" << ret << "\n";
        return false;
    }

    out = InferResult{};
    out.cam_id = cam_id;
    out.generation = generation;
    out.sequence = sequence;
    out.pts_ns = pts_ns;
    out.rga_time_us = rga_us;
    out.lb_scale = lb.scale;
    out.lb_pad_x = lb.pad_x;
    out.lb_pad_y = lb.pad_y;

    if (model_kind_ == ModelKind::kYoloV8) {
        if (use_native_int8_outputs_) {
            decodeYoloV8Int8(outputs, lb, out);
        } else {
            decodeYoloV8(outputs, lb, out);
        }
    } else if (model_kind_ == ModelKind::kClassifier && outputs[0].buf != nullptr) {
        const auto* scores = static_cast<const float*>(outputs[0].buf);
        const uint32_t n = output_attrs_[0].n_elems;
        uint32_t best_idx = 0;
        float best_val = scores[0];
        for (uint32_t i = 1; i < n; ++i) {
            if (scores[i] > best_val) {
                best_val = scores[i];
                best_idx = i;
            }
        }
        out.top_label = "CLS#" + std::to_string(best_idx);
        out.top_score = best_val;
    } else {
        out.top_label = "OUT" + std::to_string(io_num_.n_output);
        out.top_score = 0.0f;
    }

    rknn_outputs_release(ctx_, io_num_.n_output, outputs.data());
    out.infer_time_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);
    return true;
}

void RknnEngine::cleanup() {
    if (ctx_ != 0) {
        if (input_mem_ != nullptr) {
            rknn_destroy_mem(ctx_, input_mem_);
            input_mem_ = nullptr;
        }
        rknn_destroy(ctx_);
        ctx_ = 0;
    }
    output_attrs_.clear();
    prealloc_out_bufs_.clear();
    use_native_int8_outputs_ = false;
    model_data_.clear();
    in_w_ = in_h_ = in_c_ = 0;
    model_kind_ = ModelKind::kUnknown;
}

}  // namespace vp

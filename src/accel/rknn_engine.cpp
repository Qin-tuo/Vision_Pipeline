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

}  // namespace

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

    is_classifier_ = (io_num_.n_output == 1 && output_attrs_[0].n_elems >= 2 &&
                      output_attrs_[0].n_elems <= 10000);

    std::cout << "[RKNN] Loaded " << cfg_.model_path
              << " input=" << in_w_ << "x" << in_h_ << "x" << in_c_
              << " in_dmabuf_fd=" << input_mem_->fd
              << " outputs=" << io_num_.n_output
              << " mode=" << (is_classifier_ ? "classifier" : "multi-output")
              << "\n";
    return true;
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
        outputs[i].want_float = 1;
        outputs[i].is_prealloc = 0;
    }
    ret = rknn_outputs_get(ctx_, io_num_.n_output, outputs.data(), nullptr);
    if (ret != RKNN_SUCC) {
        std::cerr << "[RKNN] rknn_outputs_get failed: ret=" << ret << "\n";
        return false;
    }
    const uint32_t infer_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);

    out = InferResult{};
    out.cam_id = cam_id;
    out.generation = generation;
    out.sequence = sequence;
    out.pts_ns = pts_ns;
    out.rga_time_us = rga_us;
    out.infer_time_us = infer_us;
    out.lb_scale = lb.scale;
    out.lb_pad_x = lb.pad_x;
    out.lb_pad_y = lb.pad_y;

    if (is_classifier_ && outputs[0].buf != nullptr) {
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
    model_data_.clear();
    in_w_ = in_h_ = in_c_ = 0;
    is_classifier_ = false;
}

}  // namespace vp

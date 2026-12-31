#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "accel/rga_processor.hpp"
#include "core/frame_set.hpp"
#include "rknn_api.h"

namespace vp {

enum class NpuCoreMode {
    kAuto,
    kCore0,
    kCore1,
    kCore01,
};

enum class ModelKind {
    kUnknown,
    kClassifier,
    kYoloV8,
};

/**
 * M5 RKNN Runtime 2.1.0 零拷贝异步推理引擎。
 * - 通过 rknn_create_mem() 分配输入 DMA-BUF（inputDmabufFd），供 RGA 直接写入；
 * - 自动识别分类模型（mobilenet_v1.rknn）与 YOLOv8 RKOPT 6/9 输出检测头（DFL+NMS+Letterbox 反映射）；
 * - 支持 NPU 核心调度对比（auto / core0 / core1 / core0+1）。
 */
class RknnEngine {
public:
    struct Config {
        std::string model_path;
        NpuCoreMode core_mode = NpuCoreMode::kAuto;
        float conf_threshold = 0.30f;
        float nms_threshold = 0.45f;
    };

    explicit RknnEngine(Config cfg);
    ~RknnEngine();

    RknnEngine(const RknnEngine&) = delete;
    RknnEngine& operator=(const RknnEngine&) = delete;

    bool init();
    void cleanup();

    bool infer(uint32_t cam_id, uint64_t generation, uint64_t sequence, uint64_t pts_ns,
               const LetterboxMeta& lb, uint32_t rga_us, InferResult& out);

    int inputDmabufFd() const { return input_mem_ ? input_mem_->fd : -1; }
    uint32_t inputWidth() const { return in_w_; }
    uint32_t inputHeight() const { return in_h_; }
    uint32_t inputChannels() const { return in_c_; }
    ModelKind modelKind() const { return model_kind_; }
    bool isClassifier() const { return model_kind_ == ModelKind::kClassifier; }

    static const char* cocoClassName(int class_id);

private:
    void decodeYoloV8(const std::vector<rknn_output>& outputs,
                      const LetterboxMeta& lb, InferResult& out) const;
    void decodeYoloV8Int8(const std::vector<rknn_output>& outputs,
                          const LetterboxMeta& lb, InferResult& out) const;

    Config cfg_;
    rknn_context ctx_ = 0;
    rknn_input_output_num io_num_{};
    rknn_tensor_attr input_attr_{};
    std::vector<rknn_tensor_attr> output_attrs_;
    rknn_tensor_mem* input_mem_ = nullptr;
    uint32_t in_w_ = 0;
    uint32_t in_h_ = 0;
    uint32_t in_c_ = 0;
    ModelKind model_kind_ = ModelKind::kUnknown;
    bool use_native_int8_outputs_ = false;
    std::vector<std::vector<int8_t>> prealloc_out_bufs_;
    std::vector<uint8_t> model_data_;
};

}  // namespace vp

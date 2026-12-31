#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "core/video_frame.hpp"

namespace vp {

/** 多摄同步后打包输出的一组帧（供拼图、双目/三目模型使用）。 */
struct FrameSet {
    uint64_t ref_pts_ns = 0;          // 本组参考时间戳（纳秒）
    uint64_t max_skew_ns = 0;         // 组内最晚帧与最早帧的时间偏差
    uint32_t expected_cameras = 0;    // 期望总路数
    uint32_t online_mask = 0;         // 当前在线摄像头 bitmask
    bool degraded = false;            // true 表示有离线/超时路，本组为降级输出
    std::vector<VideoFramePtr> frames;
};

struct DetectionBox {
    float x1 = 0.0f;
    float y1 = 0.0f;
    float x2 = 0.0f;
    float y2 = 0.0f;
    float score = 0.0f;
    int class_id = -1;
    std::string label;
};

/** 异步 AI 模型输出（仅回传轻量元数据与源帧时间戳，不阻塞显示帧率）。 */
struct InferResult {
    uint32_t cam_id = 0;
    uint64_t generation = 0;
    uint64_t sequence = 0;
    uint64_t pts_ns = 0;
    uint32_t rga_time_us = 0;
    uint32_t infer_time_us = 0;
    float lb_scale = 1.0f;
    int32_t lb_pad_x = 0;
    int32_t lb_pad_y = 0;
    std::string top_label;
    float top_score = 0.0f;
    std::vector<DetectionBox> boxes;
};

enum class CodecType : uint8_t {
    kRawNv12 = 0,
    kMjpeg = 1,
    kH264 = 2,
    kH265 = 3,
    kInferMeta = 4,
};

/** MPP 硬件编码输出的码流包（供本地录像与 Eth 网络发送）。 */
struct EncodedPacket {
    uint32_t cam_id = 0;
    uint64_t sequence = 0;
    uint64_t pts_ns = 0;
    CodecType codec_type = CodecType::kH264;
    bool is_keyframe = false;
    std::vector<uint8_t> payload;
};

}  // namespace vp

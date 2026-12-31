#pragma once

#include <cstdint>
#include <functional>

#include "core/frame_set.hpp"

namespace vp {

/**
 * 第 4 关（M4）占位：多摄时间戳滑窗同步器（ApproximateTime + 超时降级）。
 * TODO(M4): 按每路 pts_ns 在 max_skew_ms 滑窗内凑齐 FrameSet；
 *           某路断流超过 timeout_ms 时降级输出剩余路帧并告警，防止整机死锁。
 */
class FrameSyncer {
public:
    struct Config {
        uint32_t camera_count = 3;
        uint32_t max_skew_ms = 18;
        uint32_t timeout_ms = 50;
    };

    using SyncCallback = std::function<void(FrameSet)>;

    explicit FrameSyncer(Config cfg) : cfg_(cfg) {}

    void setCallback(SyncCallback cb) { callback_ = std::move(cb); }
    void pushFrame(VideoFramePtr /*frame*/) {}

private:
    Config cfg_;
    SyncCallback callback_;
};

}  // namespace vp

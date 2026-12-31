#pragma once

#include <cstdint>

namespace vp {

/**
 * 轻量运行指标统计（FPS、单帧提交耗时、丢帧数与进程 CPU%）。
 * TODO(M2): 实现基于 CLOCK_MONOTONIC 与 /proc/self/stat 的周期采样与打印。
 */
class Metrics {
public:
    void onFramePresented(uint64_t submit_time_us) {
        ++frame_count_;
        total_submit_us_ += submit_time_us;
    }

    void onFrameDropped() {
        ++drop_count_;
    }

    void resetWindow() {
        frame_count_ = 0;
        drop_count_ = 0;
        total_submit_us_ = 0;
    }

    uint64_t frameCount() const { return frame_count_; }
    uint64_t dropCount() const { return drop_count_; }
    double avgSubmitUs() const {
        return frame_count_ ? static_cast<double>(total_submit_us_) / frame_count_ : 0.0;
    }

private:
    uint64_t frame_count_ = 0;
    uint64_t drop_count_ = 0;
    uint64_t total_submit_us_ = 0;
};

}  // namespace vp

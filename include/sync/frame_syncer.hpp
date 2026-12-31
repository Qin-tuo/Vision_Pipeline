#pragma once

#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <vector>

#include "core/frame_set.hpp"

namespace vp {

/**
 * M4 多摄时间戳滑窗同步器（ApproximateTime + 独立组帧超时与断流降级）。
 * - 3x30fps 最坏相位偏差为 0/11/22ms，默认 max_skew_ms=25ms；
 * - 断流检测定时器与组帧超时定时器解耦，任一路断流后剩余健康路立即降级继续输出；
 * - 回调在互斥锁外触发，避免阻塞其他采集线程。
 */
class FrameSyncer {
public:
    struct Config {
        uint32_t camera_count = 3;
        uint32_t max_skew_ms = 25;
        uint32_t assembly_timeout_ms = 60;
        uint32_t disconnect_timeout_ms = 300;
        size_t max_queue_per_cam = 8;
    };

    struct Stats {
        uint64_t synced_sets = 0;
        uint64_t degraded_sets = 0;
        uint64_t dropped_stale_frames = 0;
        uint64_t disconnect_events = 0;
        uint64_t recovery_events = 0;
        uint64_t last_skew_us = 0;
        uint64_t max_skew_us = 0;
        uint32_t online_mask = 0;
    };

    using SyncCallback = std::function<void(FrameSet)>;

    explicit FrameSyncer(Config cfg);

    void setCallback(SyncCallback cb);
    void resetStart(uint64_t now_ns);
    void pushFrame(VideoFramePtr frame);
    void tick(uint64_t now_ns);
    Stats stats() const;

private:
    struct CamState {
        std::deque<VideoFramePtr> queue;
        uint64_t last_rx_ns = 0;
        bool ever_seen = false;
        bool online = true;
    };

    void tryMatchLocked(std::vector<FrameSet>& out_sets);
    bool buildBestMatchLocked(const std::vector<uint32_t>& online_cams,
                              FrameSet& out_set);
    void refreshOnlineMaskLocked();

    Config cfg_;
    uint64_t max_skew_ns_ = 0;
    uint64_t assembly_timeout_ns_ = 0;
    uint64_t disconnect_timeout_ns_ = 0;
    uint64_t start_ns_ = 0;

    mutable std::mutex mutex_;
    SyncCallback callback_;
    std::vector<CamState> cams_;
    Stats stats_{};
};

}  // namespace vp

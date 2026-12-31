#pragma once

#include <cstdint>
#include <linux/videodev2.h>

#include "capture/frame_source.hpp"

namespace vp {

/**
 * M4 虚拟摄像头源：使用 timerfd 按指定帧率、相位偏移和故障注入窗口产生帧元数据，
 * 配合真实 IMX415 验证 >=3 路并发采集、ApproximateTime 滑窗同步及断流恢复降级。
 */
class MockCameraSource : public IFrameSource {
public:
    struct Config {
        uint32_t cam_id = 1;
        uint32_t width = 1920;
        uint32_t height = 1080;
        uint32_t fps = 30;
        uint32_t phase_offset_ms = 0;
        double drop_start_sec = 0.0;     // 0 表示不注入断流
        double drop_duration_sec = 0.0;  // 断流持续时长（秒）
    };

    explicit MockCameraSource(Config cfg);
    ~MockCameraSource() override;

    MockCameraSource(const MockCameraSource&) = delete;
    MockCameraSource& operator=(const MockCameraSource&) = delete;

    bool init() override;
    bool start() override;
    void stop() override;
    void cleanup();

    int fd() const override { return timer_fd_; }
    uint32_t camId() const override { return cfg_.cam_id; }
    VideoFramePtr dequeue() override;

    uint64_t emittedCount() const { return emitted_; }
    uint64_t droppedSimCount() const { return dropped_sim_; }

private:
    Config cfg_;
    int timer_fd_ = -1;
    bool running_ = false;
    uint64_t start_ns_ = 0;
    uint64_t seq_ = 0;
    uint64_t emitted_ = 0;
    uint64_t dropped_sim_ = 0;
};

}  // namespace vp

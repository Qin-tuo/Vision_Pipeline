#include "capture/mock_camera.hpp"

#include <cerrno>
#include <cstring>
#include <iostream>
#include <sys/timerfd.h>
#include <time.h>
#include <unistd.h>

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

}  // namespace

MockCameraSource::MockCameraSource(Config cfg) : cfg_(cfg) {}

MockCameraSource::~MockCameraSource() {
    cleanup();
}

bool MockCameraSource::init() {
    cleanup();
    if (cfg_.fps == 0) {
        std::cerr << "[MOCK] cam" << cfg_.cam_id << " fps must be > 0\n";
        return false;
    }
    timer_fd_ = timerfd_create(CLOCK_MONOTONIC, TFD_NONBLOCK | TFD_CLOEXEC);
    if (timer_fd_ < 0) {
        std::cerr << "[MOCK] cam" << cfg_.cam_id << " timerfd_create failed: "
                  << std::strerror(errno) << "\n";
        return false;
    }
    return true;
}

bool MockCameraSource::start() {
    if (timer_fd_ < 0) {
        return false;
    }
    start_ns_ = monotonicNowNs();
    const uint64_t period_ns = 1000000000ULL / cfg_.fps;
    const uint64_t init_ns =
        (cfg_.phase_offset_ms > 0) ? (static_cast<uint64_t>(cfg_.phase_offset_ms) * 1000000ULL)
                                   : period_ns;

    struct itimerspec its{};
    its.it_value.tv_sec = static_cast<time_t>(init_ns / 1000000000ULL);
    its.it_value.tv_nsec = static_cast<long>(init_ns % 1000000000ULL);
    its.it_interval.tv_sec = static_cast<time_t>(period_ns / 1000000000ULL);
    its.it_interval.tv_nsec = static_cast<long>(period_ns % 1000000000ULL);

    if (timerfd_settime(timer_fd_, 0, &its, nullptr) < 0) {
        std::cerr << "[MOCK] cam" << cfg_.cam_id << " timerfd_settime failed: "
                  << std::strerror(errno) << "\n";
        return false;
    }
    running_ = true;
    std::cout << "[MOCK] cam" << cfg_.cam_id << " started: "
              << cfg_.width << "x" << cfg_.height << "@" << cfg_.fps
              << "Hz phase=" << cfg_.phase_offset_ms << "ms";
    if (cfg_.drop_duration_sec > 0.0) {
        std::cout << " drop=[" << cfg_.drop_start_sec << "s, +"
                  << cfg_.drop_duration_sec << "s]";
    }
    std::cout << "\n";
    return true;
}

VideoFramePtr MockCameraSource::dequeue() {
    if (!running_ || timer_fd_ < 0) {
        return nullptr;
    }
    uint64_t expirations = 0;
    ssize_t n = read(timer_fd_, &expirations, sizeof(expirations));
    if (n != static_cast<ssize_t>(sizeof(expirations))) {
        return nullptr;
    }

    const uint64_t now_ns = monotonicNowNs();
    const double elapsed_sec = static_cast<double>(now_ns - start_ns_) / 1e9;

    // 故障注入窗口：静默吞掉帧模拟真实断流，窗口结束后自动恢复
    if (cfg_.drop_duration_sec > 0.0 &&
        elapsed_sec >= cfg_.drop_start_sec &&
        elapsed_sec < (cfg_.drop_start_sec + cfg_.drop_duration_sec)) {
        dropped_sim_ += expirations;
        return nullptr;
    }

    auto frame = std::make_shared<VideoFrame>();
    frame->cam_id = cfg_.cam_id;
    frame->stream_id = 0;
    frame->slot_index = 0;
    frame->generation = 1;
    frame->sequence = seq_++;
    frame->pts_ns = now_ns;
    frame->dq_mono_ns = now_ns;
    frame->ts_is_monotonic = true;
    frame->width = cfg_.width;
    frame->height = cfg_.height;
    frame->stride = cfg_.width;
    frame->fourcc = V4L2_PIX_FMT_NV12;
    ++emitted_;
    return frame;
}

void MockCameraSource::stop() {
    if (!running_ || timer_fd_ < 0) {
        return;
    }
    struct itimerspec its{};
    timerfd_settime(timer_fd_, 0, &its, nullptr);
    running_ = false;
}

void MockCameraSource::cleanup() {
    stop();
    if (timer_fd_ >= 0) {
        close(timer_fd_);
        timer_fd_ = -1;
    }
}

}  // namespace vp

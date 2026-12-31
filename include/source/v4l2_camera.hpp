#pragma once

#include <cstdint>
#include <string>

#include "source/frame_source.hpp"

namespace vp {

/**
 * 第 2 关（M2）占位：封装 V4L2 MPLANE 采集、MMAP 映射与 VIDIOC_EXPBUF 导出。
 * TODO(M2): 在 src/source/v4l2_camera.cpp 实现：
 *   1. open() + VIDIOC_QUERYCAP
 *   2. VIDIOC_S_FMT（记录驱动回填的 bytesperline 与 sizeimage）
 *   3. VIDIOC_REQBUFS(MMAP) + mmap + 可选 VIDIOC_EXPBUF
 *   4. dequeue() 包装 std::shared_ptr<VideoFrame> 并绑定自定义 Deleter 自动 QBUF
 */
class V4l2Camera : public IFrameSource {
public:
    struct Config {
        uint32_t cam_id = 0;
        std::string device = "/dev/video33";
        uint32_t width = 1024;
        uint32_t height = 600;
        uint32_t fourcc = 0;        // 例如 V4L2_PIX_FMT_NV12
        uint32_t buffer_count = 6;  // 多消费者并发建议 6~8 槽位
        bool export_dmabuf = true;
    };

    explicit V4l2Camera(Config cfg) : cfg_(std::move(cfg)) {}
    ~V4l2Camera() override = default;

    V4l2Camera(const V4l2Camera&) = delete;
    V4l2Camera& operator=(const V4l2Camera&) = delete;

    bool init() override { return false; }
    bool start() override { return false; }
    void stop() override {}
    int fd() const override { return fd_; }
    uint32_t camId() const override { return cfg_.cam_id; }
    VideoFramePtr dequeue() override { return nullptr; }

private:
    Config cfg_;
    int fd_ = -1;
};

}  // namespace vp

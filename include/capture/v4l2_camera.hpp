#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <linux/videodev2.h>

#include "capture/frame_source.hpp"
#include "core/recycle_queue.hpp"

namespace vp {

/**
 * M2 核心采集模块：封装 V4L2 连续单平面 NV12（MPLANE, num_planes=1）采集、
 * MMAP 映射（copy 模式）或 VIDIOC_EXPBUF 导出（zerocopy 模式）与代次安全归还。
 */
class V4l2Camera : public IFrameSource {
public:
    struct Config {
        uint32_t cam_id = 0;
        uint32_t stream_id = 0;
        std::string device = "/dev/video33";
        uint32_t width = 1920;
        uint32_t height = 1080;
        uint32_t fourcc = V4L2_PIX_FMT_NV12;
        uint32_t buffer_count = 6;
        bool export_dmabuf = true;
        bool mmap_buffers = false;
        std::string sensor_subdev;       // 空字符串表示自动查找唯一支持 HFLIP/VFLIP 的 subdev
        bool hflip = false;              // 传感器水平镜像（V4L2_CID_HFLIP）
        bool vflip = false;              // 传感器垂直翻转（V4L2_CID_VFLIP）
        bool transform_requested = false;  // 用户显式指定了 --rotate/--flip/--sensor-subdev
    };

    explicit V4l2Camera(Config cfg);
    ~V4l2Camera() override;

    V4l2Camera(const V4l2Camera&) = delete;
    V4l2Camera& operator=(const V4l2Camera&) = delete;

    bool init() override;
    bool start() override;
    void stop() override;
    void cleanup();

    // 在采集线程中回收已释放的槽位（核对 generation 后才执行 VIDIOC_QBUF）
    void reclaimReturnedBuffers();

    int fd() const override { return fd_; }
    uint32_t camId() const override { return cfg_.cam_id; }
    VideoFramePtr dequeue() override;

    // 供启动期 DRM 一次性预绑定 fb_id
    std::vector<VideoFrame>& slots() { return slots_; }
    const std::vector<VideoFrame>& slots() const { return slots_; }

    uint32_t width() const { return width_; }
    uint32_t height() const { return height_; }
    uint32_t stride() const { return stride_; }
    uint32_t fourcc() const { return fourcc_; }
    uint32_t quantization() const { return quantization_; }
    uint32_t ycbcrEnc() const { return ycbcr_enc_; }
    uint32_t inFlight() const { return in_flight_; }
    uint32_t peakInFlight() const { return peak_in_flight_; }
    uint64_t generation() const { return generation_; }

private:
    bool configureSensorTransform();
    void resetSensorTransform();
    bool queueSlot(uint32_t slot_index);

    Config cfg_;
    int fd_ = -1;
    bool streaming_ = false;
    uint64_t generation_ = 0;

    uint32_t width_ = 0;
    uint32_t height_ = 0;
    uint32_t stride_ = 0;
    uint32_t fourcc_ = 0;
    uint32_t quantization_ = V4L2_QUANTIZATION_DEFAULT;
    uint32_t ycbcr_enc_ = V4L2_YCBCR_ENC_DEFAULT;
    size_t plane_length_ = 0;

    uint32_t in_flight_ = 0;
    uint32_t peak_in_flight_ = 0;

    std::vector<VideoFrame> slots_;
    std::vector<bool> slot_in_user_;
    std::shared_ptr<RecycleQueue> recycle_queue_;
    std::vector<RecycleToken> reclaim_scratch_;
    std::string resolved_ctrl_dev_;
    bool applied_non_default_flip_ = false;
};

}  // namespace vp

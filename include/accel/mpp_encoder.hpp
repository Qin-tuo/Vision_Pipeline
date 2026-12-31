#pragma once

#include <cstddef>
#include <cstdint>

#include "core/frame_set.hpp"

// 前置声明，避免把 Rockchip 厂商头文件泄漏给上层模块
struct MppCtx_t;
typedef void* MppCtx;
struct MppApi_t;
typedef struct MppApi_t MppApi;
typedef void* MppEncCfg;

namespace vp {

/**
 * M6 Rockchip MPP 硬件编码器（H.264 / H.265 / MJPEG）。
 * - 使用 MPP_BUFFER_TYPE_EXT_DMA 直接零拷贝导入 NV12 DMA-BUF；
 * - 强制无 B 帧、EACH_IDR 输出 SPS/PPS/VPS，便于 RTSP/WebRTC/UDP 即时起播；
 * - 严禁直接修改共享 V4L2 NV12；如需烧录 OSD/框，由调用方先通过 RGA 拷贝到编码器私有 NV12 缓冲。
 */
class MppEncoder {
public:
    struct Config {
        uint32_t width = 1920;
        uint32_t height = 1080;
        uint32_t stride = 1920;
        uint32_t fps = 30;
        uint32_t bitrate_kbps = 4000;
        uint32_t gop = 30;
        CodecType codec = CodecType::kH264;  // kH264 | kH265 | kMjpeg
    };

    explicit MppEncoder(Config cfg);
    ~MppEncoder();

    MppEncoder(const MppEncoder&) = delete;
    MppEncoder& operator=(const MppEncoder&) = delete;

    bool init();
    void cleanup();

    bool encodeDmabuf(int dmabuf_fd, size_t size_bytes, uint32_t cam_id,
                      uint64_t seq, uint64_t pts_ns, EncodedPacket& out_pkt,
                      uint32_t* out_us = nullptr);

    bool requestIdr();
    CodecType codec() const { return cfg_.codec; }

private:
    Config cfg_;
    MppCtx ctx_ = nullptr;
    MppApi* mpi_ = nullptr;
    MppEncCfg enc_cfg_ = nullptr;
};

}  // namespace vp

#pragma once

#include <cstdint>
#include <string>
#include <sys/types.h>

#include "core/frame_set.hpp"

namespace vp {

/**
 * M6 RTSP 推流器（ffmpeg -c:v copy 无转码直推 MediaMTX）。
 * - 零 CPU 重编码：直接把 MPP 输出的 H.264/H.265 Annex-B 码流喂入 ffmpeg stdin；
 * - MediaMTX 收到 RTSP 后自动提供浏览器 WebRTC（:8889）与多端 RTSP（:8554）拉流。
 */
class RtspPusher {
public:
    RtspPusher() = default;
    ~RtspPusher();

    RtspPusher(const RtspPusher&) = delete;
    RtspPusher& operator=(const RtspPusher&) = delete;

    bool start(const std::string& rtsp_url, CodecType codec, uint32_t fps);
    bool push(const EncodedPacket& pkt);
    void stop();

    uint64_t bytesPushed() const { return bytes_pushed_; }
    uint64_t packetsPushed() const { return packets_pushed_; }

private:
    int pipe_fd_ = -1;
    pid_t child_pid_ = -1;
    uint64_t bytes_pushed_ = 0;
    uint64_t packets_pushed_ = 0;
};

}  // namespace vp

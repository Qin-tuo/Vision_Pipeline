#pragma once

#include <cstdint>

#include "core/frame_set.hpp"

namespace vp {

/** 自定义以太网图传统一帧头（网络字节序建议在实现层统一 hton/ntoh 处理）。 */
struct __attribute__((packed)) EthFrameHeader {
    uint32_t magic;       // 固定魔数，如 0x56503031 ("VP01")
    uint8_t version;      // 协议版本
    uint8_t cam_id;       // 摄像头编号
    uint8_t stream_type;  // 对应 CodecType
    uint8_t flags;        // bit0: is_keyframe
    uint64_t sequence;    // 帧序号
    uint64_t pts_ns;      // CLOCK_MONOTONIC 时间戳（纳秒）
    uint16_t frag_idx;    // 分片索引（UDP 分片单包 MTU <= 1400B）
    uint16_t frag_total;  // 总分片数
    uint32_t payload_len; // 本包载荷字节数
    uint32_t crc32;       // 校验和
};

/** 第 6 关（M6）抽象发送接口：可插拔实现 UDP / TCP / RTSP。 */
class IEthTransport {
public:
    virtual ~IEthTransport() = default;

    virtual bool open() = 0;
    virtual bool sendPacket(const EncodedPacket& pkt) = 0;
    virtual bool sendInferResult(const InferResult& res) = 0;
    virtual void close() = 0;
};

}  // namespace vp

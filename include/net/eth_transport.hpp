#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/socket.h>
#include <netinet/in.h>

#include "core/frame_set.hpp"

namespace vp {

static constexpr uint32_t kEthMagicVP01 = 0x56503031u;  // "VP01"
static constexpr uint8_t kEthProtoVersion = 1;
static constexpr size_t kEthHeaderSize = 36;
static constexpr size_t kEthUdpMaxPacket = 1400;
static constexpr size_t kEthUdpMaxPayload = kEthUdpMaxPacket - kEthHeaderSize;

/** 自定义以太网图传统一帧头（线上统一为网络大端字节序）。 */
struct __attribute__((packed)) EthFrameHeader {
    uint32_t magic;       // 固定魔数 0x56503031 ("VP01")
    uint8_t version;      // 协议版本
    uint8_t cam_id;       // 摄像头编号
    uint8_t stream_type;  // 对应 CodecType
    uint8_t flags;        // bit0: is_keyframe
    uint64_t sequence;    // 帧序号
    uint64_t pts_ns;      // CLOCK_MONOTONIC 时间戳（纳秒）
    uint16_t frag_idx;    // 分片索引（UDP 分片单包 MTU <= 1400B）
    uint16_t frag_total;  // 总分片数
    uint32_t payload_len; // 本包载荷字节数
    uint32_t crc32;       // IEEE CRC32（header[crc32=0] + payload）
};
static_assert(sizeof(EthFrameHeader) == kEthHeaderSize, "EthFrameHeader must be 36 bytes");

uint32_t ethCrc32(const uint8_t* data, size_t len, uint32_t init = 0);
void packEthHeaderBE(const EthFrameHeader& hdr, uint8_t out[kEthHeaderSize]);
std::string serializeInferMeta(const InferResult& res);

/** M6 抽象发送接口：统一支持 UDP 分片与 TCP 流。 */
class IEthTransport {
public:
    virtual ~IEthTransport() = default;

    virtual bool open() = 0;
    virtual bool sendPacket(const EncodedPacket& pkt) = 0;
    virtual bool sendInferResult(const InferResult& res) = 0;
    virtual void close() = 0;

    virtual uint64_t packetsSent() const = 0;
    virtual uint64_t bytesSent() const = 0;
    virtual uint64_t sendErrors() const = 0;
};

class UdpEthTransport : public IEthTransport {
public:
    UdpEthTransport(std::string host, uint16_t port);
    ~UdpEthTransport() override;

    bool open() override;
    bool sendPacket(const EncodedPacket& pkt) override;
    bool sendInferResult(const InferResult& res) override;
    void close() override;

    uint64_t packetsSent() const override { return pkts_sent_; }
    uint64_t bytesSent() const override { return bytes_sent_; }
    uint64_t sendErrors() const override { return errors_; }

private:
    bool sendRaw(uint8_t cam_id, CodecType type, bool is_key, uint64_t seq, uint64_t pts_ns,
                 const uint8_t* data, size_t len);

    std::string host_;
    uint16_t port_ = 0;
    int fd_ = -1;
    struct sockaddr_in addr_{};
    uint64_t pkts_sent_ = 0;
    uint64_t bytes_sent_ = 0;
    uint64_t errors_ = 0;
};

class TcpEthTransport : public IEthTransport {
public:
    TcpEthTransport(std::string host, uint16_t port);
    ~TcpEthTransport() override;

    bool open() override;
    bool sendPacket(const EncodedPacket& pkt) override;
    bool sendInferResult(const InferResult& res) override;
    void close() override;

    uint64_t packetsSent() const override { return pkts_sent_; }
    uint64_t bytesSent() const override { return bytes_sent_; }
    uint64_t sendErrors() const override { return errors_; }

private:
    bool sendRaw(uint8_t cam_id, CodecType type, bool is_key, uint64_t seq, uint64_t pts_ns,
                 const uint8_t* data, size_t len);
    bool sendAll(const uint8_t* data, size_t len);

    std::string host_;
    uint16_t port_ = 0;
    int fd_ = -1;
    uint64_t pkts_sent_ = 0;
    uint64_t bytes_sent_ = 0;
    uint64_t errors_ = 0;
};

}  // namespace vp

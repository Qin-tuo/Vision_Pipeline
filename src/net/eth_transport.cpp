#include "net/eth_transport.hpp"

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <sys/time.h>
#include <unistd.h>
#include <vector>

namespace vp {

namespace {

inline void putBE16(uint8_t* p, uint16_t v) {
    p[0] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[1] = static_cast<uint8_t>(v & 0xFF);
}

inline void putBE32(uint8_t* p, uint32_t v) {
    p[0] = static_cast<uint8_t>((v >> 24) & 0xFF);
    p[1] = static_cast<uint8_t>((v >> 16) & 0xFF);
    p[2] = static_cast<uint8_t>((v >> 8) & 0xFF);
    p[3] = static_cast<uint8_t>(v & 0xFF);
}

inline void putBE64(uint8_t* p, uint64_t v) {
    putBE32(p, static_cast<uint32_t>((v >> 32) & 0xFFFFFFFFu));
    putBE32(p + 4, static_cast<uint32_t>(v & 0xFFFFFFFFu));
}

}  // namespace

uint32_t ethCrc32(const uint8_t* data, size_t len, uint32_t init) {
    uint32_t crc = ~init;
    for (size_t i = 0; i < len; ++i) {
        crc ^= data[i];
        for (int b = 0; b < 8; ++b) {
            crc = (crc & 1u) ? ((crc >> 1) ^ 0xEDB88320u) : (crc >> 1);
        }
    }
    return ~crc;
}

void packEthHeaderBE(const EthFrameHeader& hdr, uint8_t out[kEthHeaderSize]) {
    putBE32(out + 0, hdr.magic);
    out[4] = hdr.version;
    out[5] = hdr.cam_id;
    out[6] = hdr.stream_type;
    out[7] = hdr.flags;
    putBE64(out + 8, hdr.sequence);
    putBE64(out + 16, hdr.pts_ns);
    putBE16(out + 24, hdr.frag_idx);
    putBE16(out + 26, hdr.frag_total);
    putBE32(out + 28, hdr.payload_len);
    putBE32(out + 32, hdr.crc32);
}

std::string serializeInferMeta(const InferResult& res) {
    std::string out;
    out.reserve(512);
    char head[256];
    std::snprintf(head, sizeof(head),
                  "{\"cam\":%u,\"seq\":%llu,\"pts_ns\":%llu,\"rga_us\":%u,\"infer_us\":%u,"
                  "\"top\":\"%s\",\"score\":%.4f,\"count\":%zu,\"boxes\":[",
                  res.cam_id,
                  static_cast<unsigned long long>(res.sequence),
                  static_cast<unsigned long long>(res.pts_ns),
                  res.rga_time_us, res.infer_time_us,
                  res.top_label.c_str(), res.top_score, res.boxes.size());
    out += head;
    const size_t limit = std::min<size_t>(8, res.boxes.size());
    for (size_t i = 0; i < limit; ++i) {
        const auto& b = res.boxes[i];
        char item[128];
        std::snprintf(item, sizeof(item),
                      "%s{\"cls\":\"%s\",\"s\":%.2f,\"x1\":%.0f,\"y1\":%.0f,\"x2\":%.0f,\"y2\":%.0f}",
                      (i ? "," : ""), b.label.c_str(), b.score, b.x1, b.y1, b.x2, b.y2);
        out += item;
    }
    out += "]}";
    return out;
}

// ==================== UdpEthTransport ====================

UdpEthTransport::UdpEthTransport(std::string host, uint16_t port)
    : host_(std::move(host)), port_(port) {}

UdpEthTransport::~UdpEthTransport() {
    close();
}

bool UdpEthTransport::open() {
    close();
    fd_ = socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
        std::cerr << "[ETH-UDP] socket() failed: " << std::strerror(errno) << "\n";
        return false;
    }
    std::memset(&addr_, 0, sizeof(addr_));
    addr_.sin_family = AF_INET;
    addr_.sin_port = htons(port_);
    if (inet_pton(AF_INET, host_.c_str(), &addr_.sin_addr) != 1) {
        std::cerr << "[ETH-UDP] Invalid IPv4 address: " << host_ << "\n";
        close();
        return false;
    }
    std::cout << "[ETH-UDP] Opened target " << host_ << ":" << port_
              << " (VP01, MTU<=" << kEthUdpMaxPacket << ")\n";
    return true;
}

bool UdpEthTransport::sendRaw(uint8_t cam_id, CodecType type, bool is_key, uint64_t seq,
                              uint64_t pts_ns, const uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) {
        return false;
    }
    const size_t total = (len + kEthUdpMaxPayload - 1) / kEthUdpMaxPayload;
    if (total > 65535) {
        ++errors_;
        return false;
    }
    uint8_t pkt_buf[kEthUdpMaxPacket];
    for (size_t i = 0; i < total; ++i) {
        size_t off = i * kEthUdpMaxPayload;
        size_t chunk = std::min(kEthUdpMaxPayload, len - off);

        EthFrameHeader hdr{};
        hdr.magic = kEthMagicVP01;
        hdr.version = kEthProtoVersion;
        hdr.cam_id = cam_id;
        hdr.stream_type = static_cast<uint8_t>(type);
        hdr.flags = is_key ? 1 : 0;
        hdr.sequence = seq;
        hdr.pts_ns = pts_ns;
        hdr.frag_idx = static_cast<uint16_t>(i);
        hdr.frag_total = static_cast<uint16_t>(total);
        hdr.payload_len = static_cast<uint32_t>(chunk);
        hdr.crc32 = 0;

        packEthHeaderBE(hdr, pkt_buf);
        std::memcpy(pkt_buf + kEthHeaderSize, data + off, chunk);
        uint32_t crc = ethCrc32(pkt_buf, kEthHeaderSize + chunk);
        putBE32(pkt_buf + 32, crc);

        ssize_t n = sendto(fd_, pkt_buf, kEthHeaderSize + chunk, MSG_NOSIGNAL,
                           reinterpret_cast<const struct sockaddr*>(&addr_), sizeof(addr_));
        if (n < 0) {
            ++errors_;
            return false;
        }
        ++pkts_sent_;
        bytes_sent_ += static_cast<uint64_t>(n);
    }
    return true;
}

bool UdpEthTransport::sendPacket(const EncodedPacket& pkt) {
    return sendRaw(static_cast<uint8_t>(pkt.cam_id), pkt.codec_type, pkt.is_keyframe,
                   pkt.sequence, pkt.pts_ns, pkt.payload.data(), pkt.payload.size());
}

bool UdpEthTransport::sendInferResult(const InferResult& res) {
    std::string meta = serializeInferMeta(res);
    return sendRaw(static_cast<uint8_t>(res.cam_id), CodecType::kInferMeta, false,
                   res.sequence, res.pts_ns,
                   reinterpret_cast<const uint8_t*>(meta.data()), meta.size());
}

void UdpEthTransport::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

// ==================== TcpEthTransport ====================

TcpEthTransport::TcpEthTransport(std::string host, uint16_t port)
    : host_(std::move(host)), port_(port) {}

TcpEthTransport::~TcpEthTransport() {
    close();
}

bool TcpEthTransport::open() {
    close();
    fd_ = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (fd_ < 0) {
        std::cerr << "[ETH-TCP] socket() failed: " << std::strerror(errno) << "\n";
        return false;
    }
    struct timeval tv{1, 0};
    setsockopt(fd_, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

    struct sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_port = htons(port_);
    if (inet_pton(AF_INET, host_.c_str(), &addr.sin_addr) != 1) {
        std::cerr << "[ETH-TCP] Invalid IPv4 address: " << host_ << "\n";
        close();
        return false;
    }
    if (connect(fd_, reinterpret_cast<const struct sockaddr*>(&addr), sizeof(addr)) != 0) {
        std::cerr << "[ETH-TCP] connect(" << host_ << ":" << port_
                  << ") failed: " << std::strerror(errno) << "\n";
        close();
        return false;
    }
    std::cout << "[ETH-TCP] Connected to " << host_ << ":" << port_ << " (VP01)\n";
    return true;
}

bool TcpEthTransport::sendAll(const uint8_t* data, size_t len) {
    size_t off = 0;
    while (off < len) {
        ssize_t n = send(fd_, data + off, len - off, MSG_NOSIGNAL);
        if (n < 0) {
            if (errno == EINTR) continue;
            return false;
        }
        off += static_cast<size_t>(n);
    }
    return true;
}

bool TcpEthTransport::sendRaw(uint8_t cam_id, CodecType type, bool is_key, uint64_t seq,
                              uint64_t pts_ns, const uint8_t* data, size_t len) {
    if (fd_ < 0 || !data || len == 0) {
        return false;
    }
    EthFrameHeader hdr{};
    hdr.magic = kEthMagicVP01;
    hdr.version = kEthProtoVersion;
    hdr.cam_id = cam_id;
    hdr.stream_type = static_cast<uint8_t>(type);
    hdr.flags = is_key ? 1 : 0;
    hdr.sequence = seq;
    hdr.pts_ns = pts_ns;
    hdr.frag_idx = 0;
    hdr.frag_total = 1;
    hdr.payload_len = static_cast<uint32_t>(len);
    hdr.crc32 = 0;

    uint8_t hdr_bytes[kEthHeaderSize];
    packEthHeaderBE(hdr, hdr_bytes);
    uint32_t crc = ethCrc32(hdr_bytes, kEthHeaderSize);
    crc = ethCrc32(data, len, crc);
    putBE32(hdr_bytes + 32, crc);

    if (!sendAll(hdr_bytes, kEthHeaderSize) || !sendAll(data, len)) {
        ++errors_;
        return false;
    }
    ++pkts_sent_;
    bytes_sent_ += static_cast<uint64_t>(kEthHeaderSize + len);
    return true;
}

bool TcpEthTransport::sendPacket(const EncodedPacket& pkt) {
    return sendRaw(static_cast<uint8_t>(pkt.cam_id), pkt.codec_type, pkt.is_keyframe,
                   pkt.sequence, pkt.pts_ns, pkt.payload.data(), pkt.payload.size());
}

bool TcpEthTransport::sendInferResult(const InferResult& res) {
    std::string meta = serializeInferMeta(res);
    return sendRaw(static_cast<uint8_t>(res.cam_id), CodecType::kInferMeta, false,
                   res.sequence, res.pts_ns,
                   reinterpret_cast<const uint8_t*>(meta.data()), meta.size());
}

void TcpEthTransport::close() {
    if (fd_ >= 0) {
        ::close(fd_);
        fd_ = -1;
    }
}

}  // namespace vp

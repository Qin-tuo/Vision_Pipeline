#include "accel/mpp_encoder.hpp"

#include <cstring>
#include <iostream>
#include <time.h>

#include "mpp_buffer.h"
#include "mpp_frame.h"
#include "mpp_meta.h"
#include "mpp_packet.h"
#include "rk_mpi.h"
#include "rk_venc_cfg.h"
#include "rk_venc_cmd.h"

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

MppCodingType toMppCoding(CodecType c) {
    switch (c) {
        case CodecType::kH265:  return MPP_VIDEO_CodingHEVC;
        case CodecType::kMjpeg: return MPP_VIDEO_CodingMJPEG;
        case CodecType::kH264:
        default:                return MPP_VIDEO_CodingAVC;
    }
}

const char* codecName(CodecType c) {
    switch (c) {
        case CodecType::kH265:  return "H265";
        case CodecType::kMjpeg: return "MJPEG";
        case CodecType::kH264:
        default:                return "H264";
    }
}

}  // namespace

MppEncoder::MppEncoder(Config cfg) : cfg_(cfg) {}

MppEncoder::~MppEncoder() {
    cleanup();
}

bool MppEncoder::init() {
    cleanup();
    if (cfg_.codec != CodecType::kH264 &&
        cfg_.codec != CodecType::kH265 &&
        cfg_.codec != CodecType::kMjpeg) {
        std::cerr << "[MPP] Unsupported codec type\n";
        return false;
    }

    MppCodingType coding = toMppCoding(cfg_.codec);
    if (mpp_create(&ctx_, &mpi_) != MPP_OK) {
        std::cerr << "[MPP] mpp_create failed\n";
        return false;
    }
    if (mpp_init(ctx_, MPP_CTX_ENC, coding) != MPP_OK) {
        std::cerr << "[MPP] mpp_init(" << codecName(cfg_.codec) << ") failed\n";
        cleanup();
        return false;
    }

    if (mpp_enc_cfg_init(&enc_cfg_) != MPP_OK) {
        std::cerr << "[MPP] mpp_enc_cfg_init failed\n";
        cleanup();
        return false;
    }
    if (mpi_->control(ctx_, MPP_ENC_GET_CFG, enc_cfg_) != MPP_OK) {
        std::cerr << "[MPP] MPP_ENC_GET_CFG failed\n";
        cleanup();
        return false;
    }

    const int32_t w = static_cast<int32_t>(cfg_.width);
    const int32_t h = static_cast<int32_t>(cfg_.height);
    const int32_t hor_stride = static_cast<int32_t>(cfg_.stride);
    const int32_t ver_stride = h;
    const int32_t fps = static_cast<int32_t>(cfg_.fps ? cfg_.fps : 30);
    const int32_t gop = static_cast<int32_t>(cfg_.gop ? cfg_.gop : fps);
    const int32_t bps = static_cast<int32_t>(cfg_.bitrate_kbps * 1000u);

    mpp_enc_cfg_set_s32(enc_cfg_, "prep:width", w);
    mpp_enc_cfg_set_s32(enc_cfg_, "prep:height", h);
    mpp_enc_cfg_set_s32(enc_cfg_, "prep:hor_stride", hor_stride);
    mpp_enc_cfg_set_s32(enc_cfg_, "prep:ver_stride", ver_stride);
    mpp_enc_cfg_set_s32(enc_cfg_, "prep:format", MPP_FMT_YUV420SP);

    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_in_flex", 0);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_in_num", fps);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_in_denorm", 1);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_out_flex", 0);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_out_num", fps);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:fps_out_denorm", 1);
    mpp_enc_cfg_set_s32(enc_cfg_, "rc:gop", gop);

    if (cfg_.codec == CodecType::kMjpeg) {
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:mode", MPP_ENC_RC_MODE_FIXQP);
        mpp_enc_cfg_set_s32(enc_cfg_, "jpeg:q_factor", 75);
        mpp_enc_cfg_set_s32(enc_cfg_, "jpeg:qf_max", 99);
        mpp_enc_cfg_set_s32(enc_cfg_, "jpeg:qf_min", 1);
    } else {
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:mode", MPP_ENC_RC_MODE_CBR);
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:bps_target", bps);
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:bps_max", bps * 17 / 16);
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:bps_min", bps * 15 / 16);
        mpp_enc_cfg_set_s32(enc_cfg_, "rc:max_reenc_times", 0);
        mpp_enc_cfg_set_s32(enc_cfg_, "codec:type", coding);
        if (cfg_.codec == CodecType::kH264) {
            mpp_enc_cfg_set_s32(enc_cfg_, "h264:profile", 100);  // High Profile
            mpp_enc_cfg_set_s32(enc_cfg_, "h264:level", 41);
            mpp_enc_cfg_set_s32(enc_cfg_, "h264:cabac_en", 1);
            mpp_enc_cfg_set_s32(enc_cfg_, "h264:cabac_idc", 0);
            mpp_enc_cfg_set_s32(enc_cfg_, "h264:trans8x8", 1);
        }
    }

    if (mpi_->control(ctx_, MPP_ENC_SET_CFG, enc_cfg_) != MPP_OK) {
        std::cerr << "[MPP] MPP_ENC_SET_CFG failed\n";
        cleanup();
        return false;
    }

    if (cfg_.codec != CodecType::kMjpeg) {
        MppEncHeaderMode hdr_mode = MPP_ENC_HEADER_MODE_EACH_IDR;
        if (mpi_->control(ctx_, MPP_ENC_SET_HEADER_MODE, &hdr_mode) != MPP_OK) {
            std::cerr << "[MPP] MPP_ENC_SET_HEADER_MODE(EACH_IDR) warning\n";
        }
    }

    std::cout << "[MPP] Initialized " << codecName(cfg_.codec)
              << " " << w << "x" << h << " stride=" << hor_stride
              << " fps=" << fps << " bitrate=" << cfg_.bitrate_kbps << "kbps"
              << " gop=" << gop << "\n";
    return true;
}

bool MppEncoder::requestIdr() {
    if (!ctx_ || !mpi_ || cfg_.codec == CodecType::kMjpeg) {
        return false;
    }
    return mpi_->control(ctx_, MPP_ENC_SET_IDR_FRAME, nullptr) == MPP_OK;
}

bool MppEncoder::encodeDmabuf(int dmabuf_fd, size_t size_bytes, uint32_t cam_id,
                              uint64_t seq, uint64_t pts_ns, EncodedPacket& out_pkt,
                              uint32_t* out_us) {
    if (!ctx_ || !mpi_ || dmabuf_fd < 0 || size_bytes == 0) {
        return false;
    }
    const uint64_t t0 = monotonicNowNs();

    MppBufferInfo info{};
    info.type = MPP_BUFFER_TYPE_EXT_DMA;
    info.fd = dmabuf_fd;
    info.size = size_bytes;

    MppBuffer mpp_buf = nullptr;
    if (mpp_buffer_import_with_tag(nullptr, &info, &mpp_buf, "vp_enc", __FUNCTION__) != MPP_OK) {
        std::cerr << "[MPP] mpp_buffer_import_with_tag(EXT_DMA fd=" << dmabuf_fd << ") failed\n";
        return false;
    }

    MppFrame frame = nullptr;
    if (mpp_frame_init(&frame) != MPP_OK) {
        mpp_buffer_put(mpp_buf);
        return false;
    }
    mpp_frame_set_width(frame, cfg_.width);
    mpp_frame_set_height(frame, cfg_.height);
    mpp_frame_set_hor_stride(frame, cfg_.stride);
    mpp_frame_set_ver_stride(frame, cfg_.height);
    mpp_frame_set_fmt(frame, MPP_FMT_YUV420SP);
    mpp_frame_set_pts(frame, static_cast<RK_S64>(pts_ns / 1000ULL));
    mpp_frame_set_buffer(frame, mpp_buf);

    MPP_RET ret = mpi_->encode_put_frame(ctx_, frame);
    if (ret != MPP_OK) {
        mpp_frame_deinit(&frame);
        mpp_buffer_put(mpp_buf);
        std::cerr << "[MPP] encode_put_frame failed: ret=" << ret << "\n";
        return false;
    }

    MppPacket packet = nullptr;
    ret = mpi_->encode_get_packet(ctx_, &packet);
    if (ret != MPP_OK || !packet) {
        mpp_frame_deinit(&frame);
        mpp_buffer_put(mpp_buf);
        std::cerr << "[MPP] encode_get_packet failed: ret=" << ret << "\n";
        return false;
    }

    void* ptr = mpp_packet_get_pos(packet);
    size_t len = mpp_packet_get_length(packet);
    bool is_key = (cfg_.codec == CodecType::kMjpeg);
    if (!is_key) {
        MppMeta meta = mpp_packet_get_meta(packet);
        RK_S32 is_intra = 0;
        if (meta && mpp_meta_get_s32(meta, KEY_OUTPUT_INTRA, &is_intra) == MPP_OK) {
            is_key = (is_intra != 0);
        }
    }

    out_pkt = EncodedPacket{};
    out_pkt.cam_id = cam_id;
    out_pkt.sequence = seq;
    out_pkt.pts_ns = pts_ns;
    out_pkt.codec_type = cfg_.codec;
    out_pkt.is_keyframe = is_key;
    if (ptr && len > 0) {
        const auto* bytes = static_cast<const uint8_t*>(ptr);
        out_pkt.payload.assign(bytes, bytes + len);
    }

    mpp_packet_deinit(&packet);
    mpp_frame_deinit(&frame);
    mpp_buffer_put(mpp_buf);

    if (out_us) {
        *out_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);
    }
    return !out_pkt.payload.empty();
}

void MppEncoder::cleanup() {
    if (enc_cfg_) {
        mpp_enc_cfg_deinit(enc_cfg_);
        enc_cfg_ = nullptr;
    }
    if (ctx_) {
        mpp_destroy(ctx_);
        ctx_ = nullptr;
        mpi_ = nullptr;
    }
}

}  // namespace vp

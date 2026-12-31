#include "accel/rga_processor.hpp"

#include <algorithm>
#include <iostream>
#include <time.h>

#include "im2d.h"
#include "rga.h"

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

struct HandleGuard {
    rga_buffer_handle_t handle = 0;
    ~HandleGuard() {
        if (handle != 0) {
            releasebuffer_handle(handle);
        }
    }
    HandleGuard(const HandleGuard&) = delete;
    HandleGuard& operator=(const HandleGuard&) = delete;
    explicit HandleGuard(rga_buffer_handle_t h) : handle(h) {}
};

}  // namespace

bool RgaProcessor::init() {
    const char* ver = querystring(RGA_VERSION);
    version_ = ver ? ver : "unknown";
    std::cout << "[RGA] Runtime version: " << version_ << "\n";
    if (version_.find("1.10") == std::string::npos) {
        std::cerr << "[RGA] WARNING: unexpected librga version (expected 1.10.x from /usr/lib/librga.so)\n";
    }
    return true;
}

bool RgaProcessor::nv12ToRgbLetterbox(int src_fd, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                                     int dst_fd, uint32_t dst_w, uint32_t dst_h,
                                     LetterboxMeta& out_meta, uint32_t* out_us) const {
    if (src_fd < 0 || dst_fd < 0 || src_w == 0 || src_h == 0 || dst_w == 0 || dst_h == 0) {
        return false;
    }

    const uint64_t t0 = monotonicNowNs();

    im_handle_param_t sp{};
    sp.width = src_stride;
    sp.height = src_h;
    sp.format = RK_FORMAT_YCbCr_420_SP;
    HandleGuard src_guard(importbuffer_fd(src_fd, &sp));
    if (src_guard.handle == 0) {
        std::cerr << "[RGA] importbuffer_fd(src NV12) failed\n";
        return false;
    }

    im_handle_param_t dp{};
    dp.width = dst_w;
    dp.height = dst_h;
    dp.format = RK_FORMAT_RGB_888;
    HandleGuard dst_guard(importbuffer_fd(dst_fd, &dp));
    if (dst_guard.handle == 0) {
        std::cerr << "[RGA] importbuffer_fd(dst RGB888) failed\n";
        return false;
    }

    rga_buffer_t src_buf = wrapbuffer_handle_t(
        src_guard.handle, static_cast<int>(src_w), static_cast<int>(src_h),
        static_cast<int>(src_stride), static_cast<int>(src_h), RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dst_buf = wrapbuffer_handle_t(
        dst_guard.handle, static_cast<int>(dst_w), static_cast<int>(dst_h),
        static_cast<int>(dst_w), static_cast<int>(dst_h), RK_FORMAT_RGB_888);

    float scale = std::min(static_cast<float>(dst_w) / static_cast<float>(src_w),
                           static_cast<float>(dst_h) / static_cast<float>(src_h));
    int32_t new_w = static_cast<int32_t>(static_cast<float>(src_w) * scale) & ~1;
    int32_t new_h = static_cast<int32_t>(static_cast<float>(src_h) * scale) & ~1;
    new_w = std::max<int32_t>(2, std::min<int32_t>(new_w, static_cast<int32_t>(dst_w)));
    new_h = std::max<int32_t>(2, std::min<int32_t>(new_h, static_cast<int32_t>(dst_h)));
    int32_t pad_x = ((static_cast<int32_t>(dst_w) - new_w) / 2) & ~1;
    int32_t pad_y = ((static_cast<int32_t>(dst_h) - new_h) / 2) & ~1;

    out_meta.scale = scale;
    out_meta.pad_x = pad_x;
    out_meta.pad_y = pad_y;
    out_meta.src_w = src_w;
    out_meta.src_h = src_h;
    out_meta.dst_w = dst_w;
    out_meta.dst_h = dst_h;

    if (pad_x > 0 || pad_y > 0) {
        im_rect full_dst{0, 0, static_cast<int>(dst_w), static_cast<int>(dst_h)};
        IM_STATUS fs = imfill(dst_buf, full_dst, 0x00727272, 1, nullptr);
        if (fs != IM_STATUS_SUCCESS && fs != IM_STATUS_NOERROR) {
            std::cerr << "[RGA] imfill(letterbox pad) failed: " << imStrError(fs) << "\n";
            return false;
        }
    }

    im_rect srect{0, 0, static_cast<int>(src_w), static_cast<int>(src_h)};
    im_rect drect{pad_x, pad_y, new_w, new_h};
    im_rect prect{0, 0, 0, 0};
    rga_buffer_t pat{};
    IM_STATUS st = improcess(src_buf, dst_buf, pat, srect, drect, prect, 0, nullptr, nullptr, IM_SYNC);
    if (st != IM_STATUS_SUCCESS && st != IM_STATUS_NOERROR) {
        std::cerr << "[RGA] improcess(NV12->RGB888 letterbox) failed: " << imStrError(st) << "\n";
        return false;
    }

    if (out_us) {
        *out_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);
    }
    return true;
}

bool RgaProcessor::rotateNv12(int src_fd, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                              int dst_fd, uint32_t dst_w, uint32_t dst_h, uint32_t dst_stride,
                              uint32_t degrees, uint32_t* out_us) const {
    int rot_flag = 0;
    if (degrees == 90) rot_flag = IM_HAL_TRANSFORM_ROT_90;
    else if (degrees == 180) rot_flag = IM_HAL_TRANSFORM_ROT_180;
    else if (degrees == 270) rot_flag = IM_HAL_TRANSFORM_ROT_270;
    else {
        std::cerr << "[RGA] Unsupported rotation degrees: " << degrees << "\n";
        return false;
    }

    const uint64_t t0 = monotonicNowNs();

    im_handle_param_t sp{src_stride, src_h, RK_FORMAT_YCbCr_420_SP};
    HandleGuard src_guard(importbuffer_fd(src_fd, &sp));
    if (src_guard.handle == 0) {
        std::cerr << "[RGA] importbuffer_fd(rotate src) failed\n";
        return false;
    }

    im_handle_param_t dp{dst_stride, dst_h, RK_FORMAT_YCbCr_420_SP};
    HandleGuard dst_guard(importbuffer_fd(dst_fd, &dp));
    if (dst_guard.handle == 0) {
        std::cerr << "[RGA] importbuffer_fd(rotate dst) failed\n";
        return false;
    }

    rga_buffer_t src_buf = wrapbuffer_handle_t(
        src_guard.handle, static_cast<int>(src_w), static_cast<int>(src_h),
        static_cast<int>(src_stride), static_cast<int>(src_h), RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dst_buf = wrapbuffer_handle_t(
        dst_guard.handle, static_cast<int>(dst_w), static_cast<int>(dst_h),
        static_cast<int>(dst_stride), static_cast<int>(dst_h), RK_FORMAT_YCbCr_420_SP);

    IM_STATUS st = imrotate(src_buf, dst_buf, rot_flag, 1, nullptr);
    if (st != IM_STATUS_SUCCESS && st != IM_STATUS_NOERROR) {
        std::cerr << "[RGA] imrotate(" << degrees << ") failed: " << imStrError(st) << "\n";
        return false;
    }

    if (out_us) {
        *out_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);
    }
    return true;
}

bool RgaProcessor::copyNv12(int src_fd, uint32_t w, uint32_t h, uint32_t src_stride,
                            int dst_fd, uint32_t dst_stride, uint32_t* out_us) const {
    if (src_fd < 0 || dst_fd < 0 || w == 0 || h == 0) {
        return false;
    }
    const uint64_t t0 = monotonicNowNs();

    im_handle_param_t sp{src_stride, h, RK_FORMAT_YCbCr_420_SP};
    HandleGuard src_guard(importbuffer_fd(src_fd, &sp));
    if (src_guard.handle == 0) {
        return false;
    }
    im_handle_param_t dp{dst_stride, h, RK_FORMAT_YCbCr_420_SP};
    HandleGuard dst_guard(importbuffer_fd(dst_fd, &dp));
    if (dst_guard.handle == 0) {
        return false;
    }

    rga_buffer_t src_buf = wrapbuffer_handle_t(
        src_guard.handle, static_cast<int>(w), static_cast<int>(h),
        static_cast<int>(src_stride), static_cast<int>(h), RK_FORMAT_YCbCr_420_SP);
    rga_buffer_t dst_buf = wrapbuffer_handle_t(
        dst_guard.handle, static_cast<int>(w), static_cast<int>(h),
        static_cast<int>(dst_stride), static_cast<int>(h), RK_FORMAT_YCbCr_420_SP);

    IM_STATUS st = imcopy(src_buf, dst_buf, 1, nullptr);
    if (st != IM_STATUS_SUCCESS && st != IM_STATUS_NOERROR) {
        std::cerr << "[RGA] imcopy(NV12) failed: " << imStrError(st) << "\n";
        return false;
    }
    if (out_us) {
        *out_us = static_cast<uint32_t>((monotonicNowNs() - t0) / 1000ULL);
    }
    return true;
}

}  // namespace vp

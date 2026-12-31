#pragma once

#include <cstdint>
#include <string>

namespace vp {

/** Letterbox 几何元数据（供目标检测框精确反映射回原图坐标）。 */
struct LetterboxMeta {
    float scale = 1.0f;
    int32_t pad_x = 0;
    int32_t pad_y = 0;
    uint32_t src_w = 0;
    uint32_t src_h = 0;
    uint32_t dst_w = 0;
    uint32_t dst_h = 0;
};

/**
 * M5 硬件 2D 加速器（锁定 RK3576 /usr/lib/librga.so 1.10.1_[10]）。
 * - 全部操作基于 DMA-BUF fd 零 CPU 拷贝执行；
 * - 每次 importbuffer_fd 绑定 RAII 守卫，确保 releasebuffer_handle 零泄漏。
 */
class RgaProcessor {
public:
    RgaProcessor() = default;
    ~RgaProcessor() = default;

    RgaProcessor(const RgaProcessor&) = delete;
    RgaProcessor& operator=(const RgaProcessor&) = delete;

    bool init();

    bool nv12ToRgbLetterbox(int src_fd, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                            int dst_fd, uint32_t dst_w, uint32_t dst_h,
                            LetterboxMeta& out_meta, uint32_t* out_us = nullptr) const;

    bool rotateNv12(int src_fd, uint32_t src_w, uint32_t src_h, uint32_t src_stride,
                    int dst_fd, uint32_t dst_w, uint32_t dst_h, uint32_t dst_stride,
                    uint32_t degrees, uint32_t* out_us = nullptr) const;

    bool copyNv12(int src_fd, uint32_t w, uint32_t h, uint32_t src_stride,
                  int dst_fd, uint32_t dst_stride, uint32_t* out_us = nullptr) const;

    const std::string& versionString() const { return version_; }

private:
    std::string version_;
};

}  // namespace vp

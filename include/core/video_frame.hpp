#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace vp {

/**
 * 零拷贝核心帧描述符：按 8B -> 4B -> 1B 自然对齐排列（不使用 packed），
 * 保存跨硬件引擎流转的句柄、代次与色彩/时间戳元数据，不持有像素拷贝。
 *
 * 多消费者并发时，std::shared_ptr 自定义 Deleter 不直接跨线程调用 ioctl，
 * 而是仅投递 (generation, slot_index) 令牌给对应采集线程校验后执行 VIDIOC_QBUF。
 */
struct VideoFrame {
    // 8-byte aligned fields
    uint64_t generation = 0;     // 采集流代次（防止重启后迟到归还污染新缓冲池）
    uint64_t sequence = 0;       // 驱动递增帧序号（用于检测丢帧）
    uint64_t pts_ns = 0;         // 驱动上报时间戳（纳秒）
    uint64_t dq_mono_ns = 0;     // 用户态 DQBUF 时刻的 CLOCK_MONOTONIC 纳秒（延迟统计统一基准）
    size_t size_bytes = 0;       // 缓冲总长度（字节）
    void* mmap_ptr = nullptr;    // 仅 copy 基准模式或 CPU 调试时映射的用户态指针

    // 4-byte aligned fields
    uint32_t cam_id = 0;         // 物理摄像头编号（例如 0=J25, 1=J19, 2=J20/UVC）
    uint32_t stream_id = 0;      // 同一摄像头下的流编号（0=主路, 1=副路/缩放流）
    uint32_t slot_index = 0;     // V4L2 缓冲池槽位索引
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;         // 驱动回填的 bytesperline（禁止假定等于 width）
    uint32_t data_offset = 0;    // 单平面有效像素起始偏移（bytes）
    uint32_t bytes_used = 0;     // 本帧实际有效字节数
    uint32_t fourcc = 0;         // 像素格式 FourCC（例如 NV12）
    uint32_t quantization = 0;   // V4L2_QUANTIZATION_*（Full / Limited）
    uint32_t ycbcr_enc = 0;      // V4L2_YCBCR_ENC_*
    int dmabuf_fd = -1;          // VIDIOC_EXPBUF 导出或 DMA-Heap 分配的共享句柄
    uint32_t gem_handle = 0;     // DRM PRIME 导入后的本地 GEM handle（预绑定缓存）
    uint32_t fb_id = 0;          // DRM Framebuffer ID（预绑定缓存，热路径只切换此值）

    // 1-byte fields
    bool ts_is_monotonic = false;  // true 表示 pts_ns 与 CLOCK_MONOTONIC 可直接相减
};

using VideoFramePtr = std::shared_ptr<VideoFrame>;

}  // namespace vp

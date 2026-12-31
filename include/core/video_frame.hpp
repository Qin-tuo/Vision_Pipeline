#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>

namespace vp {

/**
 * 零拷贝核心帧描述符：保存跨硬件引擎流转的句柄与元数据，不持有像素拷贝。
 * 多消费者并发时，通过 std::shared_ptr 自定义 Deleter 在最后一个消费者释放引用后
 * 自动线程安全地调用 VIDIOC_QBUF 将槽位归还采集驱动。
 */
struct VideoFrame {
    uint32_t cam_id = 0;       // 物理摄像头编号（例如 0=J25, 1=J19, 2=J20/UVC）
    uint32_t stream_id = 0;    // 同一摄像头下的流编号（0=主路, 1=副路/缩放流）
    uint32_t slot_index = 0;   // V4L2 缓冲池槽位索引
    uint64_t sequence = 0;     // 驱动递增帧序号（用于检测丢帧）
    uint64_t pts_ns = 0;       // CLOCK_MONOTONIC 单调时间戳（纳秒）

    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;       // 驱动回填的 bytesperline（禁止直接假定等于 width）
    uint32_t fourcc = 0;       // 像素格式 FourCC（例如 NV12）

    int dmabuf_fd = -1;        // VIDIOC_EXPBUF 导出或 DMA-Heap 分配的共享句柄
    void* mmap_ptr = nullptr;  // 仅 copy 基准模式或 CPU 调试时使用的用户态映射指针
    size_t size_bytes = 0;     // 缓冲总字节数

    uint32_t gem_handle = 0;   // DRM PRIME 导入后的本地 GEM handle（预绑定缓存）
    uint32_t fb_id = 0;        // DRM Framebuffer ID（预绑定缓存，热路径只切换此值）
};

using VideoFramePtr = std::shared_ptr<VideoFrame>;

}  // namespace vp

#pragma once

#include <cstdint>
#include <string>

#include <xf86drm.h>
#include <xf86drmMode.h>

#include "core/video_frame.hpp"

namespace vp {

struct DrmConfig {
    std::string device = "/dev/dri/card0";
    uint32_t connector_id = 0;  // 0 表示自动选择首个 connected 的 Connector
    uint32_t plane_id = 0;      // 0 表示自动选择满足 possible_crtcs 的 Primary Plane
    uint32_t width = 1024;
    uint32_t height = 600;
};

/** 第 1 关（M1）Dumb Buffer 描述符（用于无摄像头独立验证 60fps Atomic 翻页）。 */
struct DumbBuffer {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t pitch = 0;      // 行字节跨度（写像素必须按 pitch，禁止假定 width * 4）
    uint64_t size = 0;
    uint32_t handle = 0;
    uint32_t fb_id = 0;
    uint8_t* map = nullptr;
};

/** 初始化时一次性查询并缓存的 Atomic Property ID（热路径禁止重复查询）。 */
struct DrmPropIds {
    // Connector
    uint32_t conn_crtc_id = 0;
    // CRTC
    uint32_t crtc_active = 0;
    uint32_t crtc_mode_id = 0;
    // Primary Plane
    uint32_t plane_fb_id = 0;
    uint32_t plane_crtc_id = 0;
    uint32_t plane_src_x = 0;
    uint32_t plane_src_y = 0;
    uint32_t plane_src_w = 0;
    uint32_t plane_src_h = 0;
    uint32_t plane_crtc_x = 0;
    uint32_t plane_crtc_y = 0;
    uint32_t plane_crtc_w = 0;
    uint32_t plane_crtc_h = 0;
};

/**
 * 第 1 关（M1）核心显示模块：封装 libdrm Atomic KMS 与异步 PageFlip。
 * 遵循 RAII 原则管理 fd、Property Blob 与帧缓冲资源。
 */
class DrmCompositor {
public:
    explicit DrmCompositor(DrmConfig cfg);
    ~DrmCompositor();

    DrmCompositor(const DrmCompositor&) = delete;
    DrmCompositor& operator=(const DrmCompositor&) = delete;

    // 1. 打开设备、开启 Client Cap、发现 Connector/CRTC/Plane 并缓存 Property ID
    bool init();

    // 2. 创建/销毁 XRGB8888 Dumb Buffer（第 1 关滚动彩条验证用）
    bool createDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf);
    void destroyDumbBuffer(DumbBuffer& buf);

    // 3. 首帧全量 Modeset（DRM_MODE_ATOMIC_ALLOW_MODESET）
    bool commitModeset(uint32_t fb_id);

    // 4. 后续帧增量异步 PageFlip（NONBLOCK | PAGE_FLIP_EVENT）
    bool commitPageFlip(uint32_t fb_id, void* user_data);

    // 5. 当 poll(fd()) 可读时调用 drmHandleEvent 触发 page_flip_handler
    bool handleEvent(drmEventContext& evctx);

    // 预留给第 2 关（M2）：DMA-BUF 一次性预绑定与释放
    bool importDmabuf(VideoFrame& frame);
    void releaseDmabuf(VideoFrame& frame);

    void cleanup();

    int fd() const { return fd_; }
    uint32_t width() const { return mode_.hdisplay; }
    uint32_t height() const { return mode_.vdisplay; }

private:
    bool findPropertyId(uint32_t obj_id, uint32_t obj_type, const char* name,
                        uint32_t& out_id) const;
    bool getPlaneType(uint32_t plane_id, uint64_t& out_type) const;

    DrmConfig cfg_;
    int fd_ = -1;
    uint32_t conn_id_ = 0;
    uint32_t crtc_id_ = 0;
    int crtc_index_ = -1;
    uint32_t plane_id_ = 0;
    uint32_t mode_blob_id_ = 0;
    drmModeModeInfo mode_{};
    DrmPropIds props_{};
};

}  // namespace vp

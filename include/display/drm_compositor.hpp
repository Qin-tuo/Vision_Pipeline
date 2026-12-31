#pragma once

#include <cstdint>
#include <string>

#include <xf86drm.h>
#include <xf86drmMode.h>

#include "core/video_frame.hpp"

namespace vp {

struct Rect {
    uint32_t x = 0;
    uint32_t y = 0;
    uint32_t w = 0;
    uint32_t h = 0;
};

enum class ColorRange {
    kAuto,
    kLimited,
    kFull,
};

enum class ColorEncoding {
    kDefault,
    kBt601,
    kBt709,
};

struct DrmConfig {
    std::string device = "/dev/dri/card0";
    uint32_t connector_id = 0;     // 0 表示自动选择首个 connected 的 Connector
    uint32_t plane_id = 0;         // 0 表示自动选择满足 possible_crtcs 的 Primary Plane
    uint32_t width = 1920;
    uint32_t height = 1080;
    uint32_t refresh_hz = 60;
    uint32_t required_format = 0;  // 0 表示不限制；M2 传 DRM_FORMAT_NV12
    ColorRange color_range = ColorRange::kAuto;
    ColorEncoding color_encoding = ColorEncoding::kDefault;
    bool enable_overlay = false;   // M3：启用第二层硬件 Overlay Plane（ARGB8888 透明 OSD）
    uint32_t overlay_plane_id = 0; // 0 表示自动选择兼容 CRTC 与 overlay_format 的 Overlay Plane
    uint32_t overlay_format = 0;   // 0 默认 DRM_FORMAT_ARGB8888
};

/** Dumb Buffer 描述符（M1 XRGB8888 彩条 / M2 copy 模式 NV12 显示缓冲）。 */
struct DumbBuffer {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t pitch = 0;      // 行字节跨度（写像素必须按 pitch，禁止假定 width 或 width * 4）
    uint32_t fourcc = 0;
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
    // Plane (必选)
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
    // Plane (色彩属性，可选)
    uint32_t plane_color_range = 0;
    uint64_t color_range_limited_val = 0;
    uint64_t color_range_full_val = 0;
    bool has_color_range_limited = false;
    bool has_color_range_full = false;

    uint32_t plane_color_encoding = 0;
    uint64_t color_enc_bt601_val = 0;
    uint64_t color_enc_bt709_val = 0;
    bool has_color_enc_bt601 = false;
    bool has_color_enc_bt709 = false;
    // Primary zpos (可选，启用 Overlay 时钉在最低层)
    uint32_t plane_zpos = 0;
    uint64_t plane_zpos_min = 0;
    // Overlay Plane (M3 必选)
    uint32_t ovl_fb_id = 0;
    uint32_t ovl_crtc_id = 0;
    uint32_t ovl_src_x = 0;
    uint32_t ovl_src_y = 0;
    uint32_t ovl_src_w = 0;
    uint32_t ovl_src_h = 0;
    uint32_t ovl_crtc_x = 0;
    uint32_t ovl_crtc_y = 0;
    uint32_t ovl_crtc_w = 0;
    uint32_t ovl_crtc_h = 0;
    // Overlay Plane (可选混合与层级属性)
    uint32_t ovl_zpos = 0;
    uint64_t ovl_zpos_min = 0;
    uint64_t ovl_zpos_max = 0;
    uint32_t ovl_alpha = 0;
    uint64_t ovl_alpha_max = 65535;
    uint32_t ovl_blend_mode = 0;
    uint64_t ovl_blend_coverage_val = 0;
    bool has_ovl_blend_coverage = false;
};

/**
 * M1/M2 核心显示模块：封装 libdrm Atomic KMS、TEST_ONLY 校验、
 * 源/目标矩形拆分、COLOR_RANGE/ENCODING 配置、NV12 Dumb 与 DMA-BUF 导入。
 */
class DrmCompositor {
public:
    explicit DrmCompositor(DrmConfig cfg);
    ~DrmCompositor();

    DrmCompositor(const DrmCompositor&) = delete;
    DrmCompositor& operator=(const DrmCompositor&) = delete;

    bool init();

    bool createDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf);
    bool createArgbDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf);
    bool createNv12DumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf);
    void destroyDumbBuffer(DumbBuffer& buf);
    bool exportDumbBufferDmabuf(const DumbBuffer& buf, int& out_fd) const;

    // M1 兼容重载（源/目标均取屏幕模式全尺寸）
    bool commitModeset(uint32_t fb_id);
    // M2 完整接口：拆分源矩形/目标矩形、显式色彩属性，提交前先执行 TEST_ONLY 校验
    bool commitModeset(uint32_t fb_id, const Rect& src, const Rect& dst,
                       ColorRange range, ColorEncoding enc);
    // M3 双 Plane 原子 modeset：同时配置 Primary 视频层与 Overlay OSD 层
    bool commitModeset(uint32_t fb_id, const Rect& src, const Rect& dst,
                       ColorRange range, ColorEncoding enc,
                       uint32_t overlay_fb_id, const Rect* ovl_src, const Rect* ovl_dst);

    bool commitPageFlip(uint32_t fb_id, void* user_data);
    // M3 双 Plane 异步翻页：任一 fb_id==0 表示保持该层当前状态不变
    bool commitPageFlipPlanes(uint32_t primary_fb_id, uint32_t overlay_fb_id, void* user_data);
    bool handleEvent(drmEventContext& evctx);

    // 退出前解绑显示层，确保正在扫描的缓冲彻底脱离硬件后再销毁
    bool disablePlane();

    // M2：将连续单平面 NV12 DMA-BUF 预绑定为 DRM Framebuffer（gem_handle + fb_id）
    bool importDmabuf(VideoFrame& frame);
    void releaseDmabuf(VideoFrame& frame);

    void cleanup();

    int fd() const { return fd_; }
    uint32_t width() const { return mode_.hdisplay; }
    uint32_t height() const { return mode_.vdisplay; }
    uint32_t refreshHz() const { return mode_.vrefresh; }
    uint32_t connectorId() const { return conn_id_; }
    uint32_t crtcId() const { return crtc_id_; }
    uint32_t planeId() const { return plane_id_; }
    bool hasOverlay() const { return overlay_plane_id_ != 0; }
    uint32_t overlayPlaneId() const { return overlay_plane_id_; }

private:
    bool createRgbDumbBuffer(uint32_t width, uint32_t height, uint32_t fourcc,
                             bool clear_zero, DumbBuffer& out_buf);
    bool findPropertyId(uint32_t obj_id, uint32_t obj_type, const char* name,
                        uint32_t& out_id) const;
    bool getPlaneType(uint32_t plane_id, uint64_t& out_type) const;
    bool planeSupportsFormat(const drmModePlane* plane, uint32_t fourcc) const;
    void probeColorProperties();
    void probePlaneZposAndBlend();

    DrmConfig cfg_;
    int fd_ = -1;
    uint32_t conn_id_ = 0;
    uint32_t crtc_id_ = 0;
    int crtc_index_ = -1;
    uint32_t plane_id_ = 0;
    uint32_t overlay_plane_id_ = 0;
    uint32_t mode_blob_id_ = 0;
    drmModeModeInfo mode_{};
    DrmPropIds props_{};
};

}  // namespace vp

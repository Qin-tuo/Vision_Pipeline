#pragma once

#include <cstddef>
#include <cstdint>
#include <string>
#include <vector>

#include "display/drm_compositor.hpp"

namespace vp {

/** 目标框描述（M3 用于演示动态框，M5 直接复用承载 RKNN 检测结果）。 */
struct OsdBox {
    int32_t x = 0;
    int32_t y = 0;
    int32_t w = 0;
    int32_t h = 0;
    uint32_t argb = 0xFF22D3EEu;
    std::string label;
};

/** 顶部半透明 HUD 遥测条数据。 */
struct OsdHudInfo {
    std::string mode_tag;
    double cap_fps = 0.0;
    double flip_fps = 0.0;
    double osd_fps = 0.0;
    double cpu_pct = 0.0;
    double lat_us = 0.0;
    double avg_copy_us = 0.0;
    uint64_t dropped = 0;
    uint32_t cam_w = 0;
    uint32_t cam_h = 0;
    uint32_t disp_w = 0;
    uint32_t disp_h = 0;
    uint32_t rotate_deg = 0;
    std::string flip_mode = "none";
    std::string extra_line;  // 可选第 3 行（M4 同步状态 / M5 AI 识别结果 / M6 编码推流）
};

/**
 * M3 零依赖 ARGB8888 硬件 OSD 渲染器。
 * - 按每个双缓冲槽位独立维护上一帧脏矩形列表，仅擦除变化区域避免全屏 8MB 清零；
 * - 所有写入严格按 buf.pitch 跨度并裁剪至 [0, width) x [0, height)，绝不越界；
 * - 输出非预乘 straight-alpha ARGB8888，配合 DRM Overlay Coverage 混合模式。
 */
class OsdRenderer {
public:
    explicit OsdRenderer(size_t buffer_slots = 2);

    void clearRect(DumbBuffer& buf, const Rect& r) const;
    void drawFilledRect(DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                        uint32_t argb) const;
    void drawRectOutline(DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                         int32_t thickness, uint32_t argb) const;
    void drawCrosshair(DumbBuffer& buf, int32_t cx, int32_t cy, int32_t arm_len,
                       int32_t gap, int32_t thickness, uint32_t argb) const;
    void drawText(DumbBuffer& buf, int32_t x, int32_t y, const std::string& text,
                  int32_t scale, uint32_t argb) const;

    // 渲染一帧 OSD 并返回绘制耗时（微秒）
    uint64_t renderFrame(DumbBuffer& buf, size_t slot_idx, const OsdHudInfo& hud,
                         const std::vector<OsdBox>& boxes, bool show_crosshair = true);

private:
    static bool clipRect(const DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                         Rect& out);
    void recordDirty(size_t slot_idx, const DumbBuffer& buf,
                     int32_t x, int32_t y, int32_t w, int32_t h);

    std::vector<std::vector<Rect>> prev_dirty_;
};

}  // namespace vp

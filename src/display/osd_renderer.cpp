#include "display/osd_renderer.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <time.h>

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

// 精简 8x8 ASCII 位图字库（每行高位在左：bit7 为最左像素）。
// 覆盖空格、常用标点、数字 0-9、大写 A-Z（小写自动映射为大写以保持字模紧凑清晰）。
const uint8_t* glyphForChar(char raw) {
    char c = raw;
    if (c >= 'a' && c <= 'z') {
        c = static_cast<char>(c - 'a' + 'A');
    }

    static constexpr uint8_t kSpace[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    static constexpr uint8_t kExcl[8]  = {0x18, 0x18, 0x18, 0x18, 0x18, 0x00, 0x18, 0x00};
    static constexpr uint8_t kPct[8]   = {0x62, 0x64, 0x08, 0x10, 0x20, 0x4C, 0x8C, 0x00};
    static constexpr uint8_t kLParen[8]= {0x0C, 0x18, 0x30, 0x30, 0x30, 0x18, 0x0C, 0x00};
    static constexpr uint8_t kRParen[8]= {0x30, 0x18, 0x0C, 0x0C, 0x0C, 0x18, 0x30, 0x00};
    static constexpr uint8_t kPlus[8]  = {0x00, 0x18, 0x18, 0x7E, 0x18, 0x18, 0x00, 0x00};
    static constexpr uint8_t kComma[8] = {0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x30, 0x00};
    static constexpr uint8_t kMinus[8] = {0x00, 0x00, 0x00, 0x7E, 0x00, 0x00, 0x00, 0x00};
    static constexpr uint8_t kDot[8]   = {0x00, 0x00, 0x00, 0x00, 0x00, 0x18, 0x18, 0x00};
    static constexpr uint8_t kSlash[8] = {0x02, 0x04, 0x08, 0x10, 0x20, 0x40, 0x80, 0x00};
    static constexpr uint8_t kColon[8] = {0x00, 0x18, 0x18, 0x00, 0x00, 0x18, 0x18, 0x00};
    static constexpr uint8_t kEq[8]    = {0x00, 0x00, 0x7E, 0x00, 0x7E, 0x00, 0x00, 0x00};
    static constexpr uint8_t kLBrk[8]  = {0x3C, 0x30, 0x30, 0x30, 0x30, 0x30, 0x3C, 0x00};
    static constexpr uint8_t kRBrk[8]  = {0x3C, 0x0C, 0x0C, 0x0C, 0x0C, 0x0C, 0x3C, 0x00};
    static constexpr uint8_t kUnder[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x7E, 0x00};
    static constexpr uint8_t kPipe[8]  = {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00};
    static constexpr uint8_t kQuest[8] = {0x3C, 0x66, 0x0C, 0x18, 0x18, 0x00, 0x18, 0x00};

    static constexpr uint8_t kDigits[10][8] = {
        {0x3C, 0x66, 0x6E, 0x76, 0x66, 0x66, 0x3C, 0x00}, // 0
        {0x18, 0x38, 0x18, 0x18, 0x18, 0x18, 0x7E, 0x00}, // 1
        {0x3C, 0x66, 0x06, 0x1C, 0x30, 0x66, 0x7E, 0x00}, // 2
        {0x3C, 0x66, 0x06, 0x1C, 0x06, 0x66, 0x3C, 0x00}, // 3
        {0x0C, 0x1C, 0x3C, 0x6C, 0x7E, 0x0C, 0x0C, 0x00}, // 4
        {0x7E, 0x60, 0x7C, 0x06, 0x06, 0x66, 0x3C, 0x00}, // 5
        {0x1C, 0x30, 0x60, 0x7C, 0x66, 0x66, 0x3C, 0x00}, // 6
        {0x7E, 0x66, 0x0C, 0x18, 0x18, 0x18, 0x18, 0x00}, // 7
        {0x3C, 0x66, 0x66, 0x3C, 0x66, 0x66, 0x3C, 0x00}, // 8
        {0x3C, 0x66, 0x66, 0x3E, 0x06, 0x0C, 0x38, 0x00}, // 9
    };

    static constexpr uint8_t kAlpha[26][8] = {
        {0x18, 0x3C, 0x66, 0x66, 0x7E, 0x66, 0x66, 0x00}, // A
        {0x7C, 0x66, 0x66, 0x7C, 0x66, 0x66, 0x7C, 0x00}, // B
        {0x3C, 0x66, 0x60, 0x60, 0x60, 0x66, 0x3C, 0x00}, // C
        {0x78, 0x6C, 0x66, 0x66, 0x66, 0x6C, 0x78, 0x00}, // D
        {0x7E, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x7E, 0x00}, // E
        {0x7E, 0x60, 0x60, 0x7C, 0x60, 0x60, 0x60, 0x00}, // F
        {0x3C, 0x66, 0x60, 0x6E, 0x66, 0x66, 0x3E, 0x00}, // G
        {0x66, 0x66, 0x66, 0x7E, 0x66, 0x66, 0x66, 0x00}, // H
        {0x3C, 0x18, 0x18, 0x18, 0x18, 0x18, 0x3C, 0x00}, // I
        {0x1E, 0x0C, 0x0C, 0x0C, 0x6C, 0x6C, 0x38, 0x00}, // J
        {0x66, 0x6C, 0x78, 0x70, 0x78, 0x6C, 0x66, 0x00}, // K
        {0x60, 0x60, 0x60, 0x60, 0x60, 0x60, 0x7E, 0x00}, // L
        {0x63, 0x77, 0x7F, 0x6B, 0x63, 0x63, 0x63, 0x00}, // M
        {0x66, 0x76, 0x7E, 0x7E, 0x6E, 0x66, 0x66, 0x00}, // N
        {0x3C, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x00}, // O
        {0x7C, 0x66, 0x66, 0x7C, 0x60, 0x60, 0x60, 0x00}, // P
        {0x3C, 0x66, 0x66, 0x66, 0x6E, 0x3C, 0x0E, 0x00}, // Q
        {0x7C, 0x66, 0x66, 0x7C, 0x78, 0x6C, 0x66, 0x00}, // R
        {0x3C, 0x66, 0x60, 0x3C, 0x06, 0x66, 0x3C, 0x00}, // S
        {0x7E, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x00}, // T
        {0x66, 0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x00}, // U
        {0x66, 0x66, 0x66, 0x66, 0x66, 0x3C, 0x18, 0x00}, // V
        {0x63, 0x63, 0x63, 0x6B, 0x7F, 0x77, 0x63, 0x00}, // W
        {0x66, 0x66, 0x3C, 0x18, 0x3C, 0x66, 0x66, 0x00}, // X
        {0x66, 0x66, 0x66, 0x3C, 0x18, 0x18, 0x18, 0x00}, // Y
        {0x7E, 0x06, 0x0C, 0x18, 0x30, 0x60, 0x7E, 0x00}, // Z
    };

    if (c >= '0' && c <= '9') return kDigits[c - '0'];
    if (c >= 'A' && c <= 'Z') return kAlpha[c - 'A'];
    switch (c) {
        case ' ': return kSpace;
        case '!': return kExcl;
        case '%': return kPct;
        case '(': return kLParen;
        case ')': return kRParen;
        case '+': return kPlus;
        case ',': return kComma;
        case '-': return kMinus;
        case '.': return kDot;
        case '/': return kSlash;
        case ':': return kColon;
        case '=': return kEq;
        case '[': return kLBrk;
        case ']': return kRBrk;
        case '_': return kUnder;
        case '|': return kPipe;
        default:       return kQuest;
    }
}

}  // namespace

OsdRenderer::OsdRenderer(size_t buffer_slots)
    : prev_dirty_(std::max<size_t>(1, buffer_slots)) {}

bool OsdRenderer::clipRect(const DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                           Rect& out) {
    if (!buf.map || w <= 0 || h <= 0) {
        return false;
    }
    int32_t bw = static_cast<int32_t>(buf.width);
    int32_t bh = static_cast<int32_t>(buf.height);
    int32_t x0 = std::max<int32_t>(0, x);
    int32_t y0 = std::max<int32_t>(0, y);
    int32_t x1 = std::min<int32_t>(bw, x + w);
    int32_t y1 = std::min<int32_t>(bh, y + h);
    if (x1 <= x0 || y1 <= y0) {
        return false;
    }
    out.x = static_cast<uint32_t>(x0);
    out.y = static_cast<uint32_t>(y0);
    out.w = static_cast<uint32_t>(x1 - x0);
    out.h = static_cast<uint32_t>(y1 - y0);
    return true;
}

void OsdRenderer::recordDirty(size_t slot_idx, const DumbBuffer& buf,
                              int32_t x, int32_t y, int32_t w, int32_t h) {
    Rect clipped{};
    if (clipRect(buf, x, y, w, h, clipped)) {
        prev_dirty_[slot_idx].push_back(clipped);
    }
}

void OsdRenderer::clearRect(DumbBuffer& buf, const Rect& r) const {
    Rect clipped{};
    if (!clipRect(buf, static_cast<int32_t>(r.x), static_cast<int32_t>(r.y),
                  static_cast<int32_t>(r.w), static_cast<int32_t>(r.h), clipped)) {
        return;
    }
    const size_t row_bytes = static_cast<size_t>(clipped.w) * 4u;
    for (uint32_t y = clipped.y; y < clipped.y + clipped.h; ++y) {
        uint8_t* dst = buf.map + static_cast<size_t>(y) * buf.pitch +
                       static_cast<size_t>(clipped.x) * 4u;
        std::memset(dst, 0, row_bytes);
    }
}

void OsdRenderer::drawFilledRect(DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                                 uint32_t argb) const {
    Rect r{};
    if (!clipRect(buf, x, y, w, h, r)) {
        return;
    }
    for (uint32_t py = r.y; py < r.y + r.h; ++py) {
        auto* row = reinterpret_cast<uint32_t*>(buf.map + static_cast<size_t>(py) * buf.pitch);
        for (uint32_t px = r.x; px < r.x + r.w; ++px) {
            row[px] = argb;
        }
    }
}

void OsdRenderer::drawRectOutline(DumbBuffer& buf, int32_t x, int32_t y, int32_t w, int32_t h,
                                  int32_t thickness, uint32_t argb) const {
    int32_t t = std::max<int32_t>(1, thickness);
    drawFilledRect(buf, x, y, w, t, argb);
    drawFilledRect(buf, x, y + h - t, w, t, argb);
    drawFilledRect(buf, x, y + t, t, h - 2 * t, argb);
    drawFilledRect(buf, x + w - t, y + t, t, h - 2 * t, argb);
}

void OsdRenderer::drawCrosshair(DumbBuffer& buf, int32_t cx, int32_t cy, int32_t arm_len,
                                int32_t gap, int32_t thickness, uint32_t argb) const {
    int32_t t = std::max<int32_t>(1, thickness);
    int32_t half_t = t / 2;
    drawFilledRect(buf, cx - gap - arm_len, cy - half_t, arm_len, t, argb);
    drawFilledRect(buf, cx + gap, cy - half_t, arm_len, t, argb);
    drawFilledRect(buf, cx - half_t, cy - gap - arm_len, t, arm_len, argb);
    drawFilledRect(buf, cx - half_t, cy + gap, t, arm_len, argb);
    drawFilledRect(buf, cx - half_t, cy - half_t, t, t, argb);
}

void OsdRenderer::drawText(DumbBuffer& buf, int32_t x, int32_t y, const std::string& text,
                           int32_t scale, uint32_t argb) const {
    if (!buf.map || scale <= 0) {
        return;
    }
    const int32_t bw = static_cast<int32_t>(buf.width);
    const int32_t bh = static_cast<int32_t>(buf.height);
    const int32_t step_x = 9 * scale;  // 8px 字模 + 1px 字距
    int32_t cursor_x = x;
    for (char ch : text) {
        if (cursor_x >= bw) {
            break;
        }
        const uint8_t* glyph = glyphForChar(ch);
        if (cursor_x + 8 * scale > 0) {
            for (int row = 0; row < 8; ++row) {
                uint8_t bits = glyph[row];
                if (bits == 0) {
                    continue;
                }
                int32_t py0 = std::max<int32_t>(0, y + row * scale);
                int32_t py1 = std::min<int32_t>(bh, y + (row + 1) * scale);
                for (int32_t py = py0; py < py1; ++py) {
                    auto* dst = reinterpret_cast<uint32_t*>(
                        buf.map + static_cast<size_t>(py) * buf.pitch);
                    for (int col = 0; col < 8; ++col) {
                        if ((bits & (0x80u >> col)) == 0) {
                            continue;
                        }
                        int32_t px0 = std::max<int32_t>(0, cursor_x + col * scale);
                        int32_t px1 = std::min<int32_t>(bw, cursor_x + (col + 1) * scale);
                        for (int32_t px = px0; px < px1; ++px) {
                            dst[px] = argb;
                        }
                    }
                }
            }
        }
        cursor_x += step_x;
    }
}

uint64_t OsdRenderer::renderFrame(DumbBuffer& buf, size_t slot_idx, const OsdHudInfo& hud,
                                  const std::vector<OsdBox>& boxes, bool show_crosshair) {
    const uint64_t t0 = monotonicNowNs();
    const size_t sidx = slot_idx % prev_dirty_.size();

    // 1. 仅擦除当前槽位上一帧绘制过的脏矩形（零全屏清零开销）
    for (const Rect& r : prev_dirty_[sidx]) {
        clearRect(buf, r);
    }
    prev_dirty_[sidx].clear();

    // 2. 顶部半透明 HUD 遥测横幅（直通 Alpha，依赖 DRM Overlay Coverage 混合）
    const int32_t pad = 16;
    const int32_t bar_x = pad;
    const int32_t bar_y = pad;
    const int32_t bar_w = static_cast<int32_t>(buf.width) - pad * 2;
    const bool has_extra = !hud.extra_line.empty();
    const int32_t bar_h = has_extra ? 84 : 60;
    if (bar_w > 64) {
        drawFilledRect(buf, bar_x, bar_y, bar_w, bar_h, 0xB80F172Au);
        drawRectOutline(buf, bar_x, bar_y, bar_w, bar_h, 2, 0xE638BDF8u);

        char line1[160];
        std::snprintf(line1, sizeof(line1),
                      "%s | %uX%u->%uX%u | ROT:%u FLIP:%s | CAP:%.1f FLIP:%.1f OSD:%.1f",
                      hud.mode_tag.c_str(),
                      hud.cam_w, hud.cam_h, hud.disp_w, hud.disp_h,
                      hud.rotate_deg, hud.flip_mode.c_str(),
                      hud.cap_fps, hud.flip_fps, hud.osd_fps);

        char line2[160];
        std::snprintf(line2, sizeof(line2),
                      "CPU:%.2f%% | COPY:%.1fUS | LAT:%.0fUS | DROP:%llu | PLANE:HW-OSD",
                      hud.cpu_pct, hud.avg_copy_us, hud.lat_us,
                      static_cast<unsigned long long>(hud.dropped));

        drawText(buf, bar_x + 14, bar_y + 10, line1, 2, 0xFFF8FAFCu);
        drawText(buf, bar_x + 14, bar_y + 34, line2, 2, 0xFF7DD3FCu);
        if (has_extra) {
            drawText(buf, bar_x + 14, bar_y + 58, hud.extra_line, 2, 0xFF86EFACu);
        }
        recordDirty(sidx, buf, bar_x, bar_y, bar_w, bar_h);
    }

    // 3. 屏幕中心十字准星
    if (show_crosshair) {
        const int32_t cx = static_cast<int32_t>(buf.width) / 2;
        const int32_t cy = static_cast<int32_t>(buf.height) / 2;
        const int32_t arm = 28;
        const int32_t gap = 8;
        const int32_t th = 2;
        drawCrosshair(buf, cx, cy, arm, gap, th, 0xCC22D3EEu);
        recordDirty(sidx, buf, cx - arm - gap - 2, cy - arm - gap - 2,
                    (arm + gap + 2) * 2, (arm + gap + 2) * 2);
    }

    // 4. 目标框（边框 + 角标 + 半透明文字标签）
    for (const auto& box : boxes) {
        if (box.w < 8 || box.h < 8) {
            continue;
        }
        drawRectOutline(buf, box.x, box.y, box.w, box.h, 3, box.argb);
        const int32_t tick = std::min<int32_t>(18, std::min(box.w, box.h) / 3);
        // 四角加粗提示工业目标跟踪框
        drawFilledRect(buf, box.x - 1, box.y - 1, tick, 5, box.argb);
        drawFilledRect(buf, box.x - 1, box.y - 1, 5, tick, box.argb);
        drawFilledRect(buf, box.x + box.w - tick + 1, box.y - 1, tick, 5, box.argb);
        drawFilledRect(buf, box.x + box.w - 4, box.y - 1, 5, tick, box.argb);
        drawFilledRect(buf, box.x - 1, box.y + box.h - 4, tick, 5, box.argb);
        drawFilledRect(buf, box.x - 1, box.y + box.h - tick + 1, 5, tick, box.argb);
        drawFilledRect(buf, box.x + box.w - tick + 1, box.y + box.h - 4, tick, 5, box.argb);
        drawFilledRect(buf, box.x + box.w - 4, box.y + box.h - tick + 1, 5, tick, box.argb);
        recordDirty(sidx, buf, box.x - 2, box.y - 2, box.w + 4, box.h + 4);

        if (!box.label.empty()) {
            const int32_t scale = 2;
            const int32_t tag_w = static_cast<int32_t>(box.label.size()) * (9 * scale) + 12;
            const int32_t tag_h = 8 * scale + 10;
            const int32_t tag_x = box.x;
            const int32_t tag_y = (box.y >= tag_h + 4) ? (box.y - tag_h - 2) : (box.y + 4);
            drawFilledRect(buf, tag_x, tag_y, tag_w, tag_h, 0xCC0F172Au);
            drawRectOutline(buf, tag_x, tag_y, tag_w, tag_h, 1, box.argb);
            drawText(buf, tag_x + 6, tag_y + 5, box.label, scale, 0xFFFFFFFFu);
            recordDirty(sidx, buf, tag_x, tag_y, tag_w, tag_h);
        }
    }

    return (monotonicNowNs() - t0) / 1000ULL;
}

}  // namespace vp

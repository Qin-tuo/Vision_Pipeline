#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <poll.h>
#include <sstream>
#include <iomanip>
#include <string>
#include <time.h>
#include <vector>

#include <drm_fourcc.h>
#include <linux/videodev2.h>

#include "capture/v4l2_camera.hpp"
#include "core/metrics.hpp"
#include "display/drm_compositor.hpp"
#include "display/osd_renderer.hpp"

namespace {

volatile std::sig_atomic_t g_stop = 0;

void handleSignal(int /*signo*/) {
    g_stop = 1;
}

void installSignalHandlers() {
    struct sigaction sa{};
    sa.sa_handler = handleSignal;
    sigemptyset(&sa.sa_mask);
    // 不设 SA_RESTART，使 SIGINT/SIGTERM 能立即打断 poll() 退出循环
    sa.sa_flags = 0;
    sigaction(SIGINT, &sa, nullptr);
    sigaction(SIGTERM, &sa, nullptr);
}

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

bool parseU64Arg(const char* text, uint64_t& out) {
    if (!text || text[0] == '\0' || text[0] == '-') {
        return false;
    }
    errno = 0;
    char* end = nullptr;
    unsigned long long val = std::strtoull(text, &end, 10);
    if (errno != 0 || end == text || *end != '\0') {
        return false;
    }
    out = static_cast<uint64_t>(val);
    return true;
}

struct AppOptions {
    std::string mode = "m1";
    std::string drm_dev = "/dev/dri/card0";
    std::string v4l2_dev = "/dev/video33";
    uint32_t disp_w = 1920;
    uint32_t disp_h = 1080;
    uint32_t cam_w = 1920;
    uint32_t cam_h = 1080;
    uint32_t buffers = 6;
    uint64_t duration_sec = 0;
    vp::ColorRange color_range = vp::ColorRange::kAuto;
    vp::ColorEncoding color_encoding = vp::ColorEncoding::kDefault;
    uint32_t rotate_deg = 0;
    std::string flip_mode = "none";
    std::string sensor_subdev;
    bool enable_osd = false;
    bool osd_hz_set = false;
    uint32_t osd_hz = 10;
    bool osd_demo_box = true;
    bool osd_demo_flag_set = false;
};

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --mode <m1|copy|zerocopy>        Run mode (default: m1)\n"
              << "  --device <path>                  DRM device (default: /dev/dri/card0)\n"
              << "  --v4l2-dev <path>                V4L2 device (default: /dev/video33)\n"
              << "  --width <px>                     Display width (default: 1920)\n"
              << "  --height <px>                    Display height (default: 1080)\n"
              << "  --cam-width <px>                 Camera width (default: 1920)\n"
              << "  --cam-height <px>                Camera height (default: 1080)\n"
              << "  --buffers <n>                    V4L2 buffer count (default: 6)\n"
              << "  --color-range <auto|full|limited> DRM COLOR_RANGE (default: auto)\n"
              << "  --color-encoding <default|bt601|bt709> DRM COLOR_ENCODING (default: default)\n"
              << "  --rotate <0|180>                 Sensor rotation (90/270 requires RGA in M5)\n"
              << "  --flip <none|h|v|hv>             Sensor mirror/flip (XOR combined with --rotate)\n"
              << "  --sensor-subdev <path>           Override sensor subdev path (default: auto)\n"
              << "  --osd                            Enable M3 dual-plane ARGB8888 hardware OSD\n"
              << "  --osd-hz <1..60>                 OSD refresh rate in Hz (default: 10)\n"
              << "  --no-osd-demo-box                Hide animated demo target box on OSD\n"
              << "  --duration <sec>                 Run duration in seconds, 0=infinite\n"
              << "  --help                           Show this help message\n";
}

uint32_t bgColorForRow(uint32_t y, uint32_t height) {
    uint32_t bg_b = 28 + (y * 52) / height;
    uint32_t bg_g = 18 + (y * 24) / height;
    return (0xFFu << 24) | (14u << 16) | (bg_g << 8) | bg_b;
}

void fillBackground(vp::DumbBuffer& buf) {
    for (uint32_t y = 0; y < buf.height; ++y) {
        auto* row = reinterpret_cast<uint32_t*>(buf.map + static_cast<size_t>(y) * buf.pitch);
        uint32_t bg = bgColorForRow(y, buf.height);
        for (uint32_t x = 0; x < buf.width; ++x) {
            row[x] = bg;
        }
    }
}

void drawBarRegion(vp::DumbBuffer& buf, uint32_t start_x, uint32_t bar_w, bool is_bar) {
    for (uint32_t y = 0; y < buf.height; ++y) {
        auto* row = reinterpret_cast<uint32_t*>(buf.map + static_cast<size_t>(y) * buf.pitch);
        uint32_t color = is_bar ? 0xFF22D3EEu : bgColorForRow(y, buf.height);
        for (uint32_t dx = 0; dx < bar_w; ++dx) {
            row[(start_x + dx) % buf.width] = color;
        }
    }
}

// copy 模式：严格按源 stride 与目标 pitch 逐行复制连续 NV12（Y height 行 + UV height/2 行）
void copyNv12Frame(const vp::VideoFrame& src, vp::DumbBuffer& dst) {
    const uint8_t* src_base = static_cast<const uint8_t*>(src.mmap_ptr) + src.data_offset;
    uint8_t* dst_base = dst.map;
    const size_t row_bytes = src.width;

    // Y plane
    for (uint32_t y = 0; y < src.height; ++y) {
        std::memcpy(dst_base + static_cast<size_t>(y) * dst.pitch,
                    src_base + static_cast<size_t>(y) * src.stride,
                    row_bytes);
    }
    // UV interleaved plane
    const uint8_t* src_uv = src_base + static_cast<size_t>(src.stride) * src.height;
    uint8_t* dst_uv = dst_base + static_cast<size_t>(dst.pitch) * dst.height;
    for (uint32_t y = 0; y < src.height / 2; ++y) {
        std::memcpy(dst_uv + static_cast<size_t>(y) * dst.pitch,
                    src_uv + static_cast<size_t>(y) * src.stride,
                    row_bytes);
    }
}

// ============================ M1 模式 ============================

struct M1FlipState {
    bool pending = false;
    uint64_t total_flips = 0;
    uint64_t window_flips = 0;
};

void onM1PageFlip(int /*fd*/, unsigned int /*frame*/, unsigned int /*sec*/,
                  unsigned int /*usec*/, void* user_data) {
    auto* state = static_cast<M1FlipState*>(user_data);
    state->pending = false;
    ++state->total_flips;
    ++state->window_flips;
}

bool waitM1Flip(vp::DrmCompositor& display, drmEventContext& evctx,
                M1FlipState& state, uint64_t timeout_ms, bool allow_sig_stop) {
    struct pollfd pfd{};
    pfd.fd = display.fd();
    pfd.events = POLLIN;

    const uint64_t deadline_ns = monotonicNowNs() + timeout_ms * 1000000ULL;
    while (state.pending && !(allow_sig_stop && g_stop)) {
        uint64_t now_ns = monotonicNowNs();
        if (now_ns >= deadline_ns) {
            std::cerr << "[M1] timeout waiting for page flip event\n";
            return false;
        }
        int wait_ms = static_cast<int>(((deadline_ns - now_ns) + 999999ULL) / 1000000ULL);
        int pr = poll(&pfd, 1, wait_ms);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "[M1] poll error: " << std::strerror(errno) << "\n";
            return false;
        }
        if (pr == 0) {
            std::cerr << "[M1] poll timeout waiting for page flip event\n";
            return false;
        }
        if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::cerr << "[M1] DRM fd abnormal revents=0x" << std::hex << pfd.revents
                      << std::dec << "\n";
            return false;
        }
        if (pfd.revents & POLLIN) {
            if (!display.handleEvent(evctx)) {
                std::cerr << "[M1] handleEvent failed\n";
                return false;
            }
        } else {
            std::cerr << "[M1] unexpected poll revents=0x" << std::hex << pfd.revents
                      << std::dec << "\n";
            return false;
        }
    }
    return true;
}

int runM1(const AppOptions& opts) {
    vp::DrmConfig drm_cfg;
    drm_cfg.device = opts.drm_dev;
    drm_cfg.width = opts.disp_w;
    drm_cfg.height = opts.disp_h;

    std::cout << "[M1] Starting mode=" << opts.mode
              << " dev=" << drm_cfg.device
              << " req_mode=" << drm_cfg.width << "x" << drm_cfg.height
              << " fmt=XRGB8888"
              << " duration=" << opts.duration_sec << "s\n";

    vp::DrmCompositor display(drm_cfg);
    if (!display.init()) {
        std::cerr << "Tip: run with sudo and stop desktop first (sudo systemctl stop gdm3).\n";
        return 1;
    }

    vp::DumbBuffer bufs[2];
    if (!display.createDumbBuffer(display.width(), display.height(), bufs[0]) ||
        !display.createDumbBuffer(display.width(), display.height(), bufs[1])) {
        display.destroyDumbBuffer(bufs[0]);
        display.destroyDumbBuffer(bufs[1]);
        return 1;
    }

    std::cout << "[M1] Dumb buffers created: "
              << bufs[0].width << "x" << bufs[0].height
              << " pitch=" << bufs[0].pitch
              << " size=" << bufs[0].size
              << " fb_ids=[" << bufs[0].fb_id << ", " << bufs[1].fb_id << "]\n";

    constexpr uint32_t kBarWidth = 64;
    fillBackground(bufs[0]);
    fillBackground(bufs[1]);
    uint32_t last_bar_x[2] = { 0, 0 };
    bool has_bar[2] = { false, false };
    int front = 0;
    int back = 1;
    uint32_t bar_x = 0;

    drawBarRegion(bufs[front], bar_x, kBarWidth, true);
    last_bar_x[front] = bar_x;
    has_bar[front] = true;

    if (!display.commitModeset(bufs[front].fb_id)) {
        display.destroyDumbBuffer(bufs[0]);
        display.destroyDumbBuffer(bufs[1]);
        return 1;
    }

    drmEventContext evctx{};
    evctx.version = DRM_EVENT_CONTEXT_VERSION;
    evctx.page_flip_handler = onM1PageFlip;

    M1FlipState state;
    bool had_error = false;
    const uint64_t start_ns = monotonicNowNs();
    uint64_t last_report_ns = start_ns;

    std::cout << "[M1] Running Atomic double-buffer PageFlip"
              << (opts.duration_sec ? (" for " + std::to_string(opts.duration_sec) + "s")
                                    : " (Ctrl+C to exit)")
              << "...\n";

    while (!g_stop && !had_error) {
        if (opts.duration_sec > 0 &&
            (monotonicNowNs() - start_ns) >= opts.duration_sec * 1000000000ULL) {
            break;
        }
        if (has_bar[back]) {
            drawBarRegion(bufs[back], last_bar_x[back], kBarWidth, false);
        }
        bar_x = (bar_x + 12) % display.width();
        drawBarRegion(bufs[back], bar_x, kBarWidth, true);
        last_bar_x[back] = bar_x;
        has_bar[back] = true;

        state.pending = true;
        if (!display.commitPageFlip(bufs[back].fb_id, &state)) {
            state.pending = false;
            had_error = true;
            break;
        }
        if (!waitM1Flip(display, evctx, state, 1000, /*allow_sig_stop=*/true)) {
            had_error = true;
            break;
        }
        if (!state.pending) {
            std::swap(front, back);
        } else {
            break;
        }

        uint64_t now_ns = monotonicNowNs();
        uint64_t elapsed_ns = now_ns - last_report_ns;
        if (elapsed_ns >= 1000000000ULL) {
            double fps = static_cast<double>(state.window_flips) * 1e9 /
                         static_cast<double>(elapsed_ns);
            std::cout << "[M1] fps=" << fps << " total_flips=" << state.total_flips << "\n";
            state.window_flips = 0;
            last_report_ns = now_ns;
        }
    }

    if (!had_error && state.pending) {
        if (!waitM1Flip(display, evctx, state, 500, /*allow_sig_stop=*/false)) {
            had_error = true;
        } else if (!state.pending) {
            std::swap(front, back);
        }
    }

    display.disablePlane();
    display.destroyDumbBuffer(bufs[0]);
    display.destroyDumbBuffer(bufs[1]);

    if (had_error) {
        std::cerr << "[M1] Exiting with error, total_flips=" << state.total_flips << "\n";
        return 1;
    }
    std::cout << "[M1] Exiting cleanly, total_flips=" << state.total_flips << "\n";
    return 0;
}

// ==================== M2 模式（copy / zerocopy 公平对照） ====================

struct CamPipelineState {
    bool zerocopy = false;
    bool enable_osd = false;
    bool flip_pending = false;
    bool pending_video_swap = false;
    bool pending_osd_swap = false;
    bool modeset_done = false;
    uint64_t pending_dq_ns = 0;
    uint64_t last_presented_seq = 0;
    bool has_presented_seq = false;
    uint64_t pending_seq = 0;

    // zerocopy 模式：持有正在扫描与等待切换的 VideoFramePtr，释放即自动投递归还令牌
    vp::VideoFramePtr on_screen_frame;
    vp::VideoFramePtr pending_frame;

    // copy 模式：双 NV12 Dumb Buffer 轮转
    int front_dumb = 0;
    int back_dumb = 1;

    // M3 OSD 双 ARGB8888 Dumb Buffer 轮转与视频优先调度
    int front_osd = 0;
    int back_osd = 1;
    uint64_t total_osd_flips = 0;
    uint64_t window_osd_flips = 0;
    uint64_t osd_only_flips = 0;
    bool can_osd_only_this_gap = false;  // 每完成一帧视频翻页后仅允许抢占 1 个空闲 VSync 时隙
    uint64_t last_video_flip_done_ns = 0;

    vp::Metrics* metrics = nullptr;
};

void onCamPageFlip(int /*fd*/, unsigned int /*frame*/, unsigned int /*sec*/,
                   unsigned int /*usec*/, void* user_data) {
    auto* st = static_cast<CamPipelineState*>(user_data);
    uint64_t now_ns = monotonicNowNs();
    const bool swapped_video = st->pending_video_swap;

    if (swapped_video) {
        uint64_t lat_us = (now_ns >= st->pending_dq_ns)
                              ? (now_ns - st->pending_dq_ns) / 1000ULL
                              : 0;
        bool is_unique = (!st->has_presented_seq) || (st->pending_seq != st->last_presented_seq);
        st->has_presented_seq = true;
        st->last_presented_seq = st->pending_seq;

        if (st->zerocopy) {
            // 关键：VSync 已切走，用 pending 覆盖 on_screen，旧帧 shared_ptr 自动析构投递归还令牌
            st->on_screen_frame = std::move(st->pending_frame);
        } else {
            std::swap(st->front_dumb, st->back_dumb);
        }
        st->pending_video_swap = false;
        st->can_osd_only_this_gap = true;
        st->last_video_flip_done_ns = now_ns;
        st->metrics->onFlipComplete(lat_us, is_unique);
    }

    if (st->pending_osd_swap) {
        std::swap(st->front_osd, st->back_osd);
        ++st->total_osd_flips;
        ++st->window_osd_flips;
        if (!swapped_video) {
            // 独立 OSD 翻页不触碰 on_screen_frame，也不虚增视频 flip 计数
            ++st->osd_only_flips;
        }
        st->pending_osd_swap = false;
    }

    st->flip_pending = false;
}

vp::OsdHudInfo buildHudInfo(const char* tag, const AppOptions& opts,
                            const vp::V4l2Camera& camera, const vp::DrmCompositor& display,
                            const vp::Metrics::Snapshot& snap, double osd_fps) {
    vp::OsdHudInfo hud;
    hud.mode_tag = tag;
    hud.cap_fps = snap.cap_fps;
    hud.flip_fps = snap.flip_fps;
    hud.osd_fps = osd_fps;
    hud.cpu_pct = snap.cpu_pct;
    hud.lat_us = snap.last_lat_us;
    hud.avg_copy_us = snap.avg_copy_us;
    hud.dropped = snap.total_dropped;
    hud.cam_w = camera.width();
    hud.cam_h = camera.height();
    hud.disp_w = display.width();
    hud.disp_h = display.height();
    hud.rotate_deg = opts.rotate_deg;
    hud.flip_mode = opts.flip_mode;
    return hud;
}

std::vector<vp::OsdBox> buildDemoBoxes(uint64_t now_ns, uint64_t start_ns,
                                       uint32_t disp_w, uint32_t disp_h, bool enabled) {
    std::vector<vp::OsdBox> boxes;
    if (!enabled || disp_w < 400 || disp_h < 300) {
        return boxes;
    }
    double t = static_cast<double>(now_ns - start_ns) / 1e9;
    int32_t bw = 280;
    int32_t bh = 190;
    int32_t min_x = 40;
    int32_t max_x = static_cast<int32_t>(disp_w) - bw - 40;
    int32_t min_y = 110;
    int32_t max_y = static_cast<int32_t>(disp_h) - bh - 40;
    int32_t cx = (min_x + max_x) / 2;
    int32_t cy = (min_y + max_y) / 2;
    int32_t rx = std::max(0, (max_x - min_x) / 2 - 40);
    int32_t ry = std::max(0, (max_y - min_y) / 2 - 40);

    vp::OsdBox box;
    box.x = cx + static_cast<int32_t>(std::sin(t * 0.9) * rx);
    box.y = cy + static_cast<int32_t>(std::cos(t * 0.65) * ry);
    box.w = bw;
    box.h = bh;
    box.argb = 0xEE22C55Eu;
    box.label = "DEMO_OBJ 0.98";
    boxes.push_back(box);
    return boxes;
}

int runCameraPipeline(const AppOptions& opts, bool zerocopy) {
    const char* tag = zerocopy ? "M2-ZEROCOPY" : "M2-COPY";

    vp::V4l2Camera::Config cam_cfg;
    cam_cfg.cam_id = 0;
    cam_cfg.stream_id = 0;
    cam_cfg.device = opts.v4l2_dev;
    cam_cfg.width = opts.cam_w;
    cam_cfg.height = opts.cam_h;
    cam_cfg.fourcc = V4L2_PIX_FMT_NV12;
    cam_cfg.buffer_count = opts.buffers;
    cam_cfg.export_dmabuf = zerocopy;
    cam_cfg.mmap_buffers = !zerocopy;
    bool hflip = (opts.rotate_deg == 180);
    bool vflip = (opts.rotate_deg == 180);
    if (opts.flip_mode == "h" || opts.flip_mode == "hv") {
        hflip = !hflip;
    }
    if (opts.flip_mode == "v" || opts.flip_mode == "hv") {
        vflip = !vflip;
    }
    cam_cfg.sensor_subdev = opts.sensor_subdev;
    cam_cfg.hflip = hflip;
    cam_cfg.vflip = vflip;
    cam_cfg.transform_requested = (opts.rotate_deg != 0 || opts.flip_mode != "none" ||
                                   !opts.sensor_subdev.empty());

    vp::V4l2Camera camera(cam_cfg);
    if (!camera.init()) {
        return 1;
    }

    // auto 模式根据 V4L2 驱动回报的量化范围显式对齐 DRM COLOR_RANGE
    vp::ColorRange eff_range = opts.color_range;
    if (eff_range == vp::ColorRange::kAuto) {
        if (camera.quantization() == V4L2_QUANTIZATION_FULL_RANGE) {
            eff_range = vp::ColorRange::kFull;
        } else if (camera.quantization() == V4L2_QUANTIZATION_LIM_RANGE) {
            eff_range = vp::ColorRange::kLimited;
        }
    }

    vp::DrmConfig drm_cfg;
    drm_cfg.device = opts.drm_dev;
    drm_cfg.width = opts.disp_w;
    drm_cfg.height = opts.disp_h;
    drm_cfg.refresh_hz = 60;
    drm_cfg.required_format = DRM_FORMAT_NV12;
    drm_cfg.color_range = eff_range;
    drm_cfg.color_encoding = opts.color_encoding;
    drm_cfg.enable_overlay = opts.enable_osd;
    drm_cfg.overlay_format = DRM_FORMAT_ARGB8888;

    std::cout << "[" << tag << "] Starting v4l2=" << opts.v4l2_dev
              << " cam=" << camera.width() << "x" << camera.height()
              << " stride=" << camera.stride()
              << " drm=" << opts.drm_dev
              << " req_disp=" << opts.disp_w << "x" << opts.disp_h
              << " bufs=" << opts.buffers
              << " rotate=" << opts.rotate_deg
              << " flip=" << opts.flip_mode
              << " osd=" << (opts.enable_osd ? (std::to_string(opts.osd_hz) + "Hz") : "off")
              << " duration=" << opts.duration_sec << "s\n";

    vp::DrmCompositor display(drm_cfg);
    if (!display.init()) {
        std::cerr << "Tip: run with sudo and stop desktop first (sudo systemctl stop gdm3).\n";
        return 1;
    }

    // 启动期一次性预绑定缓冲
    vp::DumbBuffer dumb_bufs[2];
    if (zerocopy) {
        for (auto& slot : camera.slots()) {
            if (!display.importDmabuf(slot)) {
                for (auto& s : camera.slots()) {
                    display.releaseDmabuf(s);
                }
                return 1;
            }
        }
        std::cout << "[" << tag << "] Pre-bound " << camera.slots().size()
                  << " NV12 DMA-BUF slots to DRM fb_id\n";
    } else {
        if (!display.createNv12DumbBuffer(camera.width(), camera.height(), dumb_bufs[0]) ||
            !display.createNv12DumbBuffer(camera.width(), camera.height(), dumb_bufs[1])) {
            display.destroyDumbBuffer(dumb_bufs[0]);
            display.destroyDumbBuffer(dumb_bufs[1]);
            return 1;
        }
        std::cout << "[" << tag << "] Created 2 NV12 Dumb Buffers: "
                  << dumb_bufs[0].width << "x" << dumb_bufs[0].height
                  << " pitch=" << dumb_bufs[0].pitch
                  << " fb_ids=[" << dumb_bufs[0].fb_id << ", " << dumb_bufs[1].fb_id << "]\n";
    }

    vp::DumbBuffer osd_bufs[2];
    vp::OsdRenderer osd_renderer(2);
    auto release_all_buffers = [&]() {
        display.destroyDumbBuffer(osd_bufs[0]);
        display.destroyDumbBuffer(osd_bufs[1]);
        if (zerocopy) {
            for (auto& s : camera.slots()) {
                display.releaseDmabuf(s);
            }
        } else {
            display.destroyDumbBuffer(dumb_bufs[0]);
            display.destroyDumbBuffer(dumb_bufs[1]);
        }
    };

    if (opts.enable_osd) {
        if (!display.createArgbDumbBuffer(display.width(), display.height(), osd_bufs[0]) ||
            !display.createArgbDumbBuffer(display.width(), display.height(), osd_bufs[1])) {
            release_all_buffers();
            return 1;
        }
        std::cout << "[" << tag << "] Created 2 ARGB8888 OSD buffers: "
                  << osd_bufs[0].width << "x" << osd_bufs[0].height
                  << " pitch=" << osd_bufs[0].pitch
                  << " fb_ids=[" << osd_bufs[0].fb_id << ", " << osd_bufs[1].fb_id << "]\n";
    }

    if (!camera.start()) {
        release_all_buffers();
        return 1;
    }

    vp::Rect src_rect{0, 0, camera.width(), camera.height()};
    vp::Rect dst_rect{0, 0, display.width(), display.height()};
    vp::Rect osd_rect{0, 0, display.width(), display.height()};

    drmEventContext evctx{};
    evctx.version = DRM_EVENT_CONTEXT_VERSION;
    evctx.page_flip_handler = onCamPageFlip;

    vp::Metrics metrics;
    CamPipelineState st;
    st.zerocopy = zerocopy;
    st.enable_osd = opts.enable_osd;
    st.metrics = &metrics;

    const uint64_t start_ns = monotonicNowNs();
    metrics.start(start_ns);

    const uint64_t osd_interval_ns =
        opts.enable_osd ? (1000000000ULL / opts.osd_hz) : 0;
    uint64_t last_osd_draw_ns = start_ns;
    uint64_t last_osd_win_ns = start_ns;
    double cur_osd_fps = 0.0;
    uint64_t osd_draw_us_sum = 0;
    uint64_t osd_draw_cnt = 0;

    if (opts.enable_osd) {
        auto hud = buildHudInfo(tag, opts, camera, display, metrics.latestSnapshot(), 0.0);
        auto boxes = buildDemoBoxes(start_ns, start_ns, display.width(), display.height(),
                                    opts.osd_demo_box);
        uint64_t us = osd_renderer.renderFrame(osd_bufs[st.front_osd],
                                               static_cast<size_t>(st.front_osd),
                                               hud, boxes, true);
        osd_draw_us_sum += us;
        ++osd_draw_cnt;
        last_osd_draw_ns = start_ns;
    }

    struct pollfd pfds[2]{};
    pfds[0].fd = camera.fd();
    pfds[0].events = POLLIN;
    pfds[1].fd = display.fd();
    pfds[1].events = POLLIN;

    bool had_error = false;
    while (!g_stop && !had_error) {
        uint64_t now_ns = monotonicNowNs();
        if (opts.duration_sec > 0 && (now_ns - start_ns) >= opts.duration_sec * 1000000000ULL) {
            break;
        }

        // 先回收已由 VSync 释放的旧帧，避免采集队列饥饿
        camera.reclaimReturnedBuffers();

        int wait_ms = 200;
        if (opts.duration_sec > 0) {
            uint64_t end_ns = start_ns + opts.duration_sec * 1000000000ULL;
            if (now_ns < end_ns) {
                uint64_t rem_ms = ((end_ns - now_ns) + 999999ULL) / 1000000ULL;
                if (rem_ms < static_cast<uint64_t>(wait_ms)) {
                    wait_ms = static_cast<int>(rem_ms);
                }
            }
        }
        // 仅当本帧视频间隔允许插入 1 次独立 OSD 翻页时，才缩短 poll 超时
        if (opts.enable_osd && st.modeset_done && !st.flip_pending &&
            st.can_osd_only_this_gap && osd_interval_ns > 0) {
            uint64_t next_osd_ns = last_osd_draw_ns + osd_interval_ns;
            if (now_ns >= next_osd_ns) {
                wait_ms = 0;
            } else {
                uint64_t osd_wait_ms = ((next_osd_ns - now_ns) + 999999ULL) / 1000000ULL;
                if (osd_wait_ms < static_cast<uint64_t>(wait_ms)) {
                    wait_ms = static_cast<int>(osd_wait_ms);
                }
            }
        }

        int pr = poll(pfds, 2, wait_ms);
        if (pr < 0) {
            if (errno == EINTR) {
                continue;
            }
            std::cerr << "[" << tag << "] poll error: " << std::strerror(errno) << "\n";
            had_error = true;
            break;
        }

        // 1. 优先处理 DRM 翻页完成事件（尽早归还旧帧并清空 flip_pending）
        if (pfds[1].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::cerr << "[" << tag << "] DRM fd abnormal revents=0x"
                      << std::hex << pfds[1].revents << std::dec << "\n";
            had_error = true;
            break;
        }
        if (pfds[1].revents & POLLIN) {
            if (!display.handleEvent(evctx)) {
                std::cerr << "[" << tag << "] handleEvent failed\n";
                had_error = true;
                break;
            }
        }

        // 2. 处理摄像头新帧
        if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
            std::cerr << "[" << tag << "] V4L2 fd abnormal revents=0x"
                      << std::hex << pfds[0].revents << std::dec << "\n";
            had_error = true;
            break;
        }
        if (pfds[0].revents & POLLIN) {
            vp::VideoFramePtr frame = camera.dequeue();
            if (frame) {
                metrics.onCapture(frame->sequence, camera.inFlight());

                if (st.flip_pending) {
                    // 上一笔异步翻页尚未完成，丢弃当前帧（离开作用域自动投递归还令牌）
                    metrics.onDropBusy();
                } else {
                    uint32_t fb_id = 0;
                    if (zerocopy) {
                        fb_id = frame->fb_id;
                    } else {
                        uint64_t t0 = monotonicNowNs();
                        int target = st.modeset_done ? st.back_dumb : st.front_dumb;
                        copyNv12Frame(*frame, dumb_bufs[target]);
                        metrics.onCopyDone((monotonicNowNs() - t0) / 1000ULL);
                        fb_id = dumb_bufs[target].fb_id;
                    }

                    if (!st.modeset_done) {
                        uint32_t init_ovl_fb = opts.enable_osd ? osd_bufs[st.front_osd].fb_id : 0;
                        if (!display.commitModeset(fb_id, src_rect, dst_rect,
                                                   eff_range, opts.color_encoding,
                                                   init_ovl_fb,
                                                   opts.enable_osd ? &osd_rect : nullptr,
                                                   opts.enable_osd ? &osd_rect : nullptr)) {
                            had_error = true;
                            break;
                        }
                        st.modeset_done = true;
                        st.can_osd_only_this_gap = true;
                        st.last_video_flip_done_ns = monotonicNowNs();
                        st.has_presented_seq = true;
                        st.last_presented_seq = frame->sequence;
                        uint64_t dq_mono_ns = frame->dq_mono_ns;
                        if (zerocopy) {
                            st.on_screen_frame = std::move(frame);
                        }
                        uint64_t lat_us = (monotonicNowNs() - dq_mono_ns) / 1000ULL;
                        metrics.onFlipComplete(lat_us, true);
                        if (opts.enable_osd) {
                            ++st.total_osd_flips;
                            ++st.window_osd_flips;
                        }
                    } else {
                        uint32_t ovl_fb = 0;
                        uint64_t cur_ns = monotonicNowNs();
                        if (opts.enable_osd && osd_interval_ns > 0 &&
                            (cur_ns - last_osd_draw_ns) >= osd_interval_ns) {
                            auto hud = buildHudInfo(tag, opts, camera, display,
                                                    metrics.latestSnapshot(), cur_osd_fps);
                            auto boxes = buildDemoBoxes(cur_ns, start_ns,
                                                        display.width(), display.height(),
                                                        opts.osd_demo_box);
                            uint64_t us = osd_renderer.renderFrame(
                                osd_bufs[st.back_osd], static_cast<size_t>(st.back_osd),
                                hud, boxes, true);
                            osd_draw_us_sum += us;
                            ++osd_draw_cnt;
                            last_osd_draw_ns = cur_ns;
                            ovl_fb = osd_bufs[st.back_osd].fb_id;
                        }

                        st.flip_pending = true;
                        st.pending_video_swap = true;
                        st.pending_osd_swap = (ovl_fb != 0);
                        st.pending_dq_ns = frame->dq_mono_ns;
                        st.pending_seq = frame->sequence;
                        if (zerocopy) {
                            st.pending_frame = std::move(frame);
                        }
                        if (!display.commitPageFlipPlanes(fb_id, ovl_fb, &st)) {
                            st.flip_pending = false;
                            st.pending_video_swap = false;
                            st.pending_osd_swap = false;
                            st.pending_frame.reset();
                            had_error = true;
                            break;
                        }
                    }
                }
            }
        }

        // 3. 独立 OSD 翻页（视频优先：每帧视频间隔最多插入 1 次，且距视频翻页完成 <= 10ms）
        // 避免高频 OSD 抢占下一个 30fps 摄像头帧的 VSync 时隙导致 drop_busy。
        if (opts.enable_osd && st.modeset_done && !st.flip_pending &&
            st.can_osd_only_this_gap && osd_interval_ns > 0) {
            uint64_t cur_ns = monotonicNowNs();
            bool inside_safe_gap = (cur_ns >= st.last_video_flip_done_ns) &&
                                   ((cur_ns - st.last_video_flip_done_ns) <= 10000000ULL);
            if (!inside_safe_gap) {
                // 已接近下一帧视频到达窗口，放弃插入，改随下一帧视频合批翻页
                st.can_osd_only_this_gap = false;
            } else if ((cur_ns - last_osd_draw_ns) >= osd_interval_ns) {
                auto hud = buildHudInfo(tag, opts, camera, display,
                                        metrics.latestSnapshot(), cur_osd_fps);
                auto boxes = buildDemoBoxes(cur_ns, start_ns,
                                            display.width(), display.height(),
                                            opts.osd_demo_box);
                uint64_t us = osd_renderer.renderFrame(
                    osd_bufs[st.back_osd], static_cast<size_t>(st.back_osd),
                    hud, boxes, true);
                osd_draw_us_sum += us;
                ++osd_draw_cnt;
                last_osd_draw_ns = cur_ns;

                st.can_osd_only_this_gap = false;
                st.flip_pending = true;
                st.pending_video_swap = false;
                st.pending_osd_swap = true;
                if (!display.commitPageFlipPlanes(0, osd_bufs[st.back_osd].fb_id, &st)) {
                    st.flip_pending = false;
                    st.pending_osd_swap = false;
                    had_error = true;
                    break;
                }
            }
        }

        camera.reclaimReturnedBuffers();
        uint64_t rep_ns = monotonicNowNs();
        std::string extra;
        if (opts.enable_osd && (rep_ns - last_osd_win_ns) >= 1000000000ULL) {
            double osd_sec = static_cast<double>(rep_ns - last_osd_win_ns) / 1e9;
            cur_osd_fps = static_cast<double>(st.window_osd_flips) / osd_sec;
            double avg_osd_us = osd_draw_cnt
                                    ? static_cast<double>(osd_draw_us_sum) /
                                          static_cast<double>(osd_draw_cnt)
                                    : 0.0;
            std::ostringstream oss;
            oss << std::fixed << std::setprecision(2)
                << " osd_fps=" << cur_osd_fps
                << " avg_osd_us=" << avg_osd_us
                << " osd_only=" << st.osd_only_flips;
            extra = oss.str();
        }
        if (metrics.maybeReportWindow(rep_ns, tag, extra) && opts.enable_osd) {
            st.window_osd_flips = 0;
            last_osd_win_ns = rep_ns;
        }
    }

    // 退出排空：若仍有在途异步翻页，最多等待 500ms（绝对截止时间）
    if (!had_error && st.flip_pending) {
        const uint64_t deadline_ns = monotonicNowNs() + 500000000ULL;
        struct pollfd drm_pfd{display.fd(), POLLIN, 0};
        while (st.flip_pending) {
            uint64_t now_ns = monotonicNowNs();
            if (now_ns >= deadline_ns) {
                std::cerr << "[" << tag << "] Drain timeout waiting for final page flip\n";
                had_error = true;
                break;
            }
            int wait_ms = static_cast<int>(((deadline_ns - now_ns) + 999999ULL) / 1000000ULL);
            int pr = poll(&drm_pfd, 1, wait_ms);
            if (pr < 0) {
                if (errno == EINTR) continue;
                had_error = true;
                break;
            }
            if (pr == 0 || (drm_pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                had_error = true;
                break;
            }
            if ((drm_pfd.revents & POLLIN) && !display.handleEvent(evctx)) {
                had_error = true;
                break;
            }
        }
    }

    uint64_t end_now_ns = monotonicNowNs();
    std::string summary_extra;
    if (opts.enable_osd) {
        double total_sec = static_cast<double>(end_now_ns - start_ns) / 1e9;
        if (total_sec <= 0.0) {
            total_sec = 1e-9;
        }
        double osd_fps = static_cast<double>(st.total_osd_flips) / total_sec;
        double avg_osd_us = osd_draw_cnt
                                ? static_cast<double>(osd_draw_us_sum) /
                                      static_cast<double>(osd_draw_cnt)
                                : 0.0;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2)
            << " osd_fps=" << osd_fps
            << " avg_osd_us=" << avg_osd_us
            << " osd_flips=" << st.total_osd_flips
            << " osd_only_flips=" << st.osd_only_flips;
        summary_extra = oss.str();
    }
    metrics.printSummary(end_now_ns, tag, summary_extra);

    // 严格逆序释放：先同步解绑 Primary+Overlay -> 释放帧引用 -> 停流 -> 销毁全部缓冲
    display.disablePlane();
    st.pending_frame.reset();
    st.on_screen_frame.reset();
    camera.stop();
    release_all_buffers();
    camera.cleanup();
    display.cleanup();

    if (had_error) {
        std::cerr << "[" << tag << "] Exiting with error\n";
        return 1;
    }
    std::cout << "[" << tag << "] Exiting cleanly\n";
    return 0;
}

}  // namespace

int main(int argc, char** argv) {
    AppOptions opts;
    for (int i = 1; i < argc; ++i) {
        const char* arg = argv[i];
        uint64_t num = 0;
        if (std::strcmp(arg, "--help") == 0 || std::strcmp(arg, "-h") == 0) {
            printUsage(argv[0]);
            return 0;
        } else if (std::strcmp(arg, "--mode") == 0 && i + 1 < argc) {
            opts.mode = argv[++i];
        } else if (std::strcmp(arg, "--device") == 0 && i + 1 < argc) {
            opts.drm_dev = argv[++i];
        } else if (std::strcmp(arg, "--v4l2-dev") == 0 && i + 1 < argc) {
            opts.v4l2_dev = argv[++i];
        } else if (std::strcmp(arg, "--width") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], num) && num > 0 &&
                   num <= std::numeric_limits<uint32_t>::max()) {
            opts.disp_w = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--height") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], num) && num > 0 &&
                   num <= std::numeric_limits<uint32_t>::max()) {
            opts.disp_h = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--cam-width") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], num) && num > 0 &&
                   num <= std::numeric_limits<uint32_t>::max()) {
            opts.cam_w = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--cam-height") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], num) && num > 0 &&
                   num <= std::numeric_limits<uint32_t>::max()) {
            opts.cam_h = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--buffers") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], num) && num >= 3 && num <= 32) {
            opts.buffers = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--duration") == 0 && i + 1 < argc &&
                   parseU64Arg(argv[++i], opts.duration_sec)) {
            // ok
        } else if (std::strcmp(arg, "--color-range") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "auto") opts.color_range = vp::ColorRange::kAuto;
            else if (v == "full") opts.color_range = vp::ColorRange::kFull;
            else if (v == "limited") opts.color_range = vp::ColorRange::kLimited;
            else {
                std::cerr << "[CLI] Invalid --color-range: " << v << "\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--color-encoding") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "default") opts.color_encoding = vp::ColorEncoding::kDefault;
            else if (v == "bt601") opts.color_encoding = vp::ColorEncoding::kBt601;
            else if (v == "bt709") opts.color_encoding = vp::ColorEncoding::kBt709;
            else {
                std::cerr << "[CLI] Invalid --color-encoding: " << v << "\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--rotate") == 0 && i + 1 < argc) {
            const char* v = argv[++i];
            if (!parseU64Arg(v, num)) {
                std::cerr << "[CLI] Invalid --rotate: " << v << "\n";
                printUsage(argv[0]);
                return 2;
            }
            if (num == 0 || num == 180) {
                opts.rotate_deg = static_cast<uint32_t>(num);
            } else if (num == 90 || num == 270) {
                std::cerr << "[CLI] --rotate 90/270 requires RK3576 RGA 2D hardware rotation "
                          << "(planned in M5); currently supported: 0, 180\n";
                printUsage(argv[0]);
                return 2;
            } else {
                std::cerr << "[CLI] Invalid --rotate: " << v << " (supported: 0, 180)\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--flip") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "none" || v == "h" || v == "v" || v == "hv") {
                opts.flip_mode = v;
            } else {
                std::cerr << "[CLI] Invalid --flip: " << v << " (supported: none, h, v, hv)\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--sensor-subdev") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v.empty()) {
                std::cerr << "[CLI] --sensor-subdev requires a non-empty path\n";
                printUsage(argv[0]);
                return 2;
            }
            opts.sensor_subdev = v;
        } else if (std::strcmp(arg, "--osd") == 0) {
            opts.enable_osd = true;
        } else if (std::strcmp(arg, "--osd-hz") == 0 && i + 1 < argc) {
            const char* v = argv[++i];
            if (!parseU64Arg(v, num) || num < 1 || num > 60) {
                std::cerr << "[CLI] Invalid --osd-hz: " << v << " (supported: 1..60)\n";
                printUsage(argv[0]);
                return 2;
            }
            opts.osd_hz = static_cast<uint32_t>(num);
            opts.osd_hz_set = true;
        } else if (std::strcmp(arg, "--no-osd-demo-box") == 0) {
            opts.osd_demo_box = false;
            opts.osd_demo_flag_set = true;
        } else {
            std::cerr << "[CLI] Unknown or invalid option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (opts.mode == "m1" &&
        (opts.rotate_deg != 0 || opts.flip_mode != "none" || !opts.sensor_subdev.empty() ||
         opts.enable_osd || opts.osd_hz_set || opts.osd_demo_flag_set)) {
        std::cerr << "[CLI] Camera/OSD options require camera mode "
                  << "(--mode copy or zerocopy)\n";
        printUsage(argv[0]);
        return 2;
    }

    installSignalHandlers();

    if (opts.mode == "m1") {
        return runM1(opts);
    } else if (opts.mode == "copy") {
        return runCameraPipeline(opts, /*zerocopy=*/false);
    } else if (opts.mode == "zerocopy") {
        return runCameraPipeline(opts, /*zerocopy=*/true);
    }

    std::cerr << "[CLI] Unsupported mode: '" << opts.mode << "'\n";
    printUsage(argv[0]);
    return 2;
}

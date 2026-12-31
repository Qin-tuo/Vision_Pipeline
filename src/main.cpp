#include <atomic>
#include <cerrno>
#include <cmath>
#include <csignal>
#include <memory>
#include <thread>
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
#include <fstream>
#include <vector>

#include <drm_fourcc.h>
#include <linux/videodev2.h>

#include "accel/mpp_encoder.hpp"
#include "accel/rga_processor.hpp"
#include "accel/rknn_engine.hpp"
#include "capture/mock_camera.hpp"
#include "capture/v4l2_camera.hpp"
#include "core/leaky_queue.hpp"
#include "core/metrics.hpp"
#include "display/drm_compositor.hpp"
#include "display/osd_renderer.hpp"
#include "net/eth_transport.hpp"
#include "net/rtsp_pusher.hpp"
#include "sync/frame_syncer.hpp"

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
    // 忽略 SIGPIPE，避免 RTSP/TCP 远端断开直接杀死进程
    std::signal(SIGPIPE, SIG_IGN);
}

void drawNv12RectBorder(vp::DumbBuffer& buf, int x0, int y0, int x1, int y1,
                        int thickness, uint8_t y_val, uint8_t u_val, uint8_t v_val) {
    int bw = static_cast<int>(buf.width);
    int bh = static_cast<int>(buf.height);
    x0 = std::clamp(x0, 0, bw - 2) & ~1;
    y0 = std::clamp(y0, 0, bh - 2) & ~1;
    x1 = std::clamp(x1, x0 + 2, bw) & ~1;
    y1 = std::clamp(y1, y0 + 2, bh) & ~1;
    int t = std::max(2, thickness & ~1);

    uint8_t* y_plane = buf.map;
    uint8_t* uv_plane = buf.map + static_cast<size_t>(buf.pitch) * buf.height;
    auto fill_span = [&](int rx0, int ry0, int rx1, int ry1) {
        rx0 = std::clamp(rx0, 0, bw) & ~1;
        ry0 = std::clamp(ry0, 0, bh) & ~1;
        rx1 = std::clamp(rx1, rx0, bw) & ~1;
        ry1 = std::clamp(ry1, ry0, bh) & ~1;
        int w = rx1 - rx0;
        if (w <= 0 || ry1 <= ry0) return;
        for (int y = ry0; y < ry1; ++y) {
            std::memset(y_plane + static_cast<size_t>(y) * buf.pitch + rx0, y_val, w);
            if ((y & 1) == 0) {
                uint8_t* uv = uv_plane + static_cast<size_t>(y / 2) * buf.pitch + rx0;
                for (int i = 0; i < w; i += 2) {
                    uv[i] = u_val;
                    uv[i + 1] = v_val;
                }
            }
        }
    };
    fill_span(x0, y0, x1, y0 + t);
    fill_span(x0, y1 - t, x1, y1);
    fill_span(x0, y0, x0 + t, y1);
    fill_span(x1 - t, y0, x1, y1);
}

// 在编码器私有 NV12 缓冲副本上烧录状态条与真实 AI 检测框（严禁触碰共享 V4L2 NV12）
void burnPrivateNv12Marker(vp::DumbBuffer& priv_nv12, uint64_t frame_seq,
                           const std::vector<vp::DetectionBox>& boxes) {
    if (!priv_nv12.map || priv_nv12.width < 320 || priv_nv12.height < 120) {
        return;
    }
    uint8_t* y_plane = priv_nv12.map;
    uint8_t* uv_plane = priv_nv12.map + static_cast<size_t>(priv_nv12.pitch) * priv_nv12.height;
    const int x0 = 24;
    const int y0 = 24;
    const int w = 240;
    const int h = 28;
    for (int y = y0; y < y0 + h; ++y) {
        std::memset(y_plane + static_cast<size_t>(y) * priv_nv12.pitch + x0, 210, w);
        if ((y & 1) == 0) {
            uint8_t* uv = uv_plane + static_cast<size_t>(y / 2) * priv_nv12.pitch + x0;
            for (int i = 0; i < w; i += 2) {
                uv[i] = 60;
                uv[i + 1] = 100;
            }
        }
    }
    int cursor_x = x0 + static_cast<int>((frame_seq * 4) % (w - 16));
    for (int y = y0 + 4; y < y0 + h - 4; ++y) {
        std::memset(y_plane + static_cast<size_t>(y) * priv_nv12.pitch + cursor_x, 255, 16);
    }

    static constexpr uint8_t kPaletteYuv[6][3] = {
        {170, 80, 60},   // green
        {190, 175, 40},  // cyan
        {210, 40, 150},  // amber
        {120, 120, 220}, // rose
        {140, 200, 170}, // violet
        {200, 60, 180},  // orange
    };
    for (const auto& b : boxes) {
        const auto& c = kPaletteYuv[static_cast<size_t>(std::max(0, b.class_id)) % 6];
        drawNv12RectBorder(priv_nv12,
                           static_cast<int>(b.x1), static_cast<int>(b.y1),
                           static_cast<int>(b.x2), static_cast<int>(b.y2),
                           4, c[0], c[1], c[2]);
    }
}

std::vector<vp::OsdBox> buildAiOsdBoxes(const std::vector<vp::DetectionBox>& dets,
                                       uint32_t cam_w, uint32_t cam_h,
                                       const vp::Rect& dst_rect) {
    static constexpr uint32_t kColors[8] = {
        0xEE22C55Eu, 0xEE22D3EEu, 0xEEF59E0Bu, 0xEEF43F5Eu,
        0xEEA855F7u, 0xEE38BDF8u, 0xEE84CC16u, 0xEEFB923Cu,
    };
    std::vector<vp::OsdBox> out;
    if (cam_w == 0 || cam_h == 0) {
        return out;
    }
    const float sx = static_cast<float>(dst_rect.w) / static_cast<float>(cam_w);
    const float sy = static_cast<float>(dst_rect.h) / static_cast<float>(cam_h);
    out.reserve(dets.size());
    for (const auto& d : dets) {
        int32_t x1 = static_cast<int32_t>(dst_rect.x) + static_cast<int32_t>(d.x1 * sx);
        int32_t y1 = static_cast<int32_t>(dst_rect.y) + static_cast<int32_t>(d.y1 * sy);
        int32_t x2 = static_cast<int32_t>(dst_rect.x) + static_cast<int32_t>(d.x2 * sx);
        int32_t y2 = static_cast<int32_t>(dst_rect.y) + static_cast<int32_t>(d.y2 * sy);
        if (x2 - x1 < 8 || y2 - y1 < 8) {
            continue;
        }
        vp::OsdBox ob;
        ob.x = x1;
        ob.y = y1;
        ob.w = x2 - x1;
        ob.h = y2 - y1;
        ob.argb = kColors[static_cast<size_t>(std::max(0, d.class_id)) % 8];
        char lbl[64];
        std::snprintf(lbl, sizeof(lbl), "%s %.2f", d.label.c_str(), d.score);
        ob.label = lbl;
        out.push_back(std::move(ob));
    }
    return out;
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

bool parseHostPort(const std::string& text, std::string& host, uint16_t& port) {
    auto pos = text.rfind(':');
    if (pos == std::string::npos || pos == 0 || pos + 1 >= text.size()) {
        return false;
    }
    uint64_t p = 0;
    if (!parseU64Arg(text.substr(pos + 1).c_str(), p) || p == 0 || p > 65535) {
        return false;
    }
    host = text.substr(0, pos);
    port = static_cast<uint16_t>(p);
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
    // M4 multicam options
    uint32_t cams = 3;
    uint32_t max_skew_ms = 25;
    uint32_t assembly_timeout_ms = 60;
    uint32_t disconnect_timeout_ms = 300;
    uint32_t mock_drop_cam = 0;  // 0=none, 1..3
    double mock_drop_at = 2.0;
    double mock_drop_len = 2.0;
    // M5 RGA + RKNN options
    std::string rknn_model;
    vp::NpuCoreMode npu_core = vp::NpuCoreMode::kAuto;
    float conf_threshold = 0.30f;
    float nms_threshold = 0.45f;
    // M6 MPP + RTSP/WebRTC + Eth options
    std::string encode_codec = "none";  // none | h264 | h265 | mjpeg
    uint32_t bitrate_kbps = 4000;
    bool encode_osd = false;
    std::string record_path;
    std::string rtsp_url;
    std::string eth_udp;
    std::string eth_tcp;
};

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --mode <m1|copy|zerocopy|multicam> Run mode (default: m1)\n"
              << "  --device <path>                  DRM device (default: /dev/dri/card0)\n"
              << "  --v4l2-dev <path>                V4L2 device (default: /dev/video33)\n"
              << "  --width <px>                     Display width (default: 1920)\n"
              << "  --height <px>                    Display height (default: 1080)\n"
              << "  --cam-width <px>                 Camera width (default: 1920)\n"
              << "  --cam-height <px>                Camera height (default: 1080)\n"
              << "  --buffers <n>                    V4L2 buffer count (default: 6)\n"
              << "  --color-range <auto|full|limited> DRM COLOR_RANGE (default: auto)\n"
              << "  --color-encoding <default|bt601|bt709> DRM COLOR_ENCODING (default: default)\n"
              << "  --rotate <0|90|180|270>          0/180 via sensor, 90/270 via RGA 2D hardware\n"
              << "  --rknn-model <path>              Enable M5 async RGA+RKNN zero-copy inference\n"
              << "  --npu-core <auto|0|1|01>         RKNN NPU core mask (default: auto)\n"
              << "  --conf <0.05..0.95>              YOLO confidence threshold (default: 0.30)\n"
              << "  --nms <0.10..0.90>               YOLO NMS IoU threshold (default: 0.45)\n"
              << "  --encode <none|h264|h265|mjpeg>  Enable M6 MPP hardware encoder\n"
              << "  --bitrate-kbps <100..50000>      MPP CBR bitrate kbps (default: 4000)\n"
              << "  --encode-osd                     Burn marker onto RGA-copied private NV12 buffer\n"
              << "  --record <path>                  Save raw encoded bitstream to file\n"
              << "  --rtsp-url <rtsp://...>          Push H264/H265 to MediaMTX (RTSP+WebRTC)\n"
              << "  --eth-udp <ip:port>              Send VP01 framed packets/meta over UDP\n"
              << "  --eth-tcp <ip:port>              Send VP01 framed packets/meta over TCP\n"
              << "  --flip <none|h|v|hv>             Sensor mirror/flip (XOR combined with --rotate)\n"
              << "  --sensor-subdev <path>           Override sensor subdev path (default: auto)\n"
              << "  --osd                            Enable M3 dual-plane ARGB8888 hardware OSD\n"
              << "  --osd-hz <1..60>                 OSD refresh rate in Hz (default: 10)\n"
              << "  --no-osd-demo-box                Hide animated demo target box on OSD\n"
              << "  --cams <2..4>                    Camera count in multicam mode (default: 3)\n"
              << "  --max-skew-ms <1..500>           FrameSyncer max skew ms (default: 25)\n"
              << "  --assembly-timeout-ms <10..2000> Assembly timeout ms (default: 60)\n"
              << "  --disconnect-timeout-ms <50..5000> Disconnect timeout ms (default: 300)\n"
              << "  --mock-drop-cam <1..3>           Inject disconnect on mock cam (default: 0)\n"
              << "  --mock-drop-at <sec>             Disconnect start time (default: 2)\n"
              << "  --mock-drop-len <sec>            Disconnect duration (default: 2)\n"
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
    const bool rga_rotate = (opts.rotate_deg == 90 || opts.rotate_deg == 270);
    if (rga_rotate && !zerocopy) {
        std::cerr << "[CLI] --rotate 90/270 requires --mode zerocopy (RGA DMA-BUF path)\n";
        return 2;
    }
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

    // M5/M6: RGA 2D 加速器（用于 90/270 旋转、RKNN 零拷贝预处理及编码私有拷贝）
    const bool enable_encode = (opts.encode_codec != "none");
    if (enable_encode && !zerocopy) {
        std::cerr << "[CLI] --encode requires --mode zerocopy\n";
        return 2;
    }
    vp::RgaProcessor rga;
    const bool need_rga = rga_rotate || !opts.rknn_model.empty() || (enable_encode && opts.encode_osd);
    if (need_rga && !rga.init()) {
        for (auto& s : camera.slots()) display.releaseDmabuf(s);
        return 1;
    }

    vp::DumbBuffer rot_bufs[2];
    int rot_fds[2] = {-1, -1};
    uint32_t rot_w = rga_rotate ? camera.height() : camera.width();
    uint32_t rot_h = rga_rotate ? camera.width() : camera.height();

    vp::DumbBuffer enc_priv_buf;
    int enc_priv_fd = -1;

    vp::DumbBuffer osd_bufs[2];
    vp::OsdRenderer osd_renderer(2);
    auto release_all_buffers = [&]() {
        if (enc_priv_fd >= 0) {
            close(enc_priv_fd);
            enc_priv_fd = -1;
        }
        display.destroyDumbBuffer(enc_priv_buf);
        for (int i = 0; i < 2; ++i) {
            if (rot_fds[i] >= 0) {
                close(rot_fds[i]);
                rot_fds[i] = -1;
            }
            display.destroyDumbBuffer(rot_bufs[i]);
        }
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

    if (rga_rotate) {
        if (!display.createNv12DumbBuffer(rot_w, rot_h, rot_bufs[0]) ||
            !display.createNv12DumbBuffer(rot_w, rot_h, rot_bufs[1]) ||
            !display.exportDumbBufferDmabuf(rot_bufs[0], rot_fds[0]) ||
            !display.exportDumbBufferDmabuf(rot_bufs[1], rot_fds[1])) {
            release_all_buffers();
            return 1;
        }
        std::cout << "[" << tag << "] Created 2 RGA rotated NV12 buffers: "
                  << rot_w << "x" << rot_h << " pitch=" << rot_bufs[0].pitch
                  << " fds=[" << rot_fds[0] << "," << rot_fds[1] << "]\n";
    }

    std::unique_ptr<vp::RknnEngine> rknn;
    if (!opts.rknn_model.empty()) {
        if (!zerocopy) {
            std::cerr << "[CLI] --rknn-model requires --mode zerocopy\n";
            release_all_buffers();
            return 2;
        }
        vp::RknnEngine::Config rc;
        rc.model_path = opts.rknn_model;
        rc.core_mode = opts.npu_core;
        rc.conf_threshold = opts.conf_threshold;
        rc.nms_threshold = opts.nms_threshold;
        rknn = std::make_unique<vp::RknnEngine>(rc);
        if (!rknn->init()) {
            release_all_buffers();
            return 1;
        }
    }

    // M6: MPP 硬件编码器 + 可选私有 NV12 烧录缓冲 + MediaMTX RTSP + VP01 Eth 传输
    std::unique_ptr<vp::MppEncoder> encoder;
    std::unique_ptr<vp::RtspPusher> rtsp_pusher;
    std::unique_ptr<vp::IEthTransport> eth_tx;
    std::ofstream record_file;
    vp::CodecType enc_codec = vp::CodecType::kH264;
    if (enable_encode) {
        if (opts.encode_codec == "h265") enc_codec = vp::CodecType::kH265;
        else if (opts.encode_codec == "mjpeg") enc_codec = vp::CodecType::kMjpeg;
        else enc_codec = vp::CodecType::kH264;

        if (opts.encode_osd) {
            if (!display.createNv12DumbBuffer(camera.width(), camera.height(), enc_priv_buf) ||
                !display.exportDumbBufferDmabuf(enc_priv_buf, enc_priv_fd)) {
                release_all_buffers();
                return 1;
            }
            std::cout << "[" << tag << "] Created private NV12 encode-OSD buffer fd="
                      << enc_priv_fd << " pitch=" << enc_priv_buf.pitch << "\n";
        }

        vp::MppEncoder::Config ec;
        ec.width = camera.width();
        ec.height = camera.height();
        ec.stride = opts.encode_osd ? enc_priv_buf.pitch : camera.stride();
        ec.fps = 30;
        ec.bitrate_kbps = opts.bitrate_kbps;
        ec.gop = 30;
        ec.codec = enc_codec;
        encoder = std::make_unique<vp::MppEncoder>(ec);
        if (!encoder->init()) {
            release_all_buffers();
            return 1;
        }

        if (!opts.record_path.empty()) {
            record_file.open(opts.record_path, std::ios::binary | std::ios::trunc);
            if (!record_file.is_open()) {
                std::cerr << "[M6] Failed to open record file: " << opts.record_path << "\n";
                release_all_buffers();
                return 1;
            }
        }
        if (!opts.rtsp_url.empty()) {
            rtsp_pusher = std::make_unique<vp::RtspPusher>();
            if (!rtsp_pusher->start(opts.rtsp_url, enc_codec, 30)) {
                release_all_buffers();
                return 1;
            }
        }
        if (!opts.eth_udp.empty()) {
            std::string host;
            uint16_t port = 0;
            if (!parseHostPort(opts.eth_udp, host, port)) {
                std::cerr << "[CLI] Invalid --eth-udp: " << opts.eth_udp << "\n";
                release_all_buffers();
                return 2;
            }
            eth_tx = std::make_unique<vp::UdpEthTransport>(host, port);
            if (!eth_tx->open()) {
                release_all_buffers();
                return 1;
            }
        } else if (!opts.eth_tcp.empty()) {
            std::string host;
            uint16_t port = 0;
            if (!parseHostPort(opts.eth_tcp, host, port)) {
                std::cerr << "[CLI] Invalid --eth-tcp: " << opts.eth_tcp << "\n";
                release_all_buffers();
                return 2;
            }
            eth_tx = std::make_unique<vp::TcpEthTransport>(host, port);
            if (!eth_tx->open()) {
                release_all_buffers();
                return 1;
            }
        }
    }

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

    vp::Rect src_rect{0, 0, rot_w, rot_h};
    vp::Rect dst_rect{0, 0, display.width(), display.height()};
    if (rga_rotate) {
        // 竖图居中贴合横屏，保持宽高比不拉伸（偶数对齐满足 NV12 要求）
        uint32_t fit_h = display.height();
        uint32_t fit_w = static_cast<uint32_t>(
            (static_cast<uint64_t>(rot_w) * fit_h) / rot_h) & ~1u;
        if (fit_w > display.width()) {
            fit_w = display.width() & ~1u;
            fit_h = static_cast<uint32_t>(
                (static_cast<uint64_t>(rot_h) * fit_w) / rot_w) & ~1u;
        }
        dst_rect.x = ((display.width() - fit_w) / 2u) & ~1u;
        dst_rect.y = ((display.height() - fit_h) / 2u) & ~1u;
        dst_rect.w = fit_w;
        dst_rect.h = fit_h;
    }
    vp::Rect osd_rect{0, 0, display.width(), display.height()};

    // M5 异步 RKNN 推理线程（LeakyQueue(1) 隔离背压；RGA 完成后立即释放 V4L2 源帧）
    vp::LeakyQueue<vp::VideoFramePtr> ai_queue(1);
    std::mutex ai_res_mutex;
    vp::InferResult latest_ai;
    std::atomic<uint64_t> ai_count{0};
    std::atomic<uint64_t> ai_rga_us_sum{0};
    std::atomic<uint64_t> ai_infer_us_sum{0};
    std::atomic<uint64_t> rga_rot_us_sum{0};
    std::atomic<uint64_t> rga_rot_cnt{0};
    std::thread ai_thread;
    if (rknn) {
        ai_thread = std::thread([&]() {
            vp::VideoFramePtr af;
            while (ai_queue.pop(af)) {
                if (!af || af->dmabuf_fd < 0) {
                    continue;
                }
                vp::LetterboxMeta lb{};
                uint32_t rga_us = 0;
                uint32_t cam_id = af->cam_id;
                uint64_t gen = af->generation;
                uint64_t seq = af->sequence;
                uint64_t pts = af->pts_ns;
                bool rga_ok = rga.nv12ToRgbLetterbox(
                    af->dmabuf_fd, af->width, af->height, af->stride,
                    rknn->inputDmabufFd(), rknn->inputWidth(), rknn->inputHeight(),
                    lb, &rga_us);
                // 关键：RGA 写完 NPU 输入缓冲后立刻归还 V4L2 帧，不等 NPU 推理结束
                af.reset();
                if (!rga_ok) {
                    continue;
                }
                vp::InferResult res;
                if (rknn->infer(cam_id, gen, seq, pts, lb, rga_us, res)) {
                    ai_rga_us_sum.fetch_add(res.rga_time_us, std::memory_order_relaxed);
                    ai_infer_us_sum.fetch_add(res.infer_time_us, std::memory_order_relaxed);
                    ai_count.fetch_add(1, std::memory_order_relaxed);
                    if (eth_tx) {
                        eth_tx->sendInferResult(res);
                    }
                    std::lock_guard<std::mutex> lk(ai_res_mutex);
                    latest_ai = std::move(res);
                }
            }
        });
    }

    // M6 独立 MPP 硬编码线程（LeakyQueue(2) 隔离背压，绝不阻塞显示与 AI）
    vp::LeakyQueue<vp::VideoFramePtr> enc_queue(2);
    std::atomic<uint64_t> enc_frames{0};
    std::atomic<uint64_t> enc_bytes{0};
    std::atomic<uint64_t> enc_us_sum{0};
    std::atomic<uint64_t> enc_keyframes{0};
    std::thread enc_thread;
    if (encoder) {
        enc_thread = std::thread([&]() {
            vp::VideoFramePtr ef;
            while (enc_queue.pop(ef)) {
                if (!ef || ef->dmabuf_fd < 0) {
                    continue;
                }
                int src_fd = ef->dmabuf_fd;
                size_t src_sz = ef->size_bytes;
                if (opts.encode_osd && enc_priv_fd >= 0) {
                    // 安全隔离：先用 RGA 硬件拷贝到编码器私有 NV12，再在私有副本上绘制标记
                    if (!rga.copyNv12(ef->dmabuf_fd, ef->width, ef->height, ef->stride,
                                      enc_priv_fd, enc_priv_buf.pitch, nullptr)) {
                        continue;
                    }
                    std::vector<vp::DetectionBox> enc_boxes;
                    if (rknn && rknn->modelKind() == vp::ModelKind::kYoloV8) {
                        std::lock_guard<std::mutex> lk(ai_res_mutex);
                        enc_boxes = latest_ai.boxes;
                    }
                    burnPrivateNv12Marker(enc_priv_buf, ef->sequence, enc_boxes);
                    src_fd = enc_priv_fd;
                    src_sz = static_cast<size_t>(enc_priv_buf.size);
                }

                uint32_t cam_id = ef->cam_id;
                uint64_t seq = ef->sequence;
                uint64_t pts = ef->pts_ns;
                vp::EncodedPacket pkt;
                uint32_t enc_us = 0;
                bool ok = encoder->encodeDmabuf(src_fd, src_sz, cam_id, seq, pts, pkt, &enc_us);
                ef.reset();  // 编码完成后立即释放 V4L2 源帧归还采集池
                if (!ok) {
                    continue;
                }

                enc_frames.fetch_add(1, std::memory_order_relaxed);
                enc_bytes.fetch_add(pkt.payload.size(), std::memory_order_relaxed);
                enc_us_sum.fetch_add(enc_us, std::memory_order_relaxed);
                if (pkt.is_keyframe) {
                    enc_keyframes.fetch_add(1, std::memory_order_relaxed);
                }
                if (record_file.is_open()) {
                    record_file.write(reinterpret_cast<const char*>(pkt.payload.data()),
                                      static_cast<std::streamsize>(pkt.payload.size()));
                }
                if (rtsp_pusher) {
                    rtsp_pusher->push(pkt);
                }
                if (eth_tx) {
                    eth_tx->sendPacket(pkt);
                }
            }
        });
    }
    auto format_ai_line = [&]() -> std::string {
        if (!rknn) {
            return "";
        }
        uint64_t cnt = ai_count.load(std::memory_order_relaxed);
        std::lock_guard<std::mutex> lk(ai_res_mutex);
        char buf[160];
        if (cnt == 0) {
            std::snprintf(buf, sizeof(buf), "AI:WARMING UP...");
        } else {
            if (rknn->modelKind() == vp::ModelKind::kYoloV8) {
                std::snprintf(buf, sizeof(buf),
                              "AI:YOLOV8 %zu OBJS TOP:%s(%.2f) | RGA:%uUS NPU:%uUS | INF:%llu",
                              latest_ai.boxes.size(),
                              latest_ai.top_label.c_str(), latest_ai.top_score,
                              latest_ai.rga_time_us, latest_ai.infer_time_us,
                              static_cast<unsigned long long>(cnt));
            } else {
                std::snprintf(buf, sizeof(buf),
                              "AI:%s (%.2f) | RGA:%uUS NPU:%uUS | INF:%llu DROP:%llu",
                              latest_ai.top_label.c_str(), latest_ai.top_score,
                              latest_ai.rga_time_us, latest_ai.infer_time_us,
                              static_cast<unsigned long long>(cnt),
                              static_cast<unsigned long long>(ai_queue.droppedCount()));
            }
        }
        return std::string(buf);
    };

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
                    if (rknn) {
                        // 投递浅拷贝 shared_ptr 给异步 AI 线程（不阻塞主显示循环）
                        ai_queue.push(frame);
                    }
                    if (encoder) {
                        enc_queue.push(frame);
                    }
                    uint32_t fb_id = 0;
                    if (rga_rotate) {
                        int target = st.modeset_done ? st.back_dumb : st.front_dumb;
                        uint32_t rot_us = 0;
                        if (!rga.rotateNv12(frame->dmabuf_fd, frame->width, frame->height,
                                            frame->stride, rot_fds[target], rot_w, rot_h,
                                            rot_bufs[target].pitch, opts.rotate_deg, &rot_us)) {
                            had_error = true;
                            break;
                        }
                        rga_rot_us_sum.fetch_add(rot_us, std::memory_order_relaxed);
                        rga_rot_cnt.fetch_add(1, std::memory_order_relaxed);
                        fb_id = rot_bufs[target].fb_id;
                    } else if (zerocopy) {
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
                            hud.extra_line = format_ai_line();
                            std::vector<vp::OsdBox> boxes;
                            if (rknn && rknn->modelKind() == vp::ModelKind::kYoloV8) {
                                std::vector<vp::DetectionBox> dets;
                                {
                                    std::lock_guard<std::mutex> lk(ai_res_mutex);
                                    dets = latest_ai.boxes;
                                }
                                boxes = buildAiOsdBoxes(dets, camera.width(), camera.height(), dst_rect);
                            } else {
                                boxes = buildDemoBoxes(cur_ns, start_ns,
                                                       display.width(), display.height(),
                                                       opts.osd_demo_box);
                            }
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
                hud.extra_line = format_ai_line();
                std::vector<vp::OsdBox> boxes;
                if (rknn && rknn->modelKind() == vp::ModelKind::kYoloV8) {
                    std::vector<vp::DetectionBox> dets;
                    {
                        std::lock_guard<std::mutex> lk(ai_res_mutex);
                        dets = latest_ai.boxes;
                    }
                    boxes = buildAiOsdBoxes(dets, camera.width(), camera.height(), dst_rect);
                } else {
                    boxes = buildDemoBoxes(cur_ns, start_ns,
                                           display.width(), display.height(),
                                           opts.osd_demo_box);
                }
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
        if (encoder) {
            uint64_t ef = enc_frames.load(std::memory_order_relaxed);
            double avg_e = ef ? static_cast<double>(enc_us_sum.load()) / ef : 0.0;
            std::ostringstream eoss;
            eoss << std::fixed << std::setprecision(1)
                 << " enc=" << ef
                 << " enc_us=" << avg_e
                 << " kb=" << (enc_bytes.load() / 1024)
                 << " enc_drop=" << enc_queue.droppedCount();
            extra += eoss.str();
        }
        if (rknn) {
            uint64_t cnt = ai_count.load(std::memory_order_relaxed);
            double avg_r = cnt ? static_cast<double>(ai_rga_us_sum.load()) / cnt : 0.0;
            double avg_i = cnt ? static_cast<double>(ai_infer_us_sum.load()) / cnt : 0.0;
            size_t obj_cnt = 0;
            {
                std::lock_guard<std::mutex> lk(ai_res_mutex);
                obj_cnt = latest_ai.boxes.size();
            }
            std::ostringstream aoss;
            aoss << std::fixed << std::setprecision(1)
                 << " ai_cnt=" << cnt
                 << " rga_us=" << avg_r
                 << " npu_us=" << avg_i
                 << " ai_drop=" << ai_queue.droppedCount()
                 << " objs=" << obj_cnt;
            extra += aoss.str();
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
    if (encoder) {
        enc_queue.stop(/*drop_pending=*/true);
        if (enc_thread.joinable()) enc_thread.join();
        if (rtsp_pusher) rtsp_pusher->stop();
        if (record_file.is_open()) record_file.close();
        uint64_t ef = enc_frames.load();
        double total_sec = std::max(1e-9, static_cast<double>(end_now_ns - start_ns) / 1e9);
        double avg_e = ef ? static_cast<double>(enc_us_sum.load()) / ef : 0.0;
        double mbps = (static_cast<double>(enc_bytes.load()) * 8.0) / (total_sec * 1e6);
        std::ostringstream eoss;
        eoss << std::fixed << std::setprecision(2)
             << " enc_codec=" << opts.encode_codec
             << " enc_fps=" << (static_cast<double>(ef) / total_sec)
             << " enc_frames=" << ef
             << " enc_kf=" << enc_keyframes.load()
             << " enc_mbps=" << mbps
             << " avg_enc_us=" << avg_e
             << " enc_drop=" << enc_queue.droppedCount();
        if (eth_tx) {
            eoss << " eth_pkts=" << eth_tx->packetsSent()
                 << " eth_err=" << eth_tx->sendErrors();
            eth_tx->close();
        }
        summary_extra += eoss.str();
    }
    if (rknn) {
        ai_queue.stop(/*drop_pending=*/true);
        if (ai_thread.joinable()) ai_thread.join();
        uint64_t cnt = ai_count.load();
        double total_sec = std::max(1e-9, static_cast<double>(end_now_ns - start_ns) / 1e9);
        double avg_r = cnt ? static_cast<double>(ai_rga_us_sum.load()) / cnt : 0.0;
        double avg_i = cnt ? static_cast<double>(ai_infer_us_sum.load()) / cnt : 0.0;
        std::lock_guard<std::mutex> lk(ai_res_mutex);
        std::ostringstream aoss;
        aoss << std::fixed << std::setprecision(2)
             << " ai_fps=" << (static_cast<double>(cnt) / total_sec)
             << " ai_cnt=" << cnt
             << " avg_rga_us=" << avg_r
             << " avg_infer_us=" << avg_i
             << " ai_drop=" << ai_queue.droppedCount()
             << " objs=" << latest_ai.boxes.size()
             << " top=" << latest_ai.top_label << "(" << latest_ai.top_score << ")";
        summary_extra += aoss.str();
    }
    if (rga_rotate) {
        uint64_t rc = rga_rot_cnt.load();
        double avg_rot = rc ? static_cast<double>(rga_rot_us_sum.load()) / rc : 0.0;
        std::ostringstream ross;
        ross << std::fixed << std::setprecision(2) << " avg_rga_rot_us=" << avg_rot;
        summary_extra += ross.str();
    }
    metrics.printSummary(end_now_ns, tag, summary_extra);

    // 严格逆序释放：先同步解绑 Primary+Overlay -> 释放帧引用 -> 销毁全部缓冲 -> 停流 -> 释放 NPU
    display.disablePlane();
    st.pending_frame.reset();
    st.on_screen_frame.reset();
    release_all_buffers();
    camera.stop();
    encoder.reset();
    rknn.reset();
    camera.cleanup();
    display.cleanup();

    if (had_error) {
        std::cerr << "[" << tag << "] Exiting with error\n";
        return 1;
    }
    std::cout << "[" << tag << "] Exiting cleanly\n";
    return 0;
}

// ==================== M4 模式（多摄并发 + FrameSyncer 滑窗同步） ====================

int runMultiCamPipeline(const AppOptions& opts) {
    const char* tag = "M4-MULTICAM";
    if (opts.mock_drop_cam >= opts.cams) {
        std::cerr << "[CLI] --mock-drop-cam must be < --cams (" << opts.cams << ")\n";
        return 2;
    }

    vp::V4l2Camera::Config cam0_cfg;
    cam0_cfg.cam_id = 0;
    cam0_cfg.stream_id = 0;
    cam0_cfg.device = opts.v4l2_dev;
    cam0_cfg.width = opts.cam_w;
    cam0_cfg.height = opts.cam_h;
    cam0_cfg.fourcc = V4L2_PIX_FMT_NV12;
    cam0_cfg.buffer_count = opts.buffers;
    cam0_cfg.export_dmabuf = true;
    cam0_cfg.mmap_buffers = false;
    bool hflip = (opts.rotate_deg == 180);
    bool vflip = (opts.rotate_deg == 180);
    if (opts.flip_mode == "h" || opts.flip_mode == "hv") hflip = !hflip;
    if (opts.flip_mode == "v" || opts.flip_mode == "hv") vflip = !vflip;
    cam0_cfg.sensor_subdev = opts.sensor_subdev;
    cam0_cfg.hflip = hflip;
    cam0_cfg.vflip = vflip;
    cam0_cfg.transform_requested = (opts.rotate_deg != 0 || opts.flip_mode != "none" ||
                                    !opts.sensor_subdev.empty());

    vp::V4l2Camera cam0(cam0_cfg);
    if (!cam0.init()) {
        return 1;
    }

    // 相位偏移覆盖 3x30fps 最坏 0/11/22ms 情况
    static constexpr uint32_t kPhasesMs[4] = {0, 11, 22, 5};
    std::vector<std::unique_ptr<vp::MockCameraSource>> mocks;
    for (uint32_t i = 1; i < opts.cams; ++i) {
        vp::MockCameraSource::Config mc;
        mc.cam_id = i;
        mc.width = cam0.width();
        mc.height = cam0.height();
        mc.fps = 30;
        mc.phase_offset_ms = kPhasesMs[i % 4];
        if (opts.mock_drop_cam == i) {
            mc.drop_start_sec = opts.mock_drop_at;
            mc.drop_duration_sec = opts.mock_drop_len;
        }
        auto ptr = std::make_unique<vp::MockCameraSource>(mc);
        if (!ptr->init()) {
            return 1;
        }
        mocks.push_back(std::move(ptr));
    }

    vp::ColorRange eff_range = opts.color_range;
    if (eff_range == vp::ColorRange::kAuto) {
        eff_range = (cam0.quantization() == V4L2_QUANTIZATION_FULL_RANGE)
                        ? vp::ColorRange::kFull
                        : vp::ColorRange::kLimited;
    }

    const bool use_osd = true;
    vp::DrmConfig drm_cfg;
    drm_cfg.device = opts.drm_dev;
    drm_cfg.width = opts.disp_w;
    drm_cfg.height = opts.disp_h;
    drm_cfg.refresh_hz = 60;
    drm_cfg.required_format = DRM_FORMAT_NV12;
    drm_cfg.color_range = eff_range;
    drm_cfg.color_encoding = opts.color_encoding;
    drm_cfg.enable_overlay = use_osd;
    drm_cfg.overlay_format = DRM_FORMAT_ARGB8888;

    vp::DrmCompositor display(drm_cfg);
    if (!display.init()) {
        return 1;
    }

    for (auto& slot : cam0.slots()) {
        if (!display.importDmabuf(slot)) {
            for (auto& s : cam0.slots()) display.releaseDmabuf(s);
            return 1;
        }
    }

    vp::DumbBuffer osd_bufs[2];
    if (!display.createArgbDumbBuffer(display.width(), display.height(), osd_bufs[0]) ||
        !display.createArgbDumbBuffer(display.width(), display.height(), osd_bufs[1])) {
        display.destroyDumbBuffer(osd_bufs[0]);
        display.destroyDumbBuffer(osd_bufs[1]);
        for (auto& s : cam0.slots()) display.releaseDmabuf(s);
        return 1;
    }

    if (!cam0.start()) {
        display.destroyDumbBuffer(osd_bufs[0]);
        display.destroyDumbBuffer(osd_bufs[1]);
        for (auto& s : cam0.slots()) display.releaseDmabuf(s);
        return 1;
    }
    for (auto& m : mocks) {
        if (!m->start()) {
            for (auto& x : mocks) x->stop();
            cam0.stop();
            display.destroyDumbBuffer(osd_bufs[0]);
            display.destroyDumbBuffer(osd_bufs[1]);
            for (auto& s : cam0.slots()) display.releaseDmabuf(s);
            return 1;
        }
    }

    vp::FrameSyncer::Config scfg;
    scfg.camera_count = opts.cams;
    scfg.max_skew_ms = opts.max_skew_ms;
    scfg.assembly_timeout_ms = opts.assembly_timeout_ms;
    scfg.disconnect_timeout_ms = opts.disconnect_timeout_ms;
    vp::FrameSyncer syncer(scfg);
    vp::LeakyQueue<vp::FrameSet> set_queue(2);
    syncer.setCallback([&set_queue](vp::FrameSet fs) {
        set_queue.push(std::move(fs));
    });

    const uint64_t start_ns = monotonicNowNs();
    syncer.resetStart(start_ns);
    std::atomic<bool> stop_threads{false};
    vp::Metrics metrics;
    metrics.start(start_ns);

    std::cout << "[" << tag << "] Starting cams=" << opts.cams
              << " max_skew_ms=" << opts.max_skew_ms
              << " asm_to=" << opts.assembly_timeout_ms << "ms"
              << " disc_to=" << opts.disconnect_timeout_ms << "ms"
              << " drop_cam=" << opts.mock_drop_cam
              << " duration=" << opts.duration_sec << "s\n";

    // Cam0 真实采集线程
    std::thread cam0_thread([&]() {
        struct pollfd pfd{cam0.fd(), POLLIN, 0};
        while (!stop_threads.load(std::memory_order_relaxed) && !g_stop) {
            cam0.reclaimReturnedBuffers();
            int pr = poll(&pfd, 1, 20);
            if (pr < 0) {
                if (errno == EINTR) continue;
                break;
            }
            if (pr > 0 && (pfd.revents & POLLIN)) {
                vp::VideoFramePtr frame = cam0.dequeue();
                if (frame) {
                    metrics.onCapture(frame->sequence, cam0.inFlight());
                    syncer.pushFrame(std::move(frame));
                }
            }
            cam0.reclaimReturnedBuffers();
        }
        cam0.reclaimReturnedBuffers();
    });

    // Mock 摄像头采集线程
    std::vector<std::thread> mock_threads;
    for (auto& m : mocks) {
        vp::MockCameraSource* mp = m.get();
        mock_threads.emplace_back([&, mp]() {
            struct pollfd pfd{mp->fd(), POLLIN, 0};
            while (!stop_threads.load(std::memory_order_relaxed) && !g_stop) {
                int pr = poll(&pfd, 1, 20);
                if (pr < 0) {
                    if (errno == EINTR) continue;
                    break;
                }
                if (pr > 0 && (pfd.revents & POLLIN)) {
                    vp::VideoFramePtr frame = mp->dequeue();
                    if (frame) {
                        syncer.pushFrame(std::move(frame));
                    }
                }
            }
        });
    }

    vp::OsdRenderer osd_renderer(2);
    vp::Rect src_rect{0, 0, cam0.width(), cam0.height()};
    vp::Rect dst_rect{0, 0, display.width(), display.height()};
    vp::Rect osd_rect{0, 0, display.width(), display.height()};

    drmEventContext evctx{};
    evctx.version = DRM_EVENT_CONTEXT_VERSION;
    evctx.page_flip_handler = onCamPageFlip;

    CamPipelineState st;
    st.zerocopy = true;
    st.enable_osd = true;
    st.metrics = &metrics;

    uint64_t last_osd_ns = 0;
    uint64_t last_win_ns = start_ns;
    uint64_t win_osd_flips = 0;
    double cur_osd_fps = 0.0;
    bool had_error = false;
    struct pollfd drm_pfd{display.fd(), POLLIN, 0};

    while (!g_stop && !had_error) {
        uint64_t now_ns = monotonicNowNs();
        if (opts.duration_sec > 0 && (now_ns - start_ns) >= opts.duration_sec * 1000000000ULL) {
            break;
        }
        syncer.tick(now_ns);

        if (st.flip_pending) {
            int pr = poll(&drm_pfd, 1, 10);
            if (pr > 0 && (drm_pfd.revents & (POLLERR | POLLHUP | POLLNVAL))) {
                had_error = true;
                break;
            }
            if (pr > 0 && (drm_pfd.revents & POLLIN) && !display.handleEvent(evctx)) {
                had_error = true;
                break;
            }
        }

        vp::FrameSet fs;
        if (!st.flip_pending && set_queue.tryPop(fs)) {
            vp::VideoFramePtr cam0_frame;
            for (auto& f : fs.frames) {
                if (f && f->cam_id == 0) {
                    cam0_frame = std::move(f);
                    break;
                }
            }
            if (cam0_frame) {
                uint32_t fb_id = cam0_frame->fb_id;
                uint64_t cur_ns = monotonicNowNs();
                bool draw_osd = (!st.modeset_done) ||
                                ((cur_ns - last_osd_ns) >= (1000000000ULL / opts.osd_hz));
                uint32_t ovl_fb = 0;
                if (draw_osd) {
                    auto ss = syncer.stats();
                    auto hud = buildHudInfo(tag, opts, cam0, display,
                                            metrics.latestSnapshot(), cur_osd_fps);
                    char line3[160];
                    std::snprintf(line3, sizeof(line3),
                                  "SYNC:%llu DEGR:%llu SKEW:%llu/%lluUS MASK:0X%X DISC:%llu REC:%llu",
                                  static_cast<unsigned long long>(ss.synced_sets),
                                  static_cast<unsigned long long>(ss.degraded_sets),
                                  static_cast<unsigned long long>(ss.last_skew_us),
                                  static_cast<unsigned long long>(ss.max_skew_us),
                                  ss.online_mask,
                                  static_cast<unsigned long long>(ss.disconnect_events),
                                  static_cast<unsigned long long>(ss.recovery_events));
                    hud.extra_line = line3;
                    int osd_slot = st.modeset_done ? st.back_osd : st.front_osd;
                    osd_renderer.renderFrame(osd_bufs[osd_slot], static_cast<size_t>(osd_slot),
                                             hud, {}, true);
                    ovl_fb = osd_bufs[osd_slot].fb_id;
                    last_osd_ns = cur_ns;
                }

                if (!st.modeset_done) {
                    if (!display.commitModeset(fb_id, src_rect, dst_rect, eff_range,
                                               opts.color_encoding, ovl_fb,
                                               &osd_rect, &osd_rect)) {
                        had_error = true;
                        break;
                    }
                    st.modeset_done = true;
                    uint64_t dq_ns = cam0_frame->dq_mono_ns;
                    st.has_presented_seq = true;
                    st.last_presented_seq = cam0_frame->sequence;
                    st.on_screen_frame = std::move(cam0_frame);
                    metrics.onFlipComplete((monotonicNowNs() - dq_ns) / 1000ULL, true);
                    ++win_osd_flips;
                } else {
                    st.flip_pending = true;
                    st.pending_video_swap = true;
                    st.pending_osd_swap = (ovl_fb != 0);
                    st.pending_dq_ns = cam0_frame->dq_mono_ns;
                    st.pending_seq = cam0_frame->sequence;
                    st.pending_frame = std::move(cam0_frame);
                    if (!display.commitPageFlipPlanes(fb_id, ovl_fb, &st)) {
                        st.flip_pending = false;
                        st.pending_video_swap = false;
                        st.pending_osd_swap = false;
                        st.pending_frame.reset();
                        had_error = true;
                        break;
                    }
                    if (ovl_fb != 0) ++win_osd_flips;
                }
            }
        } else if (!st.flip_pending) {
            usleep(2000);
        }

        uint64_t rep_ns = monotonicNowNs();
        if ((rep_ns - last_win_ns) >= 1000000000ULL) {
            auto ss = syncer.stats();
            double sec = static_cast<double>(rep_ns - last_win_ns) / 1e9;
            cur_osd_fps = static_cast<double>(win_osd_flips) / sec;
            std::ostringstream oss;
            oss << " sync=" << ss.synced_sets
                << " degr=" << ss.degraded_sets
                << " last_skew_us=" << ss.last_skew_us
                << " max_skew_us=" << ss.max_skew_us
                << " online=0x" << std::hex << ss.online_mask << std::dec
                << " disc=" << ss.disconnect_events
                << " rec=" << ss.recovery_events
                << " q_drop=" << set_queue.droppedCount();
            if (metrics.maybeReportWindow(rep_ns, tag, oss.str())) {
                win_osd_flips = 0;
                last_win_ns = rep_ns;
            }
        }
    }

    stop_threads.store(true, std::memory_order_relaxed);
    set_queue.stop(/*drop_pending=*/true);
    for (auto& t : mock_threads) t.join();
    cam0_thread.join();

    if (!had_error && st.flip_pending) {
        uint64_t deadline = monotonicNowNs() + 500000000ULL;
        while (st.flip_pending && monotonicNowNs() < deadline) {
            int pr = poll(&drm_pfd, 1, 20);
            if (pr > 0 && (drm_pfd.revents & POLLIN)) {
                if (!display.handleEvent(evctx)) break;
            }
        }
    }

    auto ss = syncer.stats();
    std::ostringstream soss;
    soss << " sync_sets=" << ss.synced_sets
         << " degraded_sets=" << ss.degraded_sets
         << " stale_dropped=" << ss.dropped_stale_frames
         << " max_skew_us=" << ss.max_skew_us
         << " online=0x" << std::hex << ss.online_mask << std::dec
         << " disc_events=" << ss.disconnect_events
         << " rec_events=" << ss.recovery_events
         << " q_drop=" << set_queue.droppedCount();
    metrics.printSummary(monotonicNowNs(), tag, soss.str());

    display.disablePlane();
    st.pending_frame.reset();
    st.on_screen_frame.reset();
    for (auto& m : mocks) m->cleanup();
    display.destroyDumbBuffer(osd_bufs[0]);
    display.destroyDumbBuffer(osd_bufs[1]);
    for (auto& s : cam0.slots()) display.releaseDmabuf(s);
    cam0.cleanup();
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
            if (num == 0 || num == 90 || num == 180 || num == 270) {
                opts.rotate_deg = static_cast<uint32_t>(num);
            } else {
                std::cerr << "[CLI] Invalid --rotate: " << v << " (supported: 0, 90, 180, 270)\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--rknn-model") == 0 && i + 1 < argc) {
            opts.rknn_model = argv[++i];
        } else if (std::strcmp(arg, "--npu-core") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "auto") opts.npu_core = vp::NpuCoreMode::kAuto;
            else if (v == "0") opts.npu_core = vp::NpuCoreMode::kCore0;
            else if (v == "1") opts.npu_core = vp::NpuCoreMode::kCore1;
            else if (v == "01") opts.npu_core = vp::NpuCoreMode::kCore01;
            else {
                std::cerr << "[CLI] Invalid --npu-core: " << v << " (auto|0|1|01)\n";
                return 2;
            }
        } else if (std::strcmp(arg, "--conf") == 0 && i + 1 < argc) {
            char* end = nullptr;
            float val = std::strtof(argv[++i], &end);
            if (!end || *end != '\0' || !(val >= 0.05f && val <= 0.95f)) {
                std::cerr << "[CLI] Invalid --conf (supported: 0.05..0.95)\n";
                return 2;
            }
            opts.conf_threshold = val;
        } else if (std::strcmp(arg, "--nms") == 0 && i + 1 < argc) {
            char* end = nullptr;
            float val = std::strtof(argv[++i], &end);
            if (!end || *end != '\0' || !(val >= 0.10f && val <= 0.90f)) {
                std::cerr << "[CLI] Invalid --nms (supported: 0.10..0.90)\n";
                return 2;
            }
            opts.nms_threshold = val;
        } else if (std::strcmp(arg, "--encode") == 0 && i + 1 < argc) {
            std::string v = argv[++i];
            if (v == "none" || v == "h264" || v == "h265" || v == "mjpeg") {
                opts.encode_codec = v;
            } else {
                std::cerr << "[CLI] Invalid --encode: " << v << " (none|h264|h265|mjpeg)\n";
                return 2;
            }
        } else if (std::strcmp(arg, "--bitrate-kbps") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num < 100 || num > 50000) {
                std::cerr << "[CLI] Invalid --bitrate-kbps (100..50000)\n";
                return 2;
            }
            opts.bitrate_kbps = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--encode-osd") == 0) {
            opts.encode_osd = true;
        } else if (std::strcmp(arg, "--record") == 0 && i + 1 < argc) {
            opts.record_path = argv[++i];
        } else if (std::strcmp(arg, "--rtsp-url") == 0 && i + 1 < argc) {
            opts.rtsp_url = argv[++i];
        } else if (std::strcmp(arg, "--eth-udp") == 0 && i + 1 < argc) {
            opts.eth_udp = argv[++i];
        } else if (std::strcmp(arg, "--eth-tcp") == 0 && i + 1 < argc) {
            opts.eth_tcp = argv[++i];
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
        } else if (std::strcmp(arg, "--cams") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num < 2 || num > 4) {
                std::cerr << "[CLI] Invalid --cams (supported: 2..4)\n";
                return 2;
            }
            opts.cams = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--max-skew-ms") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num < 1 || num > 500) {
                std::cerr << "[CLI] Invalid --max-skew-ms (supported: 1..500)\n";
                return 2;
            }
            opts.max_skew_ms = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--assembly-timeout-ms") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num < 10 || num > 2000) {
                std::cerr << "[CLI] Invalid --assembly-timeout-ms (supported: 10..2000)\n";
                return 2;
            }
            opts.assembly_timeout_ms = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--disconnect-timeout-ms") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num < 50 || num > 5000) {
                std::cerr << "[CLI] Invalid --disconnect-timeout-ms (supported: 50..5000)\n";
                return 2;
            }
            opts.disconnect_timeout_ms = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--mock-drop-cam") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num) || num > 3) {
                std::cerr << "[CLI] Invalid --mock-drop-cam (supported: 0..3)\n";
                return 2;
            }
            opts.mock_drop_cam = static_cast<uint32_t>(num);
        } else if (std::strcmp(arg, "--mock-drop-at") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num)) {
                std::cerr << "[CLI] Invalid --mock-drop-at\n";
                return 2;
            }
            opts.mock_drop_at = static_cast<double>(num);
        } else if (std::strcmp(arg, "--mock-drop-len") == 0 && i + 1 < argc) {
            if (!parseU64Arg(argv[++i], num)) {
                std::cerr << "[CLI] Invalid --mock-drop-len\n";
                return 2;
            }
            opts.mock_drop_len = static_cast<double>(num);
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
    } else if (opts.mode == "multicam") {
        return runMultiCamPipeline(opts);
    }

    std::cerr << "[CLI] Unsupported mode: '" << opts.mode << "'\n";
    printUsage(argv[0]);
    return 2;
}

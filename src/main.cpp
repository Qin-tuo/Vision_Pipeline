#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <limits>
#include <poll.h>
#include <string>
#include <time.h>

#include "display/drm_compositor.hpp"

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

void printUsage(const char* prog) {
    std::cerr << "Usage: " << prog << " [options]\n"
              << "  --mode <m1>        Run mode (only 'm1' is implemented right now)\n"
              << "  --device <path>    DRM device path (default: /dev/dri/card0)\n"
              << "  --width <px>       Requested display width (default: 1920)\n"
              << "  --height <px>      Requested display height (default: 1080)\n"
              << "  --duration <sec>   Run duration in seconds, 0=infinite (default: 0)\n"
              << "  --help             Show this help message\n";
}

uint32_t bgColorForRow(uint32_t y, uint32_t height) {
    uint32_t bg_b = 28 + (y * 52) / height;
    uint32_t bg_g = 18 + (y * 24) / height;
    return (0xFFu << 24) | (14u << 16) | (bg_g << 8) | bg_b;
}

// 初始化时绘制一次整屏渐变背景
void fillBackground(vp::DumbBuffer& buf) {
    for (uint32_t y = 0; y < buf.height; ++y) {
        auto* row = reinterpret_cast<uint32_t*>(buf.map + static_cast<size_t>(y) * buf.pitch);
        uint32_t bg = bgColorForRow(y, buf.height);
        for (uint32_t x = 0; x < buf.width; ++x) {
            row[x] = bg;
        }
    }
}

// 局部更新竖条区域（擦除旧竖条 + 画新竖条），避免 CPU 每帧重绘 4K 整屏 33MB
void drawBarRegion(vp::DumbBuffer& buf, uint32_t start_x, uint32_t bar_w, bool is_bar) {
    for (uint32_t y = 0; y < buf.height; ++y) {
        auto* row = reinterpret_cast<uint32_t*>(buf.map + static_cast<size_t>(y) * buf.pitch);
        uint32_t color = is_bar ? 0xFF22D3EEu : bgColorForRow(y, buf.height);
        for (uint32_t dx = 0; dx < bar_w; ++dx) {
            row[(start_x + dx) % buf.width] = color;
        }
    }
}

struct FlipState {
    bool pending = false;
    uint64_t total_flips = 0;
    uint64_t window_flips = 0;
};

void onPageFlip(int /*fd*/, unsigned int /*frame*/, unsigned int /*sec*/,
                unsigned int /*usec*/, void* user_data) {
    auto* state = static_cast<FlipState*>(user_data);
    state->pending = false;
    ++state->total_flips;
    ++state->window_flips;
}

// 基于 CLOCK_MONOTONIC 绝对截止时间等待一次 PageFlip 完成事件，避免 EINTR/假唤醒重置超时
bool waitForPageFlip(vp::DrmCompositor& display, drmEventContext& evctx,
                     FlipState& state, uint64_t timeout_ms, bool allow_sig_stop) {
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

        uint64_t rem_ns = deadline_ns - now_ns;
        int wait_ms = static_cast<int>((rem_ns + 999999ULL) / 1000000ULL);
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

}  // namespace

int main(int argc, char** argv) {
    std::string mode = "m1";
    std::string device = "/dev/dri/card0";
    uint64_t duration_sec = 0;  // 0 表示持续运行直到收到 Ctrl+C
    uint64_t req_width = 1920;
    uint64_t req_height = 1080;

    for (int i = 1; i < argc; ++i) {
        const char* arg = argv[i];
        if (std::strcmp(arg, "--help") == 0 || std::strcmp(arg, "-h") == 0) {
            printUsage(argv[0]);
            return 0;
        } else if (std::strcmp(arg, "--mode") == 0) {
            if (i + 1 >= argc) {
                std::cerr << "[CLI] Missing value for --mode\n";
                printUsage(argv[0]);
                return 2;
            }
            mode = argv[++i];
        } else if (std::strcmp(arg, "--device") == 0) {
            if (i + 1 >= argc) {
                std::cerr << "[CLI] Missing value for --device\n";
                printUsage(argv[0]);
                return 2;
            }
            device = argv[++i];
        } else if (std::strcmp(arg, "--duration") == 0) {
            if (i + 1 >= argc || !parseU64Arg(argv[++i], duration_sec)) {
                std::cerr << "[CLI] Invalid value for --duration\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--width") == 0) {
            if (i + 1 >= argc || !parseU64Arg(argv[++i], req_width) ||
                req_width == 0 || req_width > std::numeric_limits<uint32_t>::max()) {
                std::cerr << "[CLI] Invalid value for --width\n";
                printUsage(argv[0]);
                return 2;
            }
        } else if (std::strcmp(arg, "--height") == 0) {
            if (i + 1 >= argc || !parseU64Arg(argv[++i], req_height) ||
                req_height == 0 || req_height > std::numeric_limits<uint32_t>::max()) {
                std::cerr << "[CLI] Invalid value for --height\n";
                printUsage(argv[0]);
                return 2;
            }
        } else {
            std::cerr << "[CLI] Unknown option: " << arg << "\n";
            printUsage(argv[0]);
            return 2;
        }
    }

    if (mode != "m1") {
        std::cerr << "[CLI] Unsupported or unimplemented mode: '" << mode
                  << "' (currently implemented: m1)\n";
        printUsage(argv[0]);
        return 2;
    }

    installSignalHandlers();

    vp::DrmConfig drm_cfg;
    drm_cfg.device = device;
    drm_cfg.width = static_cast<uint32_t>(req_width);
    drm_cfg.height = static_cast<uint32_t>(req_height);

    std::cout << "[M1] Starting mode=" << mode
              << " dev=" << drm_cfg.device
              << " req_mode=" << drm_cfg.width << "x" << drm_cfg.height
              << " fmt=XRGB8888"
              << " duration=" << duration_sec << "s\n";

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
    evctx.page_flip_handler = onPageFlip;

    FlipState state;
    bool had_error = false;
    const uint64_t start_ns = monotonicNowNs();
    uint64_t last_report_ns = start_ns;

    std::cout << "[M1] Running Atomic double-buffer PageFlip"
              << (duration_sec ? (" for " + std::to_string(duration_sec) + "s") : " (Ctrl+C to exit)")
              << "...\n";

    while (!g_stop && !had_error) {
        if (duration_sec > 0 &&
            (monotonicNowNs() - start_ns) >= duration_sec * 1000000000ULL) {
            break;
        }

        // 1. 局部更新后台缓冲（前台缓冲此刻正被 VOP2 扫描）
        if (has_bar[back]) {
            drawBarRegion(bufs[back], last_bar_x[back], kBarWidth, false);
        }
        bar_x = (bar_x + 12) % display.width();
        drawBarRegion(bufs[back], bar_x, kBarWidth, true);
        last_bar_x[back] = bar_x;
        has_bar[back] = true;

        // 2. 异步提交翻页请求（只切换 Plane 的 FB_ID，0 像素搬运）
        state.pending = true;
        if (!display.commitPageFlip(bufs[back].fb_id, &state)) {
            state.pending = false;
            had_error = true;
            break;
        }

        // 3. 使用绝对截止时间等待 VSync 翻页完成事件
        if (!waitForPageFlip(display, evctx, state, 1000, /*allow_sig_stop=*/true)) {
            had_error = true;
            break;
        }

        // 4. 仅在本次翻页确认完成时交换前后台缓冲角色
        if (!state.pending) {
            std::swap(front, back);
        } else {
            break;  // 因用户停止信号提前跳出等待，留给退出排空步骤处理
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

    // 正常退出时排空在途翻页事件（500ms 绝对截止时间），避免提前销毁硬件仍在扫描的 FB
    if (!had_error && state.pending) {
        if (!waitForPageFlip(display, evctx, state, 500, /*allow_sig_stop=*/false)) {
            had_error = true;
        } else if (!state.pending) {
            std::swap(front, back);
        }
    }

    display.destroyDumbBuffer(bufs[0]);
    display.destroyDumbBuffer(bufs[1]);

    if (had_error) {
        std::cerr << "[M1] Exiting with error, total_flips=" << state.total_flips << "\n";
        return 1;
    }

    std::cout << "[M1] Exiting cleanly, total_flips=" << state.total_flips << "\n";
    return 0;
}

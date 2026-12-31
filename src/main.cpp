#include <cerrno>
#include <csignal>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <iostream>
#include <poll.h>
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

}  // namespace

int main(int argc, char** argv) {
    uint64_t duration_sec = 0;  // 0 表示持续运行直到收到 Ctrl+C
    uint32_t req_width = 1920;
    uint32_t req_height = 1080;

    for (int i = 1; i < argc; ++i) {
        if (std::strcmp(argv[i], "--duration") == 0 && i + 1 < argc) {
            duration_sec = static_cast<uint64_t>(std::strtoull(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--width") == 0 && i + 1 < argc) {
            req_width = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        } else if (std::strcmp(argv[i], "--height") == 0 && i + 1 < argc) {
            req_height = static_cast<uint32_t>(std::strtoul(argv[++i], nullptr, 10));
        }
    }

    installSignalHandlers();

    vp::DrmConfig drm_cfg;
    drm_cfg.device = "/dev/dri/card0";
    drm_cfg.width = req_width;
    drm_cfg.height = req_height;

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

    // 记录每个缓冲区上一次画竖条的位置，局部擦除避免整帧重写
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
    struct pollfd pfd{};
    pfd.fd = display.fd();
    pfd.events = POLLIN;

    const uint64_t start_ns = monotonicNowNs();
    uint64_t last_report_ns = start_ns;
    std::cout << "[M1] Running Atomic double-buffer PageFlip"
              << (duration_sec ? (" for " + std::to_string(duration_sec) + "s") : " (Ctrl+C to exit)")
              << "...\n";

    while (!g_stop) {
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
            break;
        }

        // 3. 等待本次 VSync 翻页完成事件，确保前台旧缓冲脱离扫描后再复用
        while (state.pending && !g_stop) {
            int pr = poll(&pfd, 1, 1000);
            if (pr < 0) {
                if (errno == EINTR) {
                    continue;
                }
                std::cerr << "[M1] poll error: " << std::strerror(errno) << "\n";
                g_stop = 1;
                break;
            }
            if (pr == 0) {
                std::cerr << "[M1] poll timeout waiting for page flip event\n";
                g_stop = 1;
                break;
            }
            if (pfd.revents & POLLIN) {
                display.handleEvent(evctx);
            }
        }

        // 4. 翻页完成：交换前后台缓冲角色
        std::swap(front, back);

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

    // 退出前排空在途翻页事件，防止提前销毁硬件正在扫描的 FB
    while (state.pending) {
        if (poll(&pfd, 1, 500) > 0 && (pfd.revents & POLLIN)) {
            display.handleEvent(evctx);
        } else {
            break;
        }
    }

    std::cout << "[M1] Exiting cleanly, total_flips=" << state.total_flips << "\n";
    display.destroyDumbBuffer(bufs[0]);
    display.destroyDumbBuffer(bufs[1]);
    return 0;
}

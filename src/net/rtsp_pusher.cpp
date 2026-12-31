#include "net/rtsp_pusher.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <signal.h>
#include <sys/wait.h>
#include <unistd.h>

namespace vp {

RtspPusher::~RtspPusher() {
    stop();
}

bool RtspPusher::start(const std::string& rtsp_url, CodecType codec, uint32_t fps) {
    stop();
    if (codec != CodecType::kH264 && codec != CodecType::kH265) {
        std::cerr << "[RTSP] Only H264/H265 supported for MediaMTX RTSP push\n";
        return false;
    }

    int pfd[2] = {-1, -1};
    if (pipe(pfd) != 0) {
        std::cerr << "[RTSP] pipe() failed: " << std::strerror(errno) << "\n";
        return false;
    }

    pid_t pid = fork();
    if (pid < 0) {
        std::cerr << "[RTSP] fork() failed: " << std::strerror(errno) << "\n";
        close(pfd[0]);
        close(pfd[1]);
        return false;
    }

    if (pid == 0) {
        // 子进程：stdin 接管道，纯 copy 推 RTSP TCP 到 MediaMTX
        dup2(pfd[0], STDIN_FILENO);
        close(pfd[0]);
        close(pfd[1]);

        int devnull = open("/dev/null", O_WRONLY);
        if (devnull >= 0) {
            dup2(devnull, STDOUT_FILENO);
            close(devnull);
        }

        std::string fmt = (codec == CodecType::kH265) ? "hevc" : "h264";
        std::string fps_str = std::to_string(fps ? fps : 30);
        execlp("ffmpeg", "ffmpeg",
               "-hide_banner", "-loglevel", "error",
               "-fflags", "nobuffer",
               "-flags", "low_delay",
               "-probesize", "32768",
               "-analyzeduration", "0",
               "-f", fmt.c_str(),
               "-framerate", fps_str.c_str(),
               "-i", "pipe:0",
               "-c:v", "copy",
               "-f", "rtsp",
               "-rtsp_transport", "tcp",
               rtsp_url.c_str(),
               static_cast<char*>(nullptr));
        _exit(127);
    }

    close(pfd[0]);
    pipe_fd_ = pfd[1];
    child_pid_ = pid;
    bytes_pushed_ = 0;
    packets_pushed_ = 0;
    std::cout << "[RTSP] Pushing via ffmpeg copy -> " << rtsp_url
              << " (pid=" << child_pid_ << ")\n";
    return true;
}

bool RtspPusher::push(const EncodedPacket& pkt) {
    if (pipe_fd_ < 0 || pkt.payload.empty()) {
        return false;
    }
    const uint8_t* ptr = pkt.payload.data();
    size_t rem = pkt.payload.size();
    while (rem > 0) {
        ssize_t n = write(pipe_fd_, ptr, rem);
        if (n < 0) {
            if (errno == EINTR) {
                continue;
            }
            return false;
        }
        ptr += n;
        rem -= static_cast<size_t>(n);
    }
    bytes_pushed_ += pkt.payload.size();
    ++packets_pushed_;
    return true;
}

void RtspPusher::stop() {
    if (pipe_fd_ >= 0) {
        close(pipe_fd_);
        pipe_fd_ = -1;
    }
    if (child_pid_ > 0) {
        int status = 0;
        // 给 ffmpeg 最多 ~1s 优雅结束
        for (int i = 0; i < 20; ++i) {
            pid_t r = waitpid(child_pid_, &status, WNOHANG);
            if (r == child_pid_ || r < 0) {
                child_pid_ = -1;
                return;
            }
            usleep(50000);
        }
        kill(child_pid_, SIGTERM);
        waitpid(child_pid_, &status, 0);
        child_pid_ = -1;
    }
}

}  // namespace vp

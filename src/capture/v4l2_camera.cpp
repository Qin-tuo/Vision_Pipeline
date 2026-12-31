#include "capture/v4l2_camera.hpp"

#include <algorithm>
#include <cerrno>
#include <cstring>
#include <dirent.h>
#include <fcntl.h>
#include <fstream>
#include <iostream>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <time.h>
#include <unistd.h>

namespace vp {

namespace {

uint64_t monotonicNowNs() {
    struct timespec ts{};
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<uint64_t>(ts.tv_sec) * 1000000000ULL +
           static_cast<uint64_t>(ts.tv_nsec);
}

std::string fourccToString(uint32_t fourcc) {
    char s[5] = {
        static_cast<char>(fourcc & 0xFF),
        static_cast<char>((fourcc >> 8) & 0xFF),
        static_cast<char>((fourcc >> 16) & 0xFF),
        static_cast<char>((fourcc >> 24) & 0xFF),
        '\0',
    };
    return std::string(s);
}

const char* quantizationName(uint32_t q) {
    switch (q) {
        case V4L2_QUANTIZATION_FULL_RANGE: return "FullRange";
        case V4L2_QUANTIZATION_LIM_RANGE: return "LimitedRange";
        default: return "Default";
    }
}

const char* encodingName(uint32_t enc) {
    switch (enc) {
        case V4L2_YCBCR_ENC_601: return "BT.601";
        case V4L2_YCBCR_ENC_709: return "BT.709";
        default: return "Default";
    }
}

struct SubdevMatch {
    std::string path;
    std::string name;
};

bool queryCtrlEnabled(int fd, uint32_t ctrl_id) {
    struct v4l2_queryctrl qctrl{};
    qctrl.id = ctrl_id;
    if (ioctl(fd, VIDIOC_QUERYCTRL, &qctrl) < 0) {
        return false;
    }
    return (qctrl.flags & V4L2_CTRL_FLAG_DISABLED) == 0;
}

bool deviceSupportsFlipCtrls(int fd) {
    return queryCtrlEnabled(fd, V4L2_CID_HFLIP) && queryCtrlEnabled(fd, V4L2_CID_VFLIP);
}

std::string readSysfsSubdevName(const std::string& dev_path) {
    auto slash = dev_path.rfind('/');
    std::string base = (slash == std::string::npos) ? dev_path : dev_path.substr(slash + 1);
    std::ifstream ifs("/sys/class/video4linux/" + base + "/name");
    std::string name;
    if (!ifs.is_open() || !std::getline(ifs, name) || name.empty()) {
        return "unknown";
    }
    return name;
}

bool setCtrlBool(int fd, uint32_t ctrl_id, bool enable, const char* label) {
    struct v4l2_control ctrl{};
    ctrl.id = ctrl_id;
    ctrl.value = enable ? 1 : 0;
    if (ioctl(fd, VIDIOC_S_CTRL, &ctrl) < 0) {
        std::cerr << "[V4L2] VIDIOC_S_CTRL(" << label << "=" << ctrl.value
                  << ") failed: " << std::strerror(errno) << "\n";
        return false;
    }
    return true;
}

bool getCtrlBool(int fd, uint32_t ctrl_id, int& out_val, const char* label) {
    struct v4l2_control ctrl{};
    ctrl.id = ctrl_id;
    if (ioctl(fd, VIDIOC_G_CTRL, &ctrl) < 0) {
        std::cerr << "[V4L2] VIDIOC_G_CTRL(" << label
                  << ") failed: " << std::strerror(errno) << "\n";
        return false;
    }
    out_val = ctrl.value;
    return true;
}

bool setAndVerifyFlip(int fd, bool hflip, bool vflip, int& out_h, int& out_v) {
    if (!setCtrlBool(fd, V4L2_CID_HFLIP, hflip, "HFLIP") ||
        !setCtrlBool(fd, V4L2_CID_VFLIP, vflip, "VFLIP")) {
        return false;
    }
    if (!getCtrlBool(fd, V4L2_CID_HFLIP, out_h, "HFLIP") ||
        !getCtrlBool(fd, V4L2_CID_VFLIP, out_v, "VFLIP")) {
        return false;
    }
    const int want_h = hflip ? 1 : 0;
    const int want_v = vflip ? 1 : 0;
    if (out_h != want_h || out_v != want_v) {
        std::cerr << "[V4L2] Sensor flip readback mismatch: want=("
                  << want_h << "," << want_v << ") got=("
                  << out_h << "," << out_v << ")\n";
        return false;
    }
    return true;
}

}  // namespace

V4l2Camera::V4l2Camera(Config cfg)
    : cfg_(std::move(cfg)), recycle_queue_(std::make_shared<RecycleQueue>()) {}

V4l2Camera::~V4l2Camera() {
    cleanup();
}

bool V4l2Camera::init() {
    cleanup();

    if (cfg_.fourcc != V4L2_PIX_FMT_NV12) {
        std::cerr << "[V4L2] Only continuous NV12 is supported in M2, got "
                  << fourccToString(cfg_.fourcc) << "\n";
        return false;
    }

    // O_NONBLOCK 配合单线程 poll() 使用；O_CLOEXEC 防止 fd 泄露到子进程
    fd_ = open(cfg_.device.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
    if (fd_ < 0) {
        std::cerr << "[V4L2] open " << cfg_.device << " failed: "
                  << std::strerror(errno) << "\n";
        return false;
    }

    struct v4l2_capability cap{};
    if (ioctl(fd_, VIDIOC_QUERYCAP, &cap) < 0) {
        std::cerr << "[V4L2] VIDIOC_QUERYCAP failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
    if (!(caps & V4L2_CAP_VIDEO_CAPTURE_MPLANE) || !(caps & V4L2_CAP_STREAMING)) {
        std::cerr << "[V4L2] " << cfg_.device
                  << " lacks VIDEO_CAPTURE_MPLANE or STREAMING capability\n";
        cleanup();
        return false;
    }

    // 协商连续单平面 NV12（RKISP 主路径典型配置：num_planes=1）
    struct v4l2_format fmt{};
    fmt.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    fmt.fmt.pix_mp.width = cfg_.width;
    fmt.fmt.pix_mp.height = cfg_.height;
    fmt.fmt.pix_mp.pixelformat = cfg_.fourcc;
    fmt.fmt.pix_mp.field = V4L2_FIELD_NONE;
    fmt.fmt.pix_mp.num_planes = 1;

    if (ioctl(fd_, VIDIOC_S_FMT, &fmt) < 0) {
        std::cerr << "[V4L2] VIDIOC_S_FMT failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    const auto& pix = fmt.fmt.pix_mp;
    if (pix.pixelformat != V4L2_PIX_FMT_NV12 || pix.num_planes != 1) {
        std::cerr << "[V4L2] Unsupported negotiated layout: fmt="
                  << fourccToString(pix.pixelformat)
                  << " num_planes=" << static_cast<int>(pix.num_planes)
                  << " (M2 requires contiguous NV12 with 1 memory plane)\n";
        cleanup();
        return false;
    }

    uint32_t min_size = pix.plane_fmt[0].bytesperline * pix.height * 3 / 2;
    if (pix.plane_fmt[0].bytesperline < pix.width || pix.plane_fmt[0].sizeimage < min_size) {
        std::cerr << "[V4L2] Unexpected stride/sizeimage: stride="
                  << pix.plane_fmt[0].bytesperline
                  << " sizeimage=" << pix.plane_fmt[0].sizeimage
                  << " min_expected=" << min_size << "\n";
        cleanup();
        return false;
    }

    width_ = pix.width;
    height_ = pix.height;
    stride_ = pix.plane_fmt[0].bytesperline;
    plane_length_ = pix.plane_fmt[0].sizeimage;
    fourcc_ = pix.pixelformat;
    quantization_ = pix.quantization;
    ycbcr_enc_ = pix.ycbcr_enc;

    if (!configureSensorTransform()) {
        cleanup();
        return false;
    }

    // 申请内核缓冲队列（MMAP 基础，按配置选择 mmap 和/或 EXPBUF 导出）
    struct v4l2_requestbuffers req{};
    req.count = cfg_.buffer_count;
    req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    req.memory = V4L2_MEMORY_MMAP;
    if (ioctl(fd_, VIDIOC_REQBUFS, &req) < 0) {
        std::cerr << "[V4L2] VIDIOC_REQBUFS failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }
    if (req.count < 3) {
        std::cerr << "[V4L2] Insufficient buffers allocated: " << req.count << "\n";
        cleanup();
        return false;
    }

    slots_.assign(req.count, VideoFrame{});
    slot_in_user_.assign(req.count, false);

    for (uint32_t i = 0; i < req.count; ++i) {
        struct v4l2_plane plane{};
        struct v4l2_buffer buf{};
        buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
        buf.memory = V4L2_MEMORY_MMAP;
        buf.index = i;
        buf.length = 1;
        buf.m.planes = &plane;

        if (ioctl(fd_, VIDIOC_QUERYBUF, &buf) < 0) {
            std::cerr << "[V4L2] VIDIOC_QUERYBUF(" << i << ") failed: "
                      << std::strerror(errno) << "\n";
            cleanup();
            return false;
        }

        VideoFrame& slot = slots_[i];
        slot.cam_id = cfg_.cam_id;
        slot.stream_id = cfg_.stream_id;
        slot.slot_index = i;
        slot.width = width_;
        slot.height = height_;
        slot.stride = stride_;
        slot.fourcc = fourcc_;
        slot.quantization = quantization_;
        slot.ycbcr_enc = ycbcr_enc_;
        slot.size_bytes = plane.length;
        slot.data_offset = plane.data_offset;

        if (cfg_.mmap_buffers) {
            void* ptr = mmap(nullptr, plane.length, PROT_READ | PROT_WRITE,
                             MAP_SHARED, fd_, plane.m.mem_offset);
            if (ptr == MAP_FAILED) {
                std::cerr << "[V4L2] mmap(" << i << ") failed: "
                          << std::strerror(errno) << "\n";
                cleanup();
                return false;
            }
            slot.mmap_ptr = ptr;
        }

        if (cfg_.export_dmabuf) {
            struct v4l2_exportbuffer exp{};
            exp.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            exp.index = i;
            exp.plane = 0;
            exp.flags = O_CLOEXEC | O_RDONLY;
            if (ioctl(fd_, VIDIOC_EXPBUF, &exp) < 0) {
                std::cerr << "[V4L2] VIDIOC_EXPBUF(" << i << ") failed: "
                          << std::strerror(errno) << "\n";
                cleanup();
                return false;
            }
            slot.dmabuf_fd = exp.fd;
        }
    }

    std::cout << "[V4L2] Initialized: dev=" << cfg_.device
              << " card=\"" << reinterpret_cast<const char*>(cap.card) << "\""
              << " bus=\"" << reinterpret_cast<const char*>(cap.bus_info) << "\""
              << " fmt=" << width_ << "x" << height_ << " " << fourccToString(fourcc_)
              << " stride=" << stride_
              << " sizeimage=" << plane_length_
              << " bufs=" << req.count
              << " range=" << quantizationName(quantization_)
              << " enc=" << encodingName(ycbcr_enc_)
              << " mmap=" << (cfg_.mmap_buffers ? 1 : 0)
              << " expbuf=" << (cfg_.export_dmabuf ? 1 : 0) << "\n";
    return true;
}

bool V4l2Camera::queueSlot(uint32_t slot_index) {
    struct v4l2_plane plane{};
    struct v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.index = slot_index;
    buf.length = 1;
    buf.m.planes = &plane;

    if (ioctl(fd_, VIDIOC_QBUF, &buf) < 0) {
        std::cerr << "[V4L2] VIDIOC_QBUF(" << slot_index << ") failed: "
                  << std::strerror(errno) << "\n";
        return false;
    }
    return true;
}

bool V4l2Camera::start() {
    if (fd_ < 0 || slots_.empty()) {
        return false;
    }
    if (streaming_) {
        return true;
    }

    // 递增代次使上一轮任何迟到的归还令牌自动失效
    ++generation_;
    recycle_queue_->clear();
    in_flight_ = 0;
    peak_in_flight_ = 0;

    for (uint32_t i = 0; i < slots_.size(); ++i) {
        slot_in_user_[i] = false;
        if (!queueSlot(i)) {
            return false;
        }
    }

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd_, VIDIOC_STREAMON, &type) < 0) {
        std::cerr << "[V4L2] VIDIOC_STREAMON failed: " << std::strerror(errno) << "\n";
        return false;
    }

    streaming_ = true;
    std::cout << "[V4L2] Stream started: dev=" << cfg_.device
              << " generation=" << generation_ << "\n";
    return true;
}

void V4l2Camera::reclaimReturnedBuffers() {
    reclaim_scratch_.clear();
    recycle_queue_->drain(reclaim_scratch_);
    for (const auto& tok : reclaim_scratch_) {
        // 核对代次与运行态：已停流或上一代次的迟到令牌直接丢弃
        if (!streaming_ || tok.generation != generation_) {
            continue;
        }
        if (tok.slot_index >= slots_.size() || !slot_in_user_[tok.slot_index]) {
            continue;
        }
        if (queueSlot(tok.slot_index)) {
            slot_in_user_[tok.slot_index] = false;
            if (in_flight_ > 0) {
                --in_flight_;
            }
        }
    }
}

VideoFramePtr V4l2Camera::dequeue() {
    if (!streaming_ || fd_ < 0) {
        return nullptr;
    }

    reclaimReturnedBuffers();

    struct v4l2_plane plane{};
    struct v4l2_buffer buf{};
    buf.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    buf.memory = V4L2_MEMORY_MMAP;
    buf.length = 1;
    buf.m.planes = &plane;

    if (ioctl(fd_, VIDIOC_DQBUF, &buf) < 0) {
        if (errno == EAGAIN) {
            return nullptr;
        }
        std::cerr << "[V4L2] VIDIOC_DQBUF failed: " << std::strerror(errno) << "\n";
        return nullptr;
    }

    if (buf.index >= slots_.size()) {
        std::cerr << "[V4L2] Invalid dequeued slot index: " << buf.index << "\n";
        return nullptr;
    }

    const uint64_t dq_now = monotonicNowNs();
    const uint64_t gen = generation_;
    const uint32_t idx = buf.index;

    VideoFrame& slot = slots_[idx];
    slot.generation = gen;
    slot.sequence = buf.sequence;
    slot.pts_ns = static_cast<uint64_t>(buf.timestamp.tv_sec) * 1000000000ULL +
                  static_cast<uint64_t>(buf.timestamp.tv_usec) * 1000ULL;
    slot.ts_is_monotonic =
        ((buf.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC);
    slot.dq_mono_ns = dq_now;
    slot.data_offset = plane.data_offset;
    slot.bytes_used = plane.bytesused;

    slot_in_user_[idx] = true;
    ++in_flight_;
    if (in_flight_ > peak_in_flight_) {
        peak_in_flight_ = in_flight_;
    }

    // 自定义 Deleter 仅通过 weak_ptr 投递归还令牌，绝不跨线程直接 QBUF
    std::weak_ptr<RecycleQueue> weak_rq = recycle_queue_;
    auto* frame_copy = new VideoFrame(slot);
    return VideoFramePtr(frame_copy, [weak_rq, gen, idx](VideoFrame* p) {
        delete p;
        if (auto rq = weak_rq.lock()) {
            rq->push(RecycleToken{gen, idx});
        }
    });
}

void V4l2Camera::stop() {
    if (!streaming_ || fd_ < 0) {
        return;
    }
    streaming_ = false;
    ++generation_;  // 立刻使所有仍在外飘着的旧帧回调失效

    enum v4l2_buf_type type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
    if (ioctl(fd_, VIDIOC_STREAMOFF, &type) < 0) {
        std::cerr << "[V4L2] VIDIOC_STREAMOFF failed: " << std::strerror(errno) << "\n";
    }
    recycle_queue_->clear();
    in_flight_ = 0;
    std::fill(slot_in_user_.begin(), slot_in_user_.end(), false);
}

bool V4l2Camera::configureSensorTransform() {
    resolved_ctrl_dev_.clear();
    applied_non_default_flip_ = false;

    auto apply_on_fd = [&](int ctrl_fd, const std::string& path, const std::string& name) {
        int got_h = 0;
        int got_v = 0;
        if (!setAndVerifyFlip(ctrl_fd, cfg_.hflip, cfg_.vflip, got_h, got_v)) {
            return false;
        }
        resolved_ctrl_dev_ = path;
        applied_non_default_flip_ = (cfg_.hflip || cfg_.vflip);
        std::cout << "[V4L2] Sensor transform: dev=" << path << " (" << name
                  << ") hflip=" << got_h << " vflip=" << got_v << "\n";
        return true;
    };

    if (!cfg_.sensor_subdev.empty()) {
        int sfd = open(cfg_.sensor_subdev.c_str(), O_RDWR | O_CLOEXEC);
        if (sfd < 0) {
            std::cerr << "[V4L2] open sensor subdev " << cfg_.sensor_subdev
                      << " failed: " << std::strerror(errno) << "\n";
            return false;
        }
        if (!deviceSupportsFlipCtrls(sfd)) {
            std::cerr << "[V4L2] sensor subdev " << cfg_.sensor_subdev
                      << " does not support HFLIP/VFLIP controls\n";
            close(sfd);
            return false;
        }
        bool ok = apply_on_fd(sfd, cfg_.sensor_subdev, readSysfsSubdevName(cfg_.sensor_subdev));
        close(sfd);
        return ok;
    }

    // 自动扫描 /sys/class/video4linux/v4l-subdev*，仅在唯一匹配时应用
    std::vector<std::string> subdev_names;
    if (DIR* dir = opendir("/sys/class/video4linux")) {
        while (struct dirent* ent = readdir(dir)) {
            if (std::strncmp(ent->d_name, "v4l-subdev", 10) == 0) {
                subdev_names.emplace_back(ent->d_name);
            }
        }
        closedir(dir);
    }
    std::sort(subdev_names.begin(), subdev_names.end());

    std::vector<SubdevMatch> matches;
    for (const auto& entry : subdev_names) {
        std::string dev_path = "/dev/" + entry;
        int sfd = open(dev_path.c_str(), O_RDWR | O_CLOEXEC);
        if (sfd < 0) {
            continue;
        }
        if (deviceSupportsFlipCtrls(sfd)) {
            matches.push_back(SubdevMatch{dev_path, readSysfsSubdevName(dev_path)});
        }
        close(sfd);
    }

    if (matches.size() == 1) {
        int sfd = open(matches[0].path.c_str(), O_RDWR | O_CLOEXEC);
        if (sfd < 0) {
            std::cerr << "[V4L2] open auto-discovered subdev " << matches[0].path
                      << " failed: " << std::strerror(errno) << "\n";
            return false;
        }
        bool ok = apply_on_fd(sfd, matches[0].path, matches[0].name);
        close(sfd);
        return ok;
    }

    if (matches.size() > 1) {
        if (cfg_.transform_requested) {
            std::cerr << "[V4L2] Multiple sensor subdevs support HFLIP/VFLIP; "
                      << "please specify --sensor-subdev <path>:\n";
            for (const auto& m : matches) {
                std::cerr << "  " << m.path << " (" << m.name << ")\n";
            }
            return false;
        }
        std::cout << "[V4L2] Multiple sensor subdevs found; skipping auto flip reset\n";
        return true;
    }

    // 兜底检查主 video 节点自身（兼容未来 UVC 摄像头）
    if (fd_ >= 0 && deviceSupportsFlipCtrls(fd_)) {
        return apply_on_fd(fd_, cfg_.device, readSysfsSubdevName(cfg_.device));
    }

    if (cfg_.transform_requested) {
        std::cerr << "[V4L2] No sensor subdev or video node supports HFLIP/VFLIP controls\n";
        return false;
    }
    return true;
}

void V4l2Camera::resetSensorTransform() {
    if (!applied_non_default_flip_ || resolved_ctrl_dev_.empty()) {
        return;
    }

    const std::string dev = resolved_ctrl_dev_;
    auto do_reset = [](int ctrl_fd) {
        struct v4l2_control ctrl{};
        ctrl.id = V4L2_CID_HFLIP;
        ctrl.value = 0;
        ioctl(ctrl_fd, VIDIOC_S_CTRL, &ctrl);
        ctrl.id = V4L2_CID_VFLIP;
        ctrl.value = 0;
        ioctl(ctrl_fd, VIDIOC_S_CTRL, &ctrl);
    };

    if (dev == cfg_.device && fd_ >= 0) {
        do_reset(fd_);
    } else {
        int sfd = open(dev.c_str(), O_RDWR | O_CLOEXEC);
        if (sfd >= 0) {
            do_reset(sfd);
            close(sfd);
        }
    }

    std::cout << "[V4L2] Reset sensor transform to hflip=0 vflip=0 on " << dev << "\n";
    applied_non_default_flip_ = false;
    resolved_ctrl_dev_.clear();
}

void V4l2Camera::cleanup() {
    stop();
    resetSensorTransform();

    for (auto& slot : slots_) {
        if (slot.mmap_ptr != nullptr && slot.size_bytes > 0) {
            munmap(slot.mmap_ptr, slot.size_bytes);
            slot.mmap_ptr = nullptr;
        }
        if (slot.dmabuf_fd >= 0) {
            close(slot.dmabuf_fd);
            slot.dmabuf_fd = -1;
        }
    }

    if (fd_ >= 0) {
        if (!slots_.empty()) {
            struct v4l2_requestbuffers req{};
            req.count = 0;
            req.type = V4L2_BUF_TYPE_VIDEO_CAPTURE_MPLANE;
            req.memory = V4L2_MEMORY_MMAP;
            ioctl(fd_, VIDIOC_REQBUFS, &req);
        }
        close(fd_);
        fd_ = -1;
    }

    slots_.clear();
    slot_in_user_.clear();
    width_ = 0;
    height_ = 0;
    stride_ = 0;
    plane_length_ = 0;
    in_flight_ = 0;
}

}  // namespace vp

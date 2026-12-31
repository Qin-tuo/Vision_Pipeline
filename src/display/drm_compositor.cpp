#include "display/drm_compositor.hpp"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <iostream>
#include <sys/mman.h>
#include <unistd.h>

#include <drm_fourcc.h>

namespace vp {

DrmCompositor::DrmCompositor(DrmConfig cfg) : cfg_(std::move(cfg)) {}

DrmCompositor::~DrmCompositor() {
    cleanup();
}

bool DrmCompositor::findPropertyId(uint32_t obj_id, uint32_t obj_type,
                                   const char* name, uint32_t& out_id) const {
    drmModeObjectPropertiesPtr props = drmModeObjectGetProperties(fd_, obj_id, obj_type);
    if (!props) {
        return false;
    }

    bool found = false;
    for (uint32_t i = 0; i < props->count_props; ++i) {
        drmModePropertyPtr prop = drmModeGetProperty(fd_, props->props[i]);
        if (!prop) {
            continue;
        }
        if (std::strcmp(prop->name, name) == 0) {
            out_id = prop->prop_id;
            found = true;
        }
        drmModeFreeProperty(prop);
        if (found) {
            break;
        }
    }

    drmModeFreeObjectProperties(props);
    return found;
}

bool DrmCompositor::getPlaneType(uint32_t plane_id, uint64_t& out_type) const {
    drmModeObjectPropertiesPtr props =
        drmModeObjectGetProperties(fd_, plane_id, DRM_MODE_OBJECT_PLANE);
    if (!props) {
        return false;
    }

    bool found = false;
    for (uint32_t i = 0; i < props->count_props; ++i) {
        drmModePropertyPtr prop = drmModeGetProperty(fd_, props->props[i]);
        if (!prop) {
            continue;
        }
        if (std::strcmp(prop->name, "type") == 0) {
            out_type = props->prop_values[i];
            found = true;
        }
        drmModeFreeProperty(prop);
        if (found) {
            break;
        }
    }

    drmModeFreeObjectProperties(props);
    return found;
}

bool DrmCompositor::init() {
    cleanup();

    // Step 1: 打开 DRM 设备节点（O_CLOEXEC 防止 fd 意外继承到子进程）
    fd_ = open(cfg_.device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
        std::cerr << "[DRM] open " << cfg_.device << " failed: " << std::strerror(errno) << "\n";
        return false;
    }

    // 必须按顺序开启两项能力：
    //   UNIVERSAL_PLANES: 暴露 Primary/Cursor Plane（不开启时只能看到 Overlay）
    //   ATOMIC: 启用原子提交 API（同时要求内核驱动支持 Atomic KMS）
    if (drmSetClientCap(fd_, DRM_CLIENT_CAP_UNIVERSAL_PLANES, 1) != 0) {
        std::cerr << "[DRM] drmSetClientCap(UNIVERSAL_PLANES) failed: "
                  << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }
    if (drmSetClientCap(fd_, DRM_CLIENT_CAP_ATOMIC, 1) != 0) {
        std::cerr << "[DRM] drmSetClientCap(ATOMIC) failed: "
                  << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    // Step 2: 枚举资源，挑选 Connector、Mode、Encoder 与 CRTC
    drmModeResPtr res = drmModeGetResources(fd_);
    if (!res) {
        std::cerr << "[DRM] drmModeGetResources failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    drmModeConnectorPtr conn = nullptr;
    for (int i = 0; i < res->count_connectors; ++i) {
        drmModeConnectorPtr c = drmModeGetConnector(fd_, res->connectors[i]);
        if (!c) {
            continue;
        }
        bool match_id = (cfg_.connector_id == 0) || (c->connector_id == cfg_.connector_id);
        if (match_id && c->connection == DRM_MODE_CONNECTED && c->count_modes > 0) {
            conn = c;
            conn_id_ = c->connector_id;
            break;
        }
        drmModeFreeConnector(c);
    }

    if (!conn) {
        std::cerr << "[DRM] No connected connector with valid modes found\n";
        drmModeFreeResources(res);
        cleanup();
        return false;
    }

    // 模式选择优先级：精确匹配配置宽高 > preferred 模式 > modes[0]
    bool mode_found = false;
    for (int i = 0; i < conn->count_modes; ++i) {
        if (conn->modes[i].hdisplay == cfg_.width && conn->modes[i].vdisplay == cfg_.height) {
            mode_ = conn->modes[i];
            mode_found = true;
            break;
        }
    }
    if (!mode_found) {
        for (int i = 0; i < conn->count_modes; ++i) {
            if (conn->modes[i].type & DRM_MODE_TYPE_PREFERRED) {
                mode_ = conn->modes[i];
                mode_found = true;
                break;
            }
        }
    }
    if (!mode_found) {
        mode_ = conn->modes[0];
    }

    // 优先沿用 Connector 当前绑定的 Encoder->CRTC；停掉桌面后若 crtc_id 为 0，
    // 则遍历 Connector 支持的所有 Encoder，按 possible_crtcs 位掩码挑首个可用 CRTC。
    if (conn->encoder_id != 0) {
        drmModeEncoderPtr enc = drmModeGetEncoder(fd_, conn->encoder_id);
        if (enc) {
            if (enc->crtc_id != 0) {
                for (int j = 0; j < res->count_crtcs; ++j) {
                    if (res->crtcs[j] == enc->crtc_id) {
                        crtc_id_ = enc->crtc_id;
                        crtc_index_ = j;
                        break;
                    }
                }
            }
            drmModeFreeEncoder(enc);
        }
    }
    if (crtc_id_ == 0) {
        for (int i = 0; i < conn->count_encoders && crtc_id_ == 0; ++i) {
            drmModeEncoderPtr enc = drmModeGetEncoder(fd_, conn->encoders[i]);
            if (!enc) {
                continue;
            }
            for (int j = 0; j < res->count_crtcs; ++j) {
                if (enc->possible_crtcs & (1u << j)) {
                    crtc_id_ = res->crtcs[j];
                    crtc_index_ = j;
                    break;
                }
            }
            drmModeFreeEncoder(enc);
        }
    }

    drmModeFreeConnector(conn);
    drmModeFreeResources(res);

    if (crtc_id_ == 0 || crtc_index_ < 0) {
        std::cerr << "[DRM] No compatible CRTC found for connector " << conn_id_ << "\n";
        cleanup();
        return false;
    }

    // Step 3: 查找绑定到 crtc_index_ 的目标 Plane（默认 Primary Plane）
    drmModePlaneResPtr plane_res = drmModeGetPlaneResources(fd_);
    if (!plane_res) {
        std::cerr << "[DRM] drmModeGetPlaneResources failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    for (uint32_t i = 0; i < plane_res->count_planes; ++i) {
        drmModePlanePtr p = drmModeGetPlane(fd_, plane_res->planes[i]);
        if (!p) {
            continue;
        }
        bool crtc_ok = (p->possible_crtcs & (1u << crtc_index_)) != 0;
        if (crtc_ok) {
            if (cfg_.plane_id != 0) {
                if (p->plane_id == cfg_.plane_id) {
                    plane_id_ = p->plane_id;
                }
            } else {
                uint64_t type = 0;
                if (getPlaneType(p->plane_id, type) && type == DRM_PLANE_TYPE_PRIMARY) {
                    plane_id_ = p->plane_id;
                }
            }
        }
        drmModeFreePlane(p);
        if (plane_id_ != 0) {
            break;
        }
    }
    drmModeFreePlaneResources(plane_res);

    if (plane_id_ == 0) {
        std::cerr << "[DRM] No compatible plane found for CRTC " << crtc_id_ << "\n";
        cleanup();
        return false;
    }

    // Step 4: 把显示模式打包为内核 Blob，并一次性缓存全部 Atomic Property ID
    if (drmModeCreatePropertyBlob(fd_, &mode_, sizeof(mode_), &mode_blob_id_) != 0) {
        std::cerr << "[DRM] drmModeCreatePropertyBlob failed: " << std::strerror(errno) << "\n";
        cleanup();
        return false;
    }

    bool ok = true;
    ok &= findPropertyId(conn_id_, DRM_MODE_OBJECT_CONNECTOR, "CRTC_ID", props_.conn_crtc_id);
    ok &= findPropertyId(crtc_id_, DRM_MODE_OBJECT_CRTC, "ACTIVE", props_.crtc_active);
    ok &= findPropertyId(crtc_id_, DRM_MODE_OBJECT_CRTC, "MODE_ID", props_.crtc_mode_id);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "FB_ID", props_.plane_fb_id);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_ID", props_.plane_crtc_id);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_X", props_.plane_src_x);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_Y", props_.plane_src_y);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_W", props_.plane_src_w);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_H", props_.plane_src_h);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_X", props_.plane_crtc_x);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_Y", props_.plane_crtc_y);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_W", props_.plane_crtc_w);
    ok &= findPropertyId(plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_H", props_.plane_crtc_h);

    if (!ok) {
        std::cerr << "[DRM] Failed to resolve one or more required atomic property IDs\n";
        cleanup();
        return false;
    }

    std::cout << "[DRM] Initialized: dev=" << cfg_.device
              << " conn=" << conn_id_
              << " crtc=" << crtc_id_ << "(idx=" << crtc_index_ << ")"
              << " plane=" << plane_id_
              << " mode=" << mode_.hdisplay << "x" << mode_.vdisplay
              << "@" << mode_.vrefresh << "Hz"
              << " blob=" << mode_blob_id_ << "\n";
    return true;
}

bool DrmCompositor::createDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf) {
    out_buf = DumbBuffer{};

    // 1. 申请 Dumb Buffer（内核按驱动硬件对齐要求回填 pitch 和 size）
    struct drm_mode_create_dumb creq{};
    creq.width = width;
    creq.height = height;
    creq.bpp = 32;
    if (drmIoctl(fd_, DRM_IOCTL_MODE_CREATE_DUMB, &creq) != 0) {
        std::cerr << "[DRM] CREATE_DUMB failed: " << std::strerror(errno) << "\n";
        return false;
    }

    // 2. 把 GEM handle 注册为 DRM Framebuffer 对象（XRGB8888）
    uint32_t handles[4] = { creq.handle, 0, 0, 0 };
    uint32_t pitches[4] = { creq.pitch, 0, 0, 0 };
    uint32_t offsets[4] = { 0, 0, 0, 0 };
    uint32_t fb_id = 0;
    if (drmModeAddFB2(fd_, width, height, DRM_FORMAT_XRGB8888,
                      handles, pitches, offsets, &fb_id, 0) != 0) {
        std::cerr << "[DRM] drmModeAddFB2 failed: " << std::strerror(errno) << "\n";
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    // 3. 准备并执行 mmap，供 CPU 绘制第 1 关移动竖条测试画面
    struct drm_mode_map_dumb mreq{};
    mreq.handle = creq.handle;
    if (drmIoctl(fd_, DRM_IOCTL_MODE_MAP_DUMB, &mreq) != 0) {
        std::cerr << "[DRM] MAP_DUMB failed: " << std::strerror(errno) << "\n";
        drmModeRmFB(fd_, fb_id);
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    void* map = mmap(nullptr, creq.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, mreq.offset);
    if (map == MAP_FAILED) {
        std::cerr << "[DRM] mmap dumb buffer failed: " << std::strerror(errno) << "\n";
        drmModeRmFB(fd_, fb_id);
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    out_buf.width = width;
    out_buf.height = height;
    out_buf.pitch = creq.pitch;
    out_buf.size = creq.size;
    out_buf.handle = creq.handle;
    out_buf.fb_id = fb_id;
    out_buf.map = static_cast<uint8_t*>(map);
    std::memset(out_buf.map, 0, out_buf.size);
    return true;
}

void DrmCompositor::destroyDumbBuffer(DumbBuffer& buf) {
    // 严格逆序释放：先解绑 FB，再解除 mmap，最后销毁内核 Dumb 对象
    if (buf.fb_id != 0 && fd_ >= 0) {
        drmModeRmFB(fd_, buf.fb_id);
    }
    if (buf.map != nullptr && buf.size > 0) {
        munmap(buf.map, buf.size);
    }
    if (buf.handle != 0 && fd_ >= 0) {
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = buf.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
    }
    buf = DumbBuffer{};
}

bool DrmCompositor::commitModeset(uint32_t fb_id) {
    drmModeAtomicReqPtr req = drmModeAtomicAlloc();
    if (!req) {
        std::cerr << "[DRM] drmModeAtomicAlloc failed\n";
        return false;
    }

    int rc = 0;
    // 连接器与 CRTC 全量绑定 + 激活
    rc |= drmModeAtomicAddProperty(req, conn_id_, props_.conn_crtc_id, crtc_id_);
    rc |= drmModeAtomicAddProperty(req, crtc_id_, props_.crtc_active, 1);
    rc |= drmModeAtomicAddProperty(req, crtc_id_, props_.crtc_mode_id, mode_blob_id_);

    // Plane 全量配置：注意 SRC_* 是 16.16 定点数，必须左移 16 位；CRTC_* 是普通整数
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_fb_id, fb_id);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_id, crtc_id_);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_x, 0);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_y, 0);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_w,
                                   static_cast<uint64_t>(mode_.hdisplay) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_h,
                                   static_cast<uint64_t>(mode_.vdisplay) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_x, 0);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_y, 0);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_w, mode_.hdisplay);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_h, mode_.vdisplay);

    if (rc < 0) {
        std::cerr << "[DRM] drmModeAtomicAddProperty failed during modeset\n";
        drmModeAtomicFree(req);
        return false;
    }

    // 首帧同步点亮屏幕：允许执行耗时较长的模式设置与时钟锁定
    int ret = drmModeAtomicCommit(fd_, req, DRM_MODE_ATOMIC_ALLOW_MODESET, nullptr);
    drmModeAtomicFree(req);
    if (ret != 0) {
        std::cerr << "[DRM] commitModeset failed: " << std::strerror(-ret)
                  << " (" << ret << ")\n";
        return false;
    }
    return true;
}

bool DrmCompositor::commitPageFlip(uint32_t fb_id, void* user_data) {
    drmModeAtomicReqPtr req = drmModeAtomicAlloc();
    if (!req) {
        std::cerr << "[DRM] drmModeAtomicAlloc failed\n";
        return false;
    }

    // 热路径增量更新：只改 FB_ID，其余属性保持上一次提交状态
    if (drmModeAtomicAddProperty(req, plane_id_, props_.plane_fb_id, fb_id) < 0) {
        std::cerr << "[DRM] drmModeAtomicAddProperty(FB_ID) failed\n";
        drmModeAtomicFree(req);
        return false;
    }

    // NONBLOCK: 写入影子寄存器后立刻返回
    // PAGE_FLIP_EVENT: 硬件在下个 VSync 切换完成后向 fd_ 写入完成事件
    uint32_t flags = DRM_MODE_ATOMIC_NONBLOCK | DRM_MODE_PAGE_FLIP_EVENT;
    int ret = drmModeAtomicCommit(fd_, req, flags, user_data);
    drmModeAtomicFree(req);
    if (ret != 0) {
        std::cerr << "[DRM] commitPageFlip failed: " << std::strerror(-ret)
                  << " (" << ret << ")\n";
        return false;
    }
    return true;
}

bool DrmCompositor::handleEvent(drmEventContext& evctx) {
    return drmHandleEvent(fd_, &evctx) == 0;
}

bool DrmCompositor::importDmabuf(VideoFrame& frame) {
    // TODO(M2): drmPrimeFDToHandle -> drmModeAddFB2(DRM_FORMAT_NV12)（使用 frame.stride）
    (void)frame;
    return false;
}

void DrmCompositor::releaseDmabuf(VideoFrame& frame) {
    // TODO(M2): drmModeRmFB -> DRM_IOCTL_GEM_CLOSE
    (void)frame;
}

void DrmCompositor::cleanup() {
    if (mode_blob_id_ != 0 && fd_ >= 0) {
        drmModeDestroyPropertyBlob(fd_, mode_blob_id_);
    }
    mode_blob_id_ = 0;

    if (fd_ >= 0) {
        close(fd_);
        fd_ = -1;
    }

    conn_id_ = 0;
    crtc_id_ = 0;
    crtc_index_ = -1;
    plane_id_ = 0;
    props_ = DrmPropIds{};
}

}  // namespace vp

#include "display/drm_compositor.hpp"

#include <algorithm>
#include <cerrno>
#include <cstdlib>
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

bool DrmCompositor::planeSupportsFormat(const drmModePlane* plane, uint32_t fourcc) const {
    if (fourcc == 0) {
        return true;
    }
    for (uint32_t i = 0; i < plane->count_formats; ++i) {
        if (plane->formats[i] == fourcc) {
            return true;
        }
    }
    return false;
}

void DrmCompositor::probeColorProperties() {
    drmModeObjectPropertiesPtr props =
        drmModeObjectGetProperties(fd_, plane_id_, DRM_MODE_OBJECT_PLANE);
    if (!props) {
        return;
    }

    for (uint32_t i = 0; i < props->count_props; ++i) {
        drmModePropertyPtr prop = drmModeGetProperty(fd_, props->props[i]);
        if (!prop) {
            continue;
        }
        if (std::strcmp(prop->name, "COLOR_RANGE") == 0) {
            props_.plane_color_range = prop->prop_id;
            for (int e = 0; e < prop->count_enums; ++e) {
                const char* ename = prop->enums[e].name;
                if (std::strstr(ename, "limited") != nullptr) {
                    props_.color_range_limited_val = prop->enums[e].value;
                    props_.has_color_range_limited = true;
                } else if (std::strstr(ename, "full") != nullptr) {
                    props_.color_range_full_val = prop->enums[e].value;
                    props_.has_color_range_full = true;
                }
            }
        } else if (std::strcmp(prop->name, "COLOR_ENCODING") == 0) {
            props_.plane_color_encoding = prop->prop_id;
            for (int e = 0; e < prop->count_enums; ++e) {
                const char* ename = prop->enums[e].name;
                if (std::strstr(ename, "BT.601") != nullptr) {
                    props_.color_enc_bt601_val = prop->enums[e].value;
                    props_.has_color_enc_bt601 = true;
                } else if (std::strstr(ename, "BT.709") != nullptr) {
                    props_.color_enc_bt709_val = prop->enums[e].value;
                    props_.has_color_enc_bt709 = true;
                }
            }
        }
        drmModeFreeProperty(prop);
    }

    drmModeFreeObjectProperties(props);
}

void DrmCompositor::probePlaneZposAndBlend() {
    auto probe_zpos = [&](uint32_t pid, uint32_t& out_id, uint64_t& out_min, uint64_t& out_max) {
        drmModeObjectPropertiesPtr props =
            drmModeObjectGetProperties(fd_, pid, DRM_MODE_OBJECT_PLANE);
        if (!props) return;
        for (uint32_t i = 0; i < props->count_props; ++i) {
            drmModePropertyPtr prop = drmModeGetProperty(fd_, props->props[i]);
            if (!prop) continue;
            if (std::strcmp(prop->name, "zpos") == 0 && (prop->flags & DRM_MODE_PROP_RANGE) &&
                prop->count_values >= 2) {
                out_id = prop->prop_id;
                out_min = prop->values[0];
                out_max = prop->values[1];
            }
            drmModeFreeProperty(prop);
        }
        drmModeFreeObjectProperties(props);
    };

    uint64_t dummy_max = 0;
    probe_zpos(plane_id_, props_.plane_zpos, props_.plane_zpos_min, dummy_max);

    if (overlay_plane_id_ == 0) {
        return;
    }

    probe_zpos(overlay_plane_id_, props_.ovl_zpos, props_.ovl_zpos_min, props_.ovl_zpos_max);

    drmModeObjectPropertiesPtr props =
        drmModeObjectGetProperties(fd_, overlay_plane_id_, DRM_MODE_OBJECT_PLANE);
    if (!props) {
        return;
    }
    for (uint32_t i = 0; i < props->count_props; ++i) {
        drmModePropertyPtr prop = drmModeGetProperty(fd_, props->props[i]);
        if (!prop) continue;
        if (std::strcmp(prop->name, "alpha") == 0 && (prop->flags & DRM_MODE_PROP_RANGE) &&
            prop->count_values >= 2) {
            props_.ovl_alpha = prop->prop_id;
            props_.ovl_alpha_max = prop->values[1];
        } else if (std::strcmp(prop->name, "pixel blend mode") == 0) {
            props_.ovl_blend_mode = prop->prop_id;
            for (int e = 0; e < prop->count_enums; ++e) {
                if (std::strcmp(prop->enums[e].name, "Coverage") == 0) {
                    props_.ovl_blend_coverage_val = prop->enums[e].value;
                    props_.has_ovl_blend_coverage = true;
                    break;
                }
            }
        }
        drmModeFreeProperty(prop);
    }
    drmModeFreeObjectProperties(props);
}

bool DrmCompositor::init() {
    cleanup();

    fd_ = open(cfg_.device.c_str(), O_RDWR | O_CLOEXEC);
    if (fd_ < 0) {
        std::cerr << "[DRM] open " << cfg_.device << " failed: " << std::strerror(errno) << "\n";
        return false;
    }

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

    // 模式选择：优先匹配宽高且刷新率最接近 refresh_hz；找不到回退 preferred / modes[0]
    int best_idx = -1;
    int best_hz_diff = 100000;
    for (int i = 0; i < conn->count_modes; ++i) {
        const auto& m = conn->modes[i];
        if (m.hdisplay == cfg_.width && m.vdisplay == cfg_.height) {
            int diff = std::abs(static_cast<int>(m.vrefresh) - static_cast<int>(cfg_.refresh_hz));
            if (best_idx < 0 || diff < best_hz_diff) {
                best_idx = i;
                best_hz_diff = diff;
            }
        }
    }
    if (best_idx >= 0) {
        mode_ = conn->modes[best_idx];
    } else {
        std::cerr << "[DRM] Requested mode " << cfg_.width << "x" << cfg_.height
                  << " not listed, falling back to preferred mode\n";
        bool found_pref = false;
        for (int i = 0; i < conn->count_modes; ++i) {
            if (conn->modes[i].type & DRM_MODE_TYPE_PREFERRED) {
                mode_ = conn->modes[i];
                found_pref = true;
                break;
            }
        }
        if (!found_pref) {
            mode_ = conn->modes[0];
        }
    }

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
        bool fmt_ok = planeSupportsFormat(p, cfg_.required_format);
        if (crtc_ok && fmt_ok) {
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
    if (plane_id_ == 0) {
        drmModeFreePlaneResources(plane_res);
        std::cerr << "[DRM] No compatible plane found for CRTC " << crtc_id_ << "\n";
        cleanup();
        return false;
    }

    if (cfg_.enable_overlay) {
        uint32_t ovl_fmt = (cfg_.overlay_format != 0) ? cfg_.overlay_format : DRM_FORMAT_ARGB8888;
        for (uint32_t i = 0; i < plane_res->count_planes; ++i) {
            drmModePlanePtr p = drmModeGetPlane(fd_, plane_res->planes[i]);
            if (!p) {
                continue;
            }
            bool not_primary = (p->plane_id != plane_id_);
            bool crtc_ok = (p->possible_crtcs & (1u << crtc_index_)) != 0;
            bool fmt_ok = planeSupportsFormat(p, ovl_fmt);
            if (not_primary && crtc_ok && fmt_ok) {
                if (cfg_.overlay_plane_id != 0) {
                    if (p->plane_id == cfg_.overlay_plane_id) {
                        overlay_plane_id_ = p->plane_id;
                    }
                } else {
                    uint64_t type = 0;
                    if (getPlaneType(p->plane_id, type) && type == DRM_PLANE_TYPE_OVERLAY) {
                        overlay_plane_id_ = p->plane_id;
                    }
                }
            }
            drmModeFreePlane(p);
            if (overlay_plane_id_ != 0) {
                break;
            }
        }
        if (overlay_plane_id_ == 0) {
            drmModeFreePlaneResources(plane_res);
            std::cerr << "[DRM] No compatible overlay plane found for ARGB8888 on CRTC "
                      << crtc_id_ << "\n";
            cleanup();
            return false;
        }
    }
    drmModeFreePlaneResources(plane_res);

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

    if (overlay_plane_id_ != 0) {
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "FB_ID", props_.ovl_fb_id);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_ID", props_.ovl_crtc_id);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_X", props_.ovl_src_x);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_Y", props_.ovl_src_y);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_W", props_.ovl_src_w);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "SRC_H", props_.ovl_src_h);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_X", props_.ovl_crtc_x);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_Y", props_.ovl_crtc_y);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_W", props_.ovl_crtc_w);
        ok &= findPropertyId(overlay_plane_id_, DRM_MODE_OBJECT_PLANE, "CRTC_H", props_.ovl_crtc_h);
    }

    if (!ok) {
        std::cerr << "[DRM] Failed to resolve one or more required atomic property IDs\n";
        cleanup();
        return false;
    }

    probeColorProperties();
    probePlaneZposAndBlend();

    std::cout << "[DRM] Initialized: dev=" << cfg_.device
              << " conn=" << conn_id_
              << " crtc=" << crtc_id_ << "(idx=" << crtc_index_ << ")"
              << " plane=" << plane_id_
              << " mode=" << mode_.hdisplay << "x" << mode_.vdisplay
              << "@" << mode_.vrefresh << "Hz"
              << " blob=" << mode_blob_id_
              << " color_range_prop=" << props_.plane_color_range
              << " color_enc_prop=" << props_.plane_color_encoding;
    if (overlay_plane_id_ != 0) {
        std::cout << " overlay_plane=" << overlay_plane_id_
                  << " ovl_zpos_prop=" << props_.ovl_zpos
                  << " ovl_blend_coverage="
                  << (props_.has_ovl_blend_coverage ? std::to_string(props_.ovl_blend_coverage_val)
                                                    : "unsupported");
    }
    std::cout << "\n";
    return true;
}

bool DrmCompositor::createRgbDumbBuffer(uint32_t width, uint32_t height, uint32_t fourcc,
                                        bool clear_zero, DumbBuffer& out_buf) {
    out_buf = DumbBuffer{};

    struct drm_mode_create_dumb creq{};
    creq.width = width;
    creq.height = height;
    creq.bpp = 32;
    if (drmIoctl(fd_, DRM_IOCTL_MODE_CREATE_DUMB, &creq) != 0) {
        std::cerr << "[DRM] CREATE_DUMB failed: " << std::strerror(errno) << "\n";
        return false;
    }

    uint32_t handles[4] = { creq.handle, 0, 0, 0 };
    uint32_t pitches[4] = { creq.pitch, 0, 0, 0 };
    uint32_t offsets[4] = { 0, 0, 0, 0 };
    uint32_t fb_id = 0;
    if (drmModeAddFB2(fd_, width, height, fourcc,
                      handles, pitches, offsets, &fb_id, 0) != 0) {
        std::cerr << "[DRM] drmModeAddFB2(RGB) failed: " << std::strerror(errno) << "\n";
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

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
    out_buf.fourcc = fourcc;
    out_buf.size = creq.size;
    out_buf.handle = creq.handle;
    out_buf.fb_id = fb_id;
    out_buf.map = static_cast<uint8_t*>(map);
    if (clear_zero) {
        std::memset(out_buf.map, 0, out_buf.size);
    }
    return true;
}

bool DrmCompositor::createDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf) {
    return createRgbDumbBuffer(width, height, DRM_FORMAT_XRGB8888, true, out_buf);
}

bool DrmCompositor::createArgbDumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf) {
    // 0x00000000 在 ARGB8888 Coverage 模式下完全透明
    return createRgbDumbBuffer(width, height, DRM_FORMAT_ARGB8888, true, out_buf);
}

bool DrmCompositor::createNv12DumbBuffer(uint32_t width, uint32_t height, DumbBuffer& out_buf) {
    out_buf = DumbBuffer{};
    if ((height % 2) != 0) {
        std::cerr << "[DRM] NV12 height must be even, got " << height << "\n";
        return false;
    }

    // 连续 NV12：以 bpp=8、height*3/2 申请一块线性缓冲存放 Y 与交错 UV 平面
    struct drm_mode_create_dumb creq{};
    creq.width = width;
    creq.height = height * 3 / 2;
    creq.bpp = 8;
    if (drmIoctl(fd_, DRM_IOCTL_MODE_CREATE_DUMB, &creq) != 0) {
        std::cerr << "[DRM] CREATE_DUMB(NV12) failed: " << std::strerror(errno) << "\n";
        return false;
    }

    uint32_t handles[4] = { creq.handle, creq.handle, 0, 0 };
    uint32_t pitches[4] = { creq.pitch, creq.pitch, 0, 0 };
    uint32_t offsets[4] = { 0, creq.pitch * height, 0, 0 };
    uint32_t fb_id = 0;
    if (drmModeAddFB2(fd_, width, height, DRM_FORMAT_NV12,
                      handles, pitches, offsets, &fb_id, 0) != 0) {
        std::cerr << "[DRM] drmModeAddFB2(NV12 dumb) failed: " << std::strerror(errno) << "\n";
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    struct drm_mode_map_dumb mreq{};
    mreq.handle = creq.handle;
    if (drmIoctl(fd_, DRM_IOCTL_MODE_MAP_DUMB, &mreq) != 0) {
        std::cerr << "[DRM] MAP_DUMB(NV12) failed: " << std::strerror(errno) << "\n";
        drmModeRmFB(fd_, fb_id);
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    void* map = mmap(nullptr, creq.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, mreq.offset);
    if (map == MAP_FAILED) {
        std::cerr << "[DRM] mmap NV12 dumb buffer failed: " << std::strerror(errno) << "\n";
        drmModeRmFB(fd_, fb_id);
        struct drm_mode_destroy_dumb dreq{};
        dreq.handle = creq.handle;
        drmIoctl(fd_, DRM_IOCTL_MODE_DESTROY_DUMB, &dreq);
        return false;
    }

    out_buf.width = width;
    out_buf.height = height;
    out_buf.pitch = creq.pitch;
    out_buf.fourcc = DRM_FORMAT_NV12;
    out_buf.size = creq.size;
    out_buf.handle = creq.handle;
    out_buf.fb_id = fb_id;
    out_buf.map = static_cast<uint8_t*>(map);
    // 初始化为中性黑帧（Y=0, UV=128）
    std::memset(out_buf.map, 0, static_cast<size_t>(creq.pitch) * height);
    std::memset(out_buf.map + static_cast<size_t>(creq.pitch) * height,
                128, static_cast<size_t>(creq.pitch) * (height / 2));
    return true;
}

bool DrmCompositor::exportDumbBufferDmabuf(const DumbBuffer& buf, int& out_fd) const {
    out_fd = -1;
    if (fd_ < 0 || buf.handle == 0) {
        return false;
    }
    if (drmPrimeHandleToFD(fd_, buf.handle, DRM_CLOEXEC | DRM_RDWR, &out_fd) != 0) {
        std::cerr << "[DRM] drmPrimeHandleToFD failed: " << std::strerror(errno) << "\n";
        out_fd = -1;
        return false;
    }
    return true;
}

void DrmCompositor::destroyDumbBuffer(DumbBuffer& buf) {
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
    Rect full{0, 0, mode_.hdisplay, mode_.vdisplay};
    return commitModeset(fb_id, full, full, ColorRange::kAuto, ColorEncoding::kDefault,
                         0, nullptr, nullptr);
}

bool DrmCompositor::commitModeset(uint32_t fb_id, const Rect& src, const Rect& dst,
                                  ColorRange range, ColorEncoding enc) {
    return commitModeset(fb_id, src, dst, range, enc, 0, nullptr, nullptr);
}

bool DrmCompositor::commitModeset(uint32_t fb_id, const Rect& src, const Rect& dst,
                                  ColorRange range, ColorEncoding enc,
                                  uint32_t overlay_fb_id, const Rect* ovl_src,
                                  const Rect* ovl_dst) {
    drmModeAtomicReqPtr req = drmModeAtomicAlloc();
    if (!req) {
        std::cerr << "[DRM] drmModeAtomicAlloc failed\n";
        return false;
    }

    int rc = 0;
    rc |= drmModeAtomicAddProperty(req, conn_id_, props_.conn_crtc_id, crtc_id_);
    rc |= drmModeAtomicAddProperty(req, crtc_id_, props_.crtc_active, 1);
    rc |= drmModeAtomicAddProperty(req, crtc_id_, props_.crtc_mode_id, mode_blob_id_);

    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_fb_id, fb_id);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_id, crtc_id_);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_x,
                                   static_cast<uint64_t>(src.x) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_y,
                                   static_cast<uint64_t>(src.y) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_w,
                                   static_cast<uint64_t>(src.w) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_src_h,
                                   static_cast<uint64_t>(src.h) << 16);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_x, dst.x);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_y, dst.y);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_w, dst.w);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_h, dst.h);

    if (props_.plane_color_range != 0) {
        if (range == ColorRange::kFull && props_.has_color_range_full) {
            rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_color_range,
                                           props_.color_range_full_val);
            std::cout << "[DRM] Setting COLOR_RANGE=full(" << props_.color_range_full_val << ")\n";
        } else if (range == ColorRange::kLimited && props_.has_color_range_limited) {
            rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_color_range,
                                           props_.color_range_limited_val);
            std::cout << "[DRM] Setting COLOR_RANGE=limited(" << props_.color_range_limited_val << ")\n";
        }
    }

    if (props_.plane_color_encoding != 0) {
        if (enc == ColorEncoding::kBt601 && props_.has_color_enc_bt601) {
            rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_color_encoding,
                                           props_.color_enc_bt601_val);
            std::cout << "[DRM] Setting COLOR_ENCODING=BT.601(" << props_.color_enc_bt601_val << ")\n";
        } else if (enc == ColorEncoding::kBt709 && props_.has_color_enc_bt709) {
            rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_color_encoding,
                                           props_.color_enc_bt709_val);
            std::cout << "[DRM] Setting COLOR_ENCODING=BT.709(" << props_.color_enc_bt709_val << ")\n";
        }
    }

    if (overlay_plane_id_ != 0 && props_.plane_zpos != 0) {
        rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_zpos, props_.plane_zpos_min);
    }

    if (overlay_plane_id_ != 0 && overlay_fb_id != 0) {
        Rect full{0, 0, mode_.hdisplay, mode_.vdisplay};
        const Rect& os = ovl_src ? *ovl_src : full;
        const Rect& od = ovl_dst ? *ovl_dst : full;

        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_fb_id, overlay_fb_id);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_id, crtc_id_);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_src_x,
                                       static_cast<uint64_t>(os.x) << 16);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_src_y,
                                       static_cast<uint64_t>(os.y) << 16);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_src_w,
                                       static_cast<uint64_t>(os.w) << 16);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_src_h,
                                       static_cast<uint64_t>(os.h) << 16);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_x, od.x);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_y, od.y);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_w, od.w);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_h, od.h);

        if (props_.ovl_zpos != 0) {
            uint64_t target_z = std::min(props_.plane_zpos_min + 1, props_.ovl_zpos_max);
            target_z = std::max(target_z, props_.ovl_zpos_min);
            rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_zpos, target_z);
        }
        if (props_.ovl_alpha != 0) {
            rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_alpha,
                                           props_.ovl_alpha_max);
        }
        if (props_.ovl_blend_mode != 0 && props_.has_ovl_blend_coverage) {
            rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_blend_mode,
                                           props_.ovl_blend_coverage_val);
            std::cout << "[DRM] Overlay plane=" << overlay_plane_id_
                      << " zpos=" << std::min(props_.plane_zpos_min + 1, props_.ovl_zpos_max)
                      << " blend=Coverage(" << props_.ovl_blend_coverage_val << ")\n";
        }
    }

    if (rc < 0) {
        std::cerr << "[DRM] drmModeAtomicAddProperty failed during modeset\n";
        drmModeAtomicFree(req);
        return false;
    }

    // 先执行 TEST_ONLY 校验缩放倍率、格式、颜色属性与带宽约束，不扰动硬件
    int test_ret = drmModeAtomicCommit(
        fd_, req, DRM_MODE_ATOMIC_TEST_ONLY | DRM_MODE_ATOMIC_ALLOW_MODESET, nullptr);
    if (test_ret != 0) {
        std::cerr << "[DRM] Atomic TEST_ONLY failed: " << std::strerror(-test_ret)
                  << " (" << test_ret << ")\n";
        drmModeAtomicFree(req);
        return false;
    }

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
    return commitPageFlipPlanes(fb_id, 0, user_data);
}

bool DrmCompositor::commitPageFlipPlanes(uint32_t primary_fb_id, uint32_t overlay_fb_id,
                                         void* user_data) {
    if (primary_fb_id == 0 && overlay_fb_id == 0) {
        return false;
    }
    if (overlay_fb_id != 0 && overlay_plane_id_ == 0) {
        std::cerr << "[DRM] commitPageFlipPlanes: overlay plane not initialized\n";
        return false;
    }

    drmModeAtomicReqPtr req = drmModeAtomicAlloc();
    if (!req) {
        std::cerr << "[DRM] drmModeAtomicAlloc failed\n";
        return false;
    }

    // 关键：某层 fb_id==0 时不写入该层属性，保持其在硬件中的当前扫描缓冲不变
    int rc = 0;
    if (primary_fb_id != 0) {
        rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_fb_id, primary_fb_id);
    }
    if (overlay_fb_id != 0) {
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_fb_id, overlay_fb_id);
    }
    if (rc < 0) {
        std::cerr << "[DRM] drmModeAtomicAddProperty(FB_ID) failed\n";
        drmModeAtomicFree(req);
        return false;
    }

    uint32_t flags = DRM_MODE_ATOMIC_NONBLOCK | DRM_MODE_PAGE_FLIP_EVENT;
    int ret = drmModeAtomicCommit(fd_, req, flags, user_data);
    drmModeAtomicFree(req);
    if (ret != 0) {
        std::cerr << "[DRM] commitPageFlipPlanes failed: " << std::strerror(-ret)
                  << " (" << ret << ")\n";
        return false;
    }
    return true;
}

bool DrmCompositor::handleEvent(drmEventContext& evctx) {
    return drmHandleEvent(fd_, &evctx) == 0;
}

bool DrmCompositor::disablePlane() {
    if (fd_ < 0 || plane_id_ == 0) {
        return true;
    }
    drmModeAtomicReqPtr req = drmModeAtomicAlloc();
    if (!req) {
        return false;
    }
    int rc = 0;
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_fb_id, 0);
    rc |= drmModeAtomicAddProperty(req, plane_id_, props_.plane_crtc_id, 0);
    if (overlay_plane_id_ != 0) {
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_fb_id, 0);
        rc |= drmModeAtomicAddProperty(req, overlay_plane_id_, props_.ovl_crtc_id, 0);
    }
    if (rc < 0) {
        drmModeAtomicFree(req);
        return false;
    }
    int ret = drmModeAtomicCommit(fd_, req, DRM_MODE_ATOMIC_ALLOW_MODESET, nullptr);
    drmModeAtomicFree(req);
    return ret == 0;
}

bool DrmCompositor::importDmabuf(VideoFrame& frame) {
    if (fd_ < 0 || frame.dmabuf_fd < 0) {
        std::cerr << "[DRM] importDmabuf invalid fd\n";
        return false;
    }
    if ((frame.height % 2) != 0) {
        std::cerr << "[DRM] importDmabuf NV12 height must be even\n";
        return false;
    }

    uint32_t handle = 0;
    if (drmPrimeFDToHandle(fd_, frame.dmabuf_fd, &handle) != 0) {
        std::cerr << "[DRM] drmPrimeFDToHandle failed: " << std::strerror(errno) << "\n";
        return false;
    }

    // 连续单平面 NV12：Y 与 UV 共享同一个 GEM handle，以 offsets[1] 区分 UV 起点
    uint32_t handles[4] = { handle, handle, 0, 0 };
    uint32_t pitches[4] = { frame.stride, frame.stride, 0, 0 };
    uint32_t offsets[4] = { frame.data_offset, frame.data_offset + frame.stride * frame.height, 0, 0 };

    uint32_t fb_id = 0;
    if (drmModeAddFB2(fd_, frame.width, frame.height, DRM_FORMAT_NV12,
                      handles, pitches, offsets, &fb_id, 0) != 0) {
        std::cerr << "[DRM] drmModeAddFB2(NV12 dmabuf) failed: " << std::strerror(errno) << "\n";
        struct drm_gem_close gc{};
        gc.handle = handle;
        drmIoctl(fd_, DRM_IOCTL_GEM_CLOSE, &gc);
        return false;
    }

    frame.gem_handle = handle;
    frame.fb_id = fb_id;
    return true;
}

void DrmCompositor::releaseDmabuf(VideoFrame& frame) {
    if (frame.fb_id != 0 && fd_ >= 0) {
        drmModeRmFB(fd_, frame.fb_id);
        frame.fb_id = 0;
    }
    if (frame.gem_handle != 0 && fd_ >= 0) {
        struct drm_gem_close gc{};
        gc.handle = frame.gem_handle;
        drmIoctl(fd_, DRM_IOCTL_GEM_CLOSE, &gc);
        frame.gem_handle = 0;
    }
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
    overlay_plane_id_ = 0;
    props_ = DrmPropIds{};
}

}  // namespace vp

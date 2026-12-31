#pragma once

#include <cstdint>

#include "core/video_frame.hpp"

namespace vp {

/** 统一采集源抽象接口：支持 MIPI-CSI V4L2、USB UVC 与离线模拟/回放源。 */
class IFrameSource {
public:
    virtual ~IFrameSource() = default;

    virtual bool init() = 0;
    virtual bool start() = 0;
    virtual void stop() = 0;
    virtual int fd() const = 0;
    virtual uint32_t camId() const = 0;
    virtual VideoFramePtr dequeue() = 0;
};

}  // namespace vp

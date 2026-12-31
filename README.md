# vision_pipeline

面向 RK3576（Purple Pi OH2）的 C++17 模块化多摄零拷贝视觉管线骨架。目标是以 DMA-BUF 为核心，逐步打通：

- **第 1 关（M1）**：DRM Atomic KMS 底座 + Dumb Buffer 双缓冲 `60 fps` 无撕裂翻页
- **第 2 关（M2）**：`V4l2Camera`（`MPLANE` + `EXPBUF`）+ `--mode copy` / `--mode zerocopy` 量化对比
- **第 3 关（M3）**：`DrmCompositor` 双 Plane（`NV12` 视频层 + `ARGB8888` OSD 层）
- **第 4 关（M4）**：`FrameSyncer` 多摄时间滑窗同步（`ApproximateTime` + 超时降级）
- **第 5 关（M5）**：`RgaProcessor` 预处理/拼接 + `RknnEngine` 双核 NPU 异步线程池
- **第 6 关（M6）**：`MppEncoder` 硬编码 + `IEthTransport` 以太网图传与长时烤机验收

## 目录结构

```text
vision_pipeline/
├── CMakeLists.txt
├── include/
│   ├── core/      # VideoFrame、FrameSet/InferResult/EncodedPacket、LeakyQueue、Metrics
│   ├── source/    # IFrameSource 抽象接口与 V4l2Camera（M2）
│   ├── sync/      # FrameSyncer 多摄滑窗同步器（M4）
│   ├── display/   # DrmCompositor（M1 核心实现）
│   ├── accel/     # 预留 RGA / RKNN / MPP（M5-M6）
│   └── net/       # IEthTransport 与统一帧头协议（M6）
└── src/
    ├── main.cpp
    └── display/drm_compositor.cpp
```

## 板端构建与运行

```bash
cmake -B build
cmake --build build -j4

# 裸 DRM 模式设置前需先停桌面释放 DRM Master（调试完 start gdm3 恢复）
sudo systemctl stop gdm3
sudo ./build/vision_app
sudo systemctl start gdm3
```

## RK3576 OH2 实测基线参数

- 摄像头：`J25` -> `/dev/video33`（`rkisp_mainpath`，`platform:rkisp-vir0`，`NV12`）
- 3A 与 IQ：`rkaiq_3A_server` + `/etc/iqfiles/imx415_CMK-OT2022-PX1_IR0147-50IRC-8M-F20.json`
- 显示端：`/dev/dri/card0`（`rockchip`），`Connector 180`（`HDMI-A-1`），`CRTC 72`，`Plane 56`（Primary，`1024x600@60Hz`），`84`/`140`/`157` 支持 `NV12`

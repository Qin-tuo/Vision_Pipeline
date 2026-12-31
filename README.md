# vision_pipeline

面向 RK3576（Purple Pi OH2）的 C++17 模块化多摄零拷贝视觉管线（阶段 1–2：M1–M6）。

- **M1（✅）**：DRM Atomic KMS 底座 + Dumb Buffer 双缓冲 `60 fps` 无撕裂翻页 + 故障注入加固
- **M2（✅）**：`V4l2Camera`（连续 `1080p NV12` + `EXPBUF` + 代次安全归还）+ `--mode copy` vs `--mode zerocopy` 公平对比
- **M3（✅）**：`DrmCompositor` 双 Plane（`NV12` 视频层 + `ARGB8888` 透明 OSD 层）+ 脏矩形渲染器
- **M4（✅）**：`MockCameraSource` + `FrameSyncer` 三路时间滑窗同步（`max_skew_ms=25ms` + 断流/恢复降级）
- **M5（✅）**：锁定 `/usr/lib/librga.so` 的 `RgaProcessor` + `RknnEngine`（RKNN 2.1.0 零拷贝异步推理）+ RGA `90°/270°` 旋转
- **M6（✅）**：带标记隔离拷贝 `MppEncoder`（H.264/H.265/MJPEG）+ `MediaMTX`（RTSP/WebRTC）+ `VP01` Eth UDP/TCP + 烤机脚本

## 目录结构

```text
vision_pipeline/
├── CMakeLists.txt
├── include/
│   ├── core/      # VideoFrame（代次+时间戳）、RecycleQueue、FrameSet、LeakyQueue、Metrics
│   ├── capture/   # IFrameSource 抽象接口与 V4l2Camera（M2）
│   ├── sync/      # FrameSyncer 多摄滑窗同步器（M4）
│   ├── display/   # DrmCompositor（Atomic + TEST_ONLY + COLOR_RANGE + DMA-BUF）
│   ├── accel/     # 预留 RGA / RKNN / MPP（M5-M6）
│   └── net/       # IEthTransport 与统一帧头协议（M6）
└── src/
    ├── main.cpp
    ├── capture/v4l2_camera.cpp
    └── display/drm_compositor.cpp
```

## 板端构建与实测命令

```bash
cmake -B build
cmake --build build -j4

# 裸 DRM 模式设置前需先停桌面释放 DRM Master（调试完 start gdm3 恢复）
sudo systemctl stop gdm3

# M1: DRM Atomic 双缓冲 60fps 彩条
sudo ./build/vision_app --mode m1 --width 1920 --height 1080 --duration 5

# M2: 同配置 1080p NV12 公平对照（copy vs zerocopy）
sudo ./build/vision_app --mode copy     --v4l2-dev /dev/video33 --cam-width 1920 --cam-height 1080 --width 1920 --height 1080 --duration 10
sudo ./build/vision_app --mode zerocopy --v4l2-dev /dev/video33 --cam-width 1920 --cam-height 1080 --width 1920 --height 1080 --duration 10

# M2: 传感器层零拷贝 180° 倒装旋转 / 镜像（退出自动恢复 0,0）
sudo ./build/vision_app --mode zerocopy --rotate 180 --duration 10
sudo ./build/vision_app --mode zerocopy --flip h --duration 10       # none|h|v|hv
sudo ./build/vision_app --mode zerocopy --sensor-subdev /dev/v4l-subdev5 --rotate 180 --flip h --duration 10

# M3: 双 Plane 硬件 OSD（Plane 56 NV12 视频层 + Plane 140 ARGB8888 Coverage 叠加层）
sudo ./build/vision_app --mode zerocopy --osd --osd-hz 10 --duration 10
sudo ./build/vision_app --mode zerocopy --osd --osd-hz 60 --duration 5   # 压测帧间独立 OSD 翻页
sudo ./build/vision_app --mode zerocopy --osd --rotate 180 --duration 5  # 验证视频倒装而 OSD 保持正立

# M4: 三路并发采集 + ApproximateTime 滑窗同步 + 断流降级/恢复注入
sudo ./build/vision_app --mode multicam --cams 3 --max-skew-ms 25 --duration 6
sudo ./build/vision_app --mode multicam --cams 3 --mock-drop-cam 2 --mock-drop-at 2 --mock-drop-len 2 --duration 7

# M5: 下载 RK3576 YOLOv8n INT8 模型并运行实时目标检测（HDMI 硬件 OSD + WebRTC 带框）
./scripts/download_yolov8n.sh
sudo ./build/vision_app --mode zerocopy --osd --rknn-model models/yolov8n_rk3576_i8.rknn --npu-core 01 --conf 0.30 --nms 0.45

# M5: RGA + RKNN 2.1.0 零拷贝异步推理（分类模型对比 auto vs 01 双核）& RGA 90°/270° 旋转
sudo ./build/vision_app --mode zerocopy --osd --rknn-model /usr/share/RK3576/mobilenet_v1.rknn --npu-core auto --duration 8
sudo ./build/vision_app --mode zerocopy --osd --rknn-model /usr/share/RK3576/mobilenet_v1.rknn --npu-core 01 --duration 8
sudo ./build/vision_app --mode zerocopy --rotate 90 --duration 5

# M6: 全栈闭环（V4L2 零拷贝 + 双图层 OSD + RKNN + MPP H.264 + MediaMTX RTSP/WebRTC + VP01 UDP）
mediamtx scripts/mediamtx.yml &
sudo ./build/vision_app --mode zerocopy --osd   --rknn-model /usr/share/RK3576/mobilenet_v1.rknn --npu-core 01   --encode h264 --encode-osd --rtsp-url rtsp://127.0.0.1:8554/vision   --eth-udp 127.0.0.1:5000 --duration 30
# 浏览器打开 http://<板子IP>:8889/vision/ 即可低延迟观看 WebRTC 实时画面

# M6: 2 小时无人值守烤机脚本（监控 RSS、FD、DMA-BUF videobuf2 泄漏）
sudo ./scripts/soak_test.sh 7200
```

## RK3576 旋转/镜像硬件约束说明

- **DRM VOP2**：线性（非 AFBC）NV12 在 Cluster 平面上会拒绝 `DRM_MODE_REFLECT_X`（`-EINVAL`），Esmart 平面仅支持 `rotate-0` 与 `reflect-y`，无法在显示端直接做线性 NV12 的 `180°` 或水平镜像。
- **ISP_V39**：RK3576 使用的 `ISP_V39`（`0xa0`）不支持 `RKISP_CMD_SET_MIRROR_FLIP`。
- **IMX415 Sensor Subdev**：原生支持 `V4L2_CID_HFLIP` / `V4L2_CID_VFLIP`，在 `STREAMON` 时写入寄存器，实现全链路零拷贝 `180°` 与 `h/v/hv` 翻转（`90°/270°` 需在 M5 通过 RGA 2D 硬件完成）。

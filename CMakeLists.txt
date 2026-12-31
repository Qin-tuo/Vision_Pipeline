cmake_minimum_required(VERSION 3.16)
project(vision_pipeline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(DRM REQUIRED IMPORTED_TARGET libdrm)
pkg_check_modules(MPP REQUIRED IMPORTED_TARGET rockchip_mpp)
find_package(Threads REQUIRED)

# 显式锁定 RK3576 2025 新版 librga (1.10.1_[10])，避免误链接 /usr/lib/aarch64-linux-gnu 旧版
set(RGA_LIB "/usr/lib/librga.so")
set(RKNN_LIB "/usr/lib/librknnrt.so")

if(NOT EXISTS "${RGA_LIB}")
    message(FATAL_ERROR "Pinned RGA library not found: ${RGA_LIB}")
endif()
if(NOT EXISTS "${RKNN_LIB}")
    message(FATAL_ERROR "RKNN runtime library not found: ${RKNN_LIB}")
endif()

add_executable(vision_app
    src/main.cpp
    src/capture/mock_camera.cpp
    src/capture/v4l2_camera.cpp
    src/sync/frame_syncer.cpp
    src/display/drm_compositor.cpp
    src/display/osd_renderer.cpp
    src/accel/rga_processor.cpp
    src/accel/rknn_engine.cpp
    src/accel/mpp_encoder.cpp
    src/net/rtsp_pusher.cpp
    src/net/eth_transport.cpp
)

target_include_directories(vision_app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(vision_app SYSTEM PRIVATE
    /usr/include/rga
    /usr/include/rockchip
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party/rknn/include
)

target_compile_options(vision_app PRIVATE
    -Wall
    -Wextra
    -Werror
)

target_link_libraries(vision_app PRIVATE
    PkgConfig::DRM
    PkgConfig::MPP
    ${RGA_LIB}
    ${RKNN_LIB}
    Threads::Threads
)

set_target_properties(vision_app PROPERTIES
    BUILD_RPATH "/usr/lib"
)

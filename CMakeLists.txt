cmake_minimum_required(VERSION 3.16)
project(vision_pipeline LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(PkgConfig REQUIRED)
pkg_check_modules(DRM REQUIRED IMPORTED_TARGET libdrm)
find_package(Threads REQUIRED)

add_executable(vision_app
    src/main.cpp
    src/capture/mock_camera.cpp
    src/capture/v4l2_camera.cpp
    src/sync/frame_syncer.cpp
    src/display/drm_compositor.cpp
    src/display/osd_renderer.cpp
)

target_include_directories(vision_app PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_compile_options(vision_app PRIVATE
    -Wall
    -Wextra
    -Werror
)

target_link_libraries(vision_app PRIVATE
    PkgConfig::DRM
    Threads::Threads
)

cmake_minimum_required(VERSION 3.16)
project(jxg_web_server VERSION 4.0.0 LANGUAGES CXX)

# ---- C++17 ----
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# ---- 默认 Release(-O2) ----
if(NOT CMAKE_BUILD_TYPE)
    set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_FLAGS_RELEASE "-O2 -DNDEBUG" CACHE STRING "Release flags" FORCE)

# ---- 输出目录: 仓库根 bin/-... -> bin/web_server ----
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}/bin)

# ---- 版本与构建时间(每次 cmake 配置时生成,编译进二进制) ----
string(TIMESTAMP BUILD_NUMBER "%Y%m%d-%H%M" UTC)
string(TIMESTAMP BUILD_TIMESTAMP "%Y-%m-%d %H:%M:%S UTC" UTC)
message(STATUS "Build version: ${PROJECT_VERSION} build ${BUILD_NUMBER} @ ${BUILD_TIMESTAMP}")

find_package(Threads REQUIRED)

# ---- 策略模型根目录(控制台「主控模型」页读写的地方) ----
# 默认用本仓库 policy/;若与控制仓库 jxg-robot-control 同机部署,建议配置时
# 用 -DJXG_POLICY_DIR=/home/jinjiao/jxg-robot-control/policy 指向同一目录,
# 否则控制台里切换模型不会影响正在运行的控制进程。
set(JXG_POLICY_DIR "" CACHE PATH "策略模型根目录(默认 <repo>/policy)")
if(NOT JXG_POLICY_DIR)
    set(JXG_POLICY_DIR "${CMAKE_CURRENT_SOURCE_DIR}/policy")
endif()
message(STATUS "Policy dir: ${JXG_POLICY_DIR}")

# ---- WebBridge: 内置 HTTP + WebSocket(无第三方依赖) ----
add_library(web_bridge STATIC
    src/web_bridge/web_bridge.cpp
    src/web_bridge/yolo_api.cpp)
target_include_directories(web_bridge PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src/web_bridge)
target_compile_definitions(web_bridge PRIVATE
    POLICY_DIR="${JXG_POLICY_DIR}"
    JXG_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    APP_VERSION="${PROJECT_VERSION}"
    BUILD_NUMBER="${BUILD_NUMBER}"
    BUILD_TIMESTAMP="${BUILD_TIMESTAMP}"
)
target_link_libraries(web_bridge PUBLIC Threads::Threads)
set_target_properties(web_bridge PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)

# ---- ROS2 依赖(rclcpp / std_msgs / geometry_msgs) ----
# 大脑复用现有 micromamba ros 环境,不要求安装另一套 /opt/ros。
if(DEFINED ENV{CONDA_PREFIX} AND EXISTS "$ENV{CONDA_PREFIX}/share/rclcpp/cmake")
    list(PREPEND CMAKE_PREFIX_PATH "$ENV{CONDA_PREFIX}")
    # 系统 gst 库(1.24)优先于 conda 里的旧版 gst(1.26), 否则 libgstvideo/libgstbase
    # 版本错配导致 undefined reference。系统目录必须排在 conda 之前。
    link_directories("/usr/lib/aarch64-linux-gnu")
    link_directories("$ENV{CONDA_PREFIX}/lib")
    set(CMAKE_BUILD_RPATH "$ENV{CONDA_PREFIX}/lib")
    set(CMAKE_INSTALL_RPATH "$ENV{CONDA_PREFIX}/lib")
endif()
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(ros2_tools REQUIRED)

# ---- 系统库(sd-bus / PTY 辅助) ----
find_library(SYSTEMD_LIB systemd)
if(NOT SYSTEMD_LIB)
    message(FATAL_ERROR
        "找不到 libsystemd.so。请安装开发包: sudo apt install -y libsystemd-dev")
endif()
find_library(UTIL_LIB util)
if(NOT UTIL_LIB)
    message(FATAL_ERROR
        "找不到 libutil.so。请安装开发包: sudo apt install -y libutil-linux")
endif()

# ---- libjpeg (相机采集并入 web_server: 解码/缩放/重编码) ----
# 用 micromamba ros 环境自带的 libjpeg, 不额外装系统开发包
find_library(JPEG_LIB NAMES jpeg HINTS "$ENV{CONDA_PREFIX}/lib")
if(NOT JPEG_LIB)
    message(FATAL_ERROR
        "找不到 libjpeg.so。大脑构建应在 micromamba ros 环境内 (CONDA_PREFIX 已设置)")
endif()
message(STATUS "JPEG lib: ${JPEG_LIB}")

# ---- libzstd (累积点云 int16 量化后再压缩, 供跨公网/4G 拉取) ----
find_library(ZSTD_LIB NAMES zstd HINTS "$ENV{CONDA_PREFIX}/lib")
if(NOT ZSTD_LIB)
    message(FATAL_ERROR "找不到 libzstd.so (micromamba ros 环境应自带)")
endif()
message(STATUS "ZSTD lib: ${ZSTD_LIB}")

# ---- Rockchip MPP (H.265 硬编推流, 源码安装至 /usr/local, 见 h265-video-plan.md §4.1) ----
# 未安装时仍可编译(H.265 端点回 503, 前端自动回退 MJPEG)
find_library(MPP_LIB NAMES rockchip_mpp HINTS /usr/local/lib)
# 平台 v2.3 的 WHIP 入口可能是 https://<平台域>/api/robot/whip/...，
# 自带的 TCP HTTP 客户端不支持 TLS，这里用系统 libcurl 兜底 https。
find_library(CURL_LIB NAMES curl PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
if(MPP_LIB)
    message(STATUS "MPP lib: ${MPP_LIB}")
else()
    message(WARNING "未找到 librockchip_mpp, H.265 推流将禁用; 安装见 h265-video-plan.md")
endif()


# ---- ALSA(交底播报播放 + 麦克风采集) ----
find_library(ALSA_LIB NAMES asound REQUIRED)

# ---- Vosk C API(离线语音识别) ----
# 运行库随 micromamba ros 环境的 vosk wheel 提供, 没有独立头文件;
# src/vosk_api.h 只声明本项目用到的稳定 C 符号。
set(VOSK_DIR "$ENV{CONDA_PREFIX}/lib/python3.12/site-packages/vosk" CACHE PATH "Vosk runtime directory")
find_library(VOSK_LIB NAMES vosk HINTS "${VOSK_DIR}" NO_DEFAULT_PATH)
if(NOT VOSK_LIB)
    message(FATAL_ERROR "找不到 libvosk.so: ${VOSK_DIR}")
endif()
message(STATUS "Vosk lib: ${VOSK_LIB}")


# ---- GStreamer (WebRTC 低延迟通道: webrtcbin + rtph264pay) ----
# 系统 apt 装的 GStreamer(conda 的 pkg-config 算不出系统路径, 直接给定)
set(GST_INCLUDE_DIRS
    /usr/include/gstreamer-1.0
    /usr/include/glib-2.0
    /usr/lib/aarch64-linux-gnu/glib-2.0/include)
# 2026-12-09: 全部用 NO_DEFAULT_PATH 强制系统版。原先 HINTS 会让 CMake 优先在
# CONDA_PREFIX/lib 里找到 conda 的 1.26 版 libgstreamer-1.0.so，与系统 1.24 混链，
# 报 g_sort_array undefined（glib 版本不匹配）。
find_library(GST_LIB NAMES gstreamer-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTAPP_LIB NAMES gstapp-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTSDP_LIB NAMES gstsdp-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTWEBRTC_LIB NAMES gstwebrtc-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTVIDEO_LIB NAMES gstvideo-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
# 显式指定系统版 gst 基础库绝对路径, 避免链接器解析到 conda 的 1.26 旧版
find_library(GSTBASE_LIB NAMES gstbase-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTAUDIO_LIB NAMES gstaudio-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GSTPBUTILS_LIB NAMES gstpbutils-1.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
# 2026-12-09: glib/gobject 也必须用系统版。conda 的 libglib-2.0.so 要求符号版本
# PCRE2_10.47, 而系统 pcre2 只有 10.42, 混链会报 pcre2_*_8@PCRE2_10.47 undefined
find_library(GLIB2_LIB NAMES glib-2.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
find_library(GOBJECT_LIB NAMES gobject-2.0 PATHS /usr/lib/aarch64-linux-gnu NO_DEFAULT_PATH)
if(NOT GLIB2_LIB OR NOT GOBJECT_LIB)
    message(FATAL_ERROR "找不到系统 glib-2.0/gobject-2.0: apt install -y libglib2.0-dev")
endif()
if(NOT GST_LIB OR NOT GSTAPP_LIB OR NOT GSTSDP_LIB OR NOT GSTWEBRTC_LIB)
    message(FATAL_ERROR "找不到 GStreamer 开发库: apt install -y libgstreamer1.0-dev libgstreamer-plugins-bad1.0-dev gstreamer1.0-nice")
endif()
message(STATUS "GStreamer libs: ${GST_LIB} ${GSTWEBRTC_LIB}")

# ---- web_server 可执行 ----
add_executable(web_server
    src/web_server_main.cpp
    src/local_api.cpp
    src/briefing_audio.cpp
    src/asr_engine.cpp
    src/h265_encoder.cpp
    src/webrtc_stream.cpp
    src/whip_stream.cpp
    src/board_ops.cpp
    src/bms_ble.cpp
    src/platform_bridge.cpp
    src/brain_proxy.cpp
    src/camera_v4l2.cpp
)
target_include_directories(web_server PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${GST_INCLUDE_DIRS}
    ${CMAKE_CURRENT_SOURCE_DIR}/src/web_bridge
    "$ENV{CONDA_PREFIX}/include"
    /usr/local/include
)
target_link_libraries(web_server PRIVATE
    web_bridge
    rclcpp::rclcpp
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${ros2_tools_TARGETS}
    ${JPEG_LIB}
    ${ZSTD_LIB}
    Threads::Threads
    ${SYSTEMD_LIB}
    ${UTIL_LIB}
    ${GST_LIB}
    ${GSTAPP_LIB}
    ${GSTSDP_LIB}
    ${GSTWEBRTC_LIB}
    ${GSTVIDEO_LIB}
    ${GSTBASE_LIB}
    ${GSTAUDIO_LIB}
    ${GSTPBUTILS_LIB}
    ${GOBJECT_LIB}
    ${GLIB2_LIB}
    ${ALSA_LIB}
    ${VOSK_LIB}
    ${CURL_LIB}
)
if(CURL_LIB)
    target_compile_definitions(web_server PRIVATE JXG_HAVE_CURL=1)
endif()
# libvosk.so 位于 micromamba 环境内, 运行时靠 RPATH 定位
set_target_properties(web_server PROPERTIES
    BUILD_RPATH "${VOSK_DIR}"
    INSTALL_RPATH "${VOSK_DIR}")
target_compile_definitions(web_server PRIVATE
    WEB_ROOT="${CMAKE_CURRENT_SOURCE_DIR}/web"
    POLICY_DIR="${JXG_POLICY_DIR}"
    JXG_SOURCE_ROOT="${CMAKE_CURRENT_SOURCE_DIR}"
    APP_VERSION="${PROJECT_VERSION}"
    BUILD_NUMBER="${BUILD_NUMBER}"
    BUILD_TIMESTAMP="${BUILD_TIMESTAMP}"
)

# 系统 gst 库路径必须优先于 conda: 否则链接器会从 conda lib 解析 libgstrtp/libgstvideo
# (1.26 版) 的传递依赖, 与系统 1.24 的 libgstreamer 混链, 报 gst_structure_foreach_id_str undefined
target_link_directories(web_server PRIVATE /usr/lib/aarch64-linux-gnu)
target_link_options(web_server PRIVATE
    "LINKER:-rpath-link,/usr/lib/aarch64-linux-gnu")
set_property(TARGET web_server APPEND PROPERTY BUILD_RPATH /usr/lib/aarch64-linux-gnu)
set_property(TARGET web_server APPEND PROPERTY INSTALL_RPATH /usr/lib/aarch64-linux-gnu)

if(MPP_LIB)
    target_link_libraries(web_server PRIVATE ${MPP_LIB})
    target_compile_definitions(web_server PRIVATE JXG_HAVE_MPP=1)
    # 运行期经 systemd 启动时无 LD_LIBRARY_PATH, 需把 /usr/local/lib 编进 rpath
    set_property(TARGET web_server APPEND PROPERTY BUILD_RPATH /usr/local/lib)
endif()

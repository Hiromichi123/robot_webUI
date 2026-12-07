#!/bin/bash
# jxg-web.service 专用启动脚本:独立 Web 上位机进程(web_server)。
# 与 rl_real_JXG 分离部署 —— 重启控制程序时浏览器/SSH 会话不中断。
#
# 职责:
#   1. 兜底加载 /opt/ros/<distro>/setup.bash(web_server 链接 rclcpp/FastDDS);
#   2. FastDDS 仅用 UDP(与主程序同一 profile,跨用户收发可靠);
#   3. exec 启动 web_server(默认 0.0.0.0:8088)。
#
# 环境变量:
#   JXG_WEB_PORT     监听端口(默认 8088)
#   WEB_ROOT         静态页根目录(默认 <仓库>/web)
#   WEB_ADMIN_TOKEN  WebSSH/WebFTP/电源操作鉴权令牌(空=局域网放行)
#   JXG_BRIDGE_HOST / JXG_BRIDGE_PORT / JXG_BRIDGE_SN / JXG_BRIDGE_ENABLE
#                    管控平台 TCP 桥(由 web_server 读取,脚本仅加载 web_env.conf)
set -u

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
REPO_ROOT="$( cd "${SCRIPT_DIR}/.." && pwd )"

# 先加载角色,使 systemd 下的大脑模式也能进入正确的 ROS 环境。
ENV_FILE="${SCRIPT_DIR}/web_env.conf"
if [ -f "$ENV_FILE" ]; then
    set -a
    # shellcheck disable=SC1090
    . "$ENV_FILE"
    set +a
fi
export JXG_WEB_ROLE="${JXG_WEB_ROLE:-cerebellum}"
if [ "$JXG_WEB_ROLE" = brain ]; then
    export HOME="${JXG_WEB_HOME:-${HOME:-$(getent passwd "$(id -u)" | cut -d: -f6)}}"
    _JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
    JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
    # shellcheck disable=SC1090
    [ -r "$JXG_ENV" ] && . "$JXG_ENV"
    export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/micromamba}"
    if [ "${1:-}" != --mamba-inner ]; then
        ROS_EXEC="$JXG_SCRIPTS/jxg-ros-exec"
        if [ ! -x "$ROS_EXEC" ]; then
            echo "[web] ERROR: 大脑 ROS 环境包装器不存在: $ROS_EXEC" >&2
            exit 1
        fi
        exec "$ROS_EXEC" bash "$SCRIPT_DIR/start_web.sh" --mamba-inner
    fi
    if [ -z "${CONDA_PREFIX:-}" ] || [ ! -f "${CONDA_PREFIX:-}/lib/librclcpp.so" ]; then
        echo '[web] ERROR: micromamba ros 环境缺少 librclcpp.so' >&2
        exit 1
    fi
    if [ -f "$JXG_INSTALL/setup.bash" ]; then
        set +u
        . "$JXG_INSTALL/setup.bash"
        set -u
    fi
    export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
    # DDS 配置不在这里写死: 传感器/网卡随时可能不在线(雷达断电、相机拔线),
    # 而 CycloneDDS 对配置里显式列出但不可用的网卡会拒绝创建 participant,
    # 直接把 web_server 拖崩。web_server 启动时自己扫描在线网卡生成配置
    # (见 web_server_main.cpp 的 EnsureDdsConfig), 缺传感器只影响对应数据。
fi

# 二进制:仓库根 bin/(本仓库 CMake 输出目录),兼容旧 build/bin 布局
BIN="${REPO_ROOT}/bin/web_server"
[ -x "$BIN" ] || BIN="${REPO_ROOT}/build/bin/web_server"

# ── locale 兜底(非交互 systemd 环境下中文日志不乱码) ──
export LANG="${LANG:-C.UTF-8}"
export LC_ALL="${LC_ALL:-$LANG}"

# ── ROS2 运行时环境兜底:先用 ROS_DISTRO,否则取 /opt/ros 下第一个可用发行版 ──
if [ "$JXG_WEB_ROLE" != brain ] && [ -z "${AMENT_PREFIX_PATH:-}" ]; then
    _ros_setup=""
    if [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]; then
        _ros_setup="/opt/ros/${ROS_DISTRO}/setup.bash"
    else
        for _d in /opt/ros/*; do
            if [ -f "${_d}/setup.bash" ]; then
                _ros_setup="${_d}/setup.bash"
                break
            fi
        done
    fi
    if [ -n "$_ros_setup" ]; then
        set +u
        # shellcheck disable=SC1090
        . "$_ros_setup"
        set -u
        echo "[web] sourced $_ros_setup (ROS_DISTRO=${ROS_DISTRO:-?})"
    fi
fi

# ── FastDDS UDP-only(与主程序一致,避免 root SHM 段跨用户不可用) ──
FASTDDS_PROFILE="${REPO_ROOT}/fastdds_udp_only.xml"
if [ -f "$FASTDDS_PROFILE" ]; then
    export FASTDDS_DEFAULT_PROFILES_FILE="$FASTDDS_PROFILE"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$FASTDDS_PROFILE"
fi

if [ ! -x "$BIN" ]; then
    echo "[web] ERROR: web_server 不存在或不可执行: $BIN" >&2
    if [ "$JXG_WEB_ROLE" = brain ]; then
        echo "[web] 请在 micromamba ros 环境中构建: cmake -S \"$REPO_ROOT\" -B \"$REPO_ROOT/build\" -DCMAKE_BUILD_TYPE=Release && cmake --build \"$REPO_ROOT/build\" -j1" >&2
    else
        echo "[web] 请先构建: source /opt/ros/${ROS_DISTRO:-lyrical}/setup.bash && cmake -S \"$REPO_ROOT\" -B \"$REPO_ROOT/build\" -DCMAKE_BUILD_TYPE=Release && cmake --build \"$REPO_ROOT/build\" -j1" >&2
    fi
    exit 1
fi

export WEB_ROOT="${REPO_ROOT}/web"
export JXG_WEB_PORT="${JXG_WEB_PORT:-8088}"
cd "$REPO_ROOT"

# 导出构建库路径 + ROS 库路径兜底
# (部分环境 AMENT_PREFIX_PATH 已设置但 LD_LIBRARY_PATH 缺 ROS lib,sourced 分支被跳过)
ROS_LIB_DIR=""
if [ "$JXG_WEB_ROLE" = brain ]; then
    ROS_LIB_DIR="$CONDA_PREFIX/lib"
elif [ -n "${ROS_DISTRO:-}" ] && [ -f "/opt/ros/${ROS_DISTRO}/lib/librclcpp.so" ]; then
    ROS_LIB_DIR="/opt/ros/${ROS_DISTRO}/lib"
else
    for _d in /opt/ros/*/lib; do
        if [ -f "${_d}/librclcpp.so" ]; then
            ROS_LIB_DIR="$_d"
            break
        fi
    done
fi
# lyrical 等发行版把 fastdds/rmw 依赖拆到 lib/<arch>,两个目录都要
ROS_LIB_ARCH_DIR=""
[ -n "$ROS_LIB_DIR" ] && [ -d "${ROS_LIB_DIR}/aarch64-linux-gnu" ] && ROS_LIB_ARCH_DIR="${ROS_LIB_DIR}/aarch64-linux-gnu"
export LD_LIBRARY_PATH="${ROS_LIB_DIR:+${ROS_LIB_DIR}}${ROS_LIB_ARCH_DIR:+:${ROS_LIB_ARCH_DIR}}:${LD_LIBRARY_PATH:-}"

echo "[web] 启动 $BIN (0.0.0.0:${JXG_WEB_PORT}) web_root=${WEB_ROOT}"
# 锁定小核 CPU0-3(A53):大核预留给 rl_real_JXG 的实时控制环,
# 避免 web 的 FastDDS/HTTP 线程抢占,增加控制环调度抖动。
if command -v taskset >/dev/null 2>&1 && [ "$(nproc 2>/dev/null || echo 1)" -ge 4 ]; then
    exec taskset -c 0-3 "$BIN"
fi
exec "$BIN"

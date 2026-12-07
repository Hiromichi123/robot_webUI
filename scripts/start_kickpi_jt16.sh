#!/bin/bash
set -e
root="$HOME/ros2_ws"
export CONDA_PREFIX="$HOME/micromamba/envs/ros"
export PATH="$CONDA_PREFIX/bin:$PATH"
export AMENT_PREFIX_PATH="$CONDA_PREFIX${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
source "$root/install/local_setup.bash"
source "$root/install_integration/local_setup.bash"
export LD_LIBRARY_PATH="/usr/lib/aarch64-linux-gnu:$CONDA_PREFIX/lib:$root/install_integration/lib:$root/install/lib:$HOME/.local/lib/jxg-web:$LD_LIBRARY_PATH"
export JXG_INSTALL="$root/install_integration"
# 2026-12-06: 统一改为 FastDDS —— 与 jt16/雷达/usb_cam/tracked_base_bridge 保持一致。
# 原来这里强制 CycloneDDS，是全机唯一异类，导致 rc_cmd_vel 发布出去无人订阅、遥控失效。
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
export JXG_WEB_ROLE=brain JXG_WEB_PORT="${JXG_WEB_PORT:-8088}" JXG_BRIDGE_ENABLE=1 JXG_BRIDGE_SN=JJJS-UGV-TRK-3F4E5281 JXG_BRIDGE_NAME="无人驾驶履带车" JXG_BRIDGE_MODEL=agv
export JXG_H264_ENABLE=1 JXG_H265_ENABLE=1 JXG_IR_H264_ENABLE=0
# 2026-12-06: 本机同时承担大脑+小脑，大脑接口即本机 8088；原默认 192.168.8.137 不在线导致 SYN-SENT 卡死
export JXG_BRAIN_WEB="${JXG_BRAIN_WEB:-http://127.0.0.1:8088}"
export JXG_BRAIN_RELAY="${JXG_BRAIN_RELAY:-http://127.0.0.1:9101}"
export JXG_LIDAR_HOST="${JXG_LIDAR_HOST:-127.0.0.1}"
exec "$root/src/jxg_web_server/bin/web_server" --ros-args \
    -r /dog/mission:=/tracked_base/mission \
    -r /dog/mission_cmd:=/tracked_base/mission_cmd \
    -r /dog/mission_status:=/tracked_base/mission_status \
    -r /rl_real/web_cmd_vel:=/tracked_base/rc_cmd_vel \
    -r /rl_real/web_command:=/tracked_base/command \
    -r /rl_real/heartbeat:=/tracked_base/heartbeat \
    -r /rl_real/cmd_state:=/tracked_base/cmd_state

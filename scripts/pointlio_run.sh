#!/bin/bash
# Default navigation. Reconstruction is an explicit opt-in.
set -eu
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
export RECONSTRUCTION=0 SLAM_MAPPING=0
for option in "$@"; do
 case "$option" in
  --navigation) export RECONSTRUCTION=0 ;;
  --reconstruction) export RECONSTRUCTION=1 ;;
  --slam-mapping) export SLAM_MAPPING=1 ;;
  *) echo 'Usage: pointlio_run.sh [--navigation|--reconstruction] [--slam-mapping]' >&2; exit 2 ;;
 esac
done
exec 9>"$HOME/.fastlivo.lock"
flock -n 9 || { echo 'A SLAM stack is already running.' >&2; exit 1; }
# Freeze once before any SLAM process is started; Web already supplies its owned snapshot.
ROBODOG_SAFETY_SNAPSHOT=$(python3 "$JXG_INSTALL/lib/core_2026/start_local_safety.py" --prepare)
export ROBODOG_SAFETY_SNAPSHOT
export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/micromamba}"
# 与 web/rosbridge 使用同一套 DDS 网络配置。SLAM 栈不指定时 CycloneDDS 会绑定所有网卡
# (含 end1/USB 网卡), 订阅端(rosbridge)偶发收不到 /lidar_data —— 表现为位姿不显示。
if [ -z "${CYCLONEDDS_URI:-}" ] && [ -f "$JXG_ROS_WS/config/jxg_web_dds.xml" ]; then
    export CYCLONEDDS_URI="file://$JXG_ROS_WS/config/jxg_web_dds.xml"
fi
# fastlivo_ws 是 FAST-LIVO2 时代的叠加工作区；本机现在跑的是 point_lio（装在
# ros2_ws 里）。目录不存在时静默跳过 —— 以前用 `&& source` 硬引用，fastlivo_ws
# 被清掉后整条 SLAM 启动链在第一步就 `set -e` 退出（日志只有一行 No such file）。
exec "$JXG_SCRIPTS/jxg-ros-exec" bash -c \
 'source "$JXG_INSTALL/setup.bash"
  if [ -f "$HOME/fastlivo_ws/install/setup.bash" ]; then source "$HOME/fastlivo_ws/install/setup.bash"; fi
  exec bash "$JXG_SCRIPTS/pointlio_inner.sh"'

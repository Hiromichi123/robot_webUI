#!/bin/bash
# Independent MID360 driver; never started or stopped by the SLAM switch.
set -eu
export HOME="${HOME:-$(getent passwd "$(id -u)" | cut -d: -f6)}"
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
# CycloneDDS: 放大分片尺寸, 降低 400KB CustomMsg 的 UDP 分片与软中断开销
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
if [ -z "${CYCLONEDDS_URI:-}" ] && [ -f "$JXG_ROS_WS/config/jxg_dds_local.xml" ]; then
    export CYCLONEDDS_URI="file://$JXG_ROS_WS/config/jxg_dds_local.xml"
fi
if [ "${1:-}" != --inner ]; then
 exec 8>"$HOME/.jxg-lidar.lock"
 flock -n 8 || { echo 'MID360 driver is already running.' >&2; exit 1; }
 exec "$JXG_SCRIPTS/rosrun.sh" 'bash "$JXG_SCRIPTS/lidar_driver_run.sh" --inner'
fi
python "$JXG_SCRIPTS/check_lidar_input.py"
if pgrep -f '[/]livox_ros_driver2_node' >/dev/null; then
 echo 'Another MID360 driver exists; refusing to bind the same UDP ports.' >&2
 exit 1
fi
exec "$JXG_INSTALL/lib/livox_ros_driver2/livox_ros_driver2_node" --ros-args  -p xfer_format:=1 -p multi_topic:=0 -p data_src:=0 -p publish_freq:=10.0  -p output_data_type:=0 -p frame_id:=livox_frame  -p user_config_path:="$JXG_ROS_WS/config/MID360_config.json"  -p cmdline_input_bd_code:=livox0000000001

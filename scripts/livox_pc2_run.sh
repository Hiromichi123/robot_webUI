#!/bin/bash
# 原始雷达点云桥：/livox/lidar (CustomMsg) → /livox/lidar_pc2 (PointCloud2)。
# 8080 地面站「雷达 → 原始点云」下拉页签订阅后者。
# 独立于 SLAM：只要 jxg-lidar 在出数据就能工作；wifi/网页挂了也不影响它。
set -eu
export HOME="${HOME:-$(getent passwd "$(id -u)" | cut -d: -f6)}"
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
exec "$JXG_SCRIPTS/rosrun.sh" 'ros2 run livox_pc2 livox_pc2_node'

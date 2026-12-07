#!/bin/bash
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
# 先在网页左侧启动 ROS（或独立运行 ros_web.launch.py）。
# 一键起「链路」：雷达 + SLAM + 小脑桥（**不起 dog_node**）。
#
#   ~/start_slam.sh                  # 默认
#   ~/start_slam.sh rviz:=true       # 带 rviz 看地图
#   ~/start_slam.sh real_robot_odom_topic:=/Odometry
#   ~/start_slam.sh fake             # /lidar_data 用假节点持续发 0（无雷达联调）
#
# 起完之后链路是:
#     雷达 → livox驱动 → Point-LIO → lidar_data_node → /lidar_data
#     小脑桥 dog_ws_bridge: ws://192.168.8.236:8088/ws ↔ /rl_real/*
#
# 桥是 2026-09-28 并进来的：它零运动风险，但漏起会让 dog_node 因为
# /rl_real/* 话题不存在而白等 5s 超时。dog_node 仍要单独起 ——
# 一过预检就会让狗站起来，必须是一次明确的手动动作。
#
# 确认 /lidar_data 有数据、且日志出现「已连上小脑 WebSocket」后，
# **再独立**启动控制程序:
#     ~/rosrun.sh 'ros2 run core_2026 dog_node --ros-args -p forward_duration_s:=0.0'
#
# Ctrl-C 会一起停掉所有节点（launch 统一管理生命周期）。

# ── 已经在跑就别再起一份 ────────────────────────────────────────────
# 两份 Point-LIO 各有各的 camera_init（世界原点）。录制节点按时间戳取"最近位姿"，
# 两份同时发的时候会跨实例配对，点云被整体平移一个固定量 —— 地图上出现
# **两层一模一样的图、水平差几米**（2026-09-28 踩过两次，第二次差 3-5 米，
# 而且每层内部都自洽，特别难看出来）。
# 查的**不只是 launch 进程**：launch 被 kill 掉、节点还活着几秒的那种状态，
# 正是最容易再起一份的时候（而且新起的那份会因为端口/话题被占而半残）。
found=""
for pat in "[s]lam_only.launch.py" "[p]ointlio_mapping" "[l]ivox_ros_driver2_node" \
           "[l]idar_recorder_node"; do
    if pgrep -f "$pat" >/dev/null 2>&1; then
        found="$pat"
        break
    fi
done

if [ -z "${FORCE:-}" ] && [ -n "$found" ]; then
    echo "！！链路已经在跑了（看到 $(printf '%s' "$found" | tr -d '[]')），不再起第二份。" >&2
    echo "   两份 Point-LIO 会各建一套世界坐标系，录出来的地图会有平移的第二层。" >&2
    echo "   把现有的停干净（要等几秒让节点退完）：" >&2
    echo "       pkill -f '[s]lam_only.launch.py'; sleep 6" >&2
    echo "   确实要再起一份：FORCE=1 $0 $*" >&2
    exit 1
fi

# ── 模式开关：/lidar_data 用真的还是假的 ────────────────────────────
# 写成第一个位置参数只是为了好记，实际翻成 slam_only.launch.py 的
# lidar_source 参数。**真节点和假节点互斥**（同时发会让控制环拿到两份矛盾的
# 位姿、狗无规律乱走），所以别用 `ros2 run` 绕过这里再起一份。
# 其余参数照旧原样透传：~/start_slam.sh fake rviz:=true
if [ "$1" = "fake" ] || [ "$1" = "real" ]; then
    mode="$1"; shift
    set -- "lidar_source:=$mode" "$@"
fi

exec "$JXG_SCRIPTS/rosrun.sh" "ros2 launch core_2026 slam_only.launch.py $*"

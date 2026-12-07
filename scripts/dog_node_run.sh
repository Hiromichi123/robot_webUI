#!/bin/bash
# 独立启动 dog_node 及其附属节点，替代 `ros2 launch core_2026 dog_web.launch.py`。
#
# 启动方：webserver 调试页（/api/debug/start target=dog）。
# 组成（与 launch 等价）：
#   dog_node               任务执行（网页模式下等 /dog/mission）
#   drone_preset_bridge.py 无人机预设桥（drone_mission 步骤依赖它上线）
#   briefing_player        任务交底语音播报
#   takeoff receiver       起飞推力联动趴下（enable_takeoff_getdown=true 时启动）
#
# 关键约定：
#   1. 参数**必须**由 safety_config.py 生成，不能手抄默认值。
#      dog_node 里 safety_mode 默认是 disabled，漏传等于关掉避障保护。
#   2. 每个参数都要单独带一个 -p；`-p a:=1 b:=2` 会被 rcl 当成未知 ROS 参数。
#   3. dog_node 退出即收掉全部子进程；收到 SIGINT/SIGTERM 时先按进程树 SIGINT，
#      10 秒未退再 SIGKILL。
set -eu

export HOME="${HOME:-$(getent passwd "$(id -u)" | cut -d: -f6)}"
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
# 雷达网口 end1 无载波时**不能**显式绑定：CycloneDDS 会拒绝创建 participant，
# dog_node / briefing_player 直接 abort（雷达拔线就起不来任务执行器）。
# 有载波时用本地配置（end0+end1，能与 SLAM/雷达链互通），否则退回只绑在线网口的 web 配置。
if [ -z "${CYCLONEDDS_URI:-}" ]; then
    dds_local="$JXG_ROS_WS/config/jxg_dds_local.xml"
    dds_web="$JXG_ROS_WS/config/jxg_web_dds.xml"
    end1_carrier=0
    if [ -r /sys/class/net/end1/carrier ]; then
        end1_carrier=$(cat /sys/class/net/end1/carrier 2>/dev/null || echo 0)
    fi
    if [ "$end1_carrier" = "1" ] && [ -f "$dds_local" ]; then
        export CYCLONEDDS_URI="file://$dds_local"
    elif [ -f "$dds_web" ]; then
        export CYCLONEDDS_URI="file://$dds_web"
    elif [ -f "$dds_local" ]; then
        export CYCLONEDDS_URI="file://$dds_local"
    fi
fi

INSTALL="$JXG_INSTALL"
SHARE="$INSTALL/share/core_2026"
AUDIO_DIR="${JXG_BRIEFING_AUDIO_DIR:-$JXG_DATA/briefing_audio}"
AUDIO_DEV="${JXG_BRIEFING_AUDIO_DEVICE:-plughw:CARD=A311,DEV=0}"
# 软件增益: PCM 已 100%, wav 峰值 0.9/RMS 0.09, 默认 2.0 偏小; 4.0 由 tanh 软限幅兜底
AUDIO_GAIN="${JXG_BRIEFING_GAIN:-4.0}"
TAKEOFF_ENABLE="${JXG_TAKEOFF_GETDOWN:-true}"

# 参数与 launch 完全同源：直接调用 safety_config.py。
PARAMS=$(python3 - "$SHARE/safety_config.py" "$TAKEOFF_ENABLE" <<'PY'
import importlib.util
import sys

spec = importlib.util.spec_from_file_location('dog_safety_config', sys.argv[1])
module = importlib.util.module_from_spec(spec)
spec.loader.exec_module(module)
data = module.startup()
params = module.control_parameters(data)
lines = ['wait_for_mission:=true', 'confirm_transitions:=false',
         'enable_takeoff_getdown:=' + sys.argv[2]]
for name, value in params.items():
    rendered = str(value).lower() if isinstance(value, bool) else str(value)
    lines.append(name + ':=' + rendered)
print('\n'.join(lines))
PY
)
mapfile -t PARAM_LINES <<< "$PARAMS"
DOG_ARGS=(--ros-args)
for item in "${PARAM_LINES[@]}"; do DOG_ARGS+=(-p "$item"); done

PIDS=()

# 递归结束子进程：micromamba 包装层被 SIGINT 后不一定继续往下传，
# 这里先收集整棵进程树，避免留下孤立的 python 子进程。
kill_tree() {
    local sig="$1" pid="$2" child
    for child in $(pgrep -P "$pid" 2>/dev/null || true); do
        kill_tree "$sig" "$child"
    done
    kill -"$sig" "$pid" 2>/dev/null || true
}

cleanup() {
    trap - INT TERM
    echo "[dog_node_run] stopping children" >&2
    for pid in "${PIDS[@]}"; do kill_tree INT "$pid"; done
    for _ in $(seq 1 100); do
        alive=0
        for pid in "${PIDS[@]}"; do
            kill -0 "$pid" 2>/dev/null && alive=1
        done
        [ "$alive" -eq 0 ] && break
        sleep 0.1
    done
    for pid in "${PIDS[@]}"; do kill_tree KILL "$pid"; done
    wait 2>/dev/null || true
}

# 先挂好 trap，再启动子进程，避免启动窗口内收到停止信号时留下孤儿
trap cleanup INT TERM

"$INSTALL/lib/core_2026/dog_node" "${DOG_ARGS[@]}" &
DOG=$!
PIDS+=("$DOG")

# 无人机桥依赖 ~/web/drone_client.py；缺失时明确跳过而不是抛堆栈
if [ -f "$HOME/web/drone_client.py" ]; then
    "$INSTALL/lib/core_2026/drone_preset_bridge.py" &
    PIDS+=("$!")
else
    echo "[dog_node_run] 无人机桥跳过: 缺少 $HOME/web/drone_client.py" >&2
fi

# 交底播报播放器已并入 web_server(8088), 这里不再单独拉起,
# 否则会出现两个 briefing_player 抢同一个声卡和 /rl_briefing/play 话题。

if [ "$TAKEOFF_ENABLE" = "true" ]; then
    "$INSTALL/lib/core_2026/start_takeoff_receiver.sh" --enable-actions &
    PIDS+=("$!")
fi

echo "[dog_node_run] started pid=$$ dog_node=$DOG params=${#PARAM_LINES[@]} takeoff=$TAKEOFF_ENABLE" >&2

set +e
wait "$DOG"
STATUS=$?
set -e
echo "[dog_node_run] dog_node exited ($STATUS); stopping others" >&2
cleanup
exit "$STATUS"

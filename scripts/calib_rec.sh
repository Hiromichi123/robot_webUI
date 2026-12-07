#!/bin/bash
# 标定数据录制：start / stop 两条命令，你自己控制起止。
#
# 用法（在板上直接跑，脚本自己会调 ~/rosrun.sh 准备 ROS 环境）：
#     ~/calib_rec.sh start
#     ~/calib_rec.sh stop
#
# 三个踩过的坑，这里都绕开了：
#  1) **不能直接调 `envs/ros/bin/ros2`**：报 `AMENT_PREFIX_PATH is not set or empty` ——
#     RoboStack 的环境必须经 micromamba 才配齐。所以脚本内部统一走 `~/rosrun.sh`。
#  2) **不能裸用 `micromamba run` 起后台**：它会等自己拉起的整个进程树，后台录制一开
#     `start` 就永远不返回（实测把整条 ssh 拖到 240s 超时）。所以录制用 `setsid ... &`
#     彻底摘出去，`start` 立刻返回。
#  3) **stop 必须让 rosbag2 收到 SIGINT 才收尾**（写完 mcap 索引）；直接 kill -9 会留个
#     打不开的残缺 bag。所以 SIGINT → 等 15 秒 → 升 SIGTERM → 再升 SIGKILL。
set -u
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"

OUT="$JXG_DATA/calib_bags"
NAMEF="$JXG_DATA/calib_bags/.rec.name"
QOS="$JXG_DATA/bag_qos.yaml"
ROS="ros2"
MAX_SEC="${MAX_SEC:-300}"        # 保险：单段最长 5 分钟（忘了 stop 也不会录成几个 G）
TOPICS="/cloud_registered_body /camera/camera/color/image_rect_raw/compressed /camera/camera/color/camera_info"

ros2run() { "$JXG_SCRIPTS/rosrun.sh" "$*"; }

# ⚠️ /cloud_registered_body 是 **best_effort** 发布的(Point-LIO 用 sensor_data QoS)，
#    而 `ros2 bag record` 默认拿 **reliable** 去订 —— **静默收不到**，bag 里一条点云都没有，
#    只剩相机那两路(它们本来就是 reliable)。实测踩过。必须给按话题的 QoS 覆盖。
if [ ! -f "$QOS" ]; then
    cat > "$QOS" <<'YAML'
/cloud_registered_body:
  reliability: best_effort
  durability: volatile
  history: keep_last
  depth: 10
YAML
fi

case "${1:-}" in
start)
    if [ -f "$NAMEF" ]; then
        old=$(basename "$(cat "$NAMEF" 2>/dev/null)")
        if pgrep -f "bag reco[r]d.*$old" >/dev/null 2>&1; then
            echo "已经在录了（先 stop）：$old"
            exit 1
        fi
    fi
    if ! pgrep -f "[p]ointlio_mapping" >/dev/null; then
        echo "✗ Point-LIO 没在跑 —— 录出来不会有 /cloud_registered_body"
        exit 1
    fi
    mkdir -p "$OUT"
    bag="$OUT/bag_$(date +%m%d_%H%M%S)"
    # 用 SIGINT 收尾：rosbag2 对 SIGTERM 不响应（实测 MAX_SEC 到点后进程还活着），
    # 而 SIGINT 才会写完 mcap 索引；-k 15 兜底，防止卡死。
    setsid "$JXG_SCRIPTS/rosrun.sh" "timeout -s INT -k 15 $MAX_SEC $ROS bag record --qos-profile-overrides-path $QOS -o $bag $TOPICS" \
        >/dev/null 2>&1 < /dev/null &
    # 等它真起来（最多 8 秒），确认没被 micromamba 初始化拖死
    for _ in $(seq 1 16); do
        pgrep -f "bag reco[r]d.*$(basename "$bag")" >/dev/null 2>&1 && break
        sleep 0.5
    done
    if ! pgrep -f "bag reco[r]d.*$(basename "$bag")" >/dev/null 2>&1; then
        echo "✗ 录制进程没起来（8 秒内没看到）"
        exit 1
    fi
    # 进程在 ≠ 已经在录：micromamba + ROS 初始化要 3~4 秒，这期间数据全丢。
    # 等到 mcap 真有数据再提示「开录」，否则你以为前几秒录上了，其实没有。
    for _ in $(seq 1 40); do
        [ -n "$(find "$bag" -maxdepth 1 -name '*.mcap' -size +0c 2>/dev/null | head -1)" ] && break
        pgrep -f "bag reco[r]d.*$(basename "$bag")" >/dev/null 2>&1 || break
        sleep 0.5
    done
    if [ -z "$(find "$bag" -maxdepth 1 -name '*.mcap' -size +0c 2>/dev/null | head -1)" ]; then
        echo "✗ 进程起来了但 20 秒内没有任何数据落盘（检查 Point-LIO 是否在发 /cloud_registered_body）"
        pid=$(pgrep -f "bag reco[r]d.*$(basename "$bag")" | head -1)
        [ -n "$pid" ] && kill -INT "$pid" 2>/dev/null
        rm -f "$NAMEF"
        exit 1
    fi
    echo "$bag" > "$NAMEF"
    echo "▶ 开录：$(basename "$bag")"
    ;;

stop)
    if [ ! -f "$NAMEF" ]; then
        echo "现在没在录"
        exit 1
    fi
    bag=$(cat "$NAMEF")
    PAT="bag reco[r]d.*$(basename "$bag")"
    pid=$(pgrep -f "$PAT" | head -1)
    if [ -z "$pid" ]; then
        echo "没找到录制进程（可能已经自己结束了）"
        rm -f "$NAMEF"
        exit 1
    fi
    # ⚠️ 只 kill 一个 pid 不够：micromamba / timeout / 真正的 rosbag2 是三个进程，
    # 而且 micromamba 把 timeout 放进了**另一个进程组**（实测 pgid 各不相同），
    # 按 micromamba 的 PGID 发信号根本到不了 rosbag2。直接把匹配到的全部进程都发一遍。
    sig() { pkill -"$1" -f "$PAT" 2>/dev/null || true; }
    alive() { pgrep -f "$PAT" >/dev/null 2>&1; }
    sig INT
    for _ in $(seq 1 24); do alive || break; sleep 0.25; done
    if alive; then
        echo "  (SIGINT 没吃掉，升 SIGTERM)"
        sig TERM
        for _ in $(seq 1 20); do alive || break; sleep 0.25; done
    fi
    if alive; then
        echo "  (还没退，SIGKILL —— 这段 bag 可能是残缺的)"
        sig KILL
        sleep 1
    fi
    rm -f "$NAMEF"
    echo "■ 停录：$(basename "$bag")"
    if [ -d "$bag" ]; then
        ros2run "ros2 bag info $bag" 2>/dev/null | grep -E "^Duration|Topic:" | sed 's/^ */  /'
        echo "  体积：$(du -sh "$bag" 2>/dev/null | cut -f1)"
    fi
    echo "  —— 目前共 $(ls -d "$OUT"/bag_* 2>/dev/null | wc -l) 段 ——"
    ;;

*)
    echo "用法：$0 start | $0 stop"
    exit 1
    ;;
esac

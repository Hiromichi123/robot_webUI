#!/bin/bash
# 在大脑上跑一条 ROS 命令的包装脚本。
#
# 为什么需要它：这块板子上 `micromamba activate ros` **不生效**
# （shell hook 装好后 micromamba 成了函数，但 activate 后 CONDA_PREFIX 仍为空、
#  ros2 不在 PATH）。唯一可靠的方式是 micromamba run，但那样每条命令都要写成
#     ~/.local/bin/micromamba run -n ros bash -c 'source ~/ros2_ws/install/setup.bash && ...'
# 太啰嗦。这个脚本把它包起来。
#
# 用法（注意整个命令要用引号括起来）：
#   ~/rosrun.sh 'ros2 topic list'
#   ~/rosrun.sh 'ros2 launch livox_ros_driver2 msg_MID360_launch.py xfer_format:=1'
#
# 也支持直接给多个参数（会自动拼起来）：
#   ~/rosrun.sh ros2 topic list

export MAMBA_ROOT_PREFIX="${MAMBA_ROOT_PREFIX:-$HOME/micromamba}"

# 统一路径配置(可被同名环境变量覆盖)
_JXG_SELF_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
JXG_ENV="${JXG_ENV:-$_JXG_SELF_DIR/jxg.env}"
# shellcheck disable=SC1090
[ -r "$JXG_ENV" ] && . "$JXG_ENV"

if [ $# -eq 0 ]; then
    echo "用法: $0 'ros2 <命令>'   或   $0 ros2 <命令>" >&2
    exit 2
fi

if [ $# -eq 1 ]; then
    CMD="$1"
else
    CMD="$*"
fi

# 注意：工作区的 setup.bash 必须在 micromamba run **内部** source。
# 在外面 source 再进 micromamba，环境变量会被重置，ros2 就找不到工作区的包了。
exec "$JXG_SCRIPTS/jxg-ros-exec" bash -c \
    "source \"$JXG_INSTALL/setup.bash\" && export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp && exec $CMD"

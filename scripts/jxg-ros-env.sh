#!/bin/bash
# ============================================================
# jxg-ros-env.sh · ROS(ros/jazzy) 环境静态快照
# 由 `micromamba run -n ros env` 导出，供 jxg-ros-exec 直接 source，
# 使运行期不再依赖 micromamba（避免 libmamba proc 状态损坏导致全栈起不来）。
#
# 重新生成（安装了新包 / 改了 activate.d 之后）：
#   python3 ~/jxg-gen-ros-env.py
# ============================================================

# 安装位置不写死: 优先 MAMBA_ROOT_PREFIX/JXG_HOME, 其次 $HOME, 最后 passwd 数据库
_JXG_HOME="${JXG_HOME:-${HOME:-$(getent passwd "$(id -u)" | cut -d: -f6)}}"
_JXG_MAMBA_ROOT="${MAMBA_ROOT_PREFIX:-$_JXG_HOME/micromamba}"
_JXG_ROS_ENV="${JXG_CONDA_PREFIX:-$_JXG_MAMBA_ROOT/envs/ros}"

export AMENT_PREFIX_PATH="$_JXG_ROS_ENV"
export CONDA_DEFAULT_ENV=ros
export CONDA_PREFIX="$_JXG_ROS_ENV"
export GSETTINGS_SCHEMA_DIR="$_JXG_ROS_ENV/share/glib-2.0/schemas"
export GSETTINGS_SCHEMA_DIR_CONDA_BACKUP=''
export LD_LIBRARY_PATH="$_JXG_ROS_ENV/opt/rviz_ogre_vendor/lib"
export PATH="$_JXG_ROS_ENV/bin:$_JXG_MAMBA_ROOT/condabin:/usr/local/bin:/usr/bin:/bin:/usr/games"
export PROJ_DATA="$_JXG_ROS_ENV/share/proj"
export PROJ_NETWORK=ON
export PYTHONPATH="$_JXG_ROS_ENV/lib/python/site-packages:$_JXG_ROS_ENV/lib/python3.12/site-packages"
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_DISTRO=jazzy
export ROS_ETC_DIR="$_JXG_ROS_ENV/etc/ros"
export ROS_OS_OVERRIDE=conda:linux
export ROS_PYTHON_VERSION=3
export ROS_VERSION=2
export XML_CATALOG_FILES="file://$_JXG_ROS_ENV/etc/xml/catalog file:///etc/xml/catalog"
export _JXG_RMW_PREVIOUS=''
export _JXG_RMW_SAVED=1
export _JXG_RMW_WAS_SET=''

# 环境快照生成完成（21 个变量）

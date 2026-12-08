#!/bin/bash
set -e
source /opt/ros/jazzy/setup.bash
source "$HOME/jt16_ws/nav_install/local_setup.bash"
source "$HOME/ros2_ws/install_jt16_tracked/local_setup.bash"
exec ros2 launch "$HOME/jt16_ws/navigation_preview.launch.py"

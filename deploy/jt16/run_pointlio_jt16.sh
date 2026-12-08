#!/bin/bash
set -e
workspace="$HOME/ros2_ws"
export CONDA_PREFIX="$HOME/micromamba/envs/ros"
export PATH="$CONDA_PREFIX/bin:$PATH"
export AMENT_PREFIX_PATH="$CONDA_PREFIX${AMENT_PREFIX_PATH:+:$AMENT_PREFIX_PATH}"
source "$workspace/install/local_setup.bash"
export LD_LIBRARY_PATH="$CONDA_PREFIX/lib:$workspace/install/lib:$workspace/install/lib/aarch64-linux-gnu${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
# MUST match the rest of the stack (bridge / nav / web_server all use FastDDS).
# CycloneDDS here isolated pointlio onto lo and its odometry never reached
# stack_health, causing restart loops. Do not switch back.
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp

# Wait until lidar+IMU actually publish before starting the LIO so the IMU
# initialisation does not run on an empty stream (it used to drift to 1e5 m).
for attempt in $(seq 1 60); do
    lidar_ok=0; imu_ok=0
    timeout 3 ros2 topic echo /lidar_points --once >/dev/null 2>&1 && lidar_ok=1
    timeout 3 ros2 topic echo /jt16/imu --once >/dev/null 2>&1 && imu_ok=1
    [ "$lidar_ok" = 1 ] && [ "$imu_ok" = 1 ] && break
    sleep 2
done

exec "$workspace/install/lib/point_lio/pointlio_mapping" --ros-args --params-file "$HOME/jt16_ws/pointlio_jt16.yaml"

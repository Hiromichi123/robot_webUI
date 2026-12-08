#!/bin/bash
set -e
cd "$HOME/jt16_ws"
# Wait for the configured USB serial adapter after boot or reconnect.
serial=$(python3 - <<'CHECK'
from pathlib import Path
import yaml
config = yaml.safe_load((Path.home() / "jt16_ws/src/HesaiLidar_ROS_2.0/config/jt16_serial.yaml").read_text())
print(config["lidar"][0]["driver"]["serial_type"]["rs485_com"])
CHECK
)
for attempt in $(seq 1 40); do
    [ -c "$serial" ] && break
    sleep 1
done
[ -c "$serial" ] || { echo "JT16 serial adapter unavailable: $serial" >&2; exit 1; }
pids=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${pids[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
  # A failed health check must not wait forever for the serial driver's SIGINT.
  for attempt in 1 2 3; do
    alive=0
    for pid in "${pids[@]}"; do kill -0 "$pid" 2>/dev/null && alive=1; done
    [ "$alive" = 0 ] && break
    sleep 1
  done
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 0' INT TERM
./run_jt16.sh & pids+=("$!")
bash -c 'source /opt/ros/jazzy/setup.bash; exec /usr/bin/python3 "$HOME/jt16_ws/jt16_imu_si.py"' & pids+=("$!")


bash -c 'source /opt/ros/jazzy/setup.bash; exec /usr/bin/python3 "$HOME/jt16_ws/stack_health.py"' & pids+=("$!")
wait -n

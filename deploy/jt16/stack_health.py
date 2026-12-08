#!/usr/bin/env python3
"""Exit if SLAM stops producing fresh, finite odometry so systemd can recover."""
import math
import time
import subprocess
import json
from pathlib import Path
import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data

def valid_odometry(msg, now):
    p = msg.pose.pose.position
    q = msg.pose.pose.orientation
    stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
    values = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)
    return (all(math.isfinite(v) for v in values)
            and max(abs(p.x), abs(p.y), abs(p.z)) < 1e6
            and .9 < sum(v*v for v in (q.x, q.y, q.z, q.w)) < 1.1
            and -.1 <= now - stamp <= 2.)

def main():
    rclpy.init()
    node = rclpy.create_node("jt16_stack_health")
    started = time.monotonic()
    last_good = None
    service_was_active = False
    last_service_check = 0.
    service_active = False
    service_pid = 0
    previous_service_pid = 0

    def receive(msg):
        nonlocal last_good
        if valid_odometry(msg, node.get_clock().now().nanoseconds * 1e-9):
            last_good = time.monotonic()

    subscription = node.create_subscription(
        Odometry, "/aft_mapped_to_init", receive, qos_profile_sensor_data)
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.25)
            now = time.monotonic()
            if now-last_service_check >= 1.:
                last_service_check = now
                result = subprocess.run(['systemctl','show','jxg-jt16-slam.service','-p','ActiveState','-p','MainPID'],capture_output=True,text=True,timeout=2)
                props = dict(line.split('=',1) for line in result.stdout.splitlines() if '=' in line)
                service_active = props.get('ActiveState') == 'active'
                service_pid = int(props.get('MainPID','0'))
                if service_active and (not service_was_active or service_pid != previous_service_pid):
                    started = now
                    last_good = None
                previous_service_pid = service_pid
                service_was_active = service_active
                path = Path.home()/'.local/state/jt16-slam-health.json'
                path.parent.mkdir(parents=True,exist_ok=True)
                temporary=path.with_suffix('.tmp')
                temporary.write_text(json.dumps({'updated_at':time.time(),'slam_pid':service_pid,'active':service_active,'odom_age_s':now-last_good if last_good else None,'fresh':bool(service_active and last_good is not None and now-last_good<1.)}))
                temporary.replace(path)
            if not service_active:
                # A deliberate Web stop must remain stopped; keep raw lidar alive.
                started = now
                last_good = None
                continue
            if ((last_good is None and now-started > 45.)
                    or (last_good is not None and now-last_good > 5.)):
                node.get_logger().error("SLAM odometry invalid or stale; restarting JT16 stack")
                return 2
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0

if __name__ == "__main__":
    raise SystemExit(main())

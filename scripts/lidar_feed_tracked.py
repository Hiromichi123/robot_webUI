#!/usr/bin/env python3
"""履带车雷达馈送: 订阅 /cloud_registered_body (PointCloud2, Hesai JT16 + Point-LIO),
投影成 24 线 2D 距离, 经 TCP 9100 推给 platform_bridge。

与四足版 lidar_feed.py 的区别:
  - 数据源: /livox/lidar (livox_ros_driver2/CustomMsg) -> /cloud_registered_body (sensor_msgs/PointCloud2)
  - 本机未安装 livox_ros_driver2, 原脚本无法启动
  - 使用 body(机体系) 云而非 world 云: 车移动时 world 云会随位姿平移, 2D 扫描会漂

帧格式(一行一条 JSON, 10Hz 推送, 数据 4~5Hz 更新):
        {"ts": <秒>, "alive": true/false, "n": 24, "rays": [d0..d23]}
        索引 0 = 机体正前方向, 逆时针递增; 单位米, 上限 5m。

高度带: 以点云 z 的 3% 分位估计地面, 只保留地面以上 0.08~1.2m 的点,
避免打到地面在 2D 扫描里形成一圈假障碍。
"""
import json
import socket
import struct
import threading
import time

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py import point_cloud2

RAYS = 24
MAX_R = 5.0
MIN_R = 0.25  # 小于该半径视为机体自身遮挡, 不计入 2D 扫描
PORT = 9100
TOPIC = "/cloud_registered_body"


class LidarFeed(Node):
    def __init__(self):
        super().__init__("lidar_feed_tracked")
        self.rays = [MAX_R] * RAYS
        self.stamp = 0.0
        self.mu = threading.Lock()
        self.conns = []
        qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        self.create_subscription(PointCloud2, TOPIC, self.on_cloud, qos)
        self.create_timer(0.1, self.push)
        threading.Thread(target=self.serve, daemon=True).start()
        self.get_logger().info("lidar_feed_tracked: %s -> tcp:%d" % (TOPIC, PORT))

    def on_cloud(self, msg):
        try:
            # 只取 xyz, 跳过 ring/intensity 等字段
            arr = point_cloud2.read_points_numpy(
                msg, field_names=("x", "y", "z"), skip_nans=True
            )
            if arr is None or arr.size == 0:
                return
            arr = arr.reshape(-1, 3)
            x = arr[:, 0].astype(np.float32, copy=False)
            y = arr[:, 1].astype(np.float32, copy=False)
            z = arr[:, 2].astype(np.float32, copy=False)
            r = np.hypot(x, y)
            ok = np.isfinite(r) & (r > MIN_R) & (r < MAX_R)
            if not np.any(ok):
                return
            floor = float(np.percentile(z[ok], 3))
            band = ok & (z > floor + 0.08) & (z < floor + 1.2)
            if np.count_nonzero(band) < 30:
                band = ok
            ang = np.arctan2(y[band], x[band])
            idx = np.clip(
                np.floor(((ang + 2 * np.pi) % (2 * np.pi)) / (2 * np.pi) * RAYS).astype(np.int32),
                0, RAYS - 1,
            )
            bins = np.full(RAYS, MAX_R, dtype=np.float32)
            np.minimum.at(bins, idx, r[band].astype(np.float32))
            with self.mu:
                self.rays = [round(float(v), 2) for v in bins]
                self.stamp = time.time()
        except Exception as e:  # 单帧异常不影响后续
            self.get_logger().warn("lidar_feed 处理失败: %s" % e)

    def serve(self):
        srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        srv.bind(("0.0.0.0", PORT))
        srv.listen(4)
        while True:
            c, addr = srv.accept()
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with self.mu:
                self.conns.append(c)
            self.get_logger().info("lidar_feed 客户端接入 %s" % (addr,))
            threading.Thread(target=self.reader, args=(c,), daemon=True).start()

    def reader(self, c):
        try:
            while c.recv(256):
                pass
        except OSError:
            pass
        finally:
            with self.mu:
                if c in self.conns:
                    self.conns.remove(c)
            try:
                c.close()
            except OSError:
                pass

    def push(self):
        now = time.time()
        with self.mu:
            alive = now - self.stamp < 1.2
            line = (
                json.dumps(
                    {"ts": round(self.stamp, 3), "alive": alive, "n": RAYS, "rays": self.rays},
                    separators=(",", ":"),
                )
                + "\n"
            ).encode()
            dead = []
            for c in self.conns:
                try:
                    c.sendall(line)
                except OSError:
                    dead.append(c)
            for c in dead:
                self.conns.remove(c)
                try:
                    c.close()
                except OSError:
                    pass


def main():
    rclpy.init()
    node = LidarFeed()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

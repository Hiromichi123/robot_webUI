#!/usr/bin/env python3
"""大脑板任务中继: 导航任务收发, 走 HTTP(9101) 给平台.

点云不再由本进程中转: 现行平台直接使用 /livox/lidar_pc2 (livox_pc2 C++ 节点,
约 5 Hz PointCloud2)。旧的 CustomMsg -> 世界系点云转换、体素累积和
/cloud.bin 接口已全部移除。

接口(跨主机不依赖 DDS 互通):
  GET  /health           -> {"ok":true,"mission":{...}}
  GET  /mission/state    -> {"ts":..,"origin":{...}|null,"status":{"ts","online","data"}|null}
  POST /mission          -> 请求体为完整任务 JSON 文本, 原样发到 /dog/mission
  POST /mission_cmd      -> 请求体为 confirm / reject / abort, 发到 /dog/mission_cmd

订阅: /dog/mission_status, /navigation_origin
发布: /dog/mission, /dog/mission_cmd
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import rclpy
from rclpy.node import Node
from std_msgs.msg import String

PORT = 9101
STATUS_TIMEOUT = 1.5    # 状态超过该时长视为离线


class Relay(Node):
    def __init__(self):
        super().__init__("brain_relay")
        self.mu = threading.Lock()
        self.status_ts = 0.0
        self.status_data = None
        self.origin_ts = 0.0
        self.origin_data = None

        self.create_subscription(String, "/dog/mission_status", self.on_status, 10)
        self.create_subscription(String, "/navigation_origin", self.on_origin, 10)
        self.pub_mission = self.create_publisher(String, "/dog/mission", 10)
        self.pub_cmd = self.create_publisher(String, "/dog/mission_cmd", 10)
        self.get_logger().info(
            "brain_relay: mission HTTP:%d (point cloud relay removed)" % PORT)

    # ---------------------------------------------------------- 回调
    def on_status(self, msg):
        with self.mu:
            self.status_data = msg.data
            self.status_ts = time.time()

    def on_origin(self, msg):
        with self.mu:
            self.origin_data = msg.data
            self.origin_ts = time.time()

    # ---------------------------------------------------------- 状态
    def mission_state(self):
        now = time.time()
        with self.mu:
            st, st_ts = self.status_data, self.status_ts
            og, og_ts = self.origin_data, self.origin_ts
        status = None
        if st is not None:
            try:
                parsed = json.loads(st)
            except ValueError:
                parsed = {"raw": st}
            status = {"ts": st_ts, "age_s": round(now - st_ts, 2),
                      "online": now - st_ts < STATUS_TIMEOUT, "data": parsed}
        origin = None
        if og is not None:
            try:
                parsed = json.loads(og)
            except ValueError:
                parsed = None
            if isinstance(parsed, dict):
                origin = dict(parsed, ts=og_ts, age_s=round(now - og_ts, 2))
        return {"ts": now, "origin": origin, "status": status}

    def publish(self, text):
        msg = String()
        msg.data = text
        self.pub_mission.publish(msg)
        return time.time()

    def publish_cmd(self, text):
        msg = String()
        msg.data = text
        self.pub_cmd.publish(msg)
        return time.time()


class Handler(BaseHTTPRequestHandler):
    relay: Relay = None

    def log_message(self, fmt, *args):
        pass

    def _cors(self):
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _json(self, data, status=200):
        body = json.dumps(data, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self._cors()
        self.end_headers()
        self.wfile.write(body)

    def _text_body(self):
        length = int(self.headers.get("Content-Length") or 0)
        return self.rfile.read(length).decode("utf-8", "replace") if length else ""

    def do_OPTIONS(self):
        self.send_response(204)
        self._cors()
        self.end_headers()

    def do_GET(self):
        r = self.relay
        if self.path.startswith("/mission/state"):
            self._json(r.mission_state())
        elif self.path.startswith("/health"):
            self._json({"ok": True, "mission": r.mission_state()})
        else:
            self._json({"error": "not found"}, 404)

    def do_POST(self):
        r = self.relay
        text = self._text_body()
        if self.path.startswith("/mission_cmd"):
            cmd = text.strip()
            if cmd not in ("confirm", "reject", "abort"):
                self._json({"error": "mission_cmd 只能是 confirm/reject/abort"}, 400)
                return
            self._json({"ok": True, "cmd": cmd, "ts": r.publish_cmd(cmd)})
        elif self.path.startswith("/mission"):
            if not text.strip():
                self._json({"error": "任务 JSON 不能为空"}, 400)
                return
            try:
                plan = json.loads(text)
            except ValueError as exc:
                self._json({"error": "任务 JSON 不合法: %s" % exc}, 400)
                return
            if not isinstance(plan, dict) or "steps" not in plan:
                self._json({"error": "任务必须含 steps"}, 400)
                return
            self._json({"ok": True, "name": plan.get("name"),
                        "steps": len(plan.get("steps") or []),
                        "ts": r.publish(json.dumps(plan, ensure_ascii=False))})
        else:
            self._json({"error": "not found"}, 404)


def main():
    rclpy.init()
    node = Relay()
    Handler.relay = node

    def spin():
        try:
            rclpy.spin(node)
        except Exception:
            pass

    threading.Thread(target=spin, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
    srv.daemon_threads = True
    try:
        srv.serve_forever()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

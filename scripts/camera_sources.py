#!/usr/bin/env python3
"""Capture the chassis cameras into bounded JPEG snapshots for the Web console.

v2 采集策略（2026-12-07）
------------------------
实测结论：主控 USB 2.0 总线的等时带宽只能同时容纳 **一个** UVC 摄像头处于
STREAMON 状态，无论分辨率/帧率降到多低，第二台必然 ioctl(VIDIOC_STREAMON)
报 ENOSPC（No space left on device）。

因此不能并行采集，只能"分时独占"。旧版做法是每台每次只抓 1 帧就关闭设备，
每帧要付 ~500ms 的 UVC 协商开销，三台轮一圈 1.7s，实际每路只有 ~1fps。

v2 改成：每台相机一次独占一个时间片（默认 1.6s），期间用 `-c:v copy` 原样
输出 MJPEG 流（不做解码重编码，CPU 几乎为零），按 SOI/EOI 切分成独立帧：
  - 每帧实时推给 ROS bridge（平台 WebRTC 三路），抢到设备时就是满帧率
  - 最新一帧写成快照 jpg（网页/接口用）
然后切换到下一台。三台轮一圈 ~5s，每路等效 5~6fps 连续画面给 WebRTC，
比旧版 1fps 提升 5 倍以上，而且不再有解码/编码的 CPU 开销。
"""

import argparse
import json
import signal
import subprocess
from pathlib import Path
from threading import Event, Lock
from time import monotonic
from urllib.parse import urlsplit

# ---- ROS 上行桥（可选）：把抓到的帧顺带发布到平台 WebRTC 三路话题 ----
# usb1(左视)->infra1 / usb2(右视)->infra2 / usb3(前视)->color(compressed)
ROS_PLAN = {
    "usb1": ("mono", "/camera/camera/infra1/image_rect_raw"),
    "usb2": ("mono", "/camera/camera/infra2/image_rect_raw"),
    "usb3": ("jpeg", "/camera/camera/color/image_rect_raw/compressed"),
}


class RosBridge:
    """复用已抓好的 JPEG，发布成 ROS 话题；不额外占用 USB 带宽。"""

    def __init__(self, enabled):
        self.enabled = bool(enabled)
        self.node = None
        self.pubs = {}
        self.cv2 = None
        if not self.enabled:
            return
        try:
            import cv2
            import numpy
            import rclpy
            from rclpy.qos import (QoSProfile, ReliabilityPolicy,
                                   HistoryPolicy, DurabilityPolicy)
            from sensor_msgs.msg import Image, CompressedImage

            self.cv2 = cv2
            self.np = numpy
            self._Image = Image
            self._CompressedImage = CompressedImage

            rclpy.init()
            self.node = rclpy.create_node("jxg_camera_ros_bridge")
            qos = QoSProfile(depth=2,
                             reliability=ReliabilityPolicy.BEST_EFFORT,
                             history=HistoryPolicy.KEEP_LAST,
                             durability=DurabilityPolicy.VOLATILE)
            for slot, (mode, topic) in ROS_PLAN.items():
                cls = Image if mode == "mono" else CompressedImage
                self.pubs[slot] = (mode, self.node.create_publisher(cls, topic, qos))
            self.node.get_logger().info("ros bridge ready: " + ", ".join(ROS_PLAN))
        except Exception as exc:  # noqa: BLE001
            print(f"[ros-bridge] disabled: {exc}", flush=True)
            self.enabled = False
            self.node = None

    def publish(self, slot, jpeg_bytes):
        if not self.enabled or slot not in self.pubs:
            return
        mode, pub = self.pubs[slot]
        try:
            now = self.node.get_clock().now().to_msg()
            if mode == "jpeg":
                msg = self._CompressedImage()
                msg.header.stamp = now
                msg.header.frame_id = slot
                msg.format = "jpeg"
                msg.data = jpeg_bytes
                pub.publish(msg)
                return
            buf = self.np.frombuffer(jpeg_bytes, dtype=self.np.uint8)
            frame = self.cv2.imdecode(buf, self.cv2.IMREAD_GRAYSCALE)
            if frame is None:
                return
            msg = self._Image()
            msg.header.stamp = now
            msg.header.frame_id = slot
            msg.height, msg.width = frame.shape[0], frame.shape[1]
            msg.encoding = "mono8"
            msg.is_bigendian = 0
            msg.step = msg.width
            msg.data = frame.tobytes()
            pub.publish(msg)
        except Exception as exc:  # noqa: BLE001
            print(f"[ros-bridge] {slot} publish failed: {exc}", flush=True)

    def spin_once(self):
        if self.enabled and self.node is not None:
            try:
                import rclpy
                rclpy.spin_once(self.node, timeout_sec=0)
            except Exception:  # noqa: BLE001
                pass


def usb_identity(path):
    try:
        device = (Path("/sys/class/video4linux") / path.resolve(strict=True).name / "device").resolve(strict=True)
        parent = next(item for item in device.parents if (item / "idVendor").is_file())
        return ":".join((parent / attribute).read_text().strip()
                        for attribute in ("idVendor", "idProduct"))
    except (OSError, StopIteration):
        return None


class UsbPorts:
    def __init__(self, sources):
        self.lock = Lock()
        self.ids = {name: entry.get("usb_id") for name, entry in sources.items()
                    if entry["type"] == "usb"}
        self.paths = {name: entry.get("path") for name, entry in sources.items()
                      if entry["type"] == "usb"}

    def find(self, name):
        with self.lock:
            candidates = sorted(Path("/dev/v4l/by-path").glob("*-usb-*-video-index0"))
            for slot, preferred in self.paths.items():
                identity = self.ids[slot]
                if identity and (not preferred or usb_identity(Path(preferred)) != identity):
                    self.paths[slot] = next((str(path) for path in candidates
                                             if usb_identity(path) == identity), None)
            existing = set(filter(None, self.paths.values()))
            unassigned = (slot for slot, path in self.paths.items() if not path and not self.ids[slot])
            claimed_ids = set(filter(None, self.ids.values()))
            free = (str(path) for path in candidates if str(path) not in existing and
                    path.exists() and usb_identity(path) not in claimed_ids)
            for slot, path in zip(unassigned, free):
                self.paths[slot] = path
            raw = self.paths[name]
            return raw if raw and Path(raw).exists() else None


def write_status(directory, name, **values):
    temp = directory / f"{name}.status.tmp"
    temp.write_text(json.dumps(values, ensure_ascii=False))
    temp.replace(directory / f"{name}.json")


def iter_mjpeg_frames(stream, should_stop=None):
    """从 MJPEG 字节流里按 SOI(FFD8FF)/EOI(FFD9) 切出完整 JPEG 帧。

    用 select 做读就绪检测，避免在 .read() 上阻塞过久（每帧要凑满缓冲才返回，
    会让时间片被拖长，进而把三台轮转周期推出 2s 新鲜度阈值）。
    """
    import os
    import select
    buf = bytearray()
    fd = stream.fileno()
    idle_since = None
    while True:
        if should_stop is not None and should_stop():
            return
        ready, _, _ = select.select([fd], [], [], 0.05)
        if not ready:
            idle_since = idle_since or monotonic()
            # 连续 1.2s 没有任何新数据就放弃，交给上层切下一台
            if monotonic() - idle_since > 1.2:
                return
            continue
        idle_since = None
        chunk = os.read(fd, 262144)
        if not chunk:
            return
        buf.extend(chunk)
        while True:
            start = buf.find(b"\xff\xd8\xff")
            if start < 0:
                if len(buf) > 2:
                    del buf[:-2]
                break
            end = buf.find(b"\xff\xd9", start + 3)
            if end < 0:
                if start > 0:
                    del buf[:start]
                break
            yield bytes(buf[start:end + 2])
            del buf[:end + 2]


def stream_slot(ffmpeg, directory, name, source, target, stop,
                slice_seconds, bridge, quality, min_frames=1):
    """独占设备一段时间，把这段连续帧推给 ROS，同时刷新快照。

    硬件约束：同一时刻只能有一台 UVC 相机处于 STREAMON，第二台必然 ENOSPC。
    所以这里的 slice_seconds 是"最长占用"，而 min_frames 保证至少拿到这么多帧
    就立刻返回，把设备让给下一台 —— 三台轮转周期必须压进 2s 新鲜度阈值。
    """
    frame_path = directory / f"{name}.jpg"
    q_tmp = directory / f"{name}.jpg.tmp"

    command = [
        str(ffmpeg), "-nostdin", "-hide_banner", "-loglevel", "error",
        "-f", "v4l2", "-input_format", "mjpeg",
        "-video_size", source.get("video_size", "640x480"),
        "-framerate", str(source.get("framerate", 25)),
        "-i", str(target),
        "-an", "-sn",
        # 设备本来就输出 MJPEG，直接 copy，不解码不重编码（CPU 几乎为零）
        "-c:v", "copy", "-q:v", str(quality),
        "-f", "mjpeg", "-",
    ]
    proc = subprocess.Popen(command, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE)
    started = monotonic()
    deadline = started + slice_seconds
    count = 0
    last_frame = 0.0
    try:
        for jpeg in iter_mjpeg_frames(
                proc.stdout,
                should_stop=lambda: monotonic() >= deadline or stop.is_set()):
            now = monotonic()
            if now >= deadline or stop.is_set():
                break
            count += 1
            # 拿到足够帧数就提前交还设备，缩短轮转周期
            if count >= min_frames:
                got_enough = True
            else:
                got_enough = False
            # 快照：每 0.4s 落一次盘，避免频繁写盘
            if now - last_frame >= 0.4:
                last_frame = now
                try:
                    q_tmp.write_bytes(jpeg)
                    q_tmp.replace(frame_path)
                    write_status(directory, name, state="running",
                                 source=Path(target).name,
                                 frame_id=str(int(now * 1e9)),
                                 frame_at=int(now), bytes=len(jpeg))
                except OSError:
                    pass
            if bridge is not None:
                bridge.publish(name, jpeg)
                bridge.spin_once()
            if got_enough:
                break
    finally:
        if proc.poll() is None:
            # 直接 SIGKILL：ffmpeg 在这条路径上只做 copy，无需优雅退出，
            # 而 terminate() 会拖 1~1.5s，直接把三台轮转周期推出新鲜度阈值。
            try:
                proc.kill()
            except OSError:
                pass
            try:
                proc.wait(timeout=0.5)
            except subprocess.TimeoutExpired:
                pass
        for s in (proc.stdout, proc.stderr):
            try:
                s.close()
            except Exception:  # noqa: BLE001
                pass
    return count


def snapshot_once(ffmpeg, directory, name, source, target, quality):
    """兜底：抓单帧的旧路径（时间片模式失败时用）。"""
    frame = directory / f"{name}.jpg"
    command = [
        str(ffmpeg), "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
        "-f", "v4l2", "-input_format", "mjpeg",
        "-video_size", source["video_size"],
        "-framerate", str(source["framerate"]), "-i", str(target),
        "-frames:v", "1", "-threads", "1", "-c:v", "mjpeg", "-q:v", str(quality),
        "-f", "image2", "-update", "1", "-atomic_writing", "1", str(frame),
    ]
    result = subprocess.run(command, stdout=subprocess.DEVNULL,
                            stderr=subprocess.PIPE, timeout=4)
    if result.returncode != 0:
        raise RuntimeError(result.stderr.decode(errors="replace")[-300:])
    return frame


def run_scheduler(ffmpeg, directory, sources, stop, bridge, slice_seconds, quality):
    """串行轮转：同一时刻只有一台相机处于 STREAMON，绕开 USB 等时带宽上限。"""
    ports = UsbPorts(sources)
    usb_slots = [n for n, s in sources.items() if s["type"] == "usb"]
    # 先处理 USB（受带宽限制），网口摄像头（RTSP）带宽独立，交给后台线程
    rtsp_slots = [n for n, s in sources.items() if s["type"] != "usb"]

    stats = {n: {"frames": 0, "rounds": 0} for n in sources}

    def log(msg):
        print(f"[camera-sources] {msg}", flush=True)

    # RTSP 相机与 USB 无带宽冲突，可以并行常驻（保留原实现能力，暂时为空）
    for n in rtsp_slots:
        src = sources[n]
        url = src.get("url") or ""
        if not url or urlsplit(url).scheme != "rtsp":
            write_status(directory, n, state="unconfigured", error="尚未配置网口相机地址")

    while not stop.is_set():
        progressed = False
        for name in usb_slots:
            if stop.is_set():
                return
            source = sources[name]
            target = ports.find(name)
            if target is None:
                write_status(directory, name, state="offline",
                             error="板子未识别到这台 USB 相机")
                stop.wait(1.5)
                continue
            try:
                n = stream_slot(ffmpeg, directory, name, source, target, stop,
                                slice_seconds, bridge, quality, min_frames=2)
                if n > 0:
                    progressed = True
                    stats[name]["frames"] += n
                    stats[name]["rounds"] += 1
                else:
                    raise RuntimeError("时间片内未收到帧")
            except Exception as exc:  # noqa: BLE001
                # 时间片失败 → 退回到单帧抓取（更稳但更慢）
                try:
                    snapshot_once(ffmpeg, directory, name, source, target, quality)
                    write_status(directory, name, state="running",
                                 source=Path(target).name,
                                 frame_id=str(int(monotonic() * 1e9)))
                    progressed = True
                except Exception as exc2:  # noqa: BLE001
                    write_status(directory, name, state="offline",
                                 error=f"{exc} / {exc2}")
                    stop.wait(1.0)
        if not progressed:
            stop.wait(0.5)
        log("stats " + json.dumps(stats, ensure_ascii=False))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--ffmpeg", required=True, type=Path)
    parser.add_argument("--ros-pub", action="store_true",
                        help="把抓到的帧同时发布到 ROS 话题供平台 WebRTC 使用")
    parser.add_argument("--slice-seconds", type=float, default=0.45,
                        help="每台相机独占设备的时间片长度（秒）。"
                             "受硬件限制同一时刻只能有一台 UVC 设备 STREAMON，"
                             "必须靠缩短时间片把三台轮转周期压进 web_server 的 2s 新鲜度阈值")
    parser.add_argument("--quality", type=int, default=6,
                        help="mjpeg 质量（时间片模式仅对重编码路径生效）")
    args = parser.parse_args()

    sources = json.loads(args.config.read_text())
    args.output.mkdir(mode=0o750, parents=True, exist_ok=True)
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())

    bridge = RosBridge(enabled=args.ros_pub)
    try:
        run_scheduler(args.ffmpeg, args.output, sources, stop, bridge,
                      args.slice_seconds, args.quality)
    finally:
        if bridge.node is not None:
            try:
                bridge.node.destroy_node()
                import rclpy
                rclpy.try_shutdown()
            except Exception:  # noqa: BLE001
                pass


if __name__ == "__main__":
    main()

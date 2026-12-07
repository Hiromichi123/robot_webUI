#!/usr/bin/env python3
"""Capture the chassis cameras into bounded JPEG snapshots for the Web console."""

import argparse
import json
import signal
import subprocess
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import Event, Lock
from time import monotonic
from urllib.parse import urlsplit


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


def capture(ffmpeg, directory, name, source, ports, stop):
    frame = directory / f"{name}.jpg"
    url = source.get("url") or ""
    usb = source["type"] == "usb"
    if not usb and (not url or urlsplit(url).scheme != "rtsp"):
        frame.unlink(missing_ok=True)
        write_status(directory, name, state="unconfigured", error="尚未配置网口相机地址")
        return
    while not stop.is_set():
        target = ports.find(name) if usb else url
        label = Path(target).name if usb and target else (urlsplit(url).hostname or "")
        if target is None:
            write_status(directory, name, state="offline", error="板子未识别到这台 USB 相机")
            stop.wait(2)
            continue
        if usb:
            input_args = ["-f", "v4l2", "-video_size", source.get("video_size", "640x480")]
            if source.get("framerate"):
                input_args += ["-framerate", str(source["framerate"])]
        else:
            input_args = ["-rtsp_transport", "tcp", "-timeout", "4000000"]
        filters = "fps=5,scale=w='min(960,iw)':h=-2"
        if source.get("rotate_180", False):
            filters += ",hflip,vflip"
        command = [
            str(ffmpeg), "-nostdin", "-hide_banner", "-loglevel", "warning", "-y",
            *input_args, "-i", target, "-map", "0:v:0", "-an", "-sn",
            "-vf", filters, "-threads", "1", "-c:v", "mjpeg",
            "-q:v", "5", "-f", "image2", "-update", "1", "-atomic_writing", "1", str(frame),
        ]
        write_status(directory, name, state="connecting", source=label)
        process = subprocess.Popen(command, stdout=subprocess.DEVNULL)
        last_frame = None
        deadline = monotonic() + 9
        try:
            while not stop.wait(.18) and process.poll() is None:
                try:
                    info = frame.stat()
                except FileNotFoundError:
                    info = None
                if info is not None and info.st_mtime_ns != last_frame:
                    last_frame = info.st_mtime_ns
                    deadline = monotonic() + 4
                    write_status(directory, name, state="running", source=label,
                                 frame_id=str(last_frame), frame_at=info.st_mtime, bytes=info.st_size)
                if monotonic() >= deadline:
                    break
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()
            frame.unlink(missing_ok=True)
            frame.with_suffix(".jpg.tmp").unlink(missing_ok=True)
        write_status(directory, name, state="offline", source=label,
                     error="未收到可用视频帧，正在重连")
        stop.wait(3)



def capture_usb_snapshots(ffmpeg, directory, sources, stop):
    while not stop.is_set():
        for name, source in sources.items():
            if stop.is_set():
                return
            target = Path(source["path"])
            if not target.exists():
                write_status(directory, name, state="offline", error="USB 相机未连接")
                continue
            frame = directory / f"{name}.jpg"
            command = [
                str(ffmpeg), "-nostdin", "-hide_banner", "-loglevel", "error", "-y",
                "-f", "v4l2", "-input_format", "mjpeg", "-video_size", source["video_size"],
                "-framerate", str(source["framerate"]), "-i", str(target),
                "-frames:v", "1", "-threads", "1", "-c:v", "mjpeg", "-q:v", "5",
                "-f", "image2", "-update", "1", "-atomic_writing", "1", str(frame),
            ]
            try:
                result = subprocess.run(command, stdout=subprocess.DEVNULL,
                                        stderr=subprocess.PIPE, timeout=4)
                if result.returncode != 0:
                    raise RuntimeError(result.stderr.decode(errors="replace")[-300:])
                write_status(directory, name, state="running", source=target.name,
                             frame_id=str(frame.stat().st_mtime_ns))
            except (OSError, RuntimeError, subprocess.TimeoutExpired) as error:
                write_status(directory, name, state="offline", error=str(error))
        stop.wait(.05)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--ffmpeg", required=True, type=Path)
    args = parser.parse_args()
    sources = json.loads(args.config.read_text())
    args.output.mkdir(mode=0o750, parents=True, exist_ok=True)
    stop = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: stop.set())
    if sources and all(entry.get("snapshot_mode") for entry in sources.values()):
        capture_usb_snapshots(args.ffmpeg, args.output, sources, stop)
        return
    ports = UsbPorts(sources)
    for name in sources:
        (args.output / f"{name}.jpg").unlink(missing_ok=True)
        write_status(args.output, name, state="connecting")
    with ThreadPoolExecutor(max_workers=len(sources)) as workers:
        pending = [workers.submit(capture, args.ffmpeg, args.output, name, source, ports, stop)
                   for name, source in sources.items()]
        try:
            while not stop.wait(.5):
                for worker in pending:
                    if worker.done():
                        worker.result()
        finally:
            stop.set()


if __name__ == "__main__":
    main()

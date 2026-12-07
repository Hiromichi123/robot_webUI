#!/usr/bin/env python3
"""Publish fresh chassis USB video and microphone to a configured WHIP receiver."""
import argparse
import json
import os
import subprocess
from pathlib import Path
from tempfile import TemporaryFile
from time import monotonic, sleep, time
from urllib.parse import urlsplit

ROOT = Path(__file__).resolve().parents[1]
FFMPEG = Path.home() / "micromamba/envs/ros/bin/ffmpeg"
SOURCE = ROOT / "web/camera-live" / "usb1"


def latest():
    try:
        status = json.loads(SOURCE.with_suffix(".json").read_text())
        age = time() - status["frame_at"]
        if status["state"] != "running" or not 0 <= age < 2.0:
            return None
        image = SOURCE.with_suffix(".jpg").read_bytes()
        if image.startswith(b"\xff\xd8") and image.endswith(b"\xff\xd9"):
            return status["frame_id"], image
    except (OSError, ValueError, KeyError):
        pass
    return None


def main():
    cli = argparse.ArgumentParser(description=__doc__)
    cli.add_argument("--check", action="store_true", help="encode and decode 12 local frames")
    args = cli.parse_args()
    microphone = os.environ.get("JXG_WHIP_MIC", "plughw:CARD=CAMERA,DEV=0")
    encode = [
        str(FFMPEG), "-nostdin", "-hide_banner", "-loglevel", "error",
        "-thread_queue_size", "32", "-probesize", "32", "-analyzeduration", "0",
        "-f", "image2pipe", "-framerate", "5", "-c:v", "mjpeg", "-i", "pipe:0",
        "-thread_queue_size", "64", "-f", "alsa", "-ac", "1", "-sample_rate", "48000", "-i", microphone,
        "-map", "0:v:0", "-map", "1:a:0",
        "-vf", "format=yuv420p", "-c:v", "libx264", "-preset", "ultrafast",
        "-tune", "zerolatency", "-profile:v", "baseline", "-bf", "0", "-g", "10",
        "-threads", "2", "-c:a", "libopus", "-b:a", "32k", "-shortest",
    ]
    if args.check:
        output = ["-f", "matroska", "pipe:1"]
    else:
        url = os.environ.get("JXG_WHIP_URL", "")
        parts = urlsplit(url)
        if parts.scheme != "https" or not parts.hostname or parts.username or parts.password:
            raise SystemExit("Configure an HTTPS WHIP URL in ~/.config/jxg-cloud-camera.env")
        auth = os.environ.get("JXG_WHIP_TOKEN", "")
        output = ["-f", "whip", "-handshake_timeout", "8000", "-timeout", "8s"]
        if auth:
            output += ["-authorization", auth]
        output.append(url)

    deadline = monotonic() + 12
    frame_id = None
    frames = 0
    with TemporaryFile() as test_video, subprocess.Popen(
        encode + output, stdin=subprocess.PIPE,
        stdout=test_video if args.check else subprocess.DEVNULL,
    ) as sender:
        try:
            while (not args.check or frames < 12) and sender.poll() is None:
                if monotonic() >= deadline:
                    raise SystemExit("Cloud camera source has no fresh frames")
                capture = latest()
                if capture is not None and capture[0] != frame_id:
                    frame_id, image = capture
                    sender.stdin.write(image)
                    sender.stdin.flush()
                    frames += 1
                    deadline = monotonic() + 4
                sleep(.10)
            if not args.check:
                raise SystemExit("WHIP session ended")
            sender.stdin.close()
            sender.stdin = None
            sender.wait(timeout=8)
            test_video.seek(0)
            video = test_video.read()
            if sender.returncode or frames != 12:
                raise SystemExit(f"H.264 encode failed ({frames} frames)")
        finally:
            if sender.poll() is None:
                sender.kill()
    decoded = subprocess.run(
        [str(FFMPEG), "-nostdin", "-v", "error", "-progress", "pipe:1",
         "-f", "matroska", "-i", "pipe:0", "-map", "0:v:0", "-map", "0:a:0", "-f", "null", "-"],
        input=video, capture_output=True, timeout=8, check=True,
    )
    sizes = [int(line.split(b"=")[1]) for line in decoded.stdout.splitlines() if line.startswith(b"frame=")]
    if not sizes or sizes[-1] != frames:
        raise SystemExit("H.264 output did not decode to 12 frames")
    import io
    streams = subprocess.run(
        [str(FFMPEG.with_name("ffprobe")), "-v", "error", "-count_frames",
         "-show_entries", "stream=codec_name,codec_type,nb_read_frames", "-of", "json", "-i", "pipe:0"],
        input=video, capture_output=True, timeout=8, check=True,
    )
    audio = next(item for item in json.load(io.BytesIO(streams.stdout))["streams"] if item["codec_type"]=="audio")
    assert audio["codec_name"]=="opus" and int(audio["nb_read_frames"])>0, audio
    print(f"Verified {frames} live USB H.264 frames and {audio['nb_read_frames']} Opus audio frames")


if __name__ == "__main__":
    main()

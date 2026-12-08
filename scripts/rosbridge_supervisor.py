#!/usr/bin/python3
"""Restart ROS bridge when a callback worker dies but the HTTP process survives."""
import os
import signal
import subprocess
import sys

command = ['/bin/bash', '-lc', 'source /opt/ros/jazzy/setup.bash && exec ros2 launch rosbridge_server rosbridge_websocket_launch.xml port:=9090 address:=0.0.0.0']
child = subprocess.Popen(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                         text=True, bufsize=1, start_new_session=True)
def stop(*_):
    if child.poll() is None:
        try: os.killpg(child.pid, signal.SIGTERM)
        except ProcessLookupError: pass
        try: child.wait(timeout=5)
        except subprocess.TimeoutExpired:
            try: os.killpg(child.pid, signal.SIGKILL)
            except ProcessLookupError: pass
            child.wait()
try:
    for line in child.stdout:
        sys.stdout.write(line); sys.stdout.flush()
        if 'Exception in thread ' in line or 'Fatal Python error:' in line:
            print('[supervisor] ROS bridge worker failed; restarting service', flush=True)
            stop()
            sys.exit(1)
    sys.exit(child.wait() or 1)
finally:
    stop()

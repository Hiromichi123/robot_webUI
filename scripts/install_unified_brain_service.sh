#!/bin/bash
# Install the unified entry without replacing the existing brain lifecycle backend.
set -eu
ROOT=$(cd "$(dirname "$0")/.." && pwd)
if [ "$(id -u)" != 0 ]; then
    exec sudo /bin/bash "$0" "$@"
fi
[ -f "$ROOT/scripts/web_env.conf" ]
[ -x "$ROOT/bin/web_server" ]
[ -f "$ROOT/deploy/jxg-unified-web.service" ]
if systemctl is-active --quiet jxg-unified-web; then
    echo 'jxg-unified-web already running; no automatic restart.'
    exit 0
fi
# Only stop the manually launched instance owned by this migration, never ROS/SLAM.
if [ -f "$ROOT/unified-launch.pid" ]; then
    python3 - "$ROOT" <<'PY'
import os, signal, sys, pathlib, time
root = pathlib.Path(sys.argv[1])
pid = int((root / 'unified-launch.pid').read_text())
proc = pathlib.Path('/proc') / str(pid)
if proc.exists():
    group = os.getpgid(pid)
    expected = str(root / 'bin/web_server')
    matches = []
    for entry in pathlib.Path('/proc').iterdir():
        if not entry.name.isdigit(): continue
        try:
            if os.getpgid(int(entry.name)) == group and str((entry / 'exe').resolve()) == expected:
                matches.append(int(entry.name))
        except (FileNotFoundError, ProcessLookupError, PermissionError): pass
    if not matches or group != pid:
        raise SystemExit('Manual PID ownership not verified; refusing to stop it.')
    os.killpg(group, signal.SIGTERM)
    deadline = time.monotonic() + 15
    while time.monotonic() < deadline:
        if not any(pathlib.Path('/proc', str(p)).exists() for p in matches): break
        time.sleep(.2)
    else: raise SystemExit('Manual web process still running; installation halted.')
PY
fi
install -m 0644 "$ROOT/deploy/jxg-unified-web.service" /etc/systemd/system/jxg-unified-web.service
systemctl daemon-reload
systemctl enable --now jxg-unified-web.service
systemctl --no-pager status jxg-unified-web.service

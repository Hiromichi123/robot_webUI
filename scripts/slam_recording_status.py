"""Atomic recorder status; process identity agrees with the web controller."""
import json
import os
from pathlib import Path


def process_identity():
    pid = os.getpid()
    fields = Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()
    return {'pid': pid, 'ticks': fields[19],
            'boot': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}


def atomic_status(target, value):
    path = Path(target)
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(value, ensure_ascii=False))
    temp.replace(path)

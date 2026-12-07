#!/usr/bin/env python3
"""在 137 上生成静态 ROS 环境快照 jxg-ros-env.sh（由 micromamba run -n ros env 导出）。"""
import os
import shlex
import subprocess
import sys

HOME = os.path.expanduser("~")
MAMBA = os.path.join(HOME, ".local", "bin", "micromamba")
OUT = os.path.join(HOME, "jxg-web-server", "scripts", "jxg-ros-env.sh")

# 这些变量随会话/进程变化，固化进去没有意义甚至有害
SKIP = {
    "PWD", "OLDPWD", "SHLVL", "_", "PS1", "PS2", "PS4", "HISTSIZE", "HISTFILE",
    "TERM", "SSH_CLIENT", "SSH_CONNECTION", "SSH_TTY", "MAIL", "MAILCHECK",
    "XDG_SESSION_ID", "XDG_RUNTIME_DIR", "DBUS_SESSION_BUS_ADDRESS",
    "NOTIFY_SOCKET", "INVOCATION_ID", "JOURNAL_STREAM", "SYSTEMD_EXEC_PID",
    "MAMBA_ROOT_PREFIX", "MAMBA_EXE", "CONDA_SHLVL", "CONDA_PROMPT_MODIFIER",
    "LESSOPEN", "LS_COLORS", "container", "LANG", "LC_ALL",
}


def main() -> int:
    env = dict(os.environ)
    env.setdefault("MAMBA_ROOT_PREFIX", os.path.join(HOME, "micromamba"))
    proc = subprocess.run([MAMBA, "run", "-n", "ros", "env", "-0"],
                          capture_output=True, env=env, check=False)
    if proc.returncode != 0:
        sys.stderr.write(proc.stderr.decode("utf-8", "replace"))
        return 1

    activated = {}
    for item in proc.stdout.split(b"\0"):
        if not item or b"=" not in item:
            continue
        k, v = item.split(b"=", 1)
        activated[k.decode()] = v.decode("utf-8", "replace")

    base = dict(os.environ)
    lines = [
        "#!/bin/bash",
        "# ============================================================",
        "# jxg-ros-env.sh · ROS(ros/jazzy) 环境静态快照",
        "# 由 `micromamba run -n ros env` 导出，供 jxg-ros-exec 直接 source，",
        "# 使运行期不再依赖 micromamba（避免 libmamba proc 状态损坏导致全栈起不来）。",
        "#",
        "# 重新生成（安装了新包 / 改了 activate.d 之后）：",
        "#   python3 ~/jxg-gen-ros-env.py",
        "# ============================================================",
        "",
    ]
    changed = 0
    for k in sorted(activated):
        if k in SKIP:
            continue
        v = activated[k]
        if base.get(k) == v:
            continue
        lines.append("export {}={}".format(k, shlex.quote(v)))
        changed += 1
    lines.append("")
    lines.append("# 环境快照生成完成（%d 个变量）" % changed)

    with open(OUT, "w", encoding="utf-8") as fh:
        fh.write("\n".join(lines) + "\n")
    os.chmod(OUT, 0o644)
    print("written {} ({} vars)".format(OUT, changed))
    print("\n".join(lines[:40]))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

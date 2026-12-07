#!/bin/bash
# jxg-unified-web 的 ExecStop：只停 web_server 主进程，保留它启动的 SLAM 子进程。
#
# 背景：unit 使用 KillMode=process 时 systemd 只对主 PID（micromamba 包装器）
# 发 SIGTERM，真正监听 8088 的 web_server 子进程会成为孤儿并继续占端口。
# 这里显式给 web_server 发 SIGTERM，等它退出（最多 10s）再 SIGKILL，
# 不匹配 pointlio 等 SLAM 进程。
pkill -TERM -f '[/]bin/web_server' 2>/dev/null || true
for _ in $(seq 1 100); do
    pgrep -f '[/]bin/web_server' >/dev/null || exit 0
    sleep 0.1
done
pkill -KILL -f '[/]bin/web_server' 2>/dev/null || true
exit 0

#!/bin/bash
# 安装独立 Web 上位机服务 jxg-web(仅 web,不含 rl-real-jxg 主程序)。
#
# 完成动作:
#   - 检查 root 与 systemd;
#   - 检查 bin/web_server 是否已编译;
#   - 停止旧的 jxg-web / 手动启动的 web_server;
#   - 安装 deploy/jxg-web.service -> /etc/systemd/system/;
#   - daemon-reload + enable --now;
#   - 打印服务状态与 web_env.conf 修改方法。
#
# 用法(需 root):
#   sudo bash scripts/install_web_service.sh
set -u

SCRIPT_DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" && pwd )"
REPO_ROOT="$( cd "${SCRIPT_DIR}/.." && pwd )"

SVC="jxg-web"
BIN="${REPO_ROOT}/bin/web_server"
UNIT_SRC="${REPO_ROOT}/deploy/jxg-web.service"
UNIT_DST="/etc/systemd/system/${SVC}.service"
ENV_FILE="${REPO_ROOT}/scripts/web_env.conf"

log()  { echo "[install] $*"; }
warn() { echo "[install] WARN: $*" >&2; }
die()  { echo "[install] ERROR: $*" >&2; exit 1; }

# ── 1. 环境检查 ─────────────────────────────────────────────────
[ "$(id -u)" = "0" ] || die "需要 root 权限,请用: sudo bash $0"
command -v systemctl >/dev/null || die "系统未使用 systemd,无法安装服务"
[ -f "$UNIT_SRC" ] || die "找不到 unit 模板: $UNIT_SRC"
[ -x "$BIN" ] || die "web_server 不存在或不可执行: $BIN
        请先编译: source /opt/ros/\${ROS_DISTRO:-lyrical}/setup.bash && \
        cmake -S \"$REPO_ROOT\" -B \"$REPO_ROOT/build\" -DCMAKE_BUILD_TYPE=Release && \
        cmake --build \"$REPO_ROOT/build\" -j1"

# ── 2. 停止旧实例(服务 + 手动启动的同名进程) ──────────────────
if systemctl is-active --quiet "$SVC" 2>/dev/null; then
    log "停止已安装的旧服务 $SVC ..."
    systemctl stop "$SVC"
fi
pids="$(pgrep -x web_server 2>/dev/null || true)"
if [ -n "$pids" ]; then
    log "发现手动启动的 web_server 实例: $(echo $pids | tr '\n' ' '),发送 SIGTERM ..."
    for p in $pids; do kill -TERM "$p" 2>/dev/null || true; done
    for _ in $(seq 1 10); do
        pgrep -x web_server >/dev/null 2>&1 || { log "web_server 已退出"; break; }
        sleep 1
    done
    pids="$(pgrep -x web_server 2>/dev/null || true)"
    [ -n "$pids" ] && { warn "web_server 未退出,SIGKILL"; for p in $pids; do kill -KILL "$p" 2>/dev/null || true; done; sleep 2; }
fi

# ── 3. 安装 unit ────────────────────────────────────────────────
log "安装 $SVC: $UNIT_SRC -> $UNIT_DST"
install -m 0644 "$UNIT_SRC" "$UNIT_DST" || die "写入 $UNIT_DST 失败(期望 REPO_ROOT=$REPO_ROOT)"

# ── 4. 启用并启动 ───────────────────────────────────────────────
log "systemctl daemon-reload"
systemctl daemon-reload
systemctl reset-failed "$SVC" 2>/dev/null || true
log "启用并启动 $SVC"
systemctl enable --now "$SVC" || die "启动失败,请查看: journalctl -u $SVC -n 50"

sleep 2
PID="$(pgrep -x web_server | head -1 || true)"
echo "--------------------------------------------------------------------------------"
log "服务状态: $(systemctl is-active "$SVC" 2>/dev/null || echo unknown)   PID=${PID:-无}"
systemctl status "$SVC" --no-pager -l 2>/dev/null | sed -n '1,8p'
echo "--------------------------------------------------------------------------------"
echo "环境变量文件: $ENV_FILE"
echo "  修改后执行: sudo systemctl restart $SVC"
echo "  常用变量:   JXG_WEB_PORT(默认 8088) / WEB_ADMIN_TOKEN"
echo "              JXG_BRIDGE_HOST / JXG_BRIDGE_PORT / JXG_BRIDGE_SN / JXG_BRIDGE_ENABLE=0"
echo "  查看日志:   journalctl -u $SVC -n 100 -f"
echo "  版本自检:   curl -s http://127.0.0.1:${JXG_WEB_PORT:-8088}/api/version"

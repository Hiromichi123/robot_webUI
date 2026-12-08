#!/usr/bin/env python3
import time
"""web_server 的领域逻辑辅助进程(Unix socket, 不监听 TCP)。

web_server(C++) 负责 HTTP 入口与进程生命周期；本进程只承载三类必须复用
现有 Python 实现的领域逻辑：
    /api/mission/schedules   定时任务存储 + 每秒派发
    /api/avoidance/config    避障配置(读取 ros2_ws 里 core_2026 的 safety_config)
    /api/helmet/*            头盔检测模型注册表与推理 worker 生命周期

由 web_server 启动/监护，socket 默认 ~/.local/state/jxg-web/domain.sock。
"""
import json
import subprocess
import threading
import os
import socket
import socketserver
import sys
from http.server import BaseHTTPRequestHandler
from pathlib import Path
from urllib.parse import parse_qs, urlparse

sys.path.insert(0, str(Path(__file__).resolve().parent))

from mission_scheduler import Scheduler
from helmet_inference import HelmetInference
from avoidance_config import module as avoidance_module

_SLAM_CONTROL_LOCK = threading.Lock()
_CHASSIS_MODE_LOCK = threading.Lock()
_SCHEDULES = Scheduler()
_HELMET = HelmetInference()
_HELMET_LOCK = __import__('threading').RLock()


class Handler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.0'
    server_version = 'jxg-domain/1.0'

    def log_message(self, fmt, *args):
        sys.stderr.write('[domain] ' + (fmt % args) + '\n')
        sys.stderr.flush()

    # ── 工具 ──────────────────────────────────────────────
    def _json(self, obj, code=200):
        body = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(body)

    def _err(self, code, msg):
        self._json({'ok': False, 'error': msg}, code)

    def _body(self, limit=262144):
        try:
            length = int(self.headers.get('Content-Length') or 0)
        except ValueError:
            length = 0
        if length < 0 or length > limit:
            raise ValueError('请求体长度无效')
        return self.rfile.read(length) if length else b''

    def _origin_ok(self):
        origin = self.headers.get('Origin')
        host = self.headers.get('Host')
        if not origin:
            return True
        o = urlparse(origin)
        return o.netloc == host and o.path in ('', '/') and not o.query and not o.fragment

    # ── 路由 ──────────────────────────────────────────────
    def do_GET(self):
        path = urlparse(self.path).path
        if path == '/api/slam/control':
            return self._slam_control(False)
        if path == '/api/chassis/mode':
            return self._chassis_mode(False)
        if path == '/api/mission/schedules':
            try:
                return self._json(_SCHEDULES.list())
            except Exception as exc:  # noqa: BLE001
                return self._err(500, str(exc))
        if path == '/api/avoidance/config':
            return self._avoidance(False)
        if path == '/api/helmet/models':
            return self._json({'ok': True, 'models': _HELMET.models()})
        if path == '/api/helmet/state':
            return self._json({'ok': True, **_HELMET.state()})
        if path == '/api/helmet/frame':
            return self._helmet_frame()
        return self._err(404, '不支持的路径')

    def do_POST(self):
        path = urlparse(self.path).path
        if path == '/api/slam/control':
            return self._slam_control(True)
        if path == '/api/chassis/mode':
            return self._chassis_mode(True)
        if path == '/api/mission/schedules':
            try:
                body = json.loads(self._body(131072) or b'{}')
                return self._json(_SCHEDULES.save(body))
            except (ValueError, TypeError) as exc:
                return self._err(400, str(exc))
            except OSError as exc:
                return self._err(500, '保存定时失败：' + str(exc))
        if path == '/api/avoidance/config':
            return self._avoidance(True)
        if path == '/internal/prepare':
            return self._prepare()
        if path.startswith('/api/helmet/'):
            return self._helmet_command()
        return self._err(404, '不支持的路径')

    def do_DELETE(self):
        path = urlparse(self.path).path
        if path == '/api/mission/schedules':
            qs = parse_qs(urlparse(self.path).query)
            name = (qs.get('name') or [''])[0]
            try:
                return self._json(_SCHEDULES.disable(name, remove=qs.get('remove') == ['1']))
            except (ValueError, TypeError) as exc:
                return self._err(400, str(exc))
            except OSError as exc:
                return self._err(500, '保存定时失败：' + str(exc))
        return self._err(404, '不支持的路径')

    def _slam_control(self, write):
        if write:
            if not self._origin_ok():
                return self._err(403, 'SLAM 控制只接受同源请求')
            if self.headers.get_content_type() != 'application/json':
                return self._err(415, '必须使用 application/json')
            try:
                body=json.loads(self._body(1024))
            except (ValueError,TypeError):
                return self._err(400, '请求格式无效')
            if not isinstance(body,dict) or set(body)!={'action'} or body['action'] not in ('start','stop','restart'):
                return self._err(400, 'action 必须是 start、stop 或 restart')
            action=body['action']
        else:
            action='status'
        if write and not _SLAM_CONTROL_LOCK.acquire(blocking=False):
            return self._err(409, '正在切换 SLAM 状态')
        try:
            command=['/usr/local/lib/jxg/slam_control.py',action]
            if write: command=['/usr/bin/sudo','-n',*command]
            result=subprocess.run(command,capture_output=True,text=True,timeout=45 if write else 5)
            if result.returncode:
                sys.stderr.write('[slam-control] '+result.stderr[-2000:])
                return self._err(503, 'SLAM 控制未确认，请检查服务状态；录制中请先结束并保存')
            return self._json(json.loads(result.stdout.strip().splitlines()[-1]))
        except (subprocess.TimeoutExpired, ValueError, OSError) as exc:
            return self._err(503, 'SLAM 控制未确认: '+str(exc))
        finally:
            if write: _SLAM_CONTROL_LOCK.release()

    def _chassis_mode(self, write):
        if not write:
            try:
                import yaml
                cfg = yaml.safe_load(Path('/home/jinjiao/ros2_ws/install/share/tracked_base_bridge/config/tracked_base.yaml').read_text())
                params = cfg['/tracked_base/tracked_base_bridge']['ros__parameters']
                return self._json({'ok': True, 'mode': params['input_source']})
            except (OSError, ValueError, KeyError) as exc:
                return self._err(503, str(exc))
        if not self._origin_ok():
            return self._err(403, '控制模式切换只接受同源请求')
        if self.headers.get_content_type() != 'application/json':
            return self._err(415, '必须使用 application/json')
        try:
            body = json.loads(self._body(1024))
        except (ValueError, TypeError):
            return self._err(400, '请求格式无效')
        if not isinstance(body, dict) or set(body) != {'mode'} or body['mode'] not in ('manual', 'navigation'):
            return self._err(400, 'mode 必须为 manual 或 navigation')
        if not _CHASSIS_MODE_LOCK.acquire(blocking=False):
            return self._err(409, '正在切换底盘控制模式')
        try:
            result = subprocess.run(['/usr/bin/sudo', '-n', '/usr/local/lib/jxg/chassis_mode.py', body['mode']],
                                    capture_output=True, text=True, timeout=30)
            if result.returncode:
                sys.stderr.write('[chassis-mode] '+result.stderr[-2000:])
                return self._err(503, '切换未确认，底盘保持停车；请检查服务状态')
            return self._json(json.loads(result.stdout.strip().splitlines()[-1]))
        except (subprocess.TimeoutExpired, ValueError, OSError) as exc:
            return self._err(503, '切换未确认，请检查底盘状态: '+str(exc))
        finally:
            _CHASSIS_MODE_LOCK.release()

    # ── 避障 ──────────────────────────────────────────────
    def _avoidance(self, write):
        try:
            config = avoidance_module()
        except (OSError, RuntimeError, ImportError) as exc:
            return self._err(503, '避障配置模块不可用: ' + str(exc))
        try:
            if not write:
                return self._json(config.response())
            if not self._origin_ok():
                return self._err(403, '避障配置只接受同源写入')
            if self.headers.get_content_type() != 'application/json':
                return self._err(415, '必须使用 application/json')
            body = config.strict_json(self._body(16384))
            if isinstance(body,dict) and set(body)=={'action','expected_revision'} and body['action']=='apply':
                if getattr(config,'SCHEMA_VERSION',None)!=3 or not hasattr(config,'launch_config'):
                    return self._err(400,'此链路不支持应用 JT16 配置')
                if body['expected_revision']!=config.load()['revision']:
                    return self._err(409,'配置已变化，请重新读取')
                result=subprocess.run(['/usr/bin/sudo','-n','/usr/local/lib/jxg/slam_control.py','apply-navigation'],
                                      capture_output=True,text=True,timeout=45)
                if result.returncode:
                    sys.stderr.write('[avoidance-apply] '+result.stderr[-2000:])
                    return self._err(503,'应用未确认，请重新读取运行状态')
                for _ in range(30):
                    applied=config.response()
                    if applied.get('runtime',{} ) and applied['runtime']['revision']==applied['revision']:break
                    time.sleep(.1)
                return self._json(applied)
            if not isinstance(body, dict) or set(body) != {'config', 'expected_revision'}:
                return self._err(400, '请求必须包含 config 和 expected_revision')
            return self._json(config.save(body['config'], body['expected_revision']))
        except config.ConflictError as exc:
            return self._err(409, str(exc))
        except (ValueError, TypeError) as exc:
            return self._err(400, str(exc))
        except (OSError,subprocess.SubprocessError) as exc:
            return self._err(500, str(exc))

    def _prepare(self):
        """冻结一份避障启动快照(dog 链路启动前调用)。"""
        qs = parse_qs(urlparse(self.path).query)
        key = (qs.get('key') or ['dog'])[0]
        try:
            config = avoidance_module()
            directory = Path.home() / 'logs' / 'safety-snapshots'
            directory.mkdir(parents=True, exist_ok=True)
            snapshot, _ = config.freeze(directory)
            return self._json({'ok': True, 'key': key, 'snapshot': str(snapshot)})
        except Exception as exc:  # noqa: BLE001
            return self._err(409, '避障启动配置: ' + str(exc))

    # ── 头盔 ──────────────────────────────────────────────
    def _helmet_command(self):
        try:
            if not self._origin_ok():
                return self._err(403, '不允许跨站模型控制')
            body = json.loads(self._body(1024) or b'{}')
            if not isinstance(body, dict):
                raise ValueError('模型参数无效')
            action = urlparse(self.path).path.removeprefix('/api/helmet/')
            with _HELMET_LOCK:
                if action == 'settings':
                    if set(body) != {'confidence'}:
                        return self._err(400, '置信度参数无效')
                    return self._json({'ok': True, **_HELMET.settings(body['confidence'])})
                if set(body) - {'model_id'}:
                    return self._err(400, '模型参数无效')
                model_id = body.get('model_id')
                if model_id is not None and not isinstance(model_id, str):
                    return self._err(400, 'model_id 必须是字符串')
                return self._json({'ok': True, **_HELMET.command(action, model_id)})
        except (ValueError, TypeError) as exc:
            return self._err(409, str(exc))
        except OSError as exc:
            return self._err(500, str(exc))

    def _helmet_frame(self):
        try:
            with _HELMET_LOCK:
                data, state = _HELMET.frame()
            self.send_response(200)
            self.send_header('Content-Type', 'image/jpeg')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Helmet-Generation', str(state.get('generation', '')))
            self.send_header('X-Helmet-Frame', str(state.get('frame_id', '')))
            self.send_header('Connection', 'close')
            self.end_headers()
            self.wfile.write(data)
        except (ValueError, OSError) as exc:
            return self._err(409, str(exc))


class UnixHTTPServer(socketserver.ThreadingMixIn, socketserver.UnixStreamServer):
    daemon_threads = True
    allow_reuse_address = True

    def get_request(self):
        request, _ = super().get_request()
        return request, ('unix', 0)


def main():
    path = Path(os.environ.get('JXG_DOMAIN_SOCK',
                               str(Path.home() / '.local/state/jxg-web/domain.sock')))
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        path.unlink()
    except FileNotFoundError:
        pass
    _SCHEDULES.start()
    server = UnixHTTPServer(str(path), Handler)
    os.chmod(path, 0o600)
    print('[domain] listening on', path, flush=True)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        try:
            path.unlink()
        except FileNotFoundError:
            pass


if __name__ == '__main__':
    main()

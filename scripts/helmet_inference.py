"""Local-only model registry and owned worker lifecycle; no robot control."""
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time
import uuid
from contextlib import contextmanager


def read_json(path):
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except (OSError, ValueError):
        return {}


def atomic_json(path, data):
    path = Path(path)
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(data, ensure_ascii=False), encoding='utf-8')
    os.replace(temp, path)


def confidence_value(value):
    if type(value) not in (int, float) or not math.isfinite(value) or not .01 <= value <= .99:
        raise ValueError('置信度阈值必须是1%到99%之间的数值')
    return float(value)


def read_confidence(path):
    try:
        return confidence_value(read_json(path).get('confidence', .4))
    except ValueError:
        return .4


def identity(pid):
    try:
        fields = (Path('/proc') / str(int(pid)) / 'stat').read_text().rsplit(')', 1)[1].split()
        if fields[0] == 'Z':
            return None
        return {'pid': int(pid), 'ticks': fields[19],
                'boot': Path('/proc/sys/kernel/random/boot_id').read_text().strip()}
    except (OSError, ValueError, TypeError, IndexError):
        return None


class HelmetInference:
    def __init__(self, home=None):
        self.home = Path(home or Path.home())
        self.base = self.home / '.local/share/jxg-helmet'
        self.directory = self.home / '.local/state/jxg-helmet'
        self.directory.mkdir(parents=True, exist_ok=True)
        self.meta_path = self.directory / 'controller.json'
        self.script = Path(__file__).with_name('helmet_worker.py')
        self.lock = threading.RLock()
        self.children = []

    @contextmanager
    def locked(self):
        with self.lock, (self.directory / 'controller.lock').open('a') as file:
            fcntl.flock(file, fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(file, fcntl.LOCK_UN)

    def models(self):
        return read_json(self.base / 'registry.json').get('models', [])

    def model(self, model_id):
        for model in self.models():
            if model.get('id') == model_id:
                return model
        raise ValueError('未知模型配置，请刷新模型列表')

    def owns(self, meta):
        ident = meta.get('identity')
        if not ident or identity(ident['pid']) != ident:
            return False
        try:
            argv = (Path('/proc') / str(ident['pid']) / 'cmdline').read_bytes().decode().split('\0')
            return str(self.script) in argv and meta['generation'] in argv
        except (OSError, UnicodeError):
            return False

    def _state(self):
        self.children = [p for p in self.children if p.poll() is None]
        meta = read_json(self.meta_path)
        result = {'state': 'stopped', 'model_id': meta.get('model_id', 'ppe-nano-320'),
                  'generation': meta.get('generation'), 'frame_available': False,
                  'confidence': read_confidence(self.directory / 'settings.json')}
        if not meta.get('running'):
            return result
        if not self.owns(meta):
            failed = read_json(self.directory / meta['generation'] / 'status.json')
            return {**result, 'state': 'failed', 'error': failed.get('error', '推理进程已退出，查看日志后重启'),
                    'log_path': meta.get('log_path')}
        status = read_json(self.directory / meta['generation'] / 'status.json')
        result.update(status)
        result['model_id'] = meta['model_id']
        result['generation'] = meta['generation']
        age = max(0, time.time() - status['frame_at']) if status.get('frame_at') else None
        result['frame_age_s'] = age
        result['frame_available'] = status.get('state') == 'running' and age is not None and age < 3
        if status.get('state') == 'running' and not result['frame_available']:
            result['state'] = 'waiting_camera'
        if not status:
            result['state'] = 'loading'
        result['log_path'] = meta.get('log_path')
        return result

    def settings(self, confidence):
        value = confidence_value(confidence)
        with self.locked():
            atomic_json(self.directory / 'settings.json', {'confidence': value})
            return self._state()

    def state(self):
        with self.locked():
            return self._state()

    def _stop(self):
        meta = read_json(self.meta_path)
        if meta.get('running') and self.owns(meta):
            try:
                fd = os.pidfd_open(meta['identity']['pid'])
            except ProcessLookupError:
                meta['running'] = False
                atomic_json(self.meta_path, meta)
                return
            try:
                if not self.owns(meta):
                    raise ValueError('进程身份变化，拒绝停止')
                signal.pidfd_send_signal(fd, signal.SIGTERM)
                end = time.monotonic() + 6
                while self.owns(meta) and time.monotonic() < end:
                    time.sleep(.1)
                if self.owns(meta):
                    signal.pidfd_send_signal(fd, signal.SIGKILL)
                    end = time.monotonic() + 2
                    while self.owns(meta) and time.monotonic() < end:
                        time.sleep(.1)
                    if self.owns(meta):
                        raise ValueError('旧推理进程未退出，拒绝启动第二实例')
            except ProcessLookupError:
                pass
            finally:
                os.close(fd)
        meta['running'] = False
        atomic_json(self.meta_path, meta)

    def _start(self, model_id):
        model = self.model(model_id)
        path = (self.base / 'models' / model['file']).resolve()
        if path.parent != (self.base / 'models').resolve():
            raise ValueError('模型路径无效')
        if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != model['sha256']:
            raise ValueError('模型文件不存在或 SHA256 不符')
        generation = uuid.uuid4().hex
        directory = self.directory / generation
        directory.mkdir()
        meta = {'model_id': model_id, 'generation': generation, 'running': True,
                'log_path': str(directory / 'worker.log')}
        env = dict(os.environ, OMP_NUM_THREADS='2', OPENBLAS_NUM_THREADS='1',
                   RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                   LD_LIBRARY_PATH=str(self.home / 'micromamba/envs/ros/lib') + ':' + os.environ.get('LD_LIBRARY_PATH', ''))
        python = self.base / 'venv/bin/python'
        with Path(meta['log_path']).open('w') as log:
            process = subprocess.Popen([str(python), str(self.script), '--model', str(path),
                                        '--output', str(directory), '--generation', generation,
                                        '--model-id', model_id, '--size', str(model['size']),
                                        '--fps', str(model['fps'])],
                                       env=env, stdin=subprocess.DEVNULL, stdout=log,
                                       stderr=subprocess.STDOUT, start_new_session=True)
        self.children.append(process)
        meta['identity'] = identity(process.pid)
        atomic_json(self.meta_path, meta)
        return self._state()

    def command(self, action, model_id=None):
        with self.locked():
            meta = read_json(self.meta_path)
            selected = (meta.get('model_id', 'ppe-nano-320') if action == 'restart'
                        else model_id or meta.get('model_id', 'ppe-nano-320'))
            if action not in ('start', 'stop', 'select', 'restart'):
                raise ValueError('不支持的模型操作')
            if action == 'stop':
                self._stop()
            else:
                self.model(selected)
                if action == 'start' and meta.get('running') and self.owns(meta):
                    raise ValueError('推理已运行；更换配置请使用切换并加载')
                self._stop()
                return self._start(selected)
            return self._state()

    def frame(self):
        with self.locked():
            state = self._state()
            if not state['frame_available']:
                raise ValueError('没有新鲜检测帧')
            # Status references an immutable frame file, so metadata and JPEG cannot cross generations.
            frame_id = int(state['frame_id'])
            path = self.directory / state['generation'] / ('frame-%d.jpg' % frame_id)
            data = path.read_bytes()
            return data, state

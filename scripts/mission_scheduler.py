"""Persistent Beijing daily schedules. Claims survive edits, renames and deletion."""
from pathlib import Path
from datetime import datetime, timedelta
from zoneinfo import ZoneInfo
import copy
import json
import os
import re
import shutil
import subprocess
import threading
import uuid

TZ = ZoneInfo('Asia/Shanghai')
STATE = Path.home() / '.config/jxg/mission_schedules.json'
TYPES = {'check_stand', 'getup', 'locomotion', 'move', 'goto', 'goto_pose', 'wait', 'getdown',
         'ros_pub'}
# 每日时刻槽上限 1440（每分钟一次），支持平台分钟级重复
MAX_SLOTS = 1440


def now_local():
    return datetime.now(TZ)


def first_day(clock, now):
    hh, mm = map(int, clock.split(':'))
    target = now.replace(hour=hh, minute=mm, second=0, microsecond=0)
    return (target.date() if target > now else (target + timedelta(days=1)).date()).isoformat()


def valid_name(name):
    return isinstance(name, str) and bool(name.strip()) and len(name) <= 32


def validate(body):
    if not isinstance(body, dict):
        raise ValueError('请求体必须是对象')
    name, enabled = body.get('name'), body.get('enabled', False)
    if not valid_name(name):
        raise ValueError('任务名必须为1至32个字符')
    if not isinstance(enabled, bool):
        raise ValueError('enabled必须是布尔值')
    old_name = body.get('old_name')
    if old_name is not None and old_name != '' and not valid_name(old_name):
        raise ValueError('old_name无效')
    times = body.get('times', [body.get('time', '09:00')])
    if not isinstance(times, list) or not 1 <= len(times) <= MAX_SLOTS:
        raise ValueError(f'时间点必须为1至{MAX_SLOTS}个')
    if any(not isinstance(t, str) or not re.fullmatch(r'(?:[01][0-9]|2[0-3]):[0-5][0-9]', t) for t in times):
        raise ValueError('时间格式必须为HH:mm')
    if len(set(times)) != len(times):
        raise ValueError('时间点不能重复')
    plan = body.get('mission')
    if plan is not None:
        if not isinstance(plan, dict) or plan.get('name') != name or plan.get('confirm') not in ['each', 'none']:
            raise ValueError('定时任务数据或确认方式无效')
        steps = plan.get('steps')
        if not isinstance(steps, list) or not 1 <= len(steps) <= 100:
            raise ValueError('任务必须包含1至100个步骤')
        if any(not isinstance(s, dict) or s.get('type') not in TYPES for s in steps):
            raise ValueError('任务含未知步骤')
    ui = body.get('ui')
    if ui is not None and not isinstance(ui, dict):
        raise ValueError('ui必须是对象')
    try:
        json.dumps(body, allow_nan=False)
    except (TypeError, ValueError) as exc:
        raise ValueError('任务数据必须为有限JSON值') from exc
    return name, enabled, sorted(times), plan


def restored_ui(plan):
    """Best effort for legacy clients; only explicit UI can preserve goto z/mapPose."""
    if not plan:
        return {}
    steps = [{'type': s['type'], 'params': {k: copy.deepcopy(v) for k, v in s.items() if k != 'type'}}
             for s in plan.get('steps', [])]
    return {'steps': steps, 'confirm': plan.get('confirm', 'each'),
            'map': plan.get('map', ''), 'mapName': plan.get('map', '')}


class Scheduler:
    def __init__(self, path=STATE, publisher=None, clock=now_local):
        self.path = Path(path)
        self.lock = threading.RLock()
        self.dispatch_lock = threading.Lock()
        self.clock = clock
        self.publisher = publisher or self.dispatch
        self.items = {}
        # These are deliberately independent of schedules; deletion never erases claims.
        self.identities = {}
        self.ledger = {}
        self.published_minutes = {}
        self.stop = threading.Event()
        if self.path.exists():
            data = json.loads(self.path.read_text(encoding='utf-8'))
            self.items = data.get('schedules', {})
            self.identities = data.get('identities', {})
            self.ledger = data.get('ledger', {})
            self.published_minutes = data.get('published_minutes', {})
            if data.get('version', 1) < 2:
                backup = self.path.with_name(self.path.name + '.v1.bak')
                if not backup.exists():
                    shutil.copy2(self.path, backup)
                for name, r in self.items.items():
                    identity = self.identities.setdefault(name, uuid.uuid4().hex)
                    clock_time = r['time']
                    slot = {k: r[k] for k in ('first_day', 'last_day', 'last_status', 'last_at', 'last_detail') if k in r}
                    slot.update(time=clock_time)
                    slot.setdefault('first_day', self.clock().date().isoformat())
                    r.update(id=identity, times=[clock_time], slots=[slot], ui=r.get('ui', restored_ui(r.get('mission'))))
                    r.setdefault('revision', uuid.uuid4().hex)
                    if slot.get('last_day'):
                        self._remember(identity, slot['last_day'], clock_time, slot)
                        if slot.get('last_status') == 'published':
                            self.published_minutes[slot['last_day'] + 'T' + clock_time] = True
                self.persist()

    def _claim(self, identity, day, clock_time):
        return self.ledger.get(identity, {}).get(day, {}).get(clock_time)

    def _remember(self, identity, day, clock_time, value):
        self.ledger.setdefault(identity, {}).setdefault(day, {})[clock_time] = copy.deepcopy(value)

    def persist(self):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        temp = self.path.with_suffix('.part')
        data = {'version': 2, 'timezone': 'Asia/Shanghai', 'schedules': self.items,
                'identities': self.identities, 'ledger': self.ledger,
                'published_minutes': self.published_minutes}
        with temp.open('w', encoding='utf-8') as f:
            json.dump(data, f, ensure_ascii=False, allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        temp.replace(self.path)

    def _next_at(self, record, slot, now):
        if not record['enabled']:
            return None
        hh, mm = map(int, slot['time'].split(':'))
        target = now.replace(hour=hh, minute=mm, second=0, microsecond=0)
        # Keep an unclaimed current minute visible: it is waiting for the tick, not tomorrow.
        if target < now.replace(second=0, microsecond=0):
            target += timedelta(days=1)
        start = datetime.fromisoformat(slot['first_day']).date()
        if target.date() < start:
            target = target.replace(year=start.year, month=start.month, day=start.day)
        while self._claim(record['id'], target.date().isoformat(), slot['time']):
            target += timedelta(days=1)
        return target.isoformat()

    def list(self):
        with self.lock:
            now = self.clock().astimezone(TZ)
            records = copy.deepcopy(list(self.items.values()))
            for r in records:
                for slot in r['slots']:
                    claim = self._claim(r['id'], slot.get('last_day'), slot['time'])
                    if claim:
                        slot.update({k: claim[k] for k in ('last_day', 'last_status', 'last_at', 'last_detail') if k in claim})
                    slot['next_at'] = self._next_at(r, slot, now)
                r['next_at'] = min((s['next_at'] for s in r['slots'] if s['next_at']), default=None)
            return {'ok': True, 'timezone': 'Asia/Shanghai', 'server_now': now.isoformat(),
                    'schedules': sorted(records, key=lambda r: r['name'])}

    def save(self, body):
        name, enabled, times, plan = validate(body)
        with self.lock:
            now = self.clock().astimezone(TZ)
            old_name = body.get('old_name') or name
            if old_name != name and name in self.items:
                raise ValueError('同名持久任务已存在，不能覆盖')
            if old_name != name and old_name not in self.items:
                raise ValueError('原任务不存在，请刷新后重试')
            old = self.items.get(old_name, {})
            plan = copy.deepcopy(plan if plan is not None else old.get('mission'))
            if plan:
                plan['name'] = name
            if enabled and not plan:
                raise ValueError('启用定时必须提供完整mission')
            identity = old.get('id') or self.identities.get(name) or uuid.uuid4().hex
            # A rename into a previously deleted name must inherit BOTH histories.
            target_id = self.identities.get(name)
            if target_id and target_id != identity:
                for day, claims in self.ledger.get(target_id, {}).items():
                    for t, claim in claims.items():
                        if not self._claim(identity, day, t):
                            self._remember(identity, day, t, claim)
                for alias, value in list(self.identities.items()):
                    if value == target_id:
                        self.identities[alias] = identity
            self.identities[name] = identity
            self.identities[old_name] = identity
            old_slots = {s['time']: s for s in old.get('slots', [])}
            slots = []
            for t in times:
                slot = copy.deepcopy(old_slots.get(t, {'time': t, 'first_day': first_day(t, now), 'last_status': 'scheduled'}))
                claim = self._claim(identity, now.date().isoformat(), t)
                if claim:
                    slot.update({k: claim[k] for k in ('last_day', 'last_status', 'last_at', 'last_detail') if k in claim})
                slots.append(slot)
            r = {**old, 'id': identity, 'name': name, 'enabled': enabled, 'times': times,
                 'time': times[0], 'slots': slots, 'mission': plan,
                 'ui': copy.deepcopy(body.get('ui', old.get('ui', restored_ui(plan)))),
                 'revision': uuid.uuid4().hex, 'updated_at': now.isoformat(),
                 'last_status': 'scheduled' if enabled else 'disabled'}
            self.items.pop(old_name, None)
            self.items[name] = r
            self.persist()
        return self.list()

    def disable(self, name, remove=False):
        if not valid_name(name):
            raise ValueError('任务名无效')
        with self.lock:
            if name in self.items:
                if remove:
                    del self.items[name]
                else:
                    self.items[name].update(enabled=False, revision=uuid.uuid4().hex, last_status='disabled')
                self.persist()
        return self.list()

    def tick(self, now=None):
        # Serializes the entire dispatch cycle, including concurrent/manual ticks.
        with self.dispatch_lock:
            self._tick((now or self.clock()).astimezone(TZ))

    def _tick(self, now):
        today, clock_time = now.date().isoformat(), now.strftime('%H:%M')
        minute_key = today + 'T' + clock_time
        due = []
        with self.lock:
            for name in sorted(self.items):
                r = self.items[name]
                for slot in r['slots']:
                    if r['enabled'] and slot['time'] == clock_time and today >= slot['first_day'] and not self._claim(r['id'], today, clock_time):
                        slot.update(last_day=today, last_status='dispatching', last_at=now.isoformat())
                        self._remember(r['id'], today, clock_time, slot)
                        due.append({**copy.deepcopy(r), 'slot': copy.deepcopy(slot)})
            if due:
                self.persist()  # All claims are durable BEFORE any external publishing.
        for r in due:
            with self.lock:
                current = self.items.get(r['name'], {})
                if not current.get('enabled') or current.get('revision') != r['revision']:
                    continue
                busy = bool(self.published_minutes.get(minute_key))
            try:
                result = ({'status': 'skipped_busy', 'detail': '同分钟已有任务发布；本时间点不补发'}
                          if busy else self.publisher(r))
                if not isinstance(result, dict) or not isinstance(result.get('status'), str):
                    raise ValueError('发布器返回无效结果')
            except Exception as exc:
                result = {'status': 'failed', 'detail': str(exc)[:300]}
            with self.lock:
                if result['status'] == 'published':
                    self.published_minutes[minute_key] = True
                claim = self._claim(r['id'], today, clock_time)
                claim.update(last_status=result['status'], last_detail=result.get('detail', ''))
                current = self.items.get(r['name'], {})
                if current.get('revision') == r['revision']:
                    slot = next(s for s in current['slots'] if s['time'] == clock_time)
                    slot.update(last_status=claim['last_status'], last_detail=claim['last_detail'])
                    current.update(last_day=today, last_at=now.isoformat(), last_status=claim['last_status'], last_detail=claim['last_detail'])
                self.persist()

    def dispatch(self, record):
        h = Path.home()
        ros_ws = Path(os.environ.get('JXG_ROS_WS', str(h / 'ros2_ws')))
        install = Path(os.environ.get('JXG_INSTALL', str(ros_ws / 'install')))
        env = {**os.environ, 'CONDA_PREFIX': str(h / 'micromamba/envs/ros'), 'RMW_IMPLEMENTATION': 'rmw_cyclonedds_cpp',
               'OPENBLAS_NUM_THREADS': '1', 'LD_LIBRARY_PATH': str(h / 'micromamba/envs/ros/lib') + ':' + str(install / 'lib'),
               'PYTHONPATH': str(install / 'lib/python3.12/site-packages')}
        cmd = [str(h / 'micromamba/envs/ros/bin/python'), str(Path(__file__).with_name('mission_schedule_publish.py'))]
        p = subprocess.run(cmd, input=json.dumps({'record': record, 'state_file': str(self.path)}, ensure_ascii=False),
                           text=True, capture_output=True, env=env, timeout=15)
        if p.returncode:
            return {'status': 'failed', 'detail': p.stderr[-300:] or p.stdout[-300:]}
        return json.loads(p.stdout.strip().splitlines()[-1])

    def run(self):
        while not self.stop.wait(1):
            try:
                self.tick()
            except Exception as exc:
                print('[mission schedule]', str(exc), flush=True)

    def start(self):
        threading.Thread(target=self.run, name='mission-schedule', daemon=True).start()

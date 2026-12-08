"""Load the robot's single configuration contract without requiring a ROS environment."""
import importlib.util
import os
from pathlib import Path


def _load():
    override = os.environ.get('ROBODOG_SAFETY_MODULE')
    if not override and Path('/etc/systemd/system/jxg-jt16-navigation.service').exists():
        import jt16_avoidance_config
        return jt16_avoidance_config
    path = Path(override) if override else Path.home() / 'ros2_ws/install/share/core_2026/safety_config.py'
    spec = importlib.util.spec_from_file_location('robodog_safety_config', path)
    if not spec or not spec.loader:
        raise RuntimeError('避障配置模块未安装，请重编 core_2026')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


# Lazy loading keeps existing Web functions available if the robot package needs updating.
_module = None


def module():
    global _module
    if _module is None:
        _module = _load()
    return _module


def prepare_start(lifecycle, key):
    """Called under Lifecycle.lock; never starts/stops processes or sends ROS commands."""
    if key not in ('dog', 'slam'):
        return None
    config = module()
    other = 'slam' if key == 'dog' else 'dog'
    state = lifecycle._state(other)
    current = config.load()
    if state['running']:
        if state.get('source') != 'page':
            raise RuntimeError('另一相关链路为外部启动，无法核对避障配置；请在原入口管理')
        record = lifecycle._record(other)
        snapshot = record.get('safety_snapshot')
        if not snapshot:
            raise RuntimeError('已有链路缺少避障启动快照，请先手动停止相关链路再启动')
        applied = config.load(snapshot, missing_ok=False, allow_legacy=False)
        if applied['revision'] != record.get('safety_revision'):
            raise RuntimeError('已有链路的避障快照与启动记录不一致')
        if applied['revision'] != current['revision']:
            raise RuntimeError('避障配置待生效：请先手动停止狗节点和 SLAM，再重新启动')
        return {'safety_snapshot': str(snapshot), 'safety_revision': applied['revision']}
    snapshot, data = config.freeze(lifecycle.directory / 'safety-snapshots')
    return {'safety_snapshot': str(snapshot), 'safety_revision': data['revision']}

#!/usr/bin/env python3
"""Start navigation SLAM once through the existing Web lifecycle at boot.

2026-11-01 冷启动实测：进程起来了，但 Point-LIO 在开机高负载下会进入
`imu_coverage_gap_restart_required` 故障态（~/logs/slam.log 每秒刷），此后
/aft_mapped_to_init 与 /lidar_data 都不再出数。故障态**不会自愈**，必须重启
SLAM。因此这里在启动后检查 /lidar_data 是否真的在出数据；不出来就停掉再起
一次（仅一次，避免无限重启），再不行就让单元失败等人工处理。
"""
import argparse
import json
import os
import subprocess
import time
import urllib.error
import urllib.request


class StartupError(RuntimeError):
    pass


_HERE = os.path.dirname(os.path.abspath(__file__))
ROS_RUN = os.path.join(os.environ.get('JXG_SCRIPTS', _HERE), 'rosrun.sh')


def _admin_token():
    """web_server 的 /api/debug/* 需要管理令牌; 优先环境变量, 否则读 web_env.conf。"""
    token = os.environ.get('JXG_ADMIN_TOKEN') or os.environ.get('WEB_ADMIN_TOKEN')
    if token:
        return token.strip()
    try:
        with open(os.path.join(os.environ.get('JXG_SCRIPTS', _HERE),
                    'web_env.conf'), encoding='utf-8') as fh:
            for line in fh:
                line = line.strip()
                if line.startswith('WEB_ADMIN_TOKEN='):
                    return line.split('=', 1)[1].strip()
    except OSError:
        pass
    return ''


def lidar_pose_alive(wait_s=6):
    """True = /lidar_data 在 wait_s 内至少发布一帧（说明 Point-LIO 正常出位姿）。"""
    try:
        proc = subprocess.run(
            ['/usr/bin/timeout', str(wait_s), ROS_RUN,
             'ros2 topic echo /lidar_data --once'],
            stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True,
            timeout=wait_s + 8)
    except (subprocess.TimeoutExpired, OSError):
        return False
    return 'x:' in proc.stdout


def wait_pose_flow(timeout, interval=8):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if lidar_pose_alive():
            return True
        time.sleep(min(interval, max(0, deadline - time.monotonic())))
    return False


def restart_slam(client):
    """停掉网页拥有的 SLAM 再起一次（故障态只能靠重启恢复）。"""
    client.request('/api/debug/stop', 5, {'target': 'slam'})
    deadline = time.monotonic() + 30
    while time.monotonic() < deadline:
        state = client.request('/api/debug/state', 3)
        slam = state.get('targets', {}).get('slam', {})
        if not slam.get('running') and not slam.get('stopping'):
            break
        time.sleep(1)
    else:
        raise StartupError('SLAM did not stop for restart')
    client.request('/api/debug/start', 5,
                   {'target': 'slam', 'reconstruction': False})


class Client:
    def __init__(self, base=None):
        self.base = base or os.environ.get('JXG_WEB_URL', 'http://127.0.0.1:8088')
        self.token = _admin_token()
        self.opener = urllib.request.build_opener(urllib.request.ProxyHandler({}))

    def request(self, path, timeout, payload=None):
        data = None if payload is None else json.dumps(payload).encode('utf-8')
        headers = {'Content-Type': 'application/json'}
        if self.token:
            headers['X-Admin-Token'] = self.token
        request = urllib.request.Request(self.base + path, data=data, headers=headers)
        with self.opener.open(request, timeout=timeout) as response:
            result = json.load(response)
        if not isinstance(result, dict) or result.get('ok') is not True:
            raise StartupError('Web lifecycle returned an unsuccessful response')
        return result


def ensure_started(client, timeout=120, interval=1, clock=time.monotonic, sleep=time.sleep):
    deadline = clock() + timeout
    requested = False
    while clock() < deadline:
        remaining = deadline - clock()
        try:
            state = client.request('/api/debug/state', min(3, remaining))
        except (OSError, ValueError, urllib.error.URLError, StartupError):
            sleep(min(interval, max(0, deadline - clock())))
            continue
        targets = state.get('targets')
        if not isinstance(targets, dict):
            raise StartupError('Web lifecycle state is missing targets')
        ros = targets.get('ros', {})
        slam = targets.get('slam', {})
        if slam.get('source') == 'external':
            raise StartupError('SLAM is externally owned; refusing to create a second instance')
        if state.get('shutdown', {}).get('active') or state.get('slam_restart', {}).get('active'):
            sleep(min(interval, max(0, deadline - clock())))
            continue
        if slam.get('running'):
            if slam.get('source') != 'page':
                raise StartupError('SLAM ownership is unknown')
            if slam.get('ready') and not slam.get('stopping'):
                return {'ok': True, 'already_running': not requested,
                        'process_started': True, 'sensor_health_verified': False}
        elif requested:
            raise StartupError('SLAM exited after startup: ' + str(slam.get('error') or 'see SLAM log'))
        elif ros.get('ready') and ros.get('source') == 'page' and not ros.get('stopping'):
            remaining = deadline - clock()
            if remaining <= 0:
                break
            # Submit at most once: an ambiguous timeout must not launch duplicate stacks.
            client.request('/api/debug/start', min(5, remaining),
                           {'target': 'slam', 'reconstruction': False})
            requested = True
        sleep(min(interval, max(0, deadline - clock())))
    raise StartupError('Timed out waiting for Web/ROS/SLAM readiness; no restart loop was scheduled')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=120)
    args = parser.parse_args()
    if not 1 <= args.timeout <= 600:
        parser.error('--timeout must be between 1 and 600 seconds')
    client = Client()
    try:
        result = ensure_started(client, args.timeout)
        restarted = False
        if not wait_pose_flow(45):
            restarted = True
            restart_slam(client)
            if not wait_pose_flow(90):
                raise StartupError(
                    '/lidar_data still silent after one SLAM restart; see ~/logs/slam.log')
    except (OSError, ValueError, urllib.error.URLError, StartupError) as error:
        parser.exit(1, 'SLAM boot startup failed: ' + str(error) + '\n')
    result.update({'pose_flow_verified': True, 'slam_restarted_for_health': restarted})
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()

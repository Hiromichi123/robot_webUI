#!/usr/bin/env python3
"""Start dog_node in web-driven mode once, after ROS/SLAM are up (boot autostart).

dog_node 启动后是「网页驱动」模式(wait_for_mission:=true)：先等 /lidar_data，
再等 /dog/mission 上的任务，**不会自己站起来**。预检/起立仍然由网页任务编排触发。
所以这里只需要保证 SLAM 已就绪，串行接在 jxg-slam-autostart 之后即可。
"""
import argparse
import json
import os
import time
import urllib.error
import urllib.request


class StartupError(RuntimeError):
    pass


_HERE = os.path.dirname(os.path.abspath(__file__))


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


def ensure_started(client, timeout=90, interval=1, clock=time.monotonic, sleep=time.sleep):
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
        dog = targets.get('dog', {})
        if state.get('shutdown', {}).get('active') or state.get('slam_restart', {}).get('active'):
            sleep(min(interval, max(0, deadline - clock())))
            continue
        if dog.get('running'):
            if dog.get('source') != 'page':
                raise StartupError('dog_node is externally owned; refusing to start a second instance')
            return {'ok': True, 'already_running': not requested, 'pid': dog.get('pid')}
        if requested:
            if dog.get('phase') == 'failed':
                raise StartupError('dog_node exited after startup: ' +
                                   str(dog.get('error') or 'see dog log'))
            sleep(min(interval, max(0, deadline - clock())))
            continue
        if (slam.get('running') and slam.get('ready') and ros.get('ready')
                and not slam.get('stopping') and not ros.get('stopping')):
            remaining = deadline - clock()
            if remaining <= 0:
                break
            # Submit at most once: an ambiguous timeout must not launch duplicates.
            client.request('/api/debug/start', min(5, remaining), {'target': 'dog'})
            requested = True
        sleep(min(interval, max(0, deadline - clock())))
    raise StartupError('Timed out waiting for ROS/SLAM readiness; dog_node was not started')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--timeout', type=float, default=90)
    args = parser.parse_args()
    if not 1 <= args.timeout <= 600:
        parser.error('--timeout must be between 1 and 600 seconds')
    try:
        result = ensure_started(Client(), args.timeout)
    except (OSError, ValueError, urllib.error.URLError, StartupError) as error:
        parser.exit(1, 'dog boot startup failed: ' + str(error) + '\n')
    print(json.dumps(result), flush=True)


if __name__ == '__main__':
    main()

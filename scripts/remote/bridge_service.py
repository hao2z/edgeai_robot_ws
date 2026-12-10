"""SSH-managed bridge and read-only log service; no robot lifecycle ownership."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from bridge_config import REMOTE_CYCLONEDDS_URI, make_config


def running(item):
    try:
        stat = Path(f'/proc/{item["pid"]}/stat').read_text().split(') ', 1)[1].split()
        return stat[0] != 'Z' and stat[19] == item['start_ticks']
    except (OSError, KeyError):
        return False


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('action', choices=('start', 'stop', 'status'))
    p.add_argument('--home', type=Path, default=Path.home()/'edgeai-coordinator')
    p.add_argument('--domain', type=int, default=199)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--bridge-port', type=int, default=18988)
    p.add_argument('--log-port', type=int, default=18989)
    p.add_argument('--routes', type=Path)
    p.add_argument('--bridge-only', action='store_true', help='Coordinator container owns the HTTP service')
    a = p.parse_args()
    home = a.home.resolve()
    run = home/'run'
    run.mkdir(parents=True, exist_ok=True)
    # Serialize concurrent SSH management requests.
    import fcntl
    with (run/'control.lock').open('w') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        pidfile = run/'services.json'
        state = json.loads(pidfile.read_text()) if pidfile.exists() else {}
        if a.action == 'status':
            print(json.dumps({name: {'running': running(item), 'pid': item['pid']}
                              for name, item in state.items()}))
            return
        if a.action == 'stop':
            for item in state.values():
                if running(item):
                    os.killpg(item['pid'], signal.SIGTERM)
            deadline = time.monotonic()+5
            while any(running(i) for i in state.values()) and time.monotonic() < deadline:
                time.sleep(.1)
            for item in state.values():
                if running(item):
                    os.killpg(item['pid'], signal.SIGKILL)
            pidfile.unlink(missing_ok=True)
            print('Bridge and log service stopped')
            return
        if any(running(i) for i in state.values()):
            if set(state) == ({'bridge'} if a.bridge_only else {'bridge', 'logs'}) and all(running(i) for i in state.values()):
                requested = str(a.routes.resolve()) if a.routes else ''
                if state['bridge'].get('routes', '') != requested or state['bridge'].get('domain') != a.domain:
                    raise RuntimeError('Bridge configuration differs; stop before restarting')
                print('Bridge and log service already running')
                return
            raise RuntimeError('Partial service failure; stop before restarting')
        token = run/'bridge.key'
        config = make_config('remote', a.domain, f'tcp/{a.host}:{a.bridge_port}', token,
                             json.loads((a.routes or home/'scripts/probe-routes.json').read_text()))
        config_path = run/'bridge.json'
        config_path.write_text(json.dumps(config))
        config_path.chmod(0o600)
        logs = run/'logs'
        logs.mkdir(exist_ok=True)
        commands = {
            'bridge': [str(home/'bin/zenoh-bridge-ros2dds'), '-c', str(config_path)],
            'logs': [sys.executable, '-u', str(home/'scripts/log_service.py'), 'serve',
                     '--directory', str(logs), '--token-file', str(token),
                     '--host', a.host, '--port', str(a.log_port)],
        }
        if a.bridge_only:
            commands.pop('logs')
        environment = dict(os.environ, ROS_DISTRO='jazzy', RUST_LOG=os.environ.get('RUST_LOG', 'warn'),
                           CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,
                           ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        try:
            for name, command in commands.items():
                with (logs/(name+'.log')).open('ab') as output:
                    child = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=output,
                        stderr=subprocess.STDOUT, start_new_session=True, env=environment)
                ticks = Path(f'/proc/{child.pid}/stat').read_text().split(') ', 1)[1].split()[19]
                state[name] = {'pid': child.pid, 'start_ticks': ticks}
                if name == 'bridge':
                    state[name].update(routes=str(a.routes.resolve()) if a.routes else '', domain=a.domain)
            time.sleep(1)
            if not all(running(i) for i in state.values()):
                raise RuntimeError('Service exited during startup; inspect run/logs')
        except BaseException:
            for item in state.values():
                if running(item):
                    os.killpg(item['pid'], signal.SIGTERM)
            raise
        pidfile.write_text(json.dumps(state))
        print('Bridge services started with explicit route allowlist')


if __name__ == '__main__':
    main()

#!/usr/bin/env python3
"""Remote, user-owned supervisor for the organizer's unchanged hardware launcher.

Executed through SSH by robot_hardware.py. Never publishes a velocity command.
Only launchers created by this entry can be stopped by this entry.
"""
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import shlex
import subprocess
import sys
import time


def processes():
    result = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit():
            continue
        try:
            args = (path / 'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
            if not args or not args[0]:
                continue
            names = [Path(arg).name for arg in args[:3]]
            executable = names[0]
            if 'robot_start.sh' in names and executable in ('bash', 'sh'):
                kind = 'launcher'
            elif executable == 'robp_phidgets':
                kind = 'phidgets'
            elif executable == 'realsense2_camera_node':
                kind = 'camera'
            elif executable == 'rplidar_node':
                kind = 'lidar'
            elif executable.startswith('python') and 'odometry_node.py' in names:
                kind = 'odometry'
            elif executable.startswith('python') and 'velocity_adapter.py' in names:
                kind = 'velocity_adapter'
            elif executable.startswith('python') and 'wheel_velocity.py' in names:
                kind = 'velocity_adapter'
            else:
                continue
            # /proc stat comm can contain spaces; field 22 is the process start time.
            start = (path / 'stat').read_text().rsplit(')', 1)[1].split()[19]
            result.append({'pid': int(path.name), 'kind': kind, 'start': start,
                           'controller': 'closed_loop' if 'wheel_velocity.py' in names else 'official'})
        except (OSError, ValueError):
            continue
    return result


def status(directory):
    running = processes()
    record = None
    record_path = directory / 'launcher.json'
    if record_path.exists():
        record = json.loads(record_path.read_text())
    owned = next((p for p in running if record and p['kind'] == 'launcher'
                  and p['pid'] == record['pid'] and p['start'] == record['start']), None)
    return {'processes': running, 'owned_launcher': owned,
            'controller': next((p['controller'] for p in running if p['kind'] == 'velocity_adapter'), None),
            'log': record.get('log') if record else None,
            'missing': [kind for kind in ('phidgets', 'camera', 'lidar', 'odometry', 'velocity_adapter')
                        if not any(p['kind'] == kind for p in running)]}


def stop_owned(directory, result):
    owner = result['owned_launcher']
    if not owner:
        result['operation'] = 'not_owned' if result['processes'] else 'already_stopped'
        return result
    # Revalidate PID and start time immediately before signalling.
    current = status(directory)
    if current['owned_launcher'] != owner:
        current['operation'] = 'not_owned'
        return current
    os.kill(owner['pid'], signal.SIGTERM)
    deadline = time.monotonic() + 40
    while time.monotonic() < deadline:
        result = status(directory)
        if not result['processes']:
            break
        time.sleep(.5)
    result['operation'] = 'stopped' if not result['processes'] else 'stop_incomplete'
    return result


# Same Pixi binary, robot.env and workspace as the organizer launcher's modules.
PREWARM = r'''
cd "$(dirname "$1")"
if [ -f robot.env ]; then source robot.env; fi
PATH="$PWD/bin:$PATH"
cd "${ROBOT_WS:-$HOME/dd2419_ws}" || exit 0
exec pixi run --frozen true
'''


def prewarm(launcher, environment, timeout=180):
    """Resolve the launcher's Pixi environment once before its modules start.

    The launcher starts one `pixi run` per module two seconds apart. After a
    reboot each of them re-checks source-package build locks concurrently, and
    on 13 December two of them deadlocked (odometry, velocity_adapter).
    A serial run first leaves only cache hits for the launcher. Failure is
    reported but does not block the launcher, which remains authoritative.
    """
    try:
        completed = subprocess.run(['/bin/bash', '-c', PREWARM, 'prewarm', str(launcher)],
                                   env=environment, stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL,
                                   stderr=subprocess.PIPE, timeout=timeout)
    except subprocess.TimeoutExpired:
        return 'timeout'
    except OSError as error:
        return 'failed: ' + str(error)
    if completed.returncode == 0:
        return 'ok'
    return 'failed: ' + completed.stderr.decode(errors='replace')[-300:]


def wait_started(directory, pid, controller, timeout=150):
    deadline = time.monotonic() + timeout
    while True:
        result = status(directory)
        if not any(p['pid'] == pid and p['kind'] == 'launcher' for p in result['processes']):
            result['operation'] = 'startup_failed'
            return result
        if not result['missing'] and result['controller'] == controller:
            result['operation'] = 'started'
            return result
        if time.monotonic() >= deadline:
            result['operation'] = 'startup_timeout'
            return result
        time.sleep(.5)


def closed_loop_bridge():
    root = Path.home() / 'team_code/TeamPlaceHolder'
    if json.loads((root / 'deploy-state.json').read_text()).get('phase') != 'ready':
        raise RuntimeError('Deploy the robot workspace successfully before selecting the closed-loop driver')
    identity = json.loads((root / 'robot-identity.json').read_text())
    bridge = root / 'hardware_bridge'
    odometry = bridge / 'src/robot_odometry/robot_odometry/odometry_node.py'
    odometry.parent.mkdir(parents=True, exist_ok=True)
    official = Path.home() / 'robot_bridge_ws/src/robot_odometry/robot_odometry/odometry_node.py'
    if not official.is_file():
        raise RuntimeError('Official odometry script is missing')
    if odometry.exists() and odometry.resolve() != official.resolve():
        raise RuntimeError('Unexpected existing odometry wrapper')
    if not odometry.exists():
        odometry.symlink_to(official)
    project = root / 'project'
    # Happy's public launcher deliberately uses a pinned Pixi and CUDA=12.4.
    # Preserve that public configuration; clear its inherited override only
    # inside our project wrapper (11 December deployment guide).
    command = 'unset CONDA_OVERRIDE_CUDA; source ' + shlex.quote(str(root / 'env.sh'))
    command += '; export EDGEAI_ROS_ENV_ACTIVE=false; exec bash '
    command += shlex.quote(str(project / 'scripts/ros/ros-command.sh')) + ' python3 '
    command += shlex.quote(str(project / 'src/edgeai_hardware/scripts/wheel_velocity.py'))
    command += ' --robot ' + shlex.quote(identity['robot']) + ' --enable-motors'
    wrapper = bridge / 'scripts/velocity_adapter.py'
    wrapper.parent.mkdir(parents=True, exist_ok=True)
    wrapper.write_text('import os\nos.execv("/bin/bash", ["bash", "-c", ' + repr(command) + '])\n')
    return str(bridge)


def main():
    action, expected_user = sys.argv[1:3]
    controller = sys.argv[3] if len(sys.argv) > 3 else 'official'
    if controller not in ('official', 'closed_loop'):
        raise ValueError('Unknown hardware velocity controller')
    import getpass
    user = getpass.getuser()
    if user != expected_user:
        raise RuntimeError(f'Robot identity mismatch: {user} != {expected_user}')
    host = os.uname().nodename
    if host != user and not host.startswith(user + '-'):
        raise RuntimeError(f'Unexpected robot hostname: {host}')
    directory = Path.home() / '.local/state/TeamPlaceHolder/hardware'
    # Status does not create remote files.
    if action == 'status':
        result = status(directory)
    else:
        directory.mkdir(parents=True, exist_ok=True)
        with (directory / 'operation.lock').open('a') as lock:
            fcntl.flock(lock, fcntl.LOCK_EX)
            result = status(directory)
            if action == 'start':
                if result['processes'] and (result['missing'] or result.get('controller', 'official') != controller):
                    if result['owned_launcher']:
                        # Validate the new backend before interrupting the old one.
                        if controller == 'closed_loop':
                            closed_loop_bridge()
                        result = stop_owned(directory, result)
                    else:
                        result['operation'] = 'partial_existing_stack' if result['missing'] else 'controller_conflict'
                if result['processes']:
                    result.setdefault('operation', 'already_running')
                else:
                    launcher = Path.home() / 'robot_startup/robot_start.sh'
                    if not launcher.is_file():
                        raise RuntimeError(f'Organizer launcher missing: {launcher}')
                    log = directory / ('hardware-' + time.strftime('%Y%m%d-%H%M%S') + '.log')
                    environment = dict(os.environ)
                    environment['PATH'] = str(Path.home() / '.pixi/bin') + ':' + environment.get('PATH', '')
                    if controller == 'closed_loop':
                        environment['BRIDGE_WS'] = closed_loop_bridge()
                    warmed = prewarm(launcher, environment)
                    with log.open('ab') as output:
                        output.write(('EdgeAI Pixi prewarm: ' + warmed + '\n').encode())
                        output.flush()
                        child = subprocess.Popen(['/bin/bash', str(launcher), '--all'], cwd=launcher.parent,
                                                 stdin=subprocess.DEVNULL, stdout=output, stderr=output,
                                                 start_new_session=True, env=environment)
                    time.sleep(1)
                    current = next((p for p in processes() if p['pid'] == child.pid), None)
                    if not current:
                        raise RuntimeError('Hardware launcher exited; inspect ' + str(log) + '\n' + log.read_text()[-2500:])
                    record = dict(current, log=str(log))
                    (directory / 'launcher.json').write_text(json.dumps(record))
                    result = wait_started(directory, child.pid, controller)
                    result['prewarm'] = warmed
            elif action == 'stop':
                result = stop_owned(directory, result)
            else:
                raise ValueError('Unsupported action: ' + action)
    result.update(user=user, hostname=host)
    if result.get('operation') in ('startup_failed', 'startup_timeout') and result.get('log'):
        log = Path(result['log'])
        if log.is_file():
            contents = log.read_text(errors='replace')
            result['log_tail'] = contents[-2500:]
            failed = re.search(r'ERROR: .*?exited during startup; see (.+)', contents)
            if failed:
                module_log = Path(failed.group(1).strip())
                if module_log.is_relative_to(Path.home()) and module_log.is_file():
                    result['module_error'] = module_log.read_text(errors='replace')[-2500:]
            # Some organizer launchers stay alive after a child exits and do
            # not print ERROR. Include the missing child's actual stderr too.
            for kind in result.get('missing', []):
                match = re.search(r'Starting '+re.escape(kind)+r':[^\n]*\n[^\n]*log=([^\n]+)', contents)
                if match:
                    module_log = Path(match.group(1).strip()).resolve()
                    if module_log.is_relative_to(Path.home().resolve()) and module_log.is_file():
                        result.setdefault('module_errors', {})[kind] = module_log.read_text(errors='replace')[-2500:]
    print(json.dumps(result), flush=True)
    return 1 if result.get('operation') in ('partial_existing_stack', 'not_owned', 'stop_incomplete', 'controller_conflict', 'startup_failed', 'startup_timeout') else 0


if __name__ == '__main__':
    raise SystemExit(main())

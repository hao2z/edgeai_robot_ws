"""Stop an organizer-started hardware stack on this robot (payload sent over SSH stdin).

Only `robot_start.sh` launchers NOT recorded in our launcher.json are signalled.
SIGTERM to the launcher triggers its own `trap stop_all`, which TERMs every module
process group in reverse start order (velocity adapter first). Never SIGKILLs.

usage: python3 - <username> [--dry-run] [--orphans]
exit: 0 stopped/nothing running, 2 leftovers, 3 our own launcher is running
"""
import json
import os
import signal
import sys
import time
from pathlib import Path

MODULES = ('phidgets', 'camera', 'lidar', 'odometry', 'velocity_adapter', 'static_tf')


def processes():
    result = []
    for path in Path('/proc').iterdir():
        if not path.name.isdigit() or int(path.name) == os.getpid():
            continue
        try:
            args = (path / 'cmdline').read_bytes().decode(errors='replace').strip('\0').split('\0')
            if not args or not args[0]:
                continue
            names = [Path(arg).name for arg in args[:3]]
            exe = names[0]
            if 'robot_start.sh' in names and exe in ('bash', 'sh'):
                kind = 'launcher'
            elif exe == 'robp_phidgets':
                kind = 'phidgets'
            elif exe == 'realsense2_camera_node':
                kind = 'camera'
            elif exe == 'rplidar_node':
                kind = 'lidar'
            elif exe == 'static_transform_publisher':
                kind = 'static_tf'
            elif exe.startswith('python') and 'odometry_node.py' in names:
                kind = 'odometry'
            elif exe.startswith('python') and ('velocity_adapter.py' in names or 'wheel_velocity.py' in names):
                kind = 'velocity_adapter'
            else:
                continue
            start = (path / 'stat').read_text().rsplit(')', 1)[1].split()[19]
            result.append({'pid': int(path.name), 'pgid': os.getpgid(int(path.name)),
                           'kind': kind, 'start': start, 'cmd': ' '.join(args)[:160]})
        except (OSError, ValueError):
            continue
    return result


def owned_record():
    record = Path.home() / '.local/state/TeamPlaceHolder/hardware/launcher.json'
    try:
        return json.loads(record.read_text())
    except (OSError, ValueError):
        return None


def main():
    user = sys.argv[1]
    dry_run = '--dry-run' in sys.argv
    orphans = '--orphans' in sys.argv
    record = owned_record()
    running = processes()
    launchers = [p for p in running if p['kind'] == 'launcher']
    owned = [p for p in launchers if record and p['pid'] == record.get('pid') and p['start'] == record.get('start')]
    foreign = [p for p in launchers if p not in owned]
    result = {'user': user, 'host': os.uname().nodename, 'before': running,
              'owned_launcher': owned[0]['pid'] if owned else None,
              'foreign_launchers': [p['pid'] for p in foreign]}
    if owned:
        # Our own stack: use Start-Robots.ps1 -Action Stop so launcher.json stays consistent.
        result['operation'] = 'owned_running'
        print(json.dumps(result))
        return 3
    targets = []
    if not foreign and orphans:
        # Modules left without any launcher: TERM their process groups (never our own shell).
        mine = os.getpgid(0)
        targets = sorted({p['pgid'] for p in running if p['kind'] in MODULES and p['pgid'] != mine})
    if dry_run:
        result['operation'] = 'dry_run'
        result['would_signal'] = {'launchers': [p['pid'] for p in foreign], 'orphan_pgids': targets}
        print(json.dumps(result))
        return 0
    for p in foreign:
        try:
            os.kill(p['pid'], signal.SIGTERM)
        except ProcessLookupError:
            pass
    for pgid in targets:
        try:
            os.killpg(pgid, signal.SIGTERM)
        except ProcessLookupError:
            pass
    # Organizer stop_all waits up to 10 s; leave margin for camera/lidar shutdown.
    deadline = time.monotonic() + 30
    left = processes()
    while left and time.monotonic() < deadline and (foreign or targets):
        time.sleep(.5)
        left = processes()
    result['after'] = left
    result['signalled'] = {'launchers': [p['pid'] for p in foreign], 'orphan_pgids': targets}
    if not left:
        result['operation'] = 'stopped' if (foreign or targets) else 'already_stopped'
    else:
        result['operation'] = 'stop_incomplete' if (foreign or targets) else 'orphans_left'
    print(json.dumps(result))
    return 0 if not left else 2


if __name__ == '__main__':
    sys.exit(main())

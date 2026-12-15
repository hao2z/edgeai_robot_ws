#!/usr/bin/env python3
"""Read-only drive diagnostics: summarize the wheel driver's state transitions.

Reads the newest organizer launcher log directory on each robot and counts the
closed-loop driver's status changes (tracking, stopped, command_stale,
encoder_stale, control_gap). Never starts, stops or commands anything.
"""
import argparse
import json
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'runtime/robot-tools/deps'))
sys.path.insert(0, str(Path(__file__).resolve().parent))

REMOTE = r'''
import collections,json,pathlib,re
logs=sorted((pathlib.Path.home()/'robot_logs').glob('*/velocity_adapter.log'))
if not logs: print(json.dumps({'ok':False,'error':'no velocity_adapter.log'}));raise SystemExit
path=logs[-1];states=[]
for line in path.read_text(errors='replace').splitlines():
    m=re.search(r'\[(\d+\.\d+)\] \[[^\]]*wheel[^\]]*\]: (\w+)',line)
    if m:states.append((float(m.group(1)),m.group(2)))
counts=collections.Counter(s for _,s in states)
stale=[t for t,s in states if s in ('command_stale','control_gap','encoder_stale')]
print(json.dumps({'ok':True,'log':str(path),'transitions':len(states),'counts':counts,
    'last':[f'{t:.2f} {s}' for t,s in states],'stale_times':[round(t,2) for t in stale[-30:]]}))
'''

# Live wheel driver status (setpoint vs measured) from the hardware domain, read-only.
SAMPLE = r'''
cd "$HOME/robot_startup" || exit 1
if [ -f robot.env ]; then source robot.env; fi
PATH="$PWD/bin:${BASE:+$BASE/bin:}$HOME/.pixi/bin:$PATH"
cd "${ROBOT_WS:-$HOME/dd2419_ws}" || exit 1
export ROS_DOMAIN_ID="$1" RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
timeout "$2" pixi run --frozen ros2 topic echo --field data "/$3/hardware/wheel_velocity/status" 2>&1 | tail -n 40
'''


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'config/robot_hosts.json')
    parser.add_argument('--robots', nargs='+', default=['all'])
    parser.add_argument('--sample-seconds', type=int, default=0,
                        help='Also echo the live wheel status topic for this many seconds')
    args = parser.parse_args()
    import shlex
    credentials = json.loads(sys.stdin.read().lstrip('﻿'))
    profiles = json.loads(args.config.read_text())
    robots = list(profiles) if args.robots == ['all'] else args.robots
    from robot_ssh import connect
    failed = False
    for robot in robots:
        client = None
        try:
            client = connect(profiles[robot], credentials.get(robot))
            stdin, stdout, stderr = client.exec_command('python3 -', timeout=30)
            stdin.write(REMOTE)
            stdin.channel.shutdown_write()
            print(f'[{robot}] {stdout.read().decode(errors="replace").strip() or stderr.read().decode()[-500:]}',
                  flush=True)
            if args.sample_seconds > 0:
                domain = profiles[robot]['domain']  # Hardware ROS domain.
                command = 'bash -c ' + shlex.quote(SAMPLE) + ' sample ' + str(int(domain)) + ' ' + str(args.sample_seconds) + ' ' + robot
                _, stdout, _ = client.exec_command(command, timeout=args.sample_seconds + 60)
                for line in stdout.read().decode(errors='replace').splitlines():
                    print(f'[{robot}] status {line}', flush=True)
        except Exception as error:
            failed = True
            print(f'[{robot}] {{"ok": false, "error": "{type(error).__name__}: {error}"}}', flush=True)
        finally:
            if client:
                client.close()
    return 1 if failed else 0


if __name__ == '__main__':
    raise SystemExit(main())

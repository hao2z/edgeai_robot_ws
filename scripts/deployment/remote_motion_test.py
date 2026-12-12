#!/usr/bin/env python3
"""User-invoked local motion test entry and result retrieval. Default is preview."""
import argparse
import csv
from datetime import datetime
import json
import math
from pathlib import Path
import re
import shlex
import sys
import uuid

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/robot-tools/deps'))


REMOTE_RUN = r'''
import getpass,json,os,pathlib,signal,subprocess,sys,time
request=json.load(sys.stdin)
if getpass.getuser()!=request['username']: raise RuntimeError('Unexpected robot account')
root=pathlib.Path.home()/'team_code/TeamPlaceHolder'
project=root/'project'
directory=project/'runtime/motion-tests'/request['run_id']
# A lost SSH reply must never cause the same motion test to be executed twice.
directory.mkdir(parents=True,exist_ok=False)
(directory/'request.json').write_text(json.dumps(request,indent=2))
csv=directory/'motion.csv'
command=['bash',str(project/'scripts/ros/ros-command.sh'),'python3','-u',
 str(project/'scripts/deployment/manual_velocity_test.py'),'--robot',request['robot'],
 '--mode',request['mode'],'--speed',str(request['speed']),
 '--angular-speed',str(request['angular_speed']),'--seconds',str(request['seconds']),
 '--pause',str(request['pause']),'--output',str(csv),'--execute']
shell=['bash','-c','source "$1"; shift; exec "$@"','motion-test',str(root/'env.sh'),*command]
state={'phase':'running','request':request,'started_at':time.time()}
(directory/'result.json').write_text(json.dumps(state))
with (directory/'robot.log').open('wb') as log:
 process=subprocess.Popen(shell,cwd=project,stdin=subprocess.PIPE,stdout=log,stderr=log,start_new_session=True)
 try:
  process.communicate((request['username']+'\n').encode(),timeout=2*(request['seconds']+request['pause'])+12)
  state.update(phase='completed' if process.returncode==0 else 'failed',exit_code=process.returncode)
 except subprocess.TimeoutExpired:
  os.killpg(process.pid,signal.SIGTERM)
  try: process.communicate(timeout=3)
  except subprocess.TimeoutExpired: pass
  state.update(phase='timeout',exit_code=124)
state['finished_at']=time.time()
(directory/'result.json').write_text(json.dumps(state,indent=2))
print(json.dumps({'remote_directory':str(directory),'phase':state['phase'],'exit_code':state['exit_code']}),flush=True)
'''


def summarize(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    summary = {'samples': len(rows), 'phases': {}}
    if not rows:
        return summary
    target_key = next(k for k in rows[0] if k.startswith('setpoint_'))
    measured_key = next(k for k in rows[0] if k.startswith('measured_'))
    summary['unit'] = target_key.removeprefix('setpoint_')
    for phase in ('forward', 'stop', 'reverse', 'final_stop'):
        group = [r for r in rows if r['phase'] == phase]
        if not group:
            continue
        first = float(group[0]['elapsed_s'])
        settled = [r for r in group if float(r['elapsed_s']) - first >= .5] or group
        end = float(group[-1]['elapsed_s'])
        last_second = [r for r in group if float(r['elapsed_s']) >= end - 1.]
        last_half_second = [r for r in group if float(r['elapsed_s']) >= end - .5]
        summary['phases'][phase] = {
            'target': float(group[0][target_key]),
            'mean': sum(float(r[measured_key]) for r in group) / len(group),
            'settled_mean': sum(float(r[measured_key]) for r in settled) / len(settled),
            'last_second_mean': sum(float(r[measured_key]) for r in last_second) / len(last_second),
            'last_half_second_max_abs': max(abs(float(r[measured_key])) for r in last_half_second),
            'mean_absolute_error': sum(abs(float(r[measured_key]) - float(r[target_key])) for r in group) / len(group)}
    origin = (float(rows[0]['odom_x_m']), float(rows[0]['odom_y_m']))
    summary['max_translation_from_first_sample_m'] = max(
        math.hypot(float(r['odom_x_m']) - origin[0], float(r['odom_y_m']) - origin[1]) for r in rows)
    summary['final_offset_m'] = math.hypot(float(rows[-1]['odom_x_m']) - origin[0],
                                          float(rows[-1]['odom_y_m']) - origin[1])
    if 'odom_yaw_rad' in rows[0]:
        angles = [float(rows[0]['odom_yaw_rad'])]
        for previous, current in zip(rows, rows[1:]):
            delta = float(current['odom_yaw_rad']) - float(previous['odom_yaw_rad'])
            angles.append(angles[-1] + math.atan2(math.sin(delta), math.cos(delta)))
        summary['yaw_range_deg'] = math.degrees(max(angles) - min(angles))
    return summary


def report(destination):
    def read(name):
        path = destination / name
        return json.loads(path.read_text()) if path.exists() else {}
    result, request = read('result.json'), read('request.json')
    phase = result.get('phase', 'unknown')
    state = {'completed': '已完成', 'failed': '失败', 'timeout': '超时', 'running': '运行中'}.get(phase, phase)
    print(f"\n测试结果 | {request.get('robot', '?')} ({request.get('username', '?')}) | {destination.name}", flush=True)
    print(f"测试流程：{state}；退出码：{result.get('exit_code', '未知')}", flush=True)
    csv_path = destination / 'motion.csv'
    if not csv_path.exists():
        print('没有收到CSV，无法计算速度结果。', flush=True)
    else:
        summary = summarize(csv_path)
        (destination / 'summary.json').write_text(json.dumps(summary, indent=2))
        unit = summary.get('unit', '')
        rotating = request.get('mode') == 'rotate'
        labels = {'forward': '正转' if rotating else '前进', 'reverse': '反转' if rotating else '后退',
                  'stop': '中途停车', 'final_stop': '最终停车'}
        for name in ('forward', 'stop', 'reverse', 'final_stop'):
            data = summary['phases'].get(name)
            if not data:
                continue
            if name in ('stop', 'final_stop'):
                print(f"{labels[name]}：末0.5秒最大绝对速度 {data['last_half_second_max_abs']:.3f} {unit}", flush=True)
            else:
                target, actual = data['target'], data['last_second_mean']
                error = (abs(actual) - abs(target)) / abs(target) * 100 if target else 0.
                print(f"{labels[name]}：目标 {target:+.3f} {unit}；最后1秒均速 {actual:+.3f} {unit}"
                      f"；幅值偏差 {error:+.1f}%", flush=True)
        if summary['samples']:
            print(f"最终位置偏差 {summary['final_offset_m']:.3f} m；最大平移 {summary['max_translation_from_first_sample_m']:.3f} m", flush=True)
            if 'yaw_range_deg' in summary:
                print(f"朝向变化范围 {summary['yaw_range_deg']:.2f}°；记录 {summary['samples']} 个样本", flush=True)
        else:
            print('CSV没有运动样本。', flush=True)
    if phase not in ('completed', 'running'):
        log = destination / 'robot.log'
        if log.exists():
            print('机器人日志末尾：\n' + '\n'.join(log.read_text(errors='replace').splitlines()[-8:]), flush=True)
    print('完整记录：' + str(destination), flush=True)


def fetch(client, remote, destination):
    sftp = client.open_sftp()
    sftp.get_channel().settimeout(20)
    files = []
    try:
        for name in ('request.json', 'result.json', 'robot.log', 'motion.csv'):
            try:
                sftp.get(remote + '/' + name, str(destination / name))
                files.append(name)
            except FileNotFoundError:
                continue
    finally:
        sftp.close()
    report(destination)
    return files


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', type=Path, default=ROOT/'config/robot_hosts.json')
    parser.add_argument('--robots', nargs='+', required=True)
    parser.add_argument('--mode', choices=['rotate', 'translate'], default='rotate')
    parser.add_argument('--speed', type=float, default=.05)
    parser.add_argument('--angular-speed', type=float, default=.15)
    parser.add_argument('--seconds', type=float, default=3.)
    parser.add_argument('--pause', type=float, default=1.5)
    parser.add_argument('--run-id')
    group = parser.add_mutually_exclusive_group()
    group.add_argument('--execute', action='store_true')
    group.add_argument('--fetch-only', action='store_true')
    group.add_argument('--report-only', action='store_true', help='Display local results without SSH or motion')
    args = parser.parse_args()
    if args.report_only:
        if args.run_id and not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{1,80}', args.run_id):
            parser.error('Invalid RunId')
        base = ROOT / 'runtime/real-motion'
        if args.run_id:
            destination = base / args.run_id
        else:
            candidates = sorted((p for p in base.glob('*') if (p / 'result.json').is_file()), reverse=True)
            if not candidates:
                parser.error('No local test results')
            destination = candidates[0]
        if not (destination / 'result.json').is_file():
            parser.error('No local result.json for the selected run')
        report(destination)
        return 0
    profiles = json.loads(args.config.read_text())
    if len(args.robots) != 1 or args.robots[0] not in profiles:
        parser.error('Choose exactly one registered robot')
    if not args.fetch_only:
        active = {'speed' if args.mode == 'translate' else 'angular-speed':
                  args.speed if args.mode == 'translate' else args.angular_speed,
                  'seconds': args.seconds, 'pause': args.pause}
        for name, value in active.items():
            if not math.isfinite(value) or value < 0 or (name != 'pause' and value == 0):
                parser.error(f'--{name}={value}: expected a finite ' +
                             ('nonnegative' if name == 'pause' else 'positive') + ' number')
    if args.fetch_only and not args.run_id:
        parser.error('FetchOnly requires RunId')
    run_id = args.run_id or datetime.now().strftime('%Y%m%d-%H%M%S-') + uuid.uuid4().hex[:8]
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{1,80}', run_id):
        parser.error('Invalid RunId')
    robot = args.robots[0]
    profile = profiles[robot]
    request = dict(run_id=run_id, robot=robot, username=profile['username'], mode=args.mode,
                   speed=args.speed, angular_speed=args.angular_speed, seconds=args.seconds, pause=args.pause)
    destination = ROOT / 'runtime/real-motion' / run_id
    destination.mkdir(parents=True, exist_ok=True)
    print('RunId: ' + run_id, flush=True)
    if not args.fetch_only:
        print(json.dumps(request, indent=2), flush=True)
    if not args.execute and not args.fetch_only:
        (destination / 'preview.json').write_text(json.dumps(request, indent=2))
        print('PREVIEW ONLY: no SSH connection or motion request was sent.')
        return 0
    credentials = json.loads(sys.stdin.read().lstrip('\ufeff'))
    from robot_ssh import connect
    client = connect(profile, credentials.get(robot))
    remote = None
    try:
        sftp = client.open_sftp()
        home = sftp.normalize('.')
        sftp.close()
        remote = home + '/team_code/TeamPlaceHolder/project/runtime/motion-tests/' + run_id
        execution_code = 0
        if args.execute:
            (destination / 'request.json').write_text(json.dumps(request, indent=2))
            print('Starting the user-requested test; no automatic retry after a lost SSH reply.', flush=True)
            stdin, stdout, stderr = client.exec_command('python3 -c ' + shlex.quote(REMOTE_RUN),
                                                       timeout=2 * (args.seconds + args.pause) + 30)
            stdin.write(json.dumps(request))
            stdin.channel.shutdown_write()
            output = stdout.read().decode(errors='replace')
            error = stderr.read().decode(errors='replace')
            execution_code = stdout.channel.recv_exit_status()
            (destination / 'transport.log').write_text(output + error)
            print(output + error, flush=True)
        files = fetch(client, remote, destination)
        if 'result.json' not in files:
            return 1
        result = json.loads((destination / 'result.json').read_text())
        return 0 if execution_code == 0 and result.get('phase') == 'completed' and 'motion.csv' in files else 1
    except Exception:
        print('Do not re-run Execute to recover an uncertain test. Fetch results using RunId: ' + run_id, flush=True)
        # Try to retain whatever was already written without issuing another motion request.
        try:
            if remote is not None:
                fetch(client, remote, destination)
        except Exception:
            pass
        raise
    finally:
        client.close()


if __name__ == '__main__':
    raise SystemExit(main())

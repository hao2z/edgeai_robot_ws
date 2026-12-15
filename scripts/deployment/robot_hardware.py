#!/usr/bin/env python3
"""Manage physical robot drivers over SSH; credentials arrive only on stdin."""
import argparse
import concurrent.futures
import contextlib
from datetime import datetime
import json
import os
from pathlib import Path
import shlex
import sys
import threading
import tempfile
import time


ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/robot-tools/deps'))
HOST_KEYS_LOCK = threading.Lock()


@contextlib.contextmanager
def host_key_file_lock(path):
    # Serialize separate PowerShell invocations as well as worker threads.
    with path.open('a+b') as lock:
        if sys.platform == 'win32':
            import msvcrt
            if lock.seek(0, 2) == 0:
                lock.write(b'\0')
                lock.flush()
            lock.seek(0)
            msvcrt.locking(lock.fileno(), msvcrt.LK_LOCK, 1)
            try:
                yield
            finally:
                lock.seek(0)
                msvcrt.locking(lock.fileno(), msvcrt.LK_UNLCK, 1)
        else:
            import fcntl
            fcntl.flock(lock, fcntl.LOCK_EX)
            try:
                yield
            finally:
                fcntl.flock(lock, fcntl.LOCK_UN)


def remember_host_keys(result):
    keys = result.pop('_keys', [])
    if not keys:
        return
    import base64
    import paramiko
    known = ROOT / 'runtime/robot-tools/known_hosts'
    known.parent.mkdir(parents=True, exist_ok=True)
    with HOST_KEYS_LOCK, host_key_file_lock(known.with_suffix('.lock')):
        hosts = paramiko.HostKeys(str(known)) if known.exists() else paramiko.HostKeys()
        changed = False
        for host, kind, value in keys:
            entry = paramiko.hostkeys.HostKeyEntry.from_line(
                host + ' ' + kind + ' ' + base64.b64encode(value).decode())
            current = hosts.lookup(host)
            if current and kind in current:
                if current[kind] != entry.key:
                    raise RuntimeError('SSH host key changed during concurrent connection: ' + host)
                continue
            hosts.add(host, kind, entry.key)
            changed = True
        if not changed:
            return
        descriptor, name = tempfile.mkstemp(prefix='known_hosts-', dir=known.parent)
        os.close(descriptor)
        temporary = Path(name)
        try:
            hosts.save(str(temporary))
            for attempt in range(50):
                try:
                    temporary.replace(known)
                    break
                except PermissionError:
                    # Windows readers can briefly deny rename even though
                    # other writers are excluded by the file lock above.
                    if attempt == 49:
                        raise
                    time.sleep(.1)
        finally:
            temporary.unlink(missing_ok=True)


def execute(robot, profile, password, action, controller='official'):
    import paramiko
    client = paramiko.SSHClient()
    client.load_system_host_keys()
    # First contact is retained in this project's local known-hosts file.
    known = ROOT / 'runtime/robot-tools/known_hosts'
    known.parent.mkdir(parents=True, exist_ok=True)
    if known.exists():
        client.load_host_keys(str(known))
    # The caller persists keys through a shared lock, avoiding parallel writes.
    client.set_missing_host_key_policy(paramiko.AutoAddPolicy())
    result = {'robot': robot, 'name': profile['name'], 'host': profile['host']}
    try:
        client.connect(profile['host'], username=profile['username'], password=password,
                       timeout=12, banner_timeout=15, auth_timeout=15,
                       look_for_keys=False, allow_agent=False)
        # Feed source on stdin: organizer pgrep guards must not mistake source
        # strings in this management command for already running driver nodes.
        command = 'python3 -'
        command += ' ' + shlex.quote('status' if action == 'check' else action) + ' ' + shlex.quote(profile['username'])
        command += ' ' + shlex.quote(controller)
        # Start may prewarm Pixi (<=180 s) and wait for drivers (<=150 s) before replying.
        stdin, stdout, stderr = client.exec_command(command, timeout=420 if action == 'start' else 120)
        stdin.write(Path(__file__).with_name('hardware_service.py').read_text())
        stdin.channel.shutdown_write()
        output = stdout.read().decode(errors='replace')
        error = stderr.read().decode(errors='replace')
        code = stdout.channel.recv_exit_status()
        if output:
            result.update(json.loads(output))
        result.update(ok=code == 0, exit_code=code)
        if error:
            result['stderr'] = error
        if action == 'status' and not result.get('processes'):
            result['operation'] = 'stopped'
        if action == 'check' and result['ok']:
            probe = 'unset CONDA_OVERRIDE_CUDA; '
            probe += 'if [ -f "$HOME/team_code/TeamPlaceHolder/env.sh" ]; then '
            probe += 'source "$HOME/team_code/TeamPlaceHolder/env.sh"; export EDGEAI_ROS_ENV_ACTIVE=false; '
            probe += 'cd "$HOME/team_code/TeamPlaceHolder/project" && exec timeout 25s bash scripts/ros/ros-command.sh python3 - '
            probe += shlex.quote(str(profile['domain'])) + '; else '
            probe += 'cd "$HOME/student_ws" && exec timeout 25s "$HOME/.pixi/bin/pixi" run --frozen python - '
            probe += shlex.quote(str(profile['domain'])) + '; fi'
            stdin, stdout, stderr = client.exec_command(
                'bash -c ' + shlex.quote(probe), timeout=35)
            stdin.write(Path(__file__).with_name('hardware_probe.py').read_text())
            stdin.channel.shutdown_write()
            output = stdout.read().decode(errors='replace')
            error = stderr.read().decode(errors='replace')
            code = stdout.channel.recv_exit_status()
            if output:
                result['sensors'] = json.loads(output)
            result.update(ok=code == 0 and bool(output) and not result['missing'],
                          exit_code=code, operation='sensor_check')
            if error:
                result['stderr'] = error
        result['_keys'] = [(host, key.get_name(), key.asbytes())
                           for host, keys in client.get_host_keys().items() for key in keys.values()
                           if host == profile['host']]
    except Exception as exc:
        result.update(ok=False, error=f'{type(exc).__name__}: {exc}')
    finally:
        client.close()
    return result


def provision_and_start(robot, profile, password, controller, archive, digest):
    """Reconcile deployment and the owned stack, then verify sensor data."""
    from deploy_robots import deploy_and_wait
    deployment = deploy_and_wait(robot, profile, password, archive, digest, controller)
    if not deployment['ok']:
        return deployment
    started = execute(robot, profile, password, 'start', controller)
    if not started['ok']:
        return started
    # A newly created camera process can need several seconds before streaming.
    for attempt in range(3):
        print(f'[{robot}] verifying sensor data ({attempt + 1}/3)', flush=True)
        checked = execute(robot, profile, password, 'check', controller)
        if checked['ok'] or not checked.get('sensors') or checked.get('missing'):
            break
        if attempt < 2:
            time.sleep(2)
    if checked['ok']:
        # A driver may exit while subscriptions are running. Do not let a few
        # early messages turn that shutdown into a successful startup result.
        final = execute(robot, profile, password, 'status', controller)
        remember_host_keys(final)
        checked['final_status'] = final
        for key in ('processes', 'owned_launcher', 'missing', 'controller', 'log'):
            if key in final:
                checked[key] = final[key]
        if not final['ok'] or final.get('missing') or final.get('controller') != controller:
            checked.update(ok=False, operation='driver_exited_during_check')
    checked['startup_operation'] = started.get('operation')
    checked['source_sha256'] = digest
    return checked


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['start', 'status', 'stop', 'check'])
    parser.add_argument('--config', type=Path, default=ROOT/'config/robot_hosts.json')
    parser.add_argument('--robots', nargs='+', default=['all'])
    parser.add_argument('--controller', choices=['official', 'closed_loop'], default='official')
    args = parser.parse_args()
    profiles = json.loads(args.config.read_text())
    selected = list(profiles) if args.robots == ['all'] else args.robots
    if not selected:
        parser.error('No robots selected')
    selected = list(dict.fromkeys(selected))
    for robot in selected:
        if robot not in profiles:
            parser.error('Unknown robot: ' + robot)
    # Windows PowerShell 5.1 can prepend a UTF-8 BOM to the native pipeline.
    credentials = json.loads(sys.stdin.read().lstrip('\ufeff'))
    run = ROOT / 'runtime/robot-hardware' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    run.mkdir(parents=True)
    archive = run / 'source.tar.gz'
    digest = None
    if args.action == 'start' and args.controller == 'closed_loop':
        from deploy_robots import archive_sources
        digest = archive_sources(archive)
        print('Reconciling deployment, controller and sensor readiness on each robot.', flush=True)
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(selected)) as pool:
        if digest:
            jobs = {pool.submit(provision_and_start, r, profiles[r], credentials.get(r), args.controller, archive, digest): r for r in selected}
        else:
            jobs = {pool.submit(execute, r, profiles[r], credentials.get(r), args.action, args.controller): r for r in selected}
        for job in concurrent.futures.as_completed(jobs):
            robot = jobs[job]
            try:
                result = job.result()
            except Exception as exc:
                result = {'robot': robot, 'name': profiles[robot]['name'], 'ok': False,
                          'error': f'{type(exc).__name__}: {exc}'}
            # Serialize host key persistence; passwords are never saved in logs.
            remember_host_keys(result)
            results.append(result)
            detail = result.get('error') or result.get('operation') or ('remote_error' if result.get('stderr') else 'status')
            print(f"[{result['robot']}/{result['name']}] {'OK' if result['ok'] else 'FAIL'} {detail}; "
                  f"missing={','.join(result.get('missing', [])) or '-'}", flush=True)
            if result.get('prewarm'):
                print('  pixi prewarm: ' + result['prewarm'], flush=True)
            if result.get('log'):
                print('  log: ' + result['log'], flush=True)
            if result.get('sensors'):
                print('  Hz: ' + json.dumps(result['sensors']['observed_hz']) +
                      '; missing=' + ','.join(result['sensors']['missing']), flush=True)
            if not result['ok'] and result.get('stderr'):
                print(result['stderr'].strip(), flush=True)
            if not result['ok'] and (result.get('module_error') or result.get('log_tail')):
                print(result.get('module_error') or result['log_tail'], flush=True)
            (run / (result['robot'] + '.json')).write_text(json.dumps(result, indent=2))
    print('Results: ' + str(run), flush=True)
    return 0 if all(r['ok'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())

#!/usr/bin/env python3
"""Local process supervisor for an SSH-managed edge session and HTTP log mirror."""
import argparse
import json
import os
from pathlib import Path
import shutil
import signal
import subprocess
import threading
import time

from log_service import sync_once
from mission_routes import routes
from ssh_client import resolve_ssh


def publish_file(source, destination):
    """Keep followed log inodes stable; publish state snapshots atomically."""
    destination.parent.mkdir(parents=True, exist_ok=True)
    if destination.suffix == '.log':
        with source.open('rb') as incoming, destination.open('r+b' if destination.exists() else 'w+b') as output:
            size = output.seek(0, os.SEEK_END)
            start = max(0, size-256)
            output.seek(start)
            incoming.seek(start)
            if source.stat().st_size >= size and output.read() == incoming.read(size-start):
                output.seek(size)
                shutil.copyfileobj(incoming, output)
            else:
                incoming.seek(0)
                output.seek(0)
                shutil.copyfileobj(incoming, output)
                output.truncate()
        return
    data = source.read_bytes()
    if not destination.exists() or destination.read_bytes() != data:
        temporary = destination.with_name(destination.name+'.mirror')
        temporary.write_bytes(data)
        temporary.replace(destination)


class SessionMirror:
    AUDIT_INTERVAL_S = 5.

    def __init__(self, directory, url, token):
        self.directory = directory
        self.url = url
        self.token = token
        self.mirror = directory/'edge'
        self.source = self.mirror/directory.name
        self.next_audit = float('-inf')
        self.audit_warning = False

    def sync(self, *, final=False):
        sync_once(self.url, self.token, self.mirror, session=self.directory.name)
        for path in self.source.rglob('*'):
            if not path.is_file():
                continue
            relative = path.relative_to(self.source)
            name = relative.name
            if (name in ('mission-runtime.json', 'mission-reference.json', 'localization-state.json',
                         'handover-targets.json', 'cooperative-targets.json', 'task1-output.json',
                         'truth.jsonl', 'truth-targets.json')
                    or name.endswith(('-truth.jsonl', '-local-audit.json', '-local-audit.log'))
                    or name.startswith('.') or relative.suffix not in ('.log', '.json', '.jsonl', '.txt')):
                continue
            destination = self.directory/('edge-start.log' if relative == Path('start.log') else relative)
            publish_file(path, destination)
        if (self.source/'task2b-ready').exists():
            (self.directory/'task2b-ready').touch()

        if not final and time.monotonic() < self.next_audit:
            return
        try:
            # Keep optional audit dependencies and failures out of the mirror status.
            from local_audit import audit_session
            audit_session(self.directory, results_directory=self.source,
                          retry_interval_s=0. if final else self.AUDIT_INTERVAL_S)
            self.audit_warning = False
        except Exception as error:
            if not self.audit_warning:
                print('[WARN] R1 local truth audit failed: '+str(error), flush=True)
            self.audit_warning = True
        finally:
            self.next_audit = time.monotonic()+self.AUDIT_INTERVAL_S


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--domain', type=int, required=True)
    p.add_argument('--remote-domain', type=int, default=199)
    p.add_argument('--host', default='130.237.11.123')
    a = p.parse_args()
    if a.domain == a.remote_domain:
        p.error('Robot and edge DDS domains must differ')
    config = json.loads(a.config.read_text())
    directory = Path(config['directory'])
    root = Path(config['project_root'])
    session = directory.name
    import re
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
        p.error('Invalid session ID')
    ssh = resolve_ssh()
    if not ssh:
        raise RuntimeError('SSH client unavailable')
    options = [ssh, '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
               '-o', 'ConnectTimeout=10', 'r1']
    def remote(command, data=None):
        call = subprocess.run(options+[command], input=data, text=True,
                              capture_output=True, timeout=110)
        if call.returncode:
            raise RuntimeError('R1 SSH: '+(call.stderr or call.stdout).strip())
        return call.stdout
    ctl = 'python3 ~/edgeai-coordinator/scripts/coordinator_ctl.py '
    status = json.loads(remote(ctl+'status'))
    if status['running']:
        raise RuntimeError('R1 already owns an active session; stop it explicitly first')
    if not status.get('built') or not status.get('logs_running'):
        raise RuntimeError('R1 coordinator build or HTTP service is not ready; inspect R1-Coordinator.ps1 Status')
    print('[INFO] R1 coordinator ready; starting session bridges (inference is managed separately)', flush=True)
    local_routes = directory/'bridge-local-routes.json'
    local_routes.write_text(json.dumps(routes(config, 'local')))
    # Fixed remote path, no credentials or shell fragments in the payload.
    remote("python3 -c 'import pathlib,sys,json; d=json.load(sys.stdin); "
           "p=pathlib.Path.home()/\"edgeai-coordinator/run/mission-routes.json\"; "
           "p.write_text(json.dumps(d))'", json.dumps(routes(config, 'remote')))
    remote('python3 ~/edgeai-coordinator/scripts/bridge_service.py stop')
    remote('python3 ~/edgeai-coordinator/scripts/bridge_service.py start --bridge-only '
           f'--domain {a.remote_domain} --host {a.host} '
           '--routes ~/edgeai-coordinator/run/mission-routes.json')
    environment = dict(os.environ, EDGEAI_BRIDGE_ROUTES=str(local_routes))
    stopping = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    bridge = None
    robot_bridges = []
    started = False
    token = (root/'runtime/r1-bridge.key').read_text().strip()
    synchronize = SessionMirror(directory, f'http://{a.host}:18989', token).sync
    try:
        if (config.get('deployment',{}).get('mode') != 'distributed' or
                config.get('deployment',{}).get('bridge_mode','gateway') == 'gateway'):
            with (directory/'bridge.log').open('ab') as output:
                bridge = subprocess.Popen(['bash', str(root/'scripts/remote/connect-bridge.sh'),
                    str(a.domain), f'tcp/{a.host}:18988'], env=environment, stdout=output,
                    stderr=subprocess.STDOUT, start_new_session=True)
        elif config.get('deployment',{}).get('mode') == 'distributed':
            for robot in config['fleet']['robots']:
                with (directory/(robot+'-bridge.log')).open('ab') as output:
                    robot_bridges.append(subprocess.Popen(['python3',str(root/'scripts/deployment/runtime.py'),
                        'bridge','--config',str(a.config),'--robot',robot,
                        '--directory',str(directory/'bridges'/robot),
                        '--token-file',str(root/'runtime/r1-bridge.key')],
                        env=environment,stdout=output,stderr=subprocess.STDOUT,start_new_session=True))
        remote(ctl+f'start --session {session} --domain {a.remote_domain}')
        started = True
        print('[INFO] R1 session started; mirroring authoritative logs to the local session directory', flush=True)
        next_status = 0.
        disconnected = False
        status_warning = None
        while not stopping.is_set():
            if bridge is not None and bridge.poll() is not None:
                raise RuntimeError('Local ROS bridge exited; inspect bridge.log')
            if any(p.poll() is not None for p in robot_bridges):
                raise RuntimeError('A robot ROS bridge exited; inspect robotN-bridge.log')
            try:
                synchronize()
                if disconnected:
                    print('[INFO] R1 log service reconnected', flush=True)
                disconnected = False
            except (OSError, ValueError) as error:
                if not disconnected:
                    print('[WARN] R1 log sync retry: '+str(error), flush=True)
                disconnected = True
            if time.monotonic() >= next_status:
                next_status = time.monotonic()+5.
                try:
                    status = json.loads(remote(ctl+'status'))
                    if type(status.get('running')) is not bool:
                        raise ValueError('Missing coordinator running state')
                except (RuntimeError, OSError, ValueError, subprocess.TimeoutExpired) as error:
                    # Administrative transport failure is not a mission result.
                    # Preserve the live ROS bridge while retrying supervisor status.
                    if status_warning is None:
                        print('[WARN] R1 status unavailable; mission retained, retrying: '+str(error), flush=True)
                    status_warning = str(error)
                else:
                    if status_warning is not None:
                        print('[INFO] R1 supervisor status reconnected', flush=True)
                        status_warning = None
                    if not status['running']:
                        synchronize()
                        return status.get('exit_code') or 0
            stopping.wait(1.)
        return 130
    finally:
        if started:
            try:
                remote(ctl+f'stop --session {session}')
                synchronize(final=True)
            except (OSError, ValueError, RuntimeError, subprocess.TimeoutExpired) as error:
                print('[ERROR] R1 session cleanup or final log sync failed: '+str(error), flush=True)
        if bridge and bridge.poll() is None:
            os.killpg(bridge.pid, signal.SIGTERM)
            try:
                bridge.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(bridge.pid, signal.SIGKILL)
        for child in robot_bridges:
            if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
        for child in robot_bridges:
            try:child.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL)


if __name__ == '__main__':
    raise SystemExit(main())

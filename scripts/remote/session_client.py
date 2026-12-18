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

from log_service import TRANSIENT_SYNC_ERRORS, sync_once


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
            if name in ('events.log', 'events.jsonl', 'console.log', 'log-summary.json'):
                continue  # Derived by the local simulation's existing event reducer.
            if (name in ('mission-runtime.json', 'mission-reference.json', 'localization-state.json',
                         'handover-targets.json', 'cooperative-targets.json', 'task1-output.json',
                         'truth.jsonl', 'truth-targets.json')
                    or name.endswith(('-truth.jsonl', '-local-audit.json', '-local-audit.log'))
                    or name.startswith('.') or (relative.suffix not in ('.log', '.json', '.jsonl', '.txt') and name not in ('ready','task2b-ready'))):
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
    p.add_argument('--remote-domain', type=int)
    p.add_argument('--host', help='R1 HTTP host (default: the session deployment r1.host)')
    a = p.parse_args()
    config = json.loads(a.config.read_text())
    placement = config['deployment']
    # Sessions record the R1 block from config/deployment.yaml; older ones fall back to it.
    if 'r1' not in placement:
        import sys
        sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'deployment'))
        from deployment_settings import r1 as configured_r1
        placement['r1'] = configured_r1()
    r1 = placement['r1']
    a.host = a.host or r1['host']
    if placement.get('mode') != 'distributed' or placement.get('bridge_mode','per_robot') != 'per_robot':
        p.error('Integrated missions require distributed deployment with one bridge per robot')
    remote_domain = placement['coordinator_domain']
    if a.remote_domain is not None and a.remote_domain != remote_domain:
        p.error('--remote-domain differs from the prepared coordinator domain')
    a.remote_domain = remote_domain
    if a.domain == a.remote_domain:
        p.error('Robot and edge DDS domains must differ')
    directory = Path(config['directory'])
    root = Path(config['project_root'])
    session = directory.name
    import re
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
        p.error('Invalid session ID')
    from session_control import SessionControl
    control = SessionControl()
    status = control.call('status')
    if status['running']:
        raise RuntimeError('R1 already owns an active session; stop it explicitly first')
    if not status.get('built') or not status.get('logs_running'):
        raise RuntimeError('R1 coordinator build or HTTP service is not ready')
    print('[INFO] Shared R1 coordinator ready; starting robot bridges',flush=True)
    environment = dict(os.environ)
    stopping = threading.Event()
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    robot_bridges = []
    started = False
    token_file = Path(os.environ.get('EDGEAI_BRIDGE_TOKEN_FILE', str(root/'runtime/r1-bridge.key')))
    token = token_file.read_text().strip()
    synchronize = SessionMirror(directory, f"http://{a.host}:{r1['service_port']}", token).sync
    try:
        for robot in config['fleet']['robots']:
            with (directory/(robot+'-bridge.log')).open('ab') as output:
                robot_bridges.append(subprocess.Popen(['python3',str(root/'scripts/deployment/runtime.py'),
                    'bridge','--config',str(a.config),'--robot',robot,
                    '--directory',str(directory/'bridges'/robot),
                    '--token-file',str(token_file)],
                    env=environment,stdout=output,stderr=subprocess.STDOUT,start_new_session=True))
        from session_bootstrap import stage
        bootstrap = stage(config, directory)
        control.stage(session,a.remote_domain,bootstrap)
        control.call('start',session,a.remote_domain)
        started = True
        print('[INFO] R1 session started; mirroring authoritative logs to the local session directory', flush=True)
        failed_bridges = set()
        next_status = 0.
        disconnected = False
        status_warning = None
        while not stopping.is_set():
            for robot, child in zip(config['fleet']['robots'],robot_bridges):
                if child.poll() is not None and robot not in failed_bridges:
                    print('[ERROR] '+robot+' bridge exited; remaining fleet retained',flush=True)
                    failed_bridges.add(robot)
            try:
                synchronize()
                if disconnected:
                    print('[INFO] R1 log service reconnected', flush=True)
                disconnected = False
            except TRANSIENT_SYNC_ERRORS as error:
                if not disconnected:
                    print('[WARN] R1 log sync retry: '+str(error), flush=True)
                disconnected = True
            if time.monotonic() >= next_status:
                next_status = time.monotonic()+5.
                try:
                    status = control.call('status')
                    if type(status.get('running')) is not bool:
                        raise ValueError('Missing coordinator running state')
                except (RuntimeError, subprocess.TimeoutExpired, *TRANSIENT_SYNC_ERRORS) as error:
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
                control.call('stop',session,a.remote_domain)
                synchronize(final=True)
            except (RuntimeError, subprocess.TimeoutExpired, *TRANSIENT_SYNC_ERRORS) as error:
                print('[ERROR] R1 session cleanup or final log sync failed: '+str(error), flush=True)
        for child in robot_bridges:
            if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
        for child in robot_bridges:
            try:child.wait(timeout=10)
            except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL)


if __name__ == '__main__':
    raise SystemExit(main())

"""Team-owned process supervisor, sent over SSH by robot_services.py."""
import fcntl
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT = Path.home() / 'team_code/TeamPlaceHolder'


def alive(record):
    try:
        stat = Path('/proc', str(record['pid']), 'stat').read_text().split(') ', 1)[1].split()
        return stat[0] != 'Z' and stat[19] == record['start_ticks']
    except (OSError, KeyError):
        return False


def stop(records):
    # Keep the bridge while the agent cancels its owned profiles.
    for name in ('shared', 'agent', 'adapter', 'bridge'):
        record = records.get(name)
        if not record or not alive(record):
            continue
        os.killpg(record['pid'], signal.SIGTERM)
        deadline = time.monotonic() + 20
        while alive(record) and time.monotonic() < deadline:
            time.sleep(.1)
        if alive(record):
            os.killpg(record['pid'], signal.SIGKILL)


def main(request):
    directory = ROOT / 'runtime/services'
    statefile = directory / 'processes.json'
    if request['action'] == 'status':
        state = json.loads(statefile.read_text()) if statefile.exists() else {}
        return dict(ok=True, processes={k: dict(v, running=alive(v)) for k, v in state.get('processes', {}).items()},
                    session=state.get('session'), enable_motion=state.get('enable_motion'))
    directory.mkdir(parents=True, exist_ok=True)
    with (directory / 'control.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        state = json.loads(statefile.read_text()) if statefile.exists() else {}
        records = state.get('processes', {})
        if request['action'] == 'stop':
            stop(records)
            statefile.unlink(missing_ok=True)
            return dict(ok=True, operation='stopped')
        desired = dict(session=request['session'], enable_motion=request['enable_motion'],
                       config_sha256=request['config_sha256'])
        if any(alive(r) for r in records.values()):
            required = ['bridge', 'adapter', 'agent']
            if request['config']['deployment']['session_host'] == request['robot']:
                required.append('shared')
            if all(alive(records.get(n, {})) for n in required) and all(state.get(k) == v for k, v in desired.items()):
                return dict(ok=True, operation='already_running', **state)
            raise RuntimeError('Existing services are partial or use another configuration; stop them before restarting')
        project = ROOT / 'project'
        for path in (ROOT/'env.sh', project/'scripts/deployment/runtime.py', directory/'bridge.key', directory/'bridge-binary'):
            if not path.is_file():
                raise RuntimeError('Required deployed file missing: ' + str(path))
        identity = json.loads((ROOT/'robot-identity.json').read_text())
        if identity['robot'] != request['robot']:
            raise RuntimeError('Deployed robot identity mismatch')
        config = request['config']
        sys.path[:0] = [str(project/'src/edgeai_runtime'), str(project/'scripts/remote')]
        from bridge_config import make_config
        domain = config['deployment']['robot_domains'][request['robot']]
        if domain != identity['application_domain']:
            raise RuntimeError('Mission application domain differs from deployed hardware identity')
        endpoint = config['deployment']['r1_endpoint']
        protocol, address = endpoint.split('/', 1)
        host, port = address.rsplit(':', 1)
        if protocol != 'tcp':
            raise ValueError('This launcher requires a TCP R1 endpoint')
        with socket.create_connection((host, int(port)), timeout=8):
            pass
        source = directory / 'mission-source.json'
        source.write_text(json.dumps(config))
        bridge_config = directory / 'bridge.json'
        bridge_config.write_text(json.dumps(make_config('local', domain, endpoint, directory/'bridge.key')))
        bridge_config.chmod(0o600)
        environment = dict(os.environ, ROS_DISTRO='jazzy', ROS_DOMAIN_ID=str(domain), RUST_LOG='warn')
        def ros_command(arguments):
            import shlex
            command = 'unset CONDA_OVERRIDE_CUDA; source '+shlex.quote(str(ROOT/'env.sh'))
            command += '; export EDGEAI_ROS_ENV_ACTIVE=false; exec bash '
            command += shlex.quote(str(project/'scripts/ros/ros-command.sh'))+' '+shlex.join(arguments)
            return ['bash', '-lc', command]
        adapter = ['python3', '-u', str(project/'scripts/deployment/hardware_adapter.py'), '--robot', request['robot']]
        if request['enable_motion']:
            adapter.append('--enable-motion')
        commands = dict(bridge=[str(directory/'bridge-binary'), '-c', str(bridge_config)],
                        adapter=ros_command(adapter),
                        agent=ros_command(['python3', '-u', str(project/'scripts/deployment/runtime.py'),
                            'robot', '--config', str(source), '--robot', request['robot'],
                            '--directory', str(ROOT/'runtime/sessions'/request['session'])]))
        if config['deployment']['session_host'] == request['robot']:
            sys.path.insert(0, str(project/'scripts/deployment'))
            from runtime import bootstrap
            shared = bootstrap(config, project, ROOT/'runtime/shared'/request['session'], request['robot'])
            from edgeai_runtime.deployment import install_robot_bundle
            install_robot_bundle(request['resources'], json.loads(shared.read_text()))
            commands['shared'] = ros_command(['python3', '-u', str(project/'scripts/deployment/runtime.py'),
                'shared', '--config', str(shared), '--robot', request['robot']])
        records = {}
        try:
            for name, command in commands.items():
                log = directory / (name+'.log')
                with log.open('ab') as stream:
                    child = subprocess.Popen(command, env=environment, stdin=subprocess.DEVNULL,
                        stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
                stat = Path('/proc', str(child.pid), 'stat').read_text().split(') ', 1)[1].split()
                records[name] = dict(pid=child.pid, start_ticks=stat[19], log=str(log))
                statefile.write_text(json.dumps(dict(desired, processes=records)))
            deadline = time.monotonic()+5
            while time.monotonic()<deadline:
                for name, record in records.items():
                    if not alive(record):
                        raise RuntimeError(name+' exited: '+Path(record['log']).read_text(errors='replace')[-2000:])
                time.sleep(.2)
        except Exception:
            stop(records)
            statefile.unlink(missing_ok=True)
            raise
        return dict(ok=True, operation='processes_started', **desired, processes=records,
                    note='Process startup checked; R1 must confirm ROS management readiness')


if __name__ == '__main__':
    try:
        print(json.dumps(main(REQUEST)), flush=True)
    except Exception as error:
        print(json.dumps(dict(ok=False, error=str(error))), flush=True)
        raise SystemExit(1)

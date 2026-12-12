#!/usr/bin/env python3
"""Start one deployment role using a prepared mission configuration."""
import argparse
import copy
import json
import os
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'), str(ROOT/'scripts/remote')]
from edgeai_runtime.deployment import validate_robot, robot_domain, configure_robot_domains
from edgeai_runtime.runtime_resources import rebase


def bootstrap(source, root, directory, robot):
    validate_robot(source, robot)
    config = rebase(copy.deepcopy(source), source['directory'], source['project_root'], directory, root)
    config.update(directory=str(directory), project_root=str(root), remote_execution=False)
    config['deployment'] = dict(config.get('deployment', {}), mode='distributed', owned_robots=[robot])
    directory.mkdir(parents=True, exist_ok=True)
    path = directory/'mission-runtime.json'
    path.write_text(json.dumps(config, indent=2))
    return path


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('role', choices=('robot', 'shared', 'bridge', 'monitor'))
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--robot')
    p.add_argument('--domain',type=int,default=194,help='Isolated local monitor DDS domain')
    p.add_argument('--directory', type=Path, help='Local session directory; basename must match the source session')
    p.add_argument('--token-file', type=Path, help='Local existing credential, required for bridge and monitor')
    p.add_argument('--bridge-binary', type=Path,
                   default=Path(os.environ.get('EDGEAI_BRIDGE_BINARY',
                       str(Path.home()/'.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds'))))
    a = p.parse_args()
    if a.role == 'monitor' and a.robot is not None:
        p.error('Monitor subscribes to the configured fleet; omit --robot')
    source = json.loads(a.config.read_text())
    if a.role!='monitor':validate_robot(source, a.robot)
    source.setdefault('deployment', {})['mode'] = 'distributed'
    if a.role == 'shared':
        if source['deployment'].get('session_host', 'robot1') != a.robot:
            p.error('Only the configured session_host may start the shared stage owner')
        # Shared owner consumes a locally prepared session, including map and
        # mission files. Copying a foreign absolute path is not a deployment.
        if Path(source['project_root']).resolve() != ROOT:
            p.error('Prepare the shared mission configuration in this checkout first')
        a.config.write_text(json.dumps(source, indent=2))
        command = ['python3', '-u', str(ROOT/'src/edgeai_mission/scripts/stage_manager.py'), '--config', str(a.config)]
    elif a.role == 'robot':
        directory = a.directory or ROOT/'runtime/robot-agents'/a.robot/Path(source['directory']).name
        if directory.name != Path(source['directory']).name:
            p.error('Local session directory basename must match the source session')
        path = bootstrap(source, ROOT, directory, a.robot)
        command = ['python3', '-u', str(ROOT/'src/edgeai_runtime/scripts/robot_agent.py'),
                   '--config', str(path), '--robot', a.robot]
    else:
        if not a.token_file or not a.token_file.is_file():
            p.error('Provide the local bridge credential with --token-file')
        from bridge_config import make_config
        directory = a.directory or ROOT/'runtime/robot-bridges'/(a.robot or f'monitor-{a.domain}')
        directory.mkdir(parents=True, exist_ok=True)
        if a.role=='monitor':
            if not 0<=a.domain<=232: p.error('Monitor domain must be between 0 and 232')
            if a.domain in (*configure_robot_domains(source).values(),source['deployment'].get('coordinator_domain',196)):
                p.error('Monitor domain must differ from application/coordinator domains')
        config = make_config('local', a.domain if a.role=='monitor' else robot_domain(source,a.robot),
            source['deployment'].get('r1_endpoint','tcp/130.237.11.123:18988'), a.token_file)
        # One bridge owner for this namespace, even if accidentally started twice.
        import fcntl
        lock = (directory/'bridge.lock').open('w')
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        os.set_inheritable(lock.fileno(), True)
        # Do not overwrite a running owner's config before acquiring its lock.
        path = directory/'bridge.json'
        path.touch(mode=0o600, exist_ok=True)
        path.chmod(0o600)
        path.write_text(json.dumps(config))
        os.environ.setdefault('ROS_DISTRO', 'jazzy')
        os.environ.setdefault('RUST_LOG', 'warn')
        command = [str(a.bridge_binary), '-c', str(path)]
    os.environ['ROS_DOMAIN_ID'] = str(a.domain if a.role=='monitor' else robot_domain(source,a.robot))
    if a.role not in ('bridge','monitor'):
        command = ['bash', str(ROOT/'scripts/ros/ros-command.sh'), *command]
    os.execvp(command[0], command)


if __name__ == '__main__':
    main()

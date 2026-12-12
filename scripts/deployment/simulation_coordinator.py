#!/usr/bin/env python3
"""Run the R1 side in a second DDS domain with one bridge per distinct domain."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/remote'))
sys.path.insert(0,str(ROOT/'src/edgeai_mission'))
from edgeai_runtime.deployment import configure_robot_domains
from bridge_config import make_config, REMOTE_CYCLONEDDS_URI
from session_client import publish_file


def mirror_session(source, destination, failures):
    """Monitoring I/O must not tear down the robot/coordinator control plane."""
    for path in source.iterdir():
        try:
            if path.is_file() and (path.suffix=='.log' or path.name in
                    ('mission-result.json','task2b-ready')):
                publish_file(path,destination/path.name)
                failures.discard(path.name)
        except OSError as error:
            if path.name not in failures:
                print(f'[WARN] Log mirror deferred for {path.name}: {error}; control continues',flush=True)
                failures.add(path.name)


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config',type=Path,required=True)
    a=p.parse_args();config=json.loads(a.config.read_text())
    directory=Path(config['directory']);edge=directory/'edge'/directory.name
    edge.mkdir(parents=True,exist_ok=True)
    app=int(os.environ['ROS_DOMAIN_ID'])
    domain=int(config['deployment'].get('coordinator_domain',196))
    if abs(domain-app)<2:
        raise ValueError('Simulation DDS domains must differ by at least two to reserve participant ports')
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    # Remote monitoring attaches to this same router, never a second bridge
    # exporting/importing the application's DDS graph through another overlay.
    port=int(os.environ.get('EDGEAI_SIMULATION_ROUTER_PORT',port))
    listen=f'tcp/{"0.0.0.0" if os.environ.get("EDGEAI_SIMULATION_ROUTER_PORT") else "127.0.0.1"}:{port}'
    endpoint=f'tcp/127.0.0.1:{port}'
    token_file=os.environ.get('EDGEAI_SIMULATION_ROUTER_TOKEN_FILE')
    token=Path(token_file) if token_file else directory/'local-simulation-bridge.key'
    if not token_file:
        import secrets
        token.write_text(secrets.token_hex(32));token.chmod(0o600)
    binary=Path(os.environ.get('EDGEAI_BRIDGE_BINARY',str(Path.home()/'.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds')))
    if not binary.is_file():raise RuntimeError('Install the existing ROS bridge before distributed simulation')
    robot_domains = configure_robot_domains(config)
    children=[];stopping=False
    def stop(*_):
        nonlocal stopping
        stopping=True
    signal.signal(signal.SIGTERM,stop);signal.signal(signal.SIGINT,stop)
    def start(command,log,environment):
        with (directory/log).open('ab') as output:
            child=subprocess.Popen(command,env=environment,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);return child
    try:
        # Match hardware: one DDS graph and one bridge per robot. The router is
        # the only connection between these graphs, including peer data.
        plans=[('coordinator',domain,'remote')]+[
            (robot,dds,'local') for robot,dds in robot_domains.items()]
        for owner,dds,role in plans:
            path=directory/(owner+'-bridge.json')
            bridge=make_config(role,dds,listen if role=='remote' else endpoint,token)
            if token_file:
                bridge['plugins']['ros2dds']['pub_max_frequencies'] = [
                    '/clock=30', '.*/plan=3', '.*/costmap=1', '.*/costmap_updates=2', '.*/camera/.*=5']
                bridge['plugins']['ros2dds']['reliable_routes_blocking'] = False
            path.write_text(json.dumps(bridge))
            path.chmod(0o600)
            start([str(binary),'-c',str(path)],owner+'-bridge.log',dict(os.environ,ROS_DISTRO='jazzy',
                ROS_DOMAIN_ID=str(dds),RUST_LOG='warn',CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI))
            if role=='remote':
                end=time.monotonic()+15.
                while True:
                    try:
                        with socket.create_connection(('127.0.0.1',port),timeout=.2):break
                    except OSError:
                        if children[-1].poll() is not None or time.monotonic()>end:
                            raise RuntimeError('Coordinator bridge did not open its endpoint')
                        time.sleep(.05)
        env=dict(os.environ,ROS_DOMAIN_ID=str(domain),CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,
                 ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST')
        coordinator=start([sys.executable,str(ROOT/'scripts/remote/run_coordinator.py'),
            '--directory',str(edge),'--root',str(ROOT)],'edge-start.log',env)
        mirror_failures=set()
        def mirror():
            mirror_session(edge,directory,mirror_failures)
        coordinator_exit_reported=False
        while not stopping:
            mirror()
            if coordinator.poll() is not None and not coordinator_exit_reported:
                print(f'[ERROR] Coordinator exited ({coordinator.returncode}); robot bridges retained. '
                      'Stop this session explicitly to close transport.',flush=True)
                coordinator_exit_reported=True
            if any(c.poll() is not None for c in children[:-1]):
                raise RuntimeError('Simulation robot/coordinator bridge exited')
            time.sleep(.5)
        return coordinator.returncode or 0
    finally:
        # Keep bridges alive while the coordinator cancels outstanding actions.
        for child in reversed(children):
            if child.poll() is None:os.killpg(child.pid,signal.SIGTERM)
            try:child.wait(timeout=65 if child==children[-1] else 10)
            except subprocess.TimeoutExpired:
                os.killpg(child.pid,signal.SIGKILL);child.wait()
        if edge.exists():mirror()


if __name__=='__main__':raise SystemExit(main())

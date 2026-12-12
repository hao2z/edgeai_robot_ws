"""Session worker inside the dedicated simulation container; no host operations."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import time

from bridge_config import REMOTE_CYCLONEDDS_URI
from simulation_routes import routes

ROOT = Path('/opt/edgeai/project')
RESULTS = Path('/opt/edgeai/results')


def run(a):
    directory = RESULTS/a.session
    directory.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, EDGEAI_BUILD_ROOT='/opt/edgeai/benchmark-build',
               EDGEAI_NATIVE_CACHE='/opt/edgeai/benchmark-cache', EDGEAI_ROS_BACKEND='native',
               EDGEAI_COORDINATOR_HOST='r1', EDGEAI_SESSION_DIR=str(directory),
               EDGEAI_DEPLOYMENT_MODE='distributed', EDGEAI_EMBEDDED_COORDINATOR='true',
               EDGEAI_BRIDGE_BINARY='/opt/edgeai/monitor-bin/zenoh-bridge-ros2dds',
               EDGEAI_SIMULATION_ROUTER_PORT='18998',
               EDGEAI_R1_ENDPOINT='tcp/127.0.0.1:18998',
               EDGEAI_SIMULATION_ROUTER_TOKEN_FILE=str(RESULTS/'monitor.key'),
               EDGEAI_GUI='false', EDGEAI_RVIZ='false', EDGEAI_HEADLESS_RENDERING='true',
               EDGEAI_ROS_DOMAIN=str(a.domain), ROS_DOMAIN_ID=str(a.domain),
               RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,
               ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', GALLIUM_DRIVER='',
               EDGEAI_RUNTIME_PROFILE=a.profile)
    manifest = ROOT/'config/arenas'/('robots_'+a.arena+'.yaml')
    if a.arena == 'simple': manifest = ROOT/'config/arenas/robots.yaml'
    import yaml
    fleet = yaml.safe_load(manifest.read_text())
    count = fleet.get('robot_count', 'auto')
    robots = [r['name'] for r in fleet['robots'][:None if count == 'auto' else count]]
    env['EDGEAI_RVIZ_FPS'] = '15'
    env['EDGEAI_TASK2B_INTERACTIVE'] = str(a.task2b_interactive).lower()
    (directory/'monitor-routes.json').write_text(json.dumps(routes(robots,'local',images=a.images,costmaps=a.costmaps)))
    children=[]
    stopping=[False]
    signal.signal(signal.SIGTERM,lambda *_:stopping.__setitem__(0,True))
    signal.signal(signal.SIGINT,lambda *_:stopping.__setitem__(0,True))
    def start(command, log, environment=None):
        with (directory/log).open('ab') as output:
            child=subprocess.Popen(command,cwd=ROOT,env=environment or env,stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        children.append(child);return child
    state=RESULTS/'remote-session.json'
    state.write_text(json.dumps(dict(pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21],
                                    session=a.session,domain=a.domain,robots=robots,
                                    images=a.images,costmaps=a.costmaps,task2b_interactive=a.task2b_interactive)))
    try:
        start(['bash','scripts/ros/ros-command.sh','python3','scripts/remote/log_service.py','serve',
               '--directory',str(directory),'--session-root',str(directory/'edge'),
               '--inference-url','http://130.237.11.123:18080',
               '--token-file',str(RESULTS/'monitor.key'),'--host','0.0.0.0','--port','18999'],'monitor-logs.log',
               dict(env,ROS_DOMAIN_ID='196'))
        mission=start(['bash','scripts/ros/with-ros-env.sh','bash','scripts/simulation/run-autonomous-mission.sh',
                       str(a.duration),str(directory/'map'),'rpp',a.arena,'rectangle'],'launch.log')
        failed_monitors=set()
        while not stopping[0] and mission.poll() is None:
            for child in children[:-1]:
                if child.poll() is not None and child.pid not in failed_monitors:
                    print(f'[WARN] Monitor service exited (pid={child.pid}, code={child.returncode}); '
                          'robot mission retained.',flush=True)
                    failed_monitors.add(child.pid)
            # Generate the normal per-fleet RViz configuration once runtime config exists.
            nav=directory/'nav2-runtime.yaml'
            if nav.exists() and not (directory/'remote-monitor.rviz').exists():
                subprocess.run(['python3','scripts/ros/prepare_session_rviz.py',
                    'src/edgeai_exploration/rviz/exploration.rviz',str(directory/'remote-monitor.rviz'),
                    'false','rpp',str(nav)],cwd=ROOT,env=dict(env,EDGEAI_ROBOT_NAMES=','.join(robots),EDGEAI_JOINT_MAPPING='true'),check=True)
                from simulation_monitor import prepare_monitor_rviz
                prepare_monitor_rviz(directory/'remote-monitor.rviz', images=a.images, costmaps=a.costmaps)
            time.sleep(.5)
    finally:
        gui_state = RESULTS/'remote-gui.json'
        if gui_state.exists():
            from simulation_process import signal_record
            signal_record(gui_state)
        # Give the mission launcher time to reap its process groups before stopping transport.
        for child in reversed(children):
            if child.poll() is None:
                # The mission shell orders distributed shutdown itself. A group
                # signal would also kill bridges/agents before it can cancel
                # their outstanding management requests.
                if child is mission:
                    child.terminate()
                else:
                    os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=65)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        (directory/'remote-session-finished.json').write_text(json.dumps(dict(exit_code=mission.poll() if 'mission' in locals() else None)))
        state.unlink(missing_ok=True)
    return mission.returncode


def gui():
    state=json.loads((RESULTS/'remote-session.json').read_text())
    # Reuse the simulation's Gazebo transport partition; GUI owns no physics server.
    environment=None
    deadline=time.monotonic()+60
    while environment is None and time.monotonic()<deadline:
        directory = RESULTS/state['session']
        if (directory/'stopping').exists():
            raise RuntimeError('Simulator startup failed or stopped; inspect '+str(directory/'sim.log'))
        for entry in Path('/proc').iterdir():
            if not entry.name.isdigit():continue
            try:
                command=(entry/'cmdline').read_bytes().replace(b'\0',b' ')
                values=dict(v.split('=',1) for v in (entry/'environ').read_bytes().decode().split('\0') if '=' in v)
                if b'gz sim -r -s' in command and values.get('EDGEAI_SESSION_DIR')==str(RESULTS/state['session']):
                    environment=values;break
            except (OSError,ValueError,UnicodeError):pass
        if environment is None:time.sleep(.5)
    if environment is None:raise RuntimeError('Simulation server is not running yet')
    env=dict(os.environ,**environment);env.update(DISPLAY=':91',QT_X11_NO_MITSHM='1')
    # Keep EGL sensor rendering untouched; GUI may use software rendering on Xvfb.
    env['LIBGL_ALWAYS_SOFTWARE']='1';env.pop('GALLIUM_DRIVER',None)
    tokens = RESULTS/'monitor-desktop.tokens'
    tokens.write_text((RESULTS/'monitor.key').read_text().strip()+': 127.0.0.1:5901\n')
    tokens.chmod(0o600)
    children=[]
    marker=RESULTS/'remote-gui.json'
    marker.write_text(json.dumps(dict(pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21])))
    signal.signal(signal.SIGTERM,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        commands=[['Xvfb',':91','-screen','0','1440x900x24','-nolisten','tcp'],['openbox'],
                  ['x11vnc','-display',':91','-forever','-shared','-nopw','-localhost','-rfbport','5901'],
                  ['websockify','--web=/usr/share/novnc','--token-plugin=TokenFile',
                   '--token-source='+str(tokens),'0.0.0.0:6080'],
                  ['bash','scripts/ros/with-ros-env.sh','gz','sim','-g']]
        for command in commands:
            children.append(subprocess.Popen(command,cwd=ROOT,env=env,start_new_session=True));time.sleep(1)
        while all(p.poll() is None for p in children):time.sleep(1)
    except KeyboardInterrupt:pass
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid,signal.SIGTERM)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL)
        marker.unlink(missing_ok=True)


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('operation',choices=['run','gui'])
    p.add_argument('--session',default='remote');p.add_argument('--arena',default='obstacle_rooms')
    p.add_argument('--duration',type=int,default=3600);p.add_argument('--domain',type=int,default=198)
    p.add_argument('--profile',default='performance');p.add_argument('--images',action='store_true');p.add_argument('--costmaps',action='store_true')
    p.add_argument('--task2b-interactive',choices=['true','false'],default='true',type=lambda x:x.lower())
    a=p.parse_args()
    a.task2b_interactive=a.task2b_interactive=='true'
    raise SystemExit(run(a) if a.operation=='run' else gui())

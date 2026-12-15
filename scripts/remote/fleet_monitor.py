"""Shared fleet RViz, commands and logs for physical and simulated robots.

Closing local monitoring never sends a stop command to the remote simulation.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import shutil
import subprocess
import time


def powershell_executable():
    """Resolve Windows PowerShell even when the ROS environment strips Windows PATH."""
    executable = shutil.which('powershell.exe')
    if executable:
        return executable
    # WSL exposes the Windows system drive even with appendWindowsPath disabled.
    executable = Path('/mnt/c/Windows/System32/WindowsPowerShell/v1.0/powershell.exe')
    if executable.is_file():
        return str(executable)
    raise FileNotFoundError('Windows PowerShell unavailable: cannot open monitor windows')


def prepare_monitor_rviz(path, *, images=False, costmaps=False, north_angle=None, physical=False):
    import yaml
    path = Path(path)
    config = yaml.safe_load(path.read_text())
    panels = config.setdefault('Panels', [])
    if not any(p['Class']=='edgeai_navigation_rviz/NavigationPanel' for p in panels):
        panels.append({'Class':'edgeai_navigation_rviz/NavigationPanel','Name':'Navigation and simulation speed'})
    def displays(items):
        for item in items:
            displays(item.get('Displays', []))
            topic = item.get('Topic', {}).get('Value', '')
            if topic.endswith('/local_costmap/published_footprint'):
                item['Enabled'] = item['Value'] = True
            if topic.endswith('/published_footprint'):
                # Robot TF arrives over the network; a 1-deep TF filter queue
                # drops the footprint whenever TF is slightly late.
                item['Topic']['Depth'] = max(int(item['Topic'].get('Depth', 1)), 10)
            if physical and item.get('Class') == 'rviz_default_plugins/RobotModel':
                # monitor_robot_model.py publishes the body once, latched; a
                # Volatile subscriber started later never receives it.
                item['Description Topic']['Durability Policy'] = 'Transient Local'
                item['Description Topic']['Reliability Policy'] = 'Reliable'
            elif ('/camera/' in topic and not images) or (
                    '_costmap/' in topic and not costmaps and not topic.endswith('/local_costmap/published_footprint')):
                # costmaps=False hides grids only; the robot footprint stays on by default.
                item['Enabled'] = item['Value'] = False
    displays(config['Visualization Manager']['Displays'])
    view = config['Visualization Manager'].get('Views', {}).get('Current', {})
    if north_angle is not None and view.get('Class') == 'rviz_default_plugins/TopDownOrtho':
        # The map frame follows the primary robot's odometry, which keeps its
        # heading across sessions when hardware is not restarted. Rotate the
        # view so that robot's initial heading (arena north) points up.
        view['Angle'] = float(north_angle)
    path.write_text(yaml.safe_dump(config, sort_keys=False))


def open_gui(host, token):
    from urllib.request import urlopen
    from urllib.parse import urlencode
    base = f'http://{host}:19000/vnc.html'
    deadline = time.monotonic()+70
    while True:
        try:
            with urlopen(base, timeout=3) as response:
                if response.status == 200: break
        except OSError:
            if time.monotonic()>deadline: raise RuntimeError('Remote desktop not ready; inspect remote-gui.log')
            time.sleep(.5)
    # Fragment settings are consumed by noVNC, not sent in static HTTP requests.
    url = base+'#'+urlencode({'autoconnect':'true','resize':'scale',
                             'path':'websockify?'+urlencode({'token':token})})
    subprocess.run([powershell_executable(),'-NoProfile','-Command', f"Start-Process '{url}'"],check=True)
    print(f'Remote Gazebo desktop opened at {base}; authenticated WebSocket, no SSH tunnel.',flush=True)


def open_activity_window(root, directory, lifetime):
    """Reuse the local event window; its lifetime is owned by this monitor."""
    def windows(path):
        return subprocess.check_output(['wslpath','-w',str(path.resolve())],text=True).strip()
    (directory/'logs').mkdir(parents=True,exist_ok=True)
    (directory/'logs/events.log').touch(exist_ok=True)
    subprocess.run([powershell_executable(),'-NoProfile','-ExecutionPolicy','Bypass','-File',
        windows(root/'Open-ROS-Monitor.ps1'),'-SessionDirectory',windows(directory/'logs'),
        '-LifetimeFile',windows(lifetime)],check=True)


def open_instruction_window(root,directory,lifetime,host,session,port=18989):
    def windows(path):
        return subprocess.check_output(['wslpath','-w',str(path.resolve())],text=True).strip()
    return subprocess.Popen([powershell_executable(),'-NoProfile','-ExecutionPolicy','Bypass','-File',
        windows(root/'scripts/llm/Open-Task2B-Console.ps1'),'-WaitForStage',
        '-SessionDirectory',windows(directory/'logs'),'-SessionName',session,
        '-CommandServiceUrl',f'http://{host}:{port}','-CommandTokenFile',windows(directory/'monitor.key'),
        '-LifetimeFile',windows(lifetime)])


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', type=Path)
    p.add_argument('--stop', action='store_true', help="Detach this project's local remote monitors only")
    p.add_argument('--gui', action='store_true')
    p.add_argument('--logs-only', action='store_true')
    p.add_argument('--probe', action='store_true')
    p.add_argument('--no-activity-window',action='store_true')
    p.add_argument('--ready-file',type=Path,help='Atomic startup acknowledgement for a detached launcher')
    p.add_argument('--host', help='Direct R1 address for ROS, HTTP logs and desktop')
    p.add_argument('--physical', action='store_true', help='Monitor physical robots through the same R1 router')
    a = p.parse_args()
    root = Path(__file__).resolve().parents[2]
    from simulation_process import alive, signal_record
    registry = root/'runtime'/('physical-monitor' if a.physical else 'remote-simulation')
    registry.mkdir(parents=True, exist_ok=True)
    if a.stop:
        records = list(registry.glob('local-*.json'))
        for path in records:
            if path.exists(): signal_record(path)
        deadline = time.monotonic()+20
        while any(path.exists() and alive(json.loads(path.read_text())) for path in records):
            if time.monotonic()>deadline: raise RuntimeError('Local monitor shutdown not confirmed')
            time.sleep(.2)
        return
    if not a.directory or not a.host: p.error('--directory and --host are required when monitoring')
    info = json.loads((a.directory/'monitor-address.json').read_text())
    token = (a.directory/'monitor.key').read_text().strip()
    if a.gui:
        open_gui(a.host, token)
        return
    import fcntl
    mode = 'logs' if a.logs_only else 'rviz'
    lock = (registry/(mode+'.lock')).open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    marker = registry/(f'local-{mode}-{os.getpid()}.json')
    marker.write_text(json.dumps(dict(pid=os.getpid(),start_ticks=Path('/proc/self/stat').read_text().split()[21])))
    children = []
    sync_lock = (a.directory/'log-sync.lock').open('w')
    sync_process = None
    console_process = None
    console_lock = None
    signal.signal(signal.SIGTERM, lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    def start(args, **kw):
        child = subprocess.Popen(args, **kw); children.append(child); return child
    def acknowledge(status,**details):
        if a.ready_file:
            record=json.loads(marker.read_text())
            record.update(status=status,**details)
            temporary=a.ready_file.with_suffix('.tmp')
            temporary.write_text(json.dumps(record));temporary.replace(a.ready_file)
    def ensure_log_sync(url):
        nonlocal sync_process
        if sync_process is not None and sync_process.poll() is not None:
            # Log mirroring is auxiliary: restart it instead of closing RViz.
            print(f'Log sync exited (code {sync_process.returncode}); restarting', flush=True)
            children.remove(sync_process)
            sync_process = None
        if sync_process is not None:return
        try:fcntl.flock(sync_lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:return  # Another local view already owns this session's writer.
        command = ['python3',str(root/'scripts/remote/log_service.py'),'sync','--url',url,
            '--token-file',str(a.directory/'monitor.key'),'--directory',str(a.directory/'logs'),'--interval','2']
        command += ['--session',info['session']['session']]
        sync_process=start(command)
    try:
        from urllib.request import Request, urlopen
        log_port = 18989
        url = f'http://{a.host}:{log_port}'
        with urlopen(Request(url+'/health',headers={'Authorization':'Bearer '+token}),timeout=20) as response:
            if not json.load(response)['ok']: raise RuntimeError('Remote log service unavailable')
        ensure_log_sync(url)
        if not a.probe and not a.no_activity_window:
            open_activity_window(root,a.directory,marker)
        if not a.probe and info['session'].get('task2b_interactive',False):
            console_lock=(a.directory/'task2b-console.lock').open('w')
            try:fcntl.flock(console_lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:console_lock.close();console_lock=None
            else:
                console_process=open_instruction_window(root,a.directory,marker,a.host,info['session']['session'],log_port)
                children.append(console_process)
        if a.logs_only:
            if sync_process is not None and sync_process.poll() is not None:raise RuntimeError('Log sync exited during startup')
            acknowledge('ready',mode='logs')
            print(f'Live logs: {a.directory / "logs"}',flush=True)
            while True:
                ensure_log_sync(url)
                time.sleep(1)
        from bridge_config import make_config, REMOTE_CYCLONEDDS_URI
        env = dict(os.environ,ROS_DOMAIN_ID='194',RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                   ROS_DISTRO=os.environ.get('ROS_DISTRO') or 'jazzy',
                   CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,RUST_LOG='warn')
        config = make_config('local',194,f'tcp/{a.host}:18988',a.directory/'monitor.key')
        config['plugins']['ros2dds']['ros_automatic_discovery_range'] = 'LOCALHOST'
        if a.physical:
            # The monitor-only robot body below must never leave this machine.
            config['plugins']['ros2dds']['deny'] = {'publishers': ['/tf_static', '/robot[0-9]+/robot_description']}
        filename = a.directory/'local-bridge.json'
        filename.write_text(json.dumps(config)); filename.chmod(0o600)
        binary = Path.home()/'.cache/edgeai-bridge/1.10.2/zenoh-bridge-ros2dds'
        if not binary.exists(): subprocess.run(['bash',str(root/'scripts/remote/install-bridge.sh'),str(binary.parent)],check=True)
        with (a.directory/'local-bridge.log').open('ab') as log:
            bridge = start([str(binary),'-c',str(filename)],env=env,stdout=log,stderr=subprocess.STDOUT)
        if a.probe:
            result = subprocess.run(['bash',str(root/'scripts/ros/ros-command.sh'),'python3',
                str(root/'scripts/remote/monitor_probe.py'),'--robots',','.join(info['session']['robots'])],env=env)
            raise SystemExit(result.returncode)
        reference = a.directory/'logs/mission-reference.json'
        def read_north():
            try:return json.loads(reference.read_text())['arena_in_map'][2]
            except (OSError, ValueError, KeyError, IndexError):return None
        def launch_rviz(north):
            prepare_monitor_rviz(a.directory/'remote-monitor.rviz',images=info['session'].get('images',False),
                                 costmaps=info['session'].get('costmaps',False),north_angle=north,
                                 physical=a.physical)
            return start(['bash',str(root/'scripts/remote/monitor_rviz.sh'),
                          str(a.directory/'remote-monitor.rviz'),
                          str(info['session'].get('use_sim_time',not a.physical)).lower()],env=env)
        # The reference is written only after SLAM publishes map->odom, which is
        # usually after the monitor starts. Open RViz now; reopen it once rotated.
        deadline = time.monotonic()+10
        while (north_angle := read_north()) is None and time.monotonic()<deadline:
            ensure_log_sync(url)
            time.sleep(.5)
        if north_angle is None:
            print('Mission reference not available yet; RViz reopens north-up once it arrives.',flush=True)
        if a.physical:
            # Physical robots publish no robot_description; show their body locally.
            with (a.directory/'monitor-robot-model.log').open('ab') as log:
                start(['bash',str(root/'scripts/ros/ros-command.sh'),'python3',
                       str(root/'scripts/remote/monitor_robot_model.py'),'--robots',','.join(info['session']['robots'])],
                      env=env,stdout=log,stderr=subprocess.STDOUT)
        rviz = launch_rviz(north_angle)
        time.sleep(1)
        if rviz.poll() is not None:raise RuntimeError('RViz exited during startup')
        acknowledge('ready',mode='rviz')
        print('Remote RViz/ROS controls active on local domain 194. Close to detach; remote mission continues.',flush=True)
        while rviz.poll() is None:
            ensure_log_sync(url)
            if bridge.poll() is not None: raise RuntimeError('Monitor transport exited; inspect local-bridge.log')
            if north_angle is None and (north_angle := read_north()) is not None:
                print('Mission reference arrived; reopening RViz north-up.',flush=True)
                rviz.terminate()
                try:rviz.wait(timeout=5)
                except subprocess.TimeoutExpired:rviz.kill();rviz.wait()
                rviz = launch_rviz(north_angle)
            time.sleep(.5)
    except KeyboardInterrupt: pass
    except Exception as error:
        acknowledge('failed',error=str(error))
        raise
    finally:
        marker.unlink(missing_ok=True)  # Let owned activity/console windows close themselves first.
        for child in reversed(children):
            if child.poll() is None:
                if child is console_process:
                    try:child.wait(timeout=2)
                    except subprocess.TimeoutExpired:pass
                    else:continue
                child.terminate()
                try: child.wait(timeout=5)
                except subprocess.TimeoutExpired: child.kill(); child.wait()
        if console_lock is not None:console_lock.close()
        sync_lock.close()
        lock.close()


if __name__ == '__main__': main()

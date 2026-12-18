"""Manage simulated robots; tasks use the same standalone R1 service as hardware."""
import argparse
import json
from pathlib import Path
import re
import subprocess
import tarfile
import time
import os
import signal
import sys
import inspect


def requires_build(name, existed=True):
    if not name.startswith('src/'):
        return False
    return (not existed or name.rsplit('/',1)[-1] in ('CMakeLists.txt','package.xml','setup.py','setup.cfg')
            or name.endswith(('.cpp','.cc','.c','.h','.hpp','.hh','.inc','.cmake','.msg','.srv','.action')))


def stop_gateways():
    marker=BASE/'results'/'monitor-gateways.json'
    if marker.exists():
        for record in json.loads(marker.read_text()):
            path=Path(f"/proc/{record['pid']}/stat")
            if path.exists() and path.read_text().split()[21]==record['start_ticks']:
                os.killpg(record['pid'],signal.SIGTERM)
        marker.unlink()


def start_gateways(address, ports=(), reset=True):
    # Docker's existing dedicated container has no published ports. Use the
    # installed TCP forwarder; authentication stays in Zenoh and HTTP, not SSH.
    marker=BASE/'results'/'monitor-gateways.json'
    if reset:stop_gateways()
    records=json.loads(marker.read_text()) if marker.exists() else []
    try:
        for port in ports:
            if any(r.get('port')==port and Path(f"/proc/{r['pid']}/stat").exists() for r in records):continue
            target=6080 if port==19000 else port
            with (BASE/'results'/'monitor-gateway.log').open('ab') as log:
                child=subprocess.Popen(['socat',f'TCP-LISTEN:{port},bind=0.0.0.0,reuseaddr,fork',
                                        f'TCP:{address}:{target}'],stdout=log,stderr=log,start_new_session=True)
            time.sleep(.2)
            if child.poll() is not None:raise RuntimeError('Monitor port unavailable; inspect monitor-gateway.log')
            records.append(dict(pid=child.pid,port=port,start_ticks=Path(f'/proc/{child.pid}/stat').read_text().split()[21]))
    finally:
        (BASE/'results'/'monitor-gateways.json').write_text(json.dumps(records))

CONTAINER='edgeai-simulation-benchmark'
BASE=Path(__file__).resolve().parent  # Uploaded to <ssh-user-home>/edgeai-simulation-benchmark/.
ROOT='/opt/edgeai/project'


def command(*args, capture=False):
    result=subprocess.run(list(args),check=True,text=True,stdout=subprocess.PIPE if capture else None)
    return result.stdout.strip() if capture else None


def inside(*args,capture=False):return command('docker','exec',CONTAINER,*args,capture=capture)


def status():
    record=json.loads(command('docker','inspect',CONTAINER,capture=True))[0]
    result=dict(container=CONTAINER,running=record['State']['Running'],
                address=next((n['IPAddress'] for n in record['NetworkSettings']['Networks'].values() if n['IPAddress']),''))
    if result['running']:
        script="from pathlib import Path; import json; p=Path('/opt/edgeai/results/remote-session.json'); s=json.loads(p.read_text()) if p.exists() else {}; proc=Path('/proc/'+str(s.get('pid',0))+'/stat'); s['alive']=bool(s and proc.exists() and proc.read_text().split()[21]==s.get('start_ticks')); print(json.dumps(s))"
        result['session']=json.loads(inside('python3','-c',script,capture=True))
    return result


def wait_for_gui(directory, address, timeout=70.):
    """Report simulator startup errors instead of a later empty HTTP reply."""
    from urllib.request import build_opener, ProxyHandler
    opener = build_opener(ProxyHandler({}))
    deadline = time.monotonic()+timeout
    while True:
        if (directory/'stopping').exists() or (directory/'remote-session-finished.json').exists():
            path = directory/'sim.log'
            lines = path.read_text(errors='replace').splitlines() if path.exists() else []
            errors = [line for line in lines if '[ERROR]' in line or 'Traceback' in line]
            detail = errors[-1] if errors else 'simulation stopped; inspect launch.log and sim.log'
            raise RuntimeError('Simulation failed before desktop startup: '+detail)
        try:
            with opener.open(f'http://{address}:6080/vnc.html', timeout=2) as response:
                if response.status == 200:
                    return
        except OSError:
            pass
        if time.monotonic() >= deadline:
            raise RuntimeError('Desktop service did not become ready; inspect results/remote-gui.log')
        time.sleep(.25)


def run_pipeline(a):
    """One privileged SSH invocation; child steps inherit the authorized UID."""
    def step(operation, *arguments):
        command(sys.executable,str(Path(__file__).resolve()),operation,*arguments)
    if a.archive is not None:
        step('sync','--archive',str(a.archive))
        step('install-monitor')
        needed=inside('python3','-c',"from pathlib import Path;p=Path('/opt/edgeai/results/source-build-needed');print(not Path('/opt/edgeai/benchmark-build/install/setup.bash').exists() or p.exists() and p.read_text()=='true')",capture=True)
        if needed=='True':step('build')
        else:print('Source synchronized; configuration/script-only changes need no build',flush=True)
    if a.operation=='launch':
        arguments=['--session',a.session,'--arena',a.arena,'--duration',str(a.duration),
                   '--domain',str(a.domain),'--profile',a.profile,
                   '--task2b-interactive',getattr(a,'task2b_interactive','true')]
        if a.images:arguments.append('--images')
        if a.costmaps:arguments.append('--costmaps')
        step('start',*arguments)
        if a.desktop:step('gui')


def main():
    p=argparse.ArgumentParser();p.add_argument('operation',choices=['sync','build','start','stop','status','gui','install-monitor','export','deploy','launch'])
    p.add_argument('--archive',type=Path);p.add_argument('--session',default='remote')
    p.add_argument('--arena',choices=['simple','competition','midterm','rooms','obstacle_rooms'],default='obstacle_rooms')
    p.add_argument('--duration',type=int,default=3600);p.add_argument('--domain',type=int,default=198)
    p.add_argument('--profile',choices=['performance','debug'],default='performance')
    p.add_argument('--images',action='store_true');p.add_argument('--costmaps',action='store_true')
    p.add_argument('--desktop',action='store_true')
    p.add_argument('--task2b-interactive',choices=['true','false'],default='true')
    a=p.parse_args()
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}',a.session):p.error('Invalid session')
    if not 1<=a.domain<=232 or not 30<=a.duration<=3600:p.error('Invalid domain or duration')
    if a.operation in ('deploy','launch'):
        if a.operation=='deploy' and a.archive is None:p.error('deploy requires --archive')
        run_pipeline(a);return
    if a.operation=='export':
        directory=BASE/'results'/a.session
        if not directory.is_dir() or directory.is_symlink():raise ValueError('Unknown session')
        destination=BASE/('results-'+a.session+'.tar.gz')
        with tarfile.open(destination,'w:gz') as package:
            for path in directory.rglob('*'):
                # ROS creates ros/latest symlinks; never follow them outside the run.
                # Bridge configs contain credentials and are deliberately mode 600.
                # They are not experiment records and must not enter downloaded logs.
                if (path.name.startswith('.') or path.name == 'bridge.json' or
                        path.name.endswith(('-bridge.json','.key','.users','.lock','.pid'))):
                    continue
                if path.is_file() and not path.is_symlink() and path.resolve().is_relative_to(directory.resolve()):
                    package.add(path,arcname=path.relative_to(directory).as_posix(),recursive=False)
        print(destination);return
    if a.operation=='status':print(json.dumps(status()));return
    if a.operation=='stop':
        if status()['running']:
            inside('python3','-c',"import sys;sys.path.insert(0,'/opt/edgeai/project/scripts/remote');from simulation_process import signal_record;from pathlib import Path;p=Path('/opt/edgeai/results/remote-session.json');signal_record(p) if p.exists() else None")
            deadline=time.monotonic()+210
            while status().get('session',{}).get('alive'):
                if time.monotonic()>deadline:raise RuntimeError('Remote stop not confirmed; inspect session-worker.log')
                time.sleep(1)
            print('Remote simulation stopped; results retained')
        stop_gateways()
        command('docker','stop',CONTAINER,capture=True)
        return
    command('docker','start',CONTAINER,capture=True)
    current=status()
    if a.operation in ('sync','build','install-monitor','start') and current.get('session',{}).get('alive'):
        raise RuntimeError('Stop the existing remote simulation before changing its deployment')
    if a.operation=='sync':
        if a.archive is None:raise ValueError('sync needs --archive')
        # A manifest owns source files only: deleted sources are removed without touching caches/results.
        with tarfile.open(a.archive) as package:
            names=[]
            for entry in package.getmembers():
                path=Path(entry.name)
                if path.is_absolute() or '..' in path.parts or not entry.isfile():raise ValueError('Archive must contain regular relative source files only')
                if path.parts[0] not in ('src','scripts','config','docs','tests') and entry.name not in ('edgeai.sh','pixi.toml','pixi.lock','AGENTS.md'):
                    raise ValueError('Unexpected source path: '+entry.name)
                names.append(entry.name)
        command('docker','cp',str(a.archive),CONTAINER+':/tmp/source-sync.tar.gz')
        script=inspect.getsource(requires_build)+"\n"+"""import tarfile,json,hashlib
from pathlib import Path
root=Path('/opt/edgeai/project'); marker=Path('/opt/edgeai/results/source-manifest.json')
old=json.loads(marker.read_text()) if marker.exists() else [p.relative_to(root).as_posix() for folder in ('src','scripts','config','docs','tests') for p in (root/folder).rglob('*') if p.is_file()]
with tarfile.open('/tmp/source-sync.tar.gz') as t:
    names=[m.name for m in t.getmembers()]
    needed=any(requires_build(name,False) for name in set(old)-set(names))
    changed=[]
    for member in t.getmembers():
        target=root/member.name
        existed=target.is_file()
        if not existed or target.read_bytes()!=t.extractfile(member).read():
            changed.append(member.name)
            needed=needed or requires_build(member.name,existed)
        elif (target.stat().st_mode & 0o777) != (member.mode & 0o777):
            changed.append(member.name)
    for name in old:
        path=Path(name)
        if path.is_absolute() or '..' in path.parts or path.parts[0] not in ('src','scripts','config','docs','tests') and name not in ('edgeai.sh','pixi.toml','pixi.lock','AGENTS.md'):
            raise ValueError('Invalid old source manifest path')
        if name not in names:
            p=root/name
            if p.is_file():p.unlink()
    changed_names=set(changed)
    t.extractall(root,members=[m for m in t.getmembers() if m.name in changed_names],filter='data')
marker.write_text(json.dumps(names))
pending=Path('/opt/edgeai/results/source-build-needed')
needed=needed or (pending.exists() and pending.read_text()=='true')
pending.write_text('true' if needed else 'false')
digest=hashlib.sha256(Path('/tmp/source-sync.tar.gz').read_bytes()).hexdigest()
Path('/opt/edgeai/results/source-sha256').write_text(digest)
print(json.dumps(dict(files=len(names),changed=len(changed),build_required=needed,sha256=digest)))
"""
        inside('python3','-c',script)
    elif a.operation=='build':
        inside('bash','-c',"cd /opt/edgeai/project && EDGEAI_BUILD_ROOT=/opt/edgeai/benchmark-build EDGEAI_NATIVE_CACHE=/opt/edgeai/benchmark-cache bash scripts/setup/build-workspace.sh --parallel-workers 2 --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release")
        inside('bash','-c',"cd /opt/edgeai/project && EDGEAI_BUILD_ROOT=/opt/edgeai/benchmark-build EDGEAI_NATIVE_CACHE=/opt/edgeai/benchmark-cache bash scripts/setup/build-frontier-runtime.sh")
        (BASE/'results'/'source-build-needed').write_text('false')
    elif a.operation=='install-monitor':
        inside('bash','-c','if ! command -v Xvfb >/dev/null || ! command -v websockify >/dev/null || ! command -v x11vnc >/dev/null || ! command -v openbox >/dev/null; then apt-get update -qq && apt-get install -y --no-install-recommends xvfb openbox x11vnc novnc websockify && rm -rf /var/lib/apt/lists/*; fi')
        inside('bash','-c','test -x /opt/edgeai/monitor-bin/zenoh-bridge-ros2dds || bash '+ROOT+'/scripts/remote/install-bridge.sh /opt/edgeai/monitor-bin')
    elif a.operation=='start':
        import shutil
        shutil.copyfile(BASE/'monitor.key', BASE/'results'/'monitor.key')
        (BASE/'results'/'monitor.key').chmod(0o600)
        directory=BASE/'results'/a.session
        if directory.exists():raise RuntimeError('Use a new session name; existing results are preserved')
        directory.mkdir(parents=True)
        # R1-internal access to the existing authenticated supervisor. The
        # coordinator itself remains the single host-network service.
        gateway=command('docker','inspect','--format','{{range .NetworkSettings.Networks}}{{.Gateway}}{{end}}',CONTAINER,capture=True)
        start_gateways(current['address'])
        with (BASE/'results'/'monitor-gateway.log').open('ab') as log:
            relay=subprocess.Popen(['socat',f'TCP-LISTEN:18991,bind={gateway},reuseaddr,fork',
                'TCP:127.0.0.1:18990'],stdout=log,stderr=log,start_new_session=True)
        time.sleep(.2)
        if relay.poll() is not None:raise RuntimeError('Internal coordinator management relay failed')
        marker=BASE/'results'/'monitor-gateways.json'
        records=json.loads(marker.read_text())
        records.append(dict(pid=relay.pid,port=18991,start_ticks=Path(f'/proc/{relay.pid}/stat').read_text().split()[21]))
        marker.write_text(json.dumps(records))
        inside('mkdir','-p','/opt/edgeai/control')
        command('docker','cp',str(BASE.parent/'edgeai-coordinator/run/coordinator.key'),CONTAINER+':/opt/edgeai/control/coordinator.key')
        inside('chmod','600','/opt/edgeai/control/coordinator.key')
        args=['python3',ROOT+'/scripts/remote/simulation_session.py','run','--session',a.session,'--arena',a.arena,
              '--duration',str(a.duration),'--domain',str(a.domain),'--profile',a.profile,
              '--task2b-interactive',a.task2b_interactive]
        args += ['--images'] if a.images else []
        args += ['--costmaps'] if a.costmaps else []
        command('docker','exec','-d','-e',f'EDGEAI_R1_CONTROL_URL=http://{gateway}:18991/control',CONTAINER,'bash','-c','exec "$@" > /opt/edgeai/results/session-worker.log 2>&1','worker',*args)
        deadline=time.monotonic()+20
        while time.monotonic()<deadline:
            info=status()
            if info.get('session',{}).get('alive'):
                (BASE/'results'/'monitor-address.json').write_text(json.dumps(info))
                print(json.dumps(dict(started=a.session,address=info['address'])));break
            time.sleep(.5)
        else:raise RuntimeError('Session did not start; inspect results/session-worker.log')
    elif a.operation=='gui':
        if not current.get('session',{}).get('alive'):raise RuntimeError('Start a simulation first')
        start_gateways(current['address'],ports=(19000,),reset=False)
        exists=inside('python3','-c',"import sys,json;sys.path.insert(0,'/opt/edgeai/project/scripts/remote');from simulation_process import alive;from pathlib import Path;p=Path('/opt/edgeai/results/remote-gui.json');print(alive(json.loads(p.read_text())) if p.exists() else False)",capture=True)
        if exists != 'True':
            command('docker','exec','-d',CONTAINER,'bash','-c','exec python3 /opt/edgeai/project/scripts/remote/simulation_session.py gui > /opt/edgeai/results/remote-gui.log 2>&1')
        wait_for_gui(BASE/'results'/current['session']['session'],current['address'])


if __name__=='__main__':main()

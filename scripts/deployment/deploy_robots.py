#!/usr/bin/env python3
"""Sync canonical sources and start an independent build on each physical robot."""
import argparse
import concurrent.futures
from datetime import datetime
import hashlib
import gzip
import json
from pathlib import Path
import shlex
import subprocess
import sys
import tarfile
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/robot-tools/deps'))


def archive_sources(destination):
    files = subprocess.check_output(['git', 'ls-files', '-co', '--exclude-standard', '-z',
                                     '--', 'src', 'scripts', 'config', 'pixi.toml', 'pixi.lock', 'edgeai.sh',
                                     'docs/competition/Robot testing materias updated/locks'], cwd=ROOT).split(b'\0')
    with destination.open('wb') as output, gzip.GzipFile(fileobj=output, mode='wb', mtime=0, filename='') as compressed, \
            tarfile.open(fileobj=compressed, mode='w') as archive:
        for item in sorted(set(files)):
            if not item:
                continue
            path = Path(item.decode())
            if (ROOT / path).is_file() and '__pycache__' not in path.parts:
                info = archive.gettarinfo(str(ROOT / path), arcname=path.as_posix())
                info.uid = info.gid = info.mtime = 0
                info.uname = info.gname = ''
                with (ROOT / path).open('rb') as source:
                    # Windows checkouts carry no exec bit; ROS launch needs it for installed scripts.
                    info.mode = 0o755 if source.read(2) == b'#!' else 0o644
                    source.seek(0)
                    archive.addfile(info, source)
    return hashlib.sha256(destination.read_bytes()).hexdigest()


# Sources a running hardware stack depends on: the closed-loop wheel driver,
# its ROS wrapper and the Pixi environment. Only these force a hardware restart.
HARDWARE_SOURCES = ('src/edgeai_hardware/', 'scripts/ros/ros-command.sh', 'pixi.toml', 'pixi.lock',
                    'edgeai.sh', 'docs/competition/Robot testing materias updated/locks/')


def hardware_digest(archive):
    digest = hashlib.sha256()
    with tarfile.open(archive) as sources:
        for member in sorted(sources.getmembers(), key=lambda entry: entry.name):
            if member.name.startswith(HARDWARE_SOURCES):
                digest.update(member.name.encode() + b'\0' + sources.extractfile(member).read() + b'\0')
    return digest.hexdigest()


START = Path(__file__).with_name('source_sync.py').read_text() + r'''
import fcntl,json,os,pathlib,subprocess,sys,time
root=pathlib.Path.home()/'team_code/TeamPlaceHolder'
root.mkdir(parents=True,exist_ok=True)
with (root/'deploy.lock').open('a') as lock:
 fcntl.flock(lock,fcntl.LOCK_EX)
 state=root/'deploy-state.json'
 old=json.loads(state.read_text()) if state.exists() else {}
 if old:
  if old.get('phase')=='building':
   try:
    process=pathlib.Path('/proc',str(old['pid']))
    arguments=(process/'cmdline').read_bytes().split(b'\0')
    if any(arg.endswith(b'/scripts/deployment/deploy-worker.sh') for arg in arguments):
     print(json.dumps(old));sys.exit(0)
   except FileNotFoundError: pass
 archive=root/'source.tar.gz'
 import hashlib
 if hashlib.sha256(archive.read_bytes()).hexdigest()!=sys.argv[1]: raise RuntimeError('Source archive checksum mismatch')
 project=root/'project';project.mkdir(exist_ok=True)
 built=old.get('phase')=='ready' and old.get('exit_code',0)==0 and (root/'env.sh').is_file()
 changes=sync_archive(archive,project)
 if built and not requires_build(changes):
  # Symlinked install: edited configs/Python are live without colcon. Keep the
  # verified build and only record the new source version.
  record=dict(old,phase='ready',source_sha256=sys.argv[1],build='skipped',finished_at=time.time(),
              changed=changes['changed'][:50],
              hardware_sha256=sys.argv[2] if len(sys.argv)>2 else old.get('hardware_sha256'))
  temporary=state.with_suffix('.tmp');temporary.write_text(json.dumps(record));temporary.replace(state)
  with (root/'deploy.log').open('a') as log:
   log.write('Build skipped: %d build-free file(s) changed\n'%len(changes['changed']))
  print(json.dumps(record));sys.exit(0)
 command=['/bin/bash',str(project/'scripts/deployment/deploy-worker.sh'),sys.argv[1]]
 with (root/'deploy.log').open('ab') as log:
  process=subprocess.Popen(command,cwd=project,stdin=subprocess.DEVNULL,stdout=log,stderr=log,start_new_session=True)
 record={'phase':'building','pid':process.pid,'source_sha256':sys.argv[1],'started_at':time.time(),
         'hardware_sha256':sys.argv[2] if len(sys.argv)>2 else None}
 state.write_text(json.dumps(record))
 print(json.dumps(record))
'''

STATUS = r'''
import json,pathlib,time
root=pathlib.Path.home()/'team_code/TeamPlaceHolder'
state=json.loads((root/'deploy-state.json').read_text())
log=root/'deploy.log'
if log.exists():
 lines=log.read_text(errors='replace').splitlines()
 state['progress']=next((line for line in reversed(lines) if line.startswith(('Starting >>>','Finished <<<','Failed <<<','Summary:','ROBOT_BUILD_IMPORTS_OK','ROBOT_VERIFY_OK','ROBOT_VERIFY_FAILED'))), 'Preparing dependencies')
 state['log_updated_s_ago']=round(time.time()-log.stat().st_mtime,1)
if state.get('phase')=='building':
 process=pathlib.Path('/proc',str(state['pid']))
 try:
  arguments=(process/'cmdline').read_bytes().split(b'\0')
  if not any(arg.endswith(b'/scripts/deployment/deploy-worker.sh') for arg in arguments): state['phase']='interrupted'
 except FileNotFoundError: state['phase']='interrupted'
print(json.dumps(state))
'''


def operate(robot, profile, password, action, archive, digest):
    from robot_ssh import connect
    client = None
    step = 'ssh_connect'
    try:
        client = connect(profile, password)
        if action == 'deploy':
            step = 'identity_check'
            _, identity, _ = client.exec_command('id -un', timeout=15)
            if identity.read().decode().strip() != profile['username']:
                raise RuntimeError('Robot user mismatch')
            step = 'sftp_open'
            sftp = client.open_sftp()
            sftp.get_channel().settimeout(30)
            home = sftp.normalize('.')
            for directory in (home + '/team_code', home + '/team_code/TeamPlaceHolder'):
                try:
                    sftp.stat(directory)
                except FileNotFoundError:
                    sftp.mkdir(directory)
            step = 'source_upload'
            sftp.put(str(archive), home + '/team_code/TeamPlaceHolder/source.tar.gz')
            sftp.close()
            step = 'start_build'
            command = 'python3 - ' + shlex.quote(digest) + ' ' + shlex.quote(hardware_digest(archive))
            stdin, stdout, stderr = client.exec_command(command, timeout=30)
            stdin.write(START)
            stdin.channel.shutdown_write()
        else:
            step = 'read_' + action
            command = 'python3 -c ' + shlex.quote(STATUS) if action == 'status' else 'tail -55 ~/team_code/TeamPlaceHolder/deploy.log'
            _, stdout, stderr = client.exec_command(command, timeout=15)
        output = stdout.read().decode(errors='replace')
        error = stderr.read().decode(errors='replace')
        code = stdout.channel.recv_exit_status()
        successful = code == 0
        if action == 'status' and output:
            successful = successful and json.loads(output).get('phase') not in ('failed', 'interrupted')
        if action == 'deploy' and output and json.loads(output).get('source_sha256') != digest:
            successful = False
            error += 'An earlier source version is still building. Wait for it before redeploying.\n'
        return {'robot': robot, 'name': profile['name'], 'host': profile['host'], 'ok': successful,
                'output': output, 'error': error}
    except Exception as exc:
        return {'robot': robot, 'name': profile['name'], 'ok': False, 'error': f'{step}: {type(exc).__name__}: {exc}'}
    finally:
        if client:
            client.close()


def deploy_and_wait(robot, profile, password, archive, digest, controller='closed_loop'):
    """Prepare the isolated project over SSH and wait for build verification."""
    from robot_hardware import execute, remember_host_keys
    # Pin a first-contact key before the deployment client's stricter SSH policy.
    existing = execute(robot, profile, password, 'status', controller)
    remember_host_keys(existing)
    if not existing['ok']:
        return existing
    deadline = time.monotonic() + 1800

    def wait_for_build(deployment):
        last_progress = None
        last_report = 0
        while deployment['ok']:
            state = json.loads(deployment.get('output') or '{}')
            if state.get('phase') != 'building':
                break
            if time.monotonic() >= deadline:
                return dict(deployment, ok=False, error='Deployment timed out after 30 minutes',
                            operation='deployment_timeout')
            progress = state.get('progress', 'building')
            if progress != last_progress or time.monotonic() - last_report >= 20:
                print(f'[{robot}] deployment: {progress}', flush=True)
                last_progress, last_report = progress, time.monotonic()
            time.sleep(5)
            deployment = operate(robot, profile, password, 'status', archive, digest)
        return deployment

    deployment = operate(robot, profile, password, 'status', archive, digest)
    # A previous invocation may have left a live build. Let it finish before
    # replacing sources, including when its digest differs from this invocation.
    deployment = wait_for_build(deployment)
    if deployment.get('operation') == 'deployment_timeout':
        return deployment
    state = json.loads(deployment.get('output') or '{}') if deployment['ok'] else {}
    if state.get('phase') != 'ready' or state.get('source_sha256') != digest:
        # Re-read after a potentially lengthy build wait.
        existing = execute(robot, profile, password, 'status', controller)
        remember_host_keys(existing)
        if not existing['ok']:
            return existing
        # Hardware started from an earlier version keeps running when the sources
        # it depends on are unchanged (e.g. only arena or navigation config).
        kept = state.get('hardware_sha256')
        if kept and existing.get('processes') and kept == hardware_digest(archive):
            print(f'[{robot}] hardware sources unchanged; keeping the running hardware stack', flush=True)
        elif existing.get('processes'):
            stopped = execute(robot, profile, password, 'stop', controller)
            remember_host_keys(stopped)
            if not stopped['ok']:
                return stopped
        print(f'[{robot}] deploying current sources into the project environment', flush=True)
        deployment = operate(robot, profile, password, 'deploy', archive, digest)
        deployment = wait_for_build(deployment)
        state = json.loads(deployment.get('output') or '{}') if deployment['ok'] else {}
        if deployment['ok'] and (state.get('phase') != 'ready' or state.get('source_sha256') != digest):
            deployment.update(ok=False, error='Deployment did not produce the requested ready source version')
        if not deployment['ok']:
            deployment.setdefault('operation', 'deployment_failed')
            return deployment
    return deployment


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action', choices=['deploy', 'status', 'logs'])
    parser.add_argument('--config', type=Path, default=ROOT/'config/robot_hosts.json')
    parser.add_argument('--robots', nargs='+', default=['all'])
    args = parser.parse_args()
    profiles = json.loads(args.config.read_text())
    robots = list(profiles) if args.robots == ['all'] else args.robots
    if not robots or any(r not in profiles for r in robots):
        parser.error('Unknown robot selection')
    credentials = json.loads(sys.stdin.read().lstrip('\ufeff'))
    directory = ROOT / 'runtime/robot-deployment' / datetime.now().strftime('%Y%m%d-%H%M%S-%f')
    directory.mkdir(parents=True)
    archive = directory / 'source.tar.gz'
    digest = archive_sources(archive) if args.action == 'deploy' else None
    if digest:
        print(f'Source: {archive.stat().st_size / 1024 / 1024:.1f} MiB; SHA256={digest}', flush=True)
    results = []
    with concurrent.futures.ThreadPoolExecutor(max_workers=len(robots)) as pool:
        jobs = {pool.submit(deploy_and_wait, r, profiles[r], credentials.get(r), archive, digest): r for r in robots} \
            if args.action == 'deploy' else {pool.submit(operate, r, profiles[r], credentials.get(r), args.action, archive, digest): r for r in robots}
        for job in concurrent.futures.as_completed(jobs):
            robot = jobs[job]
            try:
                result = job.result()
            except Exception as exc:
                result = {'robot': robot, 'name': profiles[robot]['name'], 'ok': False,
                          'error': f'{type(exc).__name__}: {exc}'}
            results.append(result)
            (directory / (result['robot'] + '.json')).write_text(json.dumps(result, indent=2))
            print(f"[{result['robot']}/{result['name']}] {'OK' if result['ok'] else 'FAIL'}\n" +
                  result.get('output', '') + result.get('error', ''), flush=True)
    print('Local results: ' + str(directory), flush=True)
    return int(any(not item['ok'] for item in results))


if __name__ == '__main__':
    raise SystemExit(main())

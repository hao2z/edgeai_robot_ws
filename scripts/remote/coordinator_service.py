"""Fixed-operation coordinator supervisor; provisioned inside the R1 container."""
import argparse
import base64
import hmac
from http.server import BaseHTTPRequestHandler, HTTPServer
import io
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import tarfile
import threading
import sys
import time
from bridge_config import REMOTE_CYCLONEDDS_URI

PROJECT = Path('/opt/edgeai/project')
BUILD = Path('/opt/edgeai/build')
# provision-coordinator.sh starts this supervisor with HOME set to the R1 SSH user's home.
HOME = Path(os.environ.get('HOME') or Path.home())
RUNS = HOME/'edgeai-coordinator/run/logs'
LIMIT = 64 * 1024 * 1024


def r1_settings(project):
    """R1 address/ports from the deployed project's config/deployment.yaml."""
    path = str(Path(project)/'scripts/deployment')
    if path not in sys.path:
        sys.path.insert(0, path)
    import deployment_settings
    return deployment_settings.r1(project)


def validate(request):
    if not isinstance(request, dict):
        raise ValueError('Expected an object')
    operation = request.get('operation')
    if operation not in {'status', 'start', 'stop', 'build', 'stage', 'logs', 'sync', 'hot_sync'}:
        raise ValueError('Unknown operation')
    if set(request) - {'operation', 'session', 'domain', 'archive', 'resume_from'}:
        raise ValueError('Unknown fields')
    resume = request.get('resume_from')
    if resume is not None and (operation != 'stage' or not isinstance(resume, str)
                               or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', resume)):
        raise ValueError('Invalid resume_from')
    session = request.get('session', 'default')
    if not isinstance(session, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
        raise ValueError('Invalid session')
    domain = request.get('domain', 199)
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError('Invalid domain')
    return operation, session, domain


def extract_snapshot(data, destination):
    """Accept regular files/directories only, with bounded expanded size."""
    with tarfile.open(fileobj=io.BytesIO(data), mode='r:*') as archive:
        members = archive.getmembers()
        if len(members) > 10000 or sum(m.size for m in members) > LIMIT:
            raise ValueError('Snapshot too large')
        for member in members:
            path = Path(member.name)
            if (path.is_absolute() or '..' in path.parts or '\\' in member.name
                    or not (member.isfile() or member.isdir())):
                raise ValueError('Unsafe snapshot entry')
            target = (destination / path).resolve()
            if not target.is_relative_to(destination.resolve()):
                raise ValueError('Snapshot escapes session')
        archive.extractall(destination, members=members, filter='data')


# Finalized products of an earlier session that let a new session skip mapping
# and target search. Paths inside them are relative or session-local.
RESUME_REQUIRED = ('cooperative-map.yaml', 'cooperative-map.pgm', 'localization-handover.json',
                   'targets.json', 'coordinator-checkpoint.json')
RESUME_OPTIONAL = ('localization-graph.posegraph', 'localization-graph.data', 'localization-graph.ready',
                   'handover-targets.json', 'cooperative-targets.json', 'mission-reference.json')


def resume_session(source, directory):
    """Seed a staged session with an earlier session's map, localization prior and targets.

    The prior is the pose of each robot at that handover plus its odometry then;
    localization composes it with the odometry change since, so the hardware
    stack (odometry) must have kept running and robots must not have been carried.
    """
    import shutil
    if source.resolve() == directory.resolve() or not source.is_dir() or source.is_symlink():
        raise ValueError('Unknown resume session')
    missing = [name for name in RESUME_REQUIRED if not (source/name).is_file()]
    if missing:
        raise ValueError('Resume session lacks finalized products: '+', '.join(missing))
    bootstrap = json.loads((directory/'session-bootstrap.json').read_text())
    runtime = json.loads(base64.b64decode(bootstrap['resources']['mission-runtime.json']))
    if runtime.get('resumed_from') != source.name:
        raise ValueError('Prepared session does not declare resumed_from='+source.name)
    checkpoint = json.loads((source/'coordinator-checkpoint.json').read_text())
    if 'missing_targets' not in checkpoint:
        raise ValueError('Resume session has not completed target search')
    if runtime.get('localization', {}).get('backend') == 'slam' and not all(
            (source/name).is_file() for name in ('localization-graph.posegraph', 'localization-graph.data')):
        raise ValueError('Resume session lacks the SLAM localization graph')
    options = runtime.get('resume', {})
    stage = options.get('stage', 'rescue')
    if stage not in ('rescue', 'task2b'):
        raise ValueError('Invalid resume stage')
    # Prior-free: no earlier handover pose; localization matches scans to the map.
    fresh = bool(options.get('fresh_localization', False))
    copied = [name for name in RESUME_REQUIRED[:-1] + RESUME_OPTIONAL
              if (source/name).is_file() and not (source/name).is_symlink()
              and not (fresh and name == 'localization-handover.json')]
    for name in copied:
        shutil.copy2(source/name, directory/name)
    # The coordinator installs the bootstrap at every launch; never let a locally
    # prepared placeholder map or registry replace the resumed products.
    for name in copied:
        bootstrap['resources'].pop(name, None)
    (directory/'session-bootstrap.json').write_text(json.dumps(bootstrap))
    (directory/'coordinator-checkpoint.json').write_text(json.dumps(dict(
        session=directory.name, stage=stage, localization_ready=False,
        missing_targets=checkpoint['missing_targets'], rescue_results=[], task2b_results=[])))
    (directory/'resume-source.json').write_text(json.dumps(dict(
        session=source.name, copied=sorted(copied), stage=stage, fresh_localization=fresh)))


class Supervisor:
    def __init__(self, project=PROJECT, build=BUILD, runs=RUNS):
        self.project, self.build, self.runs = map(Path, (project, build, runs))
        self.process = None
        self.session = None
        self.domain = None
        self.kind = None
        self.log_process = None
        self.log_domain = None
        self.log_retry = 0.

    def ensure_logs(self, domain=199):
        """HTTP commands must share the coordinator's ROS environment and files."""
        credential = Path('/opt/edgeai/control/bridge.key')
        script = self.project/'scripts/remote/log_service.py'
        if not credential.is_file() or not script.is_file() or not (self.build/'coordinator-build.ok').is_file():
            return
        if self.log_process and self.log_process.poll() is None:
            if self.log_domain == domain:
                return
            self.log_process.terminate()
            self.log_process.wait(timeout=10)
        elif time.monotonic() < self.log_retry:
            return
        self.log_retry = time.monotonic() + 5.
        self.runs.mkdir(parents=True, exist_ok=True)
        r1 = r1_settings(self.project)
        env = dict(os.environ, HOME=str(HOME), ROS_DOMAIN_ID=str(domain),
                   ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST', RMW_IMPLEMENTATION='rmw_cyclonedds_cpp',
                   CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI,
                   PYTHONPATH=str(self.project/'src/edgeai_mission')+os.pathsep+os.environ.get('PYTHONPATH', ''))
        command = ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && source "$1/install/local_setup.bash" && exec python3 "$2/scripts/remote/log_service.py" serve --directory "$3" --token-file /opt/edgeai/control/bridge.key --host "$4" --port "$5" --inference-url "http://$4:$6"',
                   'coordinator-logs', str(self.build), str(self.project), str(self.runs),
                   r1['host'], str(r1['service_port']), str(r1['inference_port'])]
        with (self.runs/'http.log').open('ab') as log:
            self.log_process = subprocess.Popen(command, env=env, cwd=self.project,
                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.log_domain = domain

    def close(self):
        self.stop()
        if self.log_process and self.log_process.poll() is None:
            self.log_process.terminate()
            try:
                self.log_process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.log_process.kill()
                self.log_process.wait()

    def service_domain(self):
        return self.domain if self.kind == 'start' and self.process and self.process.poll() is None else 199

    def status(self):
        code = self.process.poll() if self.process else None
        return dict(running=self.process is not None and code is None,
                    pid=self.process.pid if self.process and code is None else None,
                    session=self.session, domain=self.domain, kind=self.kind, exit_code=code,
                    logs_running=self.log_process is not None and self.log_process.poll() is None,
                    logs_pid=self.log_process.pid if self.log_process and self.log_process.poll() is None else None,
                    logs_domain=self.log_domain,
                    project=str(self.project), runs=str(self.runs),
                    built=(self.build/'coordinator-build.ok').is_file())

    # Packages copied into the build stage by build-coordinator.sh; their
    # symlink-installed files point at this copy, not at the project tree.
    STAGED_PACKAGES = ('edgeai_mission', 'edgeai_interfaces', 'edgeai_runtime', 'edgeai_mapping_msgs')

    # Hot sync touches a running session: only Python, which every task goal
    # loads in a fresh worker process. Trees, launch files and the command
    # service are loaded once per session and stay as started.
    HOT_SUFFIXES = ('.py',)

    def sync(self, data, hot=False):
        """Replace existing build-free source files without rebuilding.

        The client decides that no build input changed. This side only accepts
        regular files that already exist, so the symlinked install stays valid.
        """
        if not data or len(data) > LIMIT:
            raise ValueError('Invalid sync archive size')
        if not (self.build/'coordinator-build.ok').is_file():
            raise ValueError('No completed build to keep; run a full Deploy and Build')
        updates = {}
        with tarfile.open(fileobj=io.BytesIO(data), mode='r:*') as archive:
            members = archive.getmembers()
            if len(members) > 2000 or sum(m.size for m in members) > LIMIT:
                raise ValueError('Sync archive too large')
            for member in members:
                path = Path(member.name)
                if (not member.isfile() or path.is_absolute() or '..' in path.parts or '\\' in member.name
                        or not path.parts or path.parts[0] not in ('src', 'scripts', 'config')):
                    raise ValueError('Unsafe sync entry: '+member.name)
                if hot and (path.suffix not in self.HOT_SUFFIXES or member.name.endswith('.launch.py')):
                    raise ValueError('Hot sync accepts task Python only: '+member.name)
                target = (self.project/path).resolve()
                if not target.is_relative_to(self.project.resolve()) or not target.is_file():
                    raise ValueError('Sync only replaces existing files: '+member.name)
                content = archive.extractfile(member).read()
                updates[target] = content
                if len(path.parts) > 2 and path.parts[0] == 'src' and path.parts[1] in self.STAGED_PACKAGES:
                    staged = (self.build/'coordinator-source').joinpath(*path.parts[1:])
                    if staged.is_file():
                        updates[staged] = content
        for target, content in updates.items():
            temporary = target.with_name('.'+target.name+'.sync')
            temporary.write_bytes(content)
            os.chmod(temporary, target.stat().st_mode & 0o777)
            temporary.replace(target)
        if hot:
            return dict(synced=len(members), files=len(updates), hot=True)
        # The HTTP command service imports project modules at startup.
        if self.log_process and self.log_process.poll() is None:
            self.log_process.terminate()
            try:
                self.log_process.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.log_process.kill()
                self.log_process.wait()
        self.log_retry = 0.
        self.ensure_logs(self.service_domain())
        return dict(synced=len(members), files=len(updates))

    def stop(self):
        if self.process and self.process.poll() is None:
            os.killpg(self.process.pid, signal.SIGINT)
            try:
                self.process.wait(timeout=75)
            except subprocess.TimeoutExpired:
                os.killpg(self.process.pid, signal.SIGTERM)
                try:
                    self.process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(self.process.pid, signal.SIGKILL)
                    self.process.wait()
        return self.status()

    def dispatch(self, request):
        operation, session, domain = validate(request)
        if operation == 'status':
            self.ensure_logs(self.service_domain())
            return self.status()
        if operation == 'logs':
            directory = self.runs / session
            if not directory.is_dir():
                raise ValueError('Unknown session')
            output = io.BytesIO()
            total = 0
            with tarfile.open(fileobj=output, mode='w:gz') as archive:
                for path in sorted(directory.rglob('*')):
                    if path.is_symlink() or not path.is_file() or path.suffix not in {'.log', '.txt', '.json', '.jsonl'}:
                        continue
                    if not path.resolve().is_relative_to(directory.resolve()):
                        continue
                    # Capture one bounded snapshot even while logs are appended.
                    with path.open('rb') as stream:
                        size = os.fstat(stream.fileno()).st_size
                        if total + size > LIMIT:
                            raise ValueError('Logs exceed export limit')
                        data = stream.read(size)
                    total += len(data)
                    member = tarfile.TarInfo(path.relative_to(directory).as_posix())
                    member.size = len(data)
                    archive.addfile(member, io.BytesIO(data))
            return dict(archive=base64.b64encode(output.getvalue()).decode('ascii'))
        if operation == 'stop':
            if self.status()['running'] and self.session != session:
                raise ValueError('Active session differs')
            return self.stop()
        if operation == 'hot_sync':
            state = self.status()
            if not state['running'] or state.get('kind') != 'start' or state.get('session') != session:
                raise ValueError('Hot sync requires this session to be running')
            return self.sync(base64.b64decode(request.get('archive', ''), validate=True), hot=True)
        if self.status()['running']:
            raise ValueError('A coordinator or build is already running')
        if operation == 'sync':
            return self.sync(base64.b64decode(request.get('archive', ''), validate=True))
        directory = self.runs / session
        if operation == 'stage':
            if directory.exists():
                raise ValueError('Session exists; use a new session ID')
            data = base64.b64decode(request.get('archive', ''), validate=True)
            if not data or len(data) > LIMIT:
                raise ValueError('Invalid snapshot size')
            # Validate before creating the session; remove partial files on failure.
            import shutil
            try:
                directory.mkdir(parents=True)
                extract_snapshot(data, directory)
                if request.get('resume_from'):
                    resume_session(self.runs/request['resume_from'], directory)
            except Exception:
                shutil.rmtree(directory)
                raise
            return dict(staged=True, directory=str(directory))
        env = dict(os.environ, ROS_DOMAIN_ID=str(domain), EDGEAI_BUILD_ROOT=str(self.build),
                   EDGEAI_ROS_BACKEND='native', HOME=str(HOME),
                   RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
                   CYCLONEDDS_URI=REMOTE_CYCLONEDDS_URI)
        if operation == 'build':
            directory.mkdir(parents=True, exist_ok=True)
            (self.build/'coordinator-build.ok').unlink(missing_ok=True)
            command = ['bash', str(self.project/'scripts/remote/build-coordinator.sh')]
        else:
            runner = self.project/'scripts/remote/run_coordinator.py'
            if not runner.is_file() or not (self.build/'coordinator-build.ok').is_file():
                raise ValueError('Deploy runner and complete Build before Start')
            directory.mkdir(parents=True, exist_ok=True)
            self.ensure_logs(domain)
            # Shell text is constant; paths are passed as positional arguments.
            command = ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && source "$1/install/local_setup.bash" && exec python3 "$2/scripts/remote/run_coordinator.py" --directory "$3" --root "$2"',
                       'coordinator', str(self.build), str(self.project), str(directory)]
        with (directory / (operation + '.log')).open('ab') as log:
            self.process = subprocess.Popen(command, cwd=self.project, env=env,
                                            stdin=subprocess.DEVNULL, stdout=log,
                                            stderr=subprocess.STDOUT, start_new_session=True)
        self.session, self.domain, self.kind = session, domain, operation
        return self.status()


def server(token, supervisor, port=18990):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def do_POST(self):
            if not hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer ' + token):
                self.send_error(401)
                return
            try:
                if self.path != '/control':
                    raise ValueError('Unknown endpoint')
                length = int(self.headers.get('Content-Length', '0'))
                if not 0 < length <= LIMIT * 2:
                    raise ValueError('Invalid request length')
                result = supervisor.dispatch(json.loads(self.rfile.read(length)))
                status = 200
            except (ValueError, OSError, tarfile.TarError) as error:
                status, result = 400, {'error': str(error)}
            data = json.dumps(result).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.end_headers()
            self.wfile.write(data)
    class ControlServer(HTTPServer):
        def service_actions(self):
            supervisor.ensure_logs(supervisor.service_domain())
    service = ControlServer(('127.0.0.1', port), Handler)
    service.timeout = 30
    return service


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--token-file', required=True)
    args = parser.parse_args()
    supervisor = Supervisor()
    service = server(Path(args.token_file).read_text().strip(), supervisor)
    def shutdown(*_):
        supervisor.close()
        threading.Thread(target=service.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        service.serve_forever()
    finally:
        supervisor.close()
        service.server_close()

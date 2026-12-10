"""Bounded asynchronous lifecycle commands; accepts operations, never shell text."""
import json
import re
from pathlib import Path
import subprocess
import threading
import uuid


OPERATIONS = ('status', 'start_mapping', 'stop_mapping', 'start_localization',
              'stop_localization', 'activate_search', 'activate_rescue', 'export_targets', 'quiesce', 'resume_exploration', 'save_map',
              'supplement_mapping', 'enable', 'disable', 'restart_navigation')


class RuntimeCommands:
    def __init__(self):
        self.lock = threading.Lock()
        self.jobs = {}

    def submit_confirmation(self, run, request_id, callback):
        # The plan request ID is stable across retries/reconnects.
        with self.lock:
            key = (run.name, request_id)
            if key in self.jobs:
                return dict(self.jobs[key])
            path = run/('runtime-command-'+request_id+'.json')
            job = dict(job_id=request_id, command='confirm', robots=[], status='running')
            self.jobs[key] = job
            path.write_text(json.dumps(job))
            def work():
                try:
                    result = dict(status='succeeded', result=callback())
                except Exception as error:
                    result = dict(status='failed', error=str(error))
                with self.lock:
                    job.update(result)
                    path.write_text(json.dumps(job))
            threading.Thread(target=work, daemon=True).start()
            return dict(job)

    def dispatch(self, owner, body):
        run = owner.session(body['session'])
        if body['operation'] == 'runtime_status':
            if set(body) != {'session', 'operation', 'job_id'}:
                raise ValueError('Expected job_id')
            if not isinstance(body['job_id'], str) or not re.fullmatch(r'[a-f0-9]{32}', body['job_id']):
                raise ValueError('Invalid lifecycle request ID')
            with self.lock:
                job = self.jobs.get((run.name, body['job_id']))
                if job is None:
                    path = owner.file(run, 'runtime-command-'+body['job_id']+'.json')
                    if not path.exists():
                        raise ValueError('Unknown lifecycle request')
                    job = json.loads(path.read_text())
                    if job['status'] == 'running':
                        job = dict(job, status='failed', error='Control service restarted; query runtime status before retry')
                return dict(job)
        if set(body) - {'session', 'operation', 'command', 'robots', 'job_id'}:
            raise ValueError('Invalid lifecycle command fields')
        command = body.get('command')
        if command not in OPERATIONS:
            raise ValueError('Unknown lifecycle operation')
        robots = body.get('robots', [])
        settings = json.loads(owner.file(run, 'mission-runtime.json').read_text())
        registered = settings['fleet']['localization_robots']
        if (not isinstance(robots, list) or any(not isinstance(r, str) or r not in registered for r in robots)
                or len(set(robots)) != len(robots)):
            raise ValueError('Expected unique registered robot names')
        if (command in ('enable', 'disable', 'restart_navigation')) != bool(robots):
            raise ValueError('Only enable/disable/restart_navigation require robots')
        job_id = body.get('job_id') or uuid.uuid4().hex
        if not isinstance(job_id, str) or not re.fullmatch(r'[a-f0-9]{32}', job_id):
            raise ValueError('Invalid lifecycle request ID')
        path = owner.file(run, 'runtime-command-'+job_id+'.json')
        with self.lock:
            if path.exists():
                previous = json.loads(path.read_text())
                if previous['command'] != command or previous['robots'] != robots:
                    raise ValueError('Request ID already used for another command')
                return dict(self.jobs.get((run.name, job_id), previous))
            if any(s == run.name and j['status'] == 'running' for (s, _), j in self.jobs.items()):
                raise ValueError('A lifecycle command is running; query its status')
            job = dict(job_id=job_id, command=command, robots=robots, status='running')
            self.jobs[run.name, job_id] = job
            path.write_text(json.dumps(job))
            threading.Thread(target=self.execute, args=(run, path, job), daemon=True).start()
            return dict(job)

    def execute(self, run, path, job):
        root = Path(__file__).resolve().parents[2]
        command = job['command']
        if command in ('enable', 'disable', 'restart_navigation'):
            args = ['python3', str(root/'scripts/remote/robot_control.py'),
                    '--session', run.name, '--robots', *job['robots']]
            if command == 'disable':
                args.append('--disable')
            elif command == 'restart_navigation':
                args.append('--restart-navigation')
            timeout = 110. * len(job['robots'])
        else:
            args = ['python3', str(root/'scripts/ros/manage_stage.py'), command]
            timeout = 650.
        try:
            checked = subprocess.run(['python3', str(root/'scripts/remote/mission_control.py'),
                'status', '--session', run.name], capture_output=True, text=True, timeout=15.)
            if checked.returncode:
                raise RuntimeError(checked.stdout.strip() or 'Active coordinator session check failed')
            result = subprocess.run(args, capture_output=True, text=True, timeout=timeout)
            if result.returncode:
                raise RuntimeError(result.stdout.strip() or result.stderr.strip() or 'Runtime command failed')
            if command in ('enable', 'disable'):
                enabled_path = run/'enabled-robots.json'
                enabled = json.loads(enabled_path.read_text()) if enabled_path.exists() else []
                if command == 'enable':
                    enabled = list(dict.fromkeys(enabled+job['robots']))
                else:
                    enabled = [r for r in enabled if r not in job['robots']]
                temporary = enabled_path.with_suffix('.tmp')
                temporary.write_text(json.dumps(enabled))
                temporary.replace(enabled_path)
            update = dict(status='succeeded', output=result.stdout.strip())
        except Exception as error:
            update = dict(status='failed', error=str(error))
        with self.lock:
            job.update(update)
            temporary = path.with_suffix('.tmp')
            temporary.write_text(json.dumps(job))
            temporary.replace(path)

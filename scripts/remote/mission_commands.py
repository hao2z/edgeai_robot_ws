"""Task instruction validation, inference and runtime command application.

Transport-independent command facade; HTTP and log replication live in log_service.
"""
import importlib.util
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time
import uuid


class Conflict(ValueError):
    """The session/request no longer accepts this operation."""


class Commands:
    """Only fixed Task 2B operations; inference and all writes stay on this host.

    One unresolved request per session, including across HTTP reconnects. A ready
    request must be confirmed or cancelled before another instruction is accepted.
    """
    def __init__(self, root, inference_url='http://127.0.0.1:18080', console=None):
        self.root = Path(root).resolve()
        self.inference_url = inference_url
        self.console = console
        self.lock = threading.RLock()
        self.requests = {}
        from runtime_commands import RuntimeCommands
        self.runtime_commands = RuntimeCommands()

    def engine(self):
        with self.lock:
            if self.console is None:
                path = Path(__file__).resolve().parents[1] / 'llm/task2b-console.py'
                spec = importlib.util.spec_from_file_location('task2b_remote_engine', path)
                module = importlib.util.module_from_spec(spec)
                spec.loader.exec_module(module)
                self.console = module
            return self.console

    def session(self, name):
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', name):
            raise ValueError('Invalid session')
        path = self.root / name
        if path.is_symlink() or path.resolve() != path or not path.is_dir():
            raise ValueError('Unknown or unsafe session')
        return path

    @staticmethod
    def file(folder, name):
        path = folder / name
        if path.is_symlink() or path.resolve() != path:
            raise ValueError('Unsafe session resource')
        return path

    def rounds(self, run):
        folders = []
        for path in run.glob('task2b-round-*'):
            if re.fullmatch(r'task2b-round-[1-9][0-9]*', path.name):
                self.file(run, path.name)
                if path.is_dir():
                    folders.append(path)
        return sorted(folders, key=lambda p: int(p.name.rsplit('-', 1)[1]))

    def accepting(self, run):
        rounds = self.rounds(run)
        if (self.file(run, 'mission-result.json').exists()
                or not self.file(run, 'task2b-ready').is_file()
                or not rounds or any(self.file(p, 'finish').exists() for p in rounds)):
            raise Conflict('Task 2B is not accepting instructions')
        return rounds

    def settings(self, run):
        settings = json.loads(self.file(run, 'mission-runtime.json').read_text(encoding='utf-8'))
        # Runtime snapshots may contain the original local directory. Validation
        # must read the staged map/registry on the coordinator host.
        settings['directory'] = str(run)
        for name in ('cooperative-targets.json', 'mission-reference.json', 'cooperative-map.yaml'):
            self.file(run, name)
        targets = [t for t in settings['required_targets'] if t['type'] == 'single' or settings['cooperative']]
        return settings, targets

    def request_path(self, run, item):
        folder = self.file(run, item['round'])
        return self.file(folder, 'task2b-request-' + item['request_id'] + '.json')

    def save(self, run, item):
        path = self.request_path(run, item)
        tmp = self.file(path.parent, path.name + '.tmp')
        with tmp.open('w', encoding='utf-8') as stream:
            json.dump(item, stream, ensure_ascii=True)
            stream.flush()
            os.fsync(stream.fileno())
        tmp.replace(path)

    def load(self, run):
        # Persisted ready requests survive restart. Interrupted inference cannot
        # silently become a validated request after the service restarts.
        for folder in self.rounds(run):
            for path in folder.glob('task2b-request-*.json'):
                self.file(folder, path.name)
                request_id = path.name[len('task2b-request-'):-5]
                if not re.fullmatch(r'[0-9a-f]{32}', request_id):
                    continue
                key = (run.name, request_id)
                if key not in self.requests:
                    item = json.loads(path.read_text(encoding='utf-8'))
                    if item['request_id'] != request_id or item['round'] != folder.name:
                        raise ValueError('Invalid saved request')
                    self.requests[key] = item
                    if item['status'] in ('running', 'activating'):
                        item.update(status='failed', error='Request interrupted by service restart; query runtime before retry')
                        self.save(run, item)

    def lookup(self, run, request_id):
        if not isinstance(request_id, str) or not re.fullmatch(r'[0-9a-f]{32}', request_id):
            raise ValueError('Invalid request_id')
        self.load(run)
        try:
            return self.requests[(run.name, request_id)]
        except KeyError:
            raise ValueError('Unknown request_id') from None

    def poll(self, session, request_id=None, offset=0):
        with self.lock:
            run = self.session(session)
            self.load(run)
            if request_id is None:
                items = [r for (s, _), r in self.requests.items() if s == session]
                items.sort(key=lambda r: r['created'])
                instructions = []
                for folder in self.rounds(run):
                    audit = self.file(folder, 'inference.jsonl')
                    if audit.is_file():
                        for line in audit.read_text(encoding='utf-8').splitlines():
                            try:
                                text = json.loads(line).get('instruction')
                                if isinstance(text, str) and text and (not instructions or instructions[-1] != text):
                                    instructions.append(text)
                            except ValueError:
                                continue
                    saved = self.file(folder, 'task2b-instruction.txt')
                    if saved.is_file():
                        text = saved.read_text(encoding='utf-8').strip()
                        if text and (not instructions or instructions[-1] != text):
                            instructions.append(text)
                for r in items:
                    if r['instruction'] not in instructions:
                        instructions.append(r['instruction'])
                return dict(instructions=instructions,
                            pending=next((r['request_id'] for r in items if r['status'] in ('running', 'ready', 'activating')), None))
            item = self.lookup(run, request_id)
            if type(offset) is not int or not 0 <= offset <= len(item['events']):
                raise ValueError('Invalid event offset')
            events = item['events'][offset:offset + 128]
            return dict(request_id=request_id, status=item['status'], round=item['round'],
                        events=events, offset=offset + len(events), total=len(item['events']),
                        plan=item.get('plan'), tasks=item.get('tasks'), error=item.get('error'))

    def dispatch(self, body, _activation_worker=False):
        if isinstance(body,dict) and body.get('operation')=='console_status':
            if set(body)!={'session','operation'}:raise ValueError('Invalid console status fields')
            run=self.session(body['session'])
            config=self.file(run,'mission-runtime.json')
            if self.file(run,'mission-result.json').exists():return dict(state='finished',reason='Mission has ended')
            if not config.exists():return dict(state='waiting',reason='Waiting for mission initialization')
            if not json.loads(config.read_text()).get('task2b_interactive',False):
                return dict(state='disabled',reason='Task 2B was disabled when this session started')
            try:self.accepting(run)
            except Conflict:return dict(state='waiting',reason='Waiting for the Task 2B stage')
            return dict(state='ready',reason='Task 2B accepts instructions')
        if isinstance(body, dict) and body.get('operation') in ('runtime', 'runtime_status'):
            return self.runtime_commands.dispatch(self, body)
        if (not _activation_worker and isinstance(body, dict) and body.get('operation') == 'confirm'
                and set(body) == {'session', 'operation', 'request_id'}):
            with self.lock:
                run = self.session(body['session'])
                item = self.lookup(run, body['request_id'])
                plan = item.get('plan', {})
                settings, _ = self.settings(run)
                enabled = self.engine().activation_robots(plan, settings, run) or plan.get('disable_robots', [])
            if enabled:
                job = self.runtime_commands.submit_confirmation(run, body['request_id'],
                    lambda: self.dispatch(body, _activation_worker=True))
                return dict(status='confirming', request_id=body['request_id'], job_id=job['job_id'])
        if isinstance(body, dict) and body.get('operation') in ('submission_begin', 'submission_end'):
            from submission_records import begin_session_stage, freeze_session_stage
            operation = body['operation']
            expected = {'session', 'operation', 'stage'}
            if operation == 'submission_end':
                expected.add('reason')
            if set(body) != expected or type(body.get('stage')) is not int or body['stage'] not in (1, 2, 3):
                raise ValueError('Invalid submission command')
            run = self.session(body['session'])
            with self.lock:
                if operation == 'submission_begin':
                    return begin_session_stage(run, body['stage'])
                directory = freeze_session_stage(run, body['stage'], body['reason'])
                return dict(sealed=True, stage=body['stage'], directory=str(directory))
        if isinstance(body, dict) and body.get('operation') == 'update_resources':
            from session_update import apply
            with self.lock:
                return apply(self.session(body.get('session')), body)
        if isinstance(body, dict) and body.get('operation') in ('start_stage', 'stage_status'):
            operation = body['operation']
            expected = {'session', 'operation', 'stage'} if operation == 'start_stage' else {'session', 'operation'}
            if set(body) != expected:
                raise ValueError('Invalid stage command fields')
            run = self.session(body['session'])
            stage = body.get('stage', 'status')
            if (operation == 'start_stage' and stage not in
                    ('mapping', 'target_search', 'rescue', 'task2b', 'restart')):
                raise ValueError('Invalid mission stage')
            # Restart relaunches the coordinator in operator mode from its
            # checkpoint, including after the mission ended; robots stay up.
            if stage != 'restart' and self.file(run, 'mission-result.json').exists():
                raise Conflict('Mission has ended; start a new session')
            result = subprocess.run(
                ['python3', str(Path(__file__).with_name('mission_control.py')),
                 stage, '--session', run.name],
                capture_output=True, text=True, timeout=15.)
            if result.returncode:
                raise Conflict(result.stdout.strip() or 'Coordinator stage control failed')
            return json.loads(result.stdout)
        if not isinstance(body, dict) or set(body) - {'session', 'operation', 'instruction', 'request_id'}:
            raise ValueError('Invalid command fields')
        operation = body.get('operation')
        fields = {'infer': {'instruction'}, 'confirm': {'request_id'},
                  'cancel': {'request_id'}, 'finish': set()}
        if operation not in fields or set(body) != {'session', 'operation'} | fields[operation]:
            raise ValueError('Invalid command')
        with self.lock:
            run = self.session(body['session'])
            rounds = self.accepting(run)
            self.load(run)
            if operation in ('confirm', 'cancel'):
                item = self.lookup(run, body['request_id'])
                if operation == 'confirm' and item['status'] == 'confirmed':
                    return dict(request_id=item['request_id'], status='confirmed')
                if item['status'] != 'ready':
                    raise Conflict('Request is not awaiting confirmation')
                if operation == 'cancel':
                    item['status'] = 'cancelled'
                    self.save(run, item)
                    return dict(request_id=item['request_id'], status=item['status'])
                folder = self.file(run, item['round'])
                if self.file(folder, 'result.json').exists():
                    raise Conflict('Round has ended')
                settings, targets = self.settings(run)
                candidate = self.file(folder, 'task2b-plan-candidate.json')
                candidate.write_text(json.dumps(item['plan']), encoding='utf-8')
                tasks = self.engine().validate_plan(candidate, settings, targets)
                enabled=self.engine().activation_robots(item['plan'],settings,run)
                disabled=item['plan'].get('disable_robots', [])
                if enabled or disabled:
                    item['status'] = 'activating'
                    self.save(run, item)
                    self.lock.release()
                    try:
                        results={}
                        for names, action in ((disabled,'disable'),(enabled,'enable')):
                            if not names:continue
                            result=subprocess.run(['python3',str(Path(__file__).with_name('robot_control.py')),
                                '--session',run.name,'--robots',*names]+(['--disable'] if action=='disable' else []),
                                capture_output=True,text=True,timeout=110.*len(names))
                            if result.returncode:raise Conflict(result.stdout.strip() or result.stderr.strip() or 'Robot runtime change failed')
                            results[action]=json.loads(result.stdout)
                    finally:
                        self.lock.acquire()
                        item['status'] = 'ready'
                        self.save(run, item)
                    item['activation']=results
                    enabled_path=self.file(run,'enabled-robots.json')
                    current=json.loads(enabled_path.read_text()) if enabled_path.exists() else []
                    temporary=enabled_path.with_suffix('.tmp')
                    temporary.write_text(json.dumps([r for r in dict.fromkeys(current+enabled) if r not in disabled]))
                    temporary.replace(enabled_path)
                    self.save(run,item)
                    if json.loads(self.file(folder,'task2b-update.json').read_text()).get('no_op'):
                        # A pure wake command does not cancel the running rescue plan.
                        item['status']='confirmed'
                        self.save(run,item)
                        return dict(request_id=item['request_id'],status='confirmed',activation=item['activation'])
                if json.loads(self.file(folder,'task2b-update.json').read_text()).get('no_op'):
                    item['status']='confirmed'
                    self.save(run,item)
                    return dict(request_id=item['request_id'],status='confirmed',no_op=True)
                submitted = self.file(folder, 'task2b-submitted.json')
                if submitted.exists():
                    # A crash after the atomic submission but before saving the
                    # request status is recoverable only for this exact payload.
                    if (json.loads(submitted.read_text()) != tasks or
                            self.file(folder, 'task2b-instruction.txt').read_text().strip() != item['instruction']):
                        raise Conflict('Round already submitted')
                else:
                    self.file(folder, 'task2b-instruction.txt').write_text(item['instruction'] + '\n', encoding='utf-8')
                    candidate.replace(self.file(folder, 'task2b-plan.yaml'))
                    tmp = self.file(folder, 'task2b-submitted.tmp')
                    tmp.write_text(json.dumps(tasks), encoding='utf-8')
                    self.accepting(run)
                    if self.file(folder, 'result.json').exists():
                        raise Conflict('Round has ended')
                    tmp.replace(submitted)  # The coordinator watches this marker.
                item['status'] = 'confirmed'
                self.save(run, item)
                return dict(request_id=item['request_id'], status='confirmed')
            active = any(s == run.name and r['status'] in ('running', 'ready', 'activating')
                         for (s, _), r in self.requests.items())
            if active:
                raise Conflict('A request is running or awaiting confirmation')
            folder = rounds[-1]
            if self.file(folder, 'task2b-submitted.json').exists() or self.file(folder, 'result.json').exists():
                folder = self.file(run, 'task2b-round-' + str(int(folder.name.rsplit('-', 1)[1]) + 1))
                folder.mkdir(exist_ok=True)
            if operation == 'finish':
                self.file(folder, 'finish').touch(exist_ok=False)
                return dict(status='finished', round=folder.name)
            instruction = body['instruction']
            if not isinstance(instruction, str) or not instruction.strip() or len(instruction) > 16000:
                raise ValueError('Invalid instruction')
            instruction.encode('utf-8', errors='strict')
            self.settings(run)
            item = dict(request_id=uuid.uuid4().hex, instruction=instruction.strip(), original_instruction=instruction,
                        round=folder.name, status='running', events=[], created=time.time())
            self.save(run, item)
            self.requests[(run.name, item['request_id'])] = item
            threading.Thread(target=self.work, args=(run, item), daemon=True).start()
            return dict(request_id=item['request_id'], status='running')

    def work(self, run, item):
        record = dict(instruction=item['instruction'], original_instruction=item.get('original_instruction', item['instruction']),
                      request_id=item['request_id'], timestamp_unix_s=item['created'])
        started = time.monotonic()
        folder = run / item['round']
        outcome = {}
        output_size = 0
        def on_chunk(kind, text):
            nonlocal output_size
            with self.lock:
                output_size += len(text)
                if output_size > 2 * 1024 * 1024:
                    raise ValueError('Inference output limit exceeded')
                item['events'].append(dict(kind=kind, text=text))
        try:
            engine = self.engine()
            settings, targets = self.settings(run)
            candidate = self.file(folder, 'task2b-plan-candidate.json')
            plan, tasks = engine.plan_instruction(self.inference_url, item['instruction'], targets,
                settings.get('task2b_target_names', {}), settings, candidate,
                turns=engine.previous_turns(run), record=record,
                robot_names=settings['fleet']['localization_robots'], on_chunk=on_chunk,
                context=engine.fleet_context(run, settings))
            self.accepting(run)
            outcome.update(status='ready', plan=plan, tasks=tasks)
        except Exception as error:
            record['error'] = str(error)
            outcome.update(status='failed', error=str(error))
        finally:
            for key in ('reasoning_content', 'content'):
                record[key] = ''.join(record.get(key, []))
            record['elapsed_s'] = time.monotonic() - started
            with self.lock:
                try:
                    record['completed_unix_s'] = time.time()
                    with self.file(folder, 'inference.jsonl').open('a', encoding='utf-8') as stream:
                        stream.write(json.dumps(record, ensure_ascii=True) + '\n')
                        stream.flush()
                        os.fsync(stream.fileno())
                except OSError as error:
                    outcome = dict(status='failed', error='Cannot save inference audit: ' + str(error))
                item.update(outcome)
                self.save(run, item)

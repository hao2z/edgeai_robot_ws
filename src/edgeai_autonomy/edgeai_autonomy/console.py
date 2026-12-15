"""Run the practice arena and its private edge coordinator on the same R1 host."""
import argparse
import gzip
import hashlib
import math
import io
import json
import os
import signal
import subprocess
import threading
import time
import zipfile
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from uuid import uuid4

from .console_monitor import Resources, tail
from .field_console import FieldConsole
from .stage3 import validate_references
from .edge_io import load_handover_portable
from .edge_service import EdgeCoordinatorRuntime, start_server_in_thread

ROOT = Path(__file__).resolve().parents[3]
FILES = {1: ('map.pgm', 'map.yaml', 'targets.csv', 'robots.csv'),
         2: ('task_allocation.csv', 'rescue_results.csv', 'robots.csv'),
         3: ('instructions.json', 'llm_outputs.json', 'task_updates.json', 'rescue_results.csv', 'robots.csv')}


def read(path):
    return json.loads(path.read_text())


def frozen_view(bundle):
    grid = bundle['map_data']
    return dict(map=dict(width=grid.shape[1], height=grid.shape[0], origin=bundle['origin'][:2],
                         resolution=bundle['resolution'], data=grid.ravel().tolist()),
                robots=[asdict(r) for r in bundle['robots'] or []], targets=bundle['targets'],
                elapsed=bundle['manifest'].get('stage_elapsed_s', 0))


class Console:
    def __init__(self, base, handover=None, stage2=None):
        self.base = base.resolve()
        self.lock = threading.RLock()
        self.stage = 0
        self.proc = self.server = self.edge = None
        self.output = self.handover = self.stage2 = None
        self.exports = {}
        self.history = {}
        self.resources = Resources()
        self.hardware = False
        self.field = FieldConsole(self.base.parent/'field', self.lock, frozen_view)
        self.busy = self.closing = False
        self.result = {}
        self.frozen = {}
        self.last = (None, 0)
        self.trails = {}
        if not handover and not stage2:
            self.restore()
        if handover:
            self.load(handover)
        if stage2:
            if not self.handover or not read(stage2/'stage2/stage2_rescue.json').get('safe_mode'):
                raise ValueError('Stage 2 requires a verified handover and stopped fleet')
            self.stage2 = stage2.resolve()
            export = self.stage2.parent/'edge/stage2_export'
            if all((export/f).is_file() for f in FILES[2]):
                self.exports[2] = export

    def record(self, stage, result):
        field = 'task_sim_seconds' if stage == 1 else 'task_seconds'
        self.history[stage] = dict(status=result.get('status'), seconds=result.get(field))

    def restore(self):
        for result in sorted(self.base.glob('*/stage1/result.json'), reverse=True):
            try:
                meta = read(result)
                if meta.get('hashes_verified') and meta.get('stop', {}).get('confirmed') and meta['status'] in ('passed', 'partial'):
                    self.load(result.parent/'part1')
                    self.record(1, meta)
                    self.result = meta
                    self.output = result.parent
                    self.stage = 1
                    break
            except (OSError, ValueError, KeyError):
                continue
        if not self.handover:
            return
        digest = hashlib.sha256((self.handover/'handover.json').read_bytes()).hexdigest()
        for run in sorted(self.base.glob('*/stage2/run.json'), reverse=True):
            path = run.parent
            export = path.parent/'edge/stage2_export'
            try:
                if read(run)['sha256'] != digest or not all((export/f).is_file() for f in FILES[2]):
                    continue
                from .stage2 import resume_stage2
                _, _, retained = resume_stage2(path, load_handover_portable(self.handover), digest)
                meta = read(path/'result.json')
                self.frozen.update(robots=retained['robots'], elapsed=meta.get('task_sim_seconds', 0))
                self.trails = {}
                self.stage2 = self.output = path
                self.stage = 2
                self.record(2, meta)
                self.result = meta
                self.exports[2] = export
                break
            except (OSError, ValueError, KeyError):
                continue

    def load(self, directory):
        bundle = load_handover_portable(directory)
        self.frozen = frozen_view(bundle)
        mission = directory/'mission.json'
        if mission.exists():
            try:
                self.trails = {'robot_1': [sample[1:3] for sample in read(mission)['trajectory_map']]}
            except (OSError, ValueError, KeyError, TypeError):
                self.trails = {}
        self.exports[1] = directory
        self.handover = directory.resolve() if bundle['targets'] else None

    def start(self, stage):
        with self.lock:
            if self.hardware:
                raise ValueError('Hardware control is not connected.')
            if self.proc or self.busy:
                raise ValueError('Wait for the current stage to stop and freeze.')
            if type(stage) is not int or stage not in FILES or (stage == 2 and not self.handover) or (stage == 3 and not self.stage2):
                raise ValueError('A verified handover from the previous stage is required.')
            if self.server:
                self.server.shutdown()
                self.server.server_close()
                self.server = self.edge = None
            folder = self.base/(time.strftime('%Y%m%d_%H%M%S')+'_'+uuid4().hex[:6])
            folder.mkdir(parents=True)
            out = folder/('stage'+str(stage))
            if stage == 1:
                self.exports.clear()
                self.handover = self.stage2 = None
                self.frozen = {}
                cmd = ['scripts/run_task1.sh', '--fleet', '--budget', '360']
            else:
                if stage == 2:
                    self.stage2 = None
                self.edge = EdgeCoordinatorRuntime(folder/'edge')
                self.server, url = start_server_in_thread(self.edge)
                cmd = ['scripts/run_stage2.sh', '--handover', str(self.handover), '--edge-url', url]
                if stage == 3:
                    schedule = folder/'interactive.json'
                    schedule.write_text('{"prompts":[]}')
                    cmd.extend(['--stage2-run', str(self.stage2), '--stage3-prompts', str(schedule)])
            for key in range(stage, 4):
                self.exports.pop(key, None)
                self.history.pop(key, None)
            cmd.extend(['--no-gui', '--speed', '2', '--output', str(out)])
            with (folder/'runner.log').open('w') as log:
                self.proc = subprocess.Popen(cmd, cwd=ROOT, stdout=log, stderr=subprocess.STDOUT,
                                             start_new_session=True, env=dict(os.environ, EDGEAI_GPU='off'))
            self.trails = {}
            self.output, self.stage, self.result = out, stage, {}
            self.closing = False
            self.last = (None, 0)
            threading.Thread(target=self._collect, daemon=True).start()
            return dict(run=folder.name)

    def _collect(self):
        code = self.proc.wait()
        with self.lock:
            try:
                result = read(self.output/'result.json')
                self.result = result
                if self.stage == 1:
                    if result.get('hashes_verified') and result.get('stop', {}).get('confirmed'):
                        self.load(self.output/'part1')
                        if result['status'] == 'failed':
                            self.handover = None
                else:
                    export = self.output.parent/'edge'/f'stage{self.stage}_export'
                    if self.edge.stage == f'stage{self.stage}_done' and all((export/f).is_file() for f in FILES[self.stage]):
                        self.exports[self.stage] = export
                        report = read(self.output/f'stage{self.stage}'/f'stage{self.stage}_rescue.json')
                        if self.stage == 2 and report.get('safe_mode'):
                            self.stage2 = self.output
            except (OSError, ValueError, KeyError) as err:
                self.result = dict(status='failed', error=f'{err} (exit {code}, see runner.log)')
            finally:
                self.record(self.stage, self.result)
                self.proc = None
                self.closing = False

    def can_finish(self):
        if self.stage != 3 or self.busy or self.edge.stage != 'stage3':
            return False
        with self.edge.lock:
            engine = self.edge.stage3
            return bool(engine.tasks) and not engine.active_runs and all(
                t['status'] in ('completed','cancelled','failed') for t in engine.tasks.values())

    def action(self, name, data):
        if name == 'robot':
            return self.field.poll(data)
        if name != 'mode':
            with self.lock:
                hardware = self.hardware
                if hardware != data.get('hardware', False) and name != 'stop':
                    raise ValueError('Operating mode changed. Refresh first.')
            if hardware:
                return self.field.action(name, data)
        if name == 'start':
            return self.start(data['stage'])
        with self.lock:
            if name == 'mode':
                if self.proc or self.busy or self.field.running or self.field.busy or data.get('mode') not in ('simulation', 'hardware'):
                    raise ValueError('Stop the stage before switching modes.')
                self.field.enabled = self.hardware = data['mode'] == 'hardware'
                return dict(mode=data['mode'])
            if name == 'instruct':
                english = data.get('english')
                if not isinstance(english, str) or not english.strip():
                    raise ValueError('Enter an English instruction.')
                validate_references(english, [target['id'] for target in self.frozen.get('targets', [])])
                if not self.proc:
                    self.start(3)
            if not self.proc or self.closing:
                raise ValueError('No stage is active.')
            if name in ('stop', 'finish'):
                if name == 'finish' and not self.can_finish():
                    raise ValueError('Tasks or instructions are still pending.')
                if self.stage == 1:
                    # ros2 run expects terminal SIGINT to reach its child as well.
                    # Gazebo and the mission are in separate sessions, so Task 1
                    # can still stop the vehicle and collect the frozen package.
                    os.killpg(self.proc.pid, signal.SIGINT)
                else:
                    d = self.output/f'stage{self.stage}'
                    if not d.exists():
                        self.proc.send_signal(signal.SIGINT)
                    else:
                        (d/(name+'.request')).touch()
                self.closing = True
                return dict(requested=name)
            if name != 'instruct' or self.stage != 3 or self.busy:
                raise ValueError('Wait for Stage 3 or the previous instruction.')
            self.busy = True
        try:
            deadline = time.monotonic() + 90
            while self.edge.stage != 'stage3':
                if self.closing or not self.proc or time.monotonic() >= deadline:
                    raise ValueError('Stage 3 did not become ready. Instruction not sent.')
                time.sleep(.2)
            if self.closing or not self.proc:
                raise ValueError('Stage 3 stopped. Instruction not sent.')
            return self.edge.instruct_stage3(dict(english=english))
        finally:
            with self.lock:
                self.busy = False

    def monitor(self):
        with self.lock:
            output, stage, hardware = self.output, self.stage, self.hardware
            updates = []
            if not hardware and stage == 3 and self.edge:
                with self.edge.lock:
                    if self.edge.stage3:
                        updates = [str(row)[:240] for row in self.edge.stage3.updates[-8:]]
        info = dict(resources=self.resources.sample(), logs=[])
        if hardware:
            with self.lock:
                info['logs'] = list(self.field.logs)
        elif output:
            path = output/'part1/events.jsonl' if stage == 1 else output/f'stage{stage}/rescue_events.jsonl'
            info['logs'] = (tail(path) or tail(output.parent/'runner.log')) + updates
        return info

    def view(self):
        with self.lock:
            if self.hardware:
                return self.field.view()
            running = self.proc is not None
            stage = self.stage
            data = dict(self.frozen)
            ready = False
            done, tasks, instructions = [], [], []
            if running and stage == 1:
                path = self.output/'part1/view.json'
                if path.exists():
                    data = read(path)
                    ready = True
            if self.edge:
                with self.edge.lock:
                    state = self.edge.status()
                    ready = state['stage'] == f'stage{stage}'
                    data.update(robots=state['robots'], elapsed=self.edge.latest_now_s)
                    done = state[f'stage{stage}_completed']
                    if stage == 3 and self.edge.stage3:
                        instructions = list(self.edge.stage3.instructions)
                        tasks = [dict(id=k, status=v['status'] if v['status'] != 'queued' else
                                      'Queued · waiting for ' + (v.get('after') or 'available robots and a feasible route'))
                                 for k,v in self.edge.stage3.tasks.items()]
                    elif stage == 2 and self.edge.stage2:
                        tasks = [dict(id='marker_'+str(j['marker_id']), status=', '.join(j['robots']))
                                 for j in self.edge.stage2.active_jobs.values()]
            now = time.monotonic()
            elapsed = data.get('elapsed')
            if elapsed != self.last[0]:
                self.last = (elapsed, now)
            fresh = running and ready and now-self.last[1] < 2.
            if fresh:
                for robot in data.get('robots', []):
                    if robot.get('localized'):
                        line = self.trails.setdefault(robot['robot_id'], [])
                        point = (robot['x_m'], robot['y_m'])
                        if not line or math.dist(line[-1], point) >= .02:
                            line.append(point)
            finalizing = running and stage == 1 and (self.output/'part1/handover.json').is_file()
            data.update(history=self.history.copy(), finalizing=finalizing, trails={k: v.copy() for k, v in self.trails.items()},
                        map_run=self.handover.parent.parent.name if self.handover else None,
                        stage=stage, running=running, fresh=fresh, ready=ready,
                        closing=self.closing, busy=self.busy, can_finish=self.can_finish(),
                        available=[1]+([2] if self.handover else [])+([3] if self.stage2 else []),
                        exports=sorted(self.exports), result=self.result, completed=done, tasks=tasks, instructions=instructions,
                        run=self.output.parent.name if self.output else None)
            return data

    def download(self, stage):
        with self.lock:
            directory = (self.field.exports if self.hardware else self.exports)[stage]
        out = io.BytesIO()
        with zipfile.ZipFile(out, 'w', compression=zipfile.ZIP_DEFLATED) as z:
            for name in FILES[stage]:
                z.write(directory/name, name)
        return out.getvalue()


def handler(console):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def send(self, body, kind='application/json', code=200):
            if not isinstance(body, bytes):
                body = json.dumps(body, allow_nan=False, ensure_ascii=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', kind)
            self.send_header('Cache-Control', 'no-store')
            self.send_header('X-Frame-Options', 'DENY')
            if 'gzip' in self.headers.get('Accept-Encoding', '') and len(body)>1024:
                body = gzip.compress(body, compresslevel=1)
                self.send_header('Content-Encoding', 'gzip')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            host = self.headers.get('Host', '')
            return (host.split(':')[0] in ('127.0.0.1', 'localhost')
                    and self.headers.get('Origin', 'http://'+host) == 'http://'+host)

        def do_GET(self):
            if not self.allowed():
                return self.send({}, code=403)
            if self.path == '/':
                return self.send((ROOT/'scripts/console.html').read_bytes(), 'text/html; charset=utf-8')
            if self.path == '/api/monitor':
                return self.send(console.monitor())
            if self.path == '/api/view':
                return self.send(console.view())
            for stage in FILES:
                if self.path == f'/stage{stage}.zip' and stage in (console.field.exports if console.hardware else console.exports):
                    return self.send(console.download(stage), 'application/zip')
            self.send({}, code=404)

        def do_POST(self):
            if not self.allowed() or self.headers.get('X-Console') != '1':
                return self.send({}, code=403)
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length <= (8*1024*1024 if self.path == '/api/robot' else 16384):
                    raise ValueError('Invalid request length')
                data = json.loads(self.rfile.read(length))
                name = self.path.removeprefix('/api/')
                self.send(console.action(name, data))
            except (TypeError, KeyError, ValueError, OSError, RuntimeError) as exc:
                self.send(dict(error=str(exc)), code=400)
    return Handler


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--handover', type=Path)
    parser.add_argument('--stage2-run', type=Path)
    parser.add_argument('--port', type=int, default=19096)
    args = parser.parse_args()
    console = Console(ROOT/'artifacts/console', args.handover, args.stage2_run)
    def interrupt(*_):
        raise KeyboardInterrupt
    for sig in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(sig, interrupt)
    with ThreadingHTTPServer(('127.0.0.1', args.port), handler(console)) as http:
        print(f'Console ready on 127.0.0.1:{args.port}', flush=True)
        try:
            http.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            with console.lock:
                proc = console.proc
                if proc and not console.closing:
                    console.action('stop', {})
            if proc:
                proc.wait()
            if console.server:
                console.server.shutdown()
                console.server.server_close()


if __name__ == '__main__':
    main()

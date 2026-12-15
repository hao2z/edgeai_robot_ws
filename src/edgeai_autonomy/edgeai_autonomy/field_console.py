"""One physical arena per console session. All allocation and timing run on R1."""
from collections import deque
import json
import math
import threading
import time
from uuid import uuid4

from .edge_service import EdgeCoordinatorRuntime
from .field_locate import patch_bundle
from .field_profile import IDS, validate_profile
from .stage3 import validate_references


def assignment(jobs, rid, states, now):
    for job in jobs:
        team = job['robots']
        if rid not in team:
            continue
        rank = team.index(rid)
        lead = states[team[0]]
        docked = lead.get('task_id') == job['assignment_id'] and lead['status'] == 'holding'
        # Retry with a longer, finite stagger. A follower can start travelling
        # while the leader is still en route.
        headway = job['release_headway_s']
        if rank and not docked and now-job['assigned_s'] < (12. if headway >= 1e8 else headway):
            return {}
        slot = job['slots'][rank]
        peers = []
        for i, peer_id in enumerate(team):
            if i == rank:
                continue
            peer = states[peer_id]
            pose = [peer['x_m'], peer['y_m'], peer['yaw_rad']] if peer.get('localized') else None
            holding = peer.get('task_id') == job['assignment_id'] and peer['status'] == 'holding'
            peers.append(dict(pose=pose, holding=holding, slot=job['slots'][i]))
        return dict(assignment_id=job['assignment_id'], goal_pose=slot['pose'],
                    approach_pose=slot['approach'], waypoints=job['waypoints'],
                    target=job.get('target'), peers=peers)
    return {}


class FieldConsole:
    def __init__(self, base, lock, frozen_view):
        self.base, self.lock, self.frozen_view = base, lock, frozen_view
        self.stage, self.run = 0, None
        self.running = self.closing = self.busy = False
        self.peers, self.exports, self.history = {}, {}, {}
        self.snapshot, self.result, self.trails, self.tick = {}, {}, {}, {}
        self.logs = deque(maxlen=80)
        self.elapsed = 0.
        self.sessions = {}
        self.enabled = False
        self.locating = False
        self.located, self.locate_sent = {}, set()
        self.locate_started, self.raw_bundle = 0., None

    def log(self, message):
        line = f'{self.elapsed:6.1f}s  {message}'
        self.logs.append(line)
        with (self.edge.runtime_dir/'field.log').open('a') as f:
            print(line, file=f)

    def connected(self):
        now = time.monotonic()
        return {rid: peer for rid, peer in self.peers.items() if now-peer['at'] < 2.5}

    def ready_peers(self):
        return {rid: peer for rid, peer in sorted(self.connected().items()) if not peer['issues']}

    def mapping_robot(self, peers):
        # Older R01 agents included the camera in their mandatory preflight.
        return next((rid for rid, peer in peers.items() if peer['camera_ready']), None)

    def available(self):
        peers = self.ready_peers()
        if self.running or len(peers) < 2:
            return []
        domains = [p['domain'] for p in peers.values() if p['domain'] is not None]
        if len(set(domains)) != len(domains) or len({p['host'] for p in peers.values()}) != len(peers):
            return []
        result = [1] if self.mapping_robot(peers) else []
        if self.sessions and all(peers.get(r, {}).get('session') == session
                                 for r, session in self.sessions.items()):
            located = {s['robot_id'] for s in self.snapshot.get('robots', []) if s['localized']}
            if (self.stage == 1 and 1 in self.exports and self.snapshot.get('targets')
                    and set(self.sessions) <= located):
                result.append(2)
            if self.stage == 2 and 2 in self.exports and self.result.get('status') in ('passed','partial'):
                result.append(3)
        return result

    def start(self, stage, data):
        if not self.enabled or type(stage) != int or stage not in self.available() or self.busy:
            raise ValueError('Check robot readiness, camera availability and the previous handover.')
        if stage == 1:
            profile = validate_profile(data['profile'])
            folder = self.base/uuid4().hex
            self.edge = EdgeCoordinatorRuntime(folder)
            self.profile = profile
            (folder/'profile.json').write_text(json.dumps(profile, indent=2))
            peers = self.ready_peers()
            self.sessions = {rid: peer['session'] for rid, peer in peers.items()}
            self.mapper = self.mapping_robot(peers)
            self.snapshot, self.exports, self.history = {}, {}, {}
            self.logs.clear()
        else:
            prev_robots = [s for s in self.snapshot.get('robots', []) if s.get('localized')]
            self.initial = {s['robot_id']:[s['x_m'],s['y_m'],s['yaw_rad']]
                            for s in prev_robots}
            if set(self.initial) != set(self.sessions):
                raise ValueError('Missing a frozen pose. Remap before dispatch.')
            self.snapshot = dict(self.snapshot, robots=[])
            hw_cfg = dict(
                global_planner_radius_m=0.22,
                initial_robots=prev_robots,
                comparison_robots=list(self.sessions),
                hold_tolerances=dict(max_age=0.80, max_gap=0.80, linear=0.025, angular=0.04),
            )
            if stage == 2:
                self.edge.start_stage2(hw_cfg)
            else:
                self.edge.start_stage3(hw_cfg)
        self.stage, self.run = stage, uuid4().hex
        self.started, self.elapsed = time.monotonic(), 0.
        self.running, self.closing, self.error = True, False, ''
        self.locating, self.located, self.locate_sent, self.raw_bundle = False, {}, set(), None
        self.done, self.seen = set(), set()
        self.states, self.events, self.commands, self.trails = {}, [], {}, {}
        self.tick, self.result = {}, {}
        self.members = (self.mapper,) if stage == 1 else tuple(self.sessions)
        self.log(f'Stage {stage} started with {len(self.sessions)} robots. Mapper: {self.mapper}.')
        threading.Thread(target=self.worker, args=(self.run,), daemon=True).start()
        return dict(run=self.run)

    def stop(self, error=''):
        if not self.closing:
            self.closing, self.stopping = True, time.monotonic()
            self.log(error or 'Stopping and waiting for stationary odometry.')
        self.error = self.error or error
        self.commands.clear()

    def worker(self, run):
        try:
            while True:
                time.sleep(.05)
                with self.lock:
                    if not self.running or self.run != run:
                        return
                    now = time.monotonic()
                    if not self.closing:
                        self.elapsed = now-self.started
                        if not self.sessions.keys() <= self.connected().keys():
                            self.stop('Robot link lost. Check the fleet before remapping.')
                        elif self.elapsed >= (360 if self.stage == 1 else 480) and not self.locating:
                            self.stop()
                    if self.locating:
                        if len(self.located) == len(self.sessions)-1 or now-self.locate_started > 25:
                            self.finalize_stage1()
                        continue
                    if self.closing:
                        if self.done.issuperset(self.members):
                            self.complete()
                            return
                        if now-self.stopping > 25:
                            self.fail('Stop not confirmed by all robots. Check physical stops.')
                            return
                        continue
                    if self.stage == 1:
                        continue
                    if any(self.elapsed-s['sample_s'] > 2.5 for s in self.states.values()):
                        self.stop('Stale odometry. Check the fleet.')
                        continue
                    if len(self.states) < len(self.members):
                        if self.elapsed > 75:
                            self.stop('AMCL timeout: '+', '.join(r for r in self.members if r not in self.states))
                        continue
                    payload = dict(now_s=self.elapsed, robots=list(self.states.values()), events=self.events)
                    self.events = []
                step = self.edge.step_stage2 if self.stage == 2 else self.edge.step_stage3
                tick = step(payload)
                with self.lock:
                    if self.closing:
                        continue
                    self.tick = tick
                    self.commands = {rid:assignment(tick['active'], rid, self.states, self.elapsed) for rid in self.members}
                    for entry in tick['dispatched']:
                        self.log(f'Dispatched {str(entry)[:240]}')
                    if tick.get('all_completed') or tick.get('unsolvable'):
                        self.stop()
        except Exception as exc:
            with self.lock:
                self.stop(str(exc))
                self.fail(str(exc))

    def finalize_stage1(self):
        """Parked robots have localised themselves on the new map. Sign the four-robot handover."""
        self.locating = False
        poses = {}
        for rid in self.sessions.keys()-{self.mapper}:
            fix = self.located.get(rid) or {}
            if fix.get('pose'):
                poses[rid] = fix['pose']
            self.log(f"{rid} self-localisation: " + (f"ok, residual {fix['residual']:.3f} m" if fix.get('pose')
                     else fix.get('error', 'no answer')))
        try:
            self.accept_bundle(patch_bundle(self.raw_bundle, poses))
            self.stop()
        except Exception as exc:
            self.stop(f'Invalid handover: {exc}')
        self.raw_bundle = None

    def accept_bundle(self, bundle):
        if bundle.get('standby_poses'):
            raise ValueError('Standby positions must be frozen before signing.')
        self.package = bundle
        self.edge.upload_stage1(self.package)
        m = self.edge.bundle['manifest']
        if not m.get('stop_confirmed') or not {'robots.csv','targets.csv'} < m['sha256'].keys():
            raise ValueError('Unverified hardware handover')
        for t in self.edge.bundle['targets']:
            key = 'normal' if t['type'] == 'normal' else 'coop'
            if t['id'] not in self.profile[key]:
                raise ValueError('Target type differs from the field profile.')
        self.snapshot = self.frozen_view(self.edge.bundle)

    def fail(self, error):
        self.log(error)
        self.result = dict(status='failed', error=error)
        self.running = self.closing = False
        self.sessions = {}

    def complete(self):
        if self.error:
            self.fail(self.error)
            return
        if self.stage == 1:
            manifest = self.edge.bundle['manifest']
            self.elapsed = manifest['stage_elapsed_s']
            expected = set(self.profile['normal']+self.profile['coop'])
            found = {t['id'] for t in self.snapshot['targets']}
            count = self.profile['target_count']
            matched = len(found & expected)
            status = 'passed' if manifest['status'] == 'completed' and matched >= count else 'partial'
            self.log(f'Verified map. Targets confirmed: {matched}/{count}. IDs: {sorted(found)}')
            self.exports[1] = self.edge.runtime_dir/'stage1_snapshot'
        else:
            if len(self.states) != len(self.members):
                self.fail('Fleet localization did not complete.')
                return
            final = [dict(s,status='idle', task_id=None) for s in self.states.values()]
            self.snapshot['robots'] = final
            if self.stage == 2:
                res = self.edge.finish_stage2(dict(robots=final, elapsed_s=self.elapsed))
                status = 'passed' if res['summary']['status'] == 'completed' else 'partial'
            else:
                self.edge.finish_stage3(dict(robots=final))
                status = 'passed' if self.can_finish() and not any(
                    t['status']=='failed' for t in self.edge.stage3.tasks.values()) else 'partial'
            self.exports[self.stage] = self.edge.runtime_dir/f'stage{self.stage}_export'
        self.result = dict(status=status, task_seconds=self.elapsed)
        self.history[self.stage] = dict(status=status, seconds=self.elapsed)
        self.running = self.closing = False
        self.log(f'Stage {self.stage} {status}. Export ready.')

    def can_finish(self):
        return self.stage == 3 and not self.busy and self.tick.get('all_tasks_terminal', False)

    def action(self, name, data):
        with self.lock:
            if name == 'start':
                return self.start(data['stage'], data)
            if name in ('stop','finish') and self.running:
                if name == 'finish' and not self.can_finish():
                    raise ValueError('Tasks still pending.')
                self.stop()
                return dict(requested=name)
            if name != 'instruct' or self.busy or self.closing or self.running and self.stage != 3:
                raise ValueError('Stage unavailable.')
            english = data.get('english')
            if not isinstance(english, str) or not english.strip():
                raise ValueError('Enter an English instruction.')
            validate_references(english, [t['id'] for t in self.snapshot.get('targets',[])])
            if not self.running:
                self.start(3, data)
            self.busy = True
        try:
            result = self.edge.instruct_stage3(dict(english=english))
            with self.lock:
                self.tick['all_tasks_terminal'] = False
                self.log(f"Instruction {result.get('status')}")
            return result
        finally:
            with self.lock:
                self.busy = False

    def poll(self, d):
        rid = d['id']
        if rid not in IDS:
            raise ValueError('Invalid robot ID')
        now = time.monotonic()
        with self.lock:
            old = self.connected().get(rid)
            if old and old['session'] != d['session']:
                raise ValueError('Robot ID already connected')
            self.peers[rid] = dict(at=now, host=d['host'], session=d['session'], issues=d['issues'],
                                   domain=d.get('domain'), camera_ready=d.get('camera_ready', rid == IDS[0]))
            if not self.running:
                return dict(stop=True)
            if rid not in self.sessions:
                return dict(stop=True)
            if self.sessions[rid] != d['session']:
                self.stop('Robot session changed. Remap required.')
                return dict(stop=True)
            if rid not in self.members:
                if d['issues']:
                    self.stop(f"{rid} standby check failed: {d['issues']}")
                elif self.locating:
                    fix = d.get('located')
                    if fix and fix.get('run') == self.run:
                        self.located[rid] = fix
                    elif rid not in self.locate_sent:
                        self.locate_sent.add(rid)
                        return dict(stop=True, locate=dict(run=self.run, bundle=self.raw_bundle))
                return dict(stop=True)
            if self.locating and d.get('run') != self.run:
                self.done.add(rid)
                return dict(stop=True)
            if d.get('run') != self.run:
                if self.closing or d['issues'] or d.get('run'):
                    if d['issues']:
                        self.stop(f"{rid}: {d['issues']}")
                    self.done.add(rid)
                    return dict(stop=True)
                payload = dict(run=self.run, stage=self.stage, profile=self.profile)
                if self.stage > 1:
                    payload.update(bundle=self.package, initial=self.initial[rid])
                return payload
            if d.get('error'):
                self.stop(f"{rid}: {d['error']}")
            if self.stage == 1 and d.get('view'):
                self.snapshot = d['view']
            if self.stage > 1 and d.get('robot'):
                s = d['robot']
                if s['robot_id'] != rid or not s['localized']:
                    self.stop(f'{rid} lost localization.')
                else:
                    age = float(d['age'])
                    if not 0 <= age < 2.5:
                        self.stop(f'{rid} stale sample.')
                    else:
                        self.states[rid] = dict(s, sample_s=max(0., now-self.started-age))
                        self.snapshot['robots'] = list(self.states.values())
                ev = d.get('event')
                ev_key = (rid, ev.get('assignment_id'), ev.get('event'), ev.get('waypoint_index')) if ev else None
                if ev and ev.get('robot_id') == rid and ev_key not in self.seen:
                    self.seen.add(ev_key)
                    self.events.append(ev)
                    self.log(f"{rid} {ev['assignment_id']} {ev['event']}")
            for r in self.snapshot.get('robots', []):
                if r['robot_id'] == rid and r.get('localized'):
                    xy = [r['x_m'],r['y_m']]
                    trail = self.trails.setdefault(rid, [])
                    if not trail or math.dist(xy,trail[-1]) >= .025:
                        trail.append(xy)
            if d.get('done'):
                if not self.error and self.stage == 1:
                    try:
                        if d['bundle'].get('standby_poses'):
                            raise ValueError('Standby positions must be frozen before signing.')
                        self.raw_bundle = d['bundle']
                        self.locating, self.located, self.locate_sent = True, {}, set()
                        self.locate_started = now
                        self.log('Map saved. Parked robots are localising themselves on it.')
                    except Exception as exc:
                        self.stop(f'Invalid handover: {exc}')
                if not self.closing and not self.locating:
                    self.stop(f'{rid} stopped unexpectedly.')
                self.done.add(rid)
                return dict(stop=True, ack=True)
            return dict(run=self.run, stop=self.closing, command=self.commands.get(rid, {}))

    def view(self):
        peers = self.connected()
        instructions = []
        if self.stage == 3 and getattr(self, 'edge', None) and self.edge.stage3:
            with self.edge.lock:
                tasks = [dict(id=k, status=v['status']) for k, v in self.edge.stage3.tasks.items()]
                instructions = list(self.edge.stage3.instructions)
        elif self.stage == 2:
            tasks = [dict(id=f"{j['target']['target_id']} → {','.join(j['robots'])}", status='active')
                     for j in self.tick.get('active', [])]
        else:
            tasks = []
        return dict(self.snapshot, hardware=True, stage=self.stage, run=self.run, running=self.running,
                    closing=self.closing, locating=self.locating, busy=self.busy, available=self.available(), exports=sorted(self.exports),
                    history=self.history.copy(), elapsed=self.elapsed, result=self.result,
                    ready=bool(self.snapshot) if self.stage==1 else len(getattr(self,'states',{}))==len(self.sessions),
                    fresh=self.running and self.sessions.keys() <= peers.keys() and bool(self.snapshot.get('robots')),
                    links=peers, participants=list(self.sessions), mapper=self.mapper if self.sessions else None, completed=self.tick.get('completed', []), trails=self.trails,
                    tasks=tasks, instructions=instructions, can_finish=self.can_finish())

"""R1 Edge Node Autonomous Stage 2 & Stage 3 Mission Coordinator Service.

Runs directly on the designated Edge Node (R1, e.g. 127.0.0.1:18995) with zero ROS
dependencies (Python stdlib + numpy + scipy only):
  - Stores and SHA256-verifies frozen Stage 1 map, targets, and 4-robot states
  - Stage 2: automatic multi-robot planning, task allocation, simultaneous 10 s
    cooperative overlap hold verification (using robot base-center distance),
    automatic robot reuse across waves, and export of task_allocation.csv,
    rescue_results.csv, and robots.csv
  - Stage 3: live English instruction intake -> local R1 Qwen3 LLM inference
    (127.0.0.1:18080/v1) -> dynamic planning, waypoints, availability constraints,
    reallocation with confirmed stop, and export of all 5 required Stage 3 files.
"""
import argparse
from dataclasses import asdict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import math
from pathlib import Path
import threading
import time
import traceback

from .edge_io import (
    load_handover_portable,
    robot_state_from_dict,
    unpack_stage1_bundle,
    write_csv_atomic,
    write_robots_csv,
)
from .edge_llm import DEFAULT_LLM_URL, EdgeLLMInterpreter
from .stage2_policy import DWELL, ParkingPlanner, SharedHold
from .stage3 import ALL_ROBOT_IDS, DynamicStage3Engine
from .stage_contract import RobotState


class EdgeStage2Engine:
    """Automatic Stage 2 multi-robot rescue planner, allocator, and hold monitor on R1."""
    def __init__(self, bundle: dict, *, planner_radius: float = 0.30,
                 headway_s: float = 8.0, max_target_attempts: int = 3,
                 eligible_robots: list[str] | None = None,
                 hold_tolerances: dict | None = None,
                 center_offset_x: float = 0.0):
        self.bundle = bundle
        self.planner = ParkingPlanner(bundle, float(planner_radius))
        self.headway_s = float(headway_s)
        self.max_target_attempts = int(max_target_attempts)
        self.eligible_all = tuple(eligible_robots or ALL_ROBOT_IDS)
        self.hold_tolerances = dict(hold_tolerances or dict(max_age=.25, max_gap=.25, linear=.02, angular=.03))
        self.center_offset_x = float(center_offset_x)

        self.targets = list(self.planner.targets)
        self.attempts: dict[int, int] = {t.marker_id: 0 for t in self.targets}
        self.excluded: set[tuple[int, tuple[int, ...]]] = set()
        self.active_jobs: dict[str, dict] = {}
        self.allocations: list[dict] = []
        self.completed: dict[int, dict] = {}
        self.needs_schedule = True
        self.scheduled_positions = {}

    def step(self, now_s: float, states: list[RobotState], events: list[dict] = ()) -> dict:
        now_s = float(now_s)
        by_id = {s.robot_id: s for s in states}

        # 1. Process navigation/docking failure or arrival events reported by clients
        for ev in events or ():
            aid = ev.get('assignment_id')
            etype = ev.get('event')
            job = self.active_jobs.get(aid)
            if job is None:
                continue
            if etype == 'arrived' and ev.get('robot_id'):
                job['arrived_robots'].add(ev['robot_id'])
            elif etype == 'nav_failed':
                job['allocation']['status'] = 'failed'
                job['allocation']['ended_s'] = round(now_s, 4)
                self.excluded.add((job['marker_id'], tuple(job['robot_indices'])))
                del self.active_jobs[aid]
                self.needs_schedule = True

        # 2. Monitor strict Normal (10s <=0.5m) & Cooperative (10s simultaneous <=0.7m) holds on R1
        for aid, job in list(self.active_jobs.items()):
            team_states = [by_id[r] for r in job['robots'] if r in by_id]
            done = job['hold'].update(now_s, aid, team_states)
            if done and job['hold'].since is not None and now_s - job['hold'].since >= DWELL + 0.35:
                target = job['plan'].target
                rec = dict(
                    target_id=target.target_id,
                    marker_id=target.marker_id,
                    kind=target.kind,
                    assignment_id=aid,
                    robots=','.join(job['robots']),
                    since_s=round(float(job['hold'].since), 4),
                    completed_s=round(now_s, 4),
                )
                self.completed[target.marker_id] = rec
                job['allocation']['status'] = 'completed'
                job['allocation']['ended_s'] = round(now_s, 4)
                del self.active_jobs[aid]
                self.excluded.clear()
                self.needs_schedule = True

        # 3. Run Edge allocation / robot reuse across waves when fleet availability changes
        exhausted = {k for k, v in self.attempts.items() if v >= self.max_target_attempts}
        active_markers = {j['marker_id'] for j in self.active_jobs.values()}
        busy_indices = {idx for j in self.active_jobs.values() for idx in j['robot_indices']}
        pending_done = set(self.completed) | exhausted | active_markers
        dispatched = []
        any_holding_timer = any(j['hold'].since is not None for j in self.active_jobs.values())
        all_eligible_localized = all(
            s.localized and s.usable(now_s, .4)
            for s in states if s.robot_id in self.eligible_all
        )
        # A robot leaving a narrow passage can open a route before it finishes
        # its own rescue. Replan only after meaningful displacement.
        if len(pending_done) < len(self.targets) and all_eligible_localized:
            if not busy_indices or any(
                math.dist((states[i].x_m, states[i].y_m), self.scheduled_positions[i]) >= self.planner.radius
                for i in busy_indices if i in self.scheduled_positions
            ):
                self.needs_schedule = True

        if (self.needs_schedule and len(pending_done) < len(self.targets)
                and not any_holding_timer and all_eligible_localized):
            free_eligible = tuple(
                states[i].robot_id for i in range(len(states))
                if i not in busy_indices
                and states[i].robot_id in self.eligible_all
                and states[i].status == 'idle'
                and states[i].usable(now_s, .4)
            )
            if free_eligible:
                self.needs_schedule = False
                self.scheduled_positions = {i: (s.x_m, s.y_m) for i, s in enumerate(states) if s.localized}
                plans = self.planner.plans(states, now_s, pending_done, self.excluded, eligible=free_eligible)
                if not plans and self.excluded and not self.active_jobs:
                    self.excluded.clear()
                    plans = self.planner.plans(states, now_s, pending_done, eligible=free_eligible)
                for plan in plans:
                    key = plan.target.marker_id
                    if key in active_markers or key in self.completed or key in exhausted:
                        continue
                    if busy_indices.intersection(plan.robots):
                        continue
                    # A cooperative plan sums two path lengths. That cost does
                    # not measure contention with the teams already en route.
                    if any(math.dist(slot.pose[:2], reserved.pose[:2]) < .59
                           for active in self.active_jobs.values()
                           for reserved in active['plan'].slots for slot in plan.slots):
                        continue
                    self.attempts[key] += 1
                    aid = f's2-{key}-{self.attempts[key]}'
                    assigned_ids = [states[i].robot_id for i in plan.robots]
                    alloc = dict(
                        assignment_id=aid,
                        target_id=plan.target.target_id,
                        attempt=self.attempts[key],
                        assigned_s=round(now_s, 4),
                        robots=','.join(assigned_ids),
                        status='interrupted',
                        ended_s='',
                    )
                    self.allocations.append(alloc)
                    hold = SharedHold(plan.target, **self.hold_tolerances, center_offset_x=self.center_offset_x)
                    slots_dicts = [dict(pose=list(s.pose), approach=list(s.approach)) for s in plan.slots]
                    job = dict(
                        assignment_id=aid,
                        marker_id=key,
                        plan=plan,
                        robots=assigned_ids,
                        robot_indices=list(plan.robots),
                        slots=slots_dicts,
                        release_headway_s=self.headway_s if self.attempts[key] == 1 else math.inf,
                        assigned_s=round(now_s, 4),
                        allocation=alloc,
                        hold=hold,
                        arrived_robots=set(),
                    )
                    self.active_jobs[aid] = job
                    busy_indices.update(plan.robots)
                    active_markers.add(key)
                    dispatched.append(self._serialize_job(job))

        all_completed = len(self.completed) == len(self.targets)
        unsolvable = (not all_completed and not self.active_jobs
                      and len(set(self.completed) | exhausted) >= len(self.targets))
        return dict(
            now_s=now_s,
            dispatched=dispatched,
            active=[self._serialize_job(j) for j in self.active_jobs.values()],
            completed=list(self.completed.values()),
            allocations=list(self.allocations),
            attempts=dict(self.attempts),
            all_completed=all_completed,
            unsolvable=unsolvable,
        )

    @staticmethod
    def _serialize_job(job: dict) -> dict:
        t = job['plan'].target
        headway = job['release_headway_s']
        return dict(
            assignment_id=job['assignment_id'],
            target=dict(
                target_id=t.target_id,
                marker_id=t.marker_id,
                kind=t.kind,
                x_m=t.x_m,
                y_m=t.y_m,
                required_robots=t.required_robots,
            ),
            robots=job['robots'],
            robot_indices=job['robot_indices'],
            slots=job['slots'],
            waypoints=[],
            release_headway_s=headway if math.isfinite(headway) else 1e9,
            assigned_s=job['assigned_s'],
        )

    def finish(self, directory: Path, final_states: list[RobotState], elapsed_s: float) -> dict:
        directory = Path(directory).resolve()
        directory.mkdir(parents=True, exist_ok=True)
        elapsed_s = round(float(elapsed_s), 4)
        for alloc in self.allocations:
            if alloc.get('ended_s') in ('', None):
                alloc['ended_s'] = elapsed_s
        write_csv_atomic(
            directory / 'task_allocation.csv',
            ['assignment_id', 'target_id', 'attempt', 'assigned_s', 'robots', 'status', 'ended_s'],
            self.allocations,
        )
        completed_list = list(self.completed.values())
        write_csv_atomic(
            directory / 'rescue_results.csv',
            ['target_id', 'marker_id', 'kind', 'assignment_id', 'robots', 'since_s', 'completed_s'],
            completed_list,
        )
        write_robots_csv(directory / 'robots.csv', final_states)
        summary = dict(
            status='completed' if len(completed_list) == len(self.targets) else 'partial',
            elapsed_s=elapsed_s,
            attempts=self.attempts,
            completed=completed_list,
            allocations=self.allocations,
        )
        (directory / 'stage2_rescue.json').write_text(json.dumps(summary, indent=2) + '\n', encoding='utf-8')
        retained = dict(
            robots=[asdict(s) for s in final_states],
            assignments=list(self.allocations),
            rescues=completed_list,
        )
        return dict(
            directory=str(directory),
            summary=summary,
            retained=retained,
            files=['task_allocation.csv', 'rescue_results.csv', 'robots.csv', 'stage2_rescue.json'],
        )


class EdgeCoordinatorRuntime:
    """Thread-safe Edge Node runtime hosting Stage 1 snapshot, Stage 2, and Stage 3."""
    def __init__(self, runtime_dir: Path, *, llm_url: str | None = None,
                 llm_model: str = 'edgeai-qwen3', interpreter=None):
        self.runtime_dir = Path(runtime_dir).resolve()
        self.runtime_dir.mkdir(parents=True, exist_ok=True)
        self.llm_url = llm_url or DEFAULT_LLM_URL
        self.llm_model = llm_model
        self._injected_interpreter = interpreter
        self.lock = threading.RLock()
        self.llm_lock = threading.Lock()

        self.stage = 'idle'
        self.bundle: dict | None = None
        self.fleet_states: dict[str, RobotState] = {
            rid: RobotState(rid, 'no_telemetry') for rid in ALL_ROBOT_IDS
        }
        self.stage2: EdgeStage2Engine | None = None
        self.stage2_retained: dict | None = None
        self.stage3: DynamicStage3Engine | None = None
        self.stage_started_wall_s: float | None = None
        self.latest_now_s: float = 0.0

        # Auto-load existing Stage 1 snapshot if already present on R1 disk
        snap_dir = self.runtime_dir / 'stage1_snapshot'
        if (snap_dir / 'handover.json').is_file():
            try:
                self.bundle = load_handover_portable(snap_dir, allow_partial=True)
                for r in self.bundle.get('robots') or []:
                    self.fleet_states[r.robot_id] = r
                self.stage = 'stage1_ready'
            except Exception:
                pass

    def _ordered_states(self) -> list[RobotState]:
        return [self.fleet_states[rid] for rid in ALL_ROBOT_IDS]

    def _update_states(self, raw_states: list[dict]) -> list[RobotState]:
        for item in raw_states:
            rs = robot_state_from_dict(item)
            if rs.robot_id in self.fleet_states:
                self.fleet_states[rs.robot_id] = rs
        return self._ordered_states()

    def status(self) -> dict:
        with self.lock:
            return dict(
                ok=True,
                stage=self.stage,
                runtime_dir=str(self.runtime_dir),
                llm_url=self.llm_url,
                llm_model=self.llm_model,
                has_stage1=self.bundle is not None,
                target_count=len(self.bundle['targets']) if self.bundle else 0,
                robots=[asdict(s) for s in self._ordered_states()],
                stage2_completed=list(self.stage2.completed.values()) if self.stage2 else (
                    self.stage2_retained['rescues'] if self.stage2_retained else []),
                stage3_instructions=len(self.stage3.instructions) if self.stage3 else 0,
                stage3_completed=list(self.stage3.completed_records) if self.stage3 else [],
            )

    def upload_stage1(self, payload: dict) -> dict:
        with self.lock:
            snap_dir = self.runtime_dir / 'stage1_snapshot'
            self.bundle = unpack_stage1_bundle(payload, snap_dir)
            for r in self.bundle.get('effective_robots') or self.bundle.get('robots') or []:
                self.fleet_states[r.robot_id] = r
            self.stage = 'stage1_ready'
            return dict(
                ok=True,
                stage=self.stage,
                snapshot_dir=str(snap_dir),
                target_count=len(self.bundle['targets']),
                robots=[asdict(s) for s in self._ordered_states()],
            )

    def start_stage2(self, cfg: dict | None = None) -> dict:
        cfg = cfg or {}
        with self.lock:
            if self.bundle is None:
                raise ValueError('Upload Stage 1 snapshot before starting Stage 2')
            if cfg.get('initial_robots'):
                self._update_states(cfg['initial_robots'])
            self.stage2 = EdgeStage2Engine(
                self.bundle,
                planner_radius=float(cfg.get('global_planner_radius_m', 0.30)),
                headway_s=float(cfg.get('cooperative_headway_s', 8.0)),
                max_target_attempts=int(cfg.get('max_target_attempts', 3)),
                eligible_robots=cfg.get('comparison_robots'),
                hold_tolerances=cfg.get('hold_tolerances'),
                center_offset_x=float(cfg.get('center_offset_x', 0.0)),
            )
            self.stage = 'stage2'
            self.stage_started_wall_s = time.monotonic()
            self.latest_now_s = 0.0
            return dict(ok=True, stage=self.stage, targets=len(self.stage2.targets))

    def step_stage2(self, payload: dict) -> dict:
        with self.lock:
            if self.stage2 is None:
                raise ValueError('Stage 2 has not been started on Edge Node')
            now_s = float(payload['now_s'])
            self.latest_now_s = now_s
            states = self._update_states(payload.get('robots') or [])
            return self.stage2.step(now_s, states, payload.get('events') or [])

    def finish_stage2(self, payload: dict | None = None) -> dict:
        payload = payload or {}
        with self.lock:
            if self.stage2 is None:
                raise ValueError('Stage 2 is not initialized')
            if payload.get('robots'):
                self._update_states(payload['robots'])
            elapsed_s = float(payload.get('elapsed_s', self.latest_now_s))
            out_dir = self.runtime_dir / 'stage2_export'
            res = self.stage2.finish(out_dir, self._ordered_states(), elapsed_s)
            self.stage2_retained = res['retained']
            (self.runtime_dir / 'stage2_retained.json').write_text(
                json.dumps(self.stage2_retained, indent=2) + '\n', encoding='utf-8'
            )
            self.stage = 'stage2_done'
            return dict(ok=True, stage=self.stage, **res)

    def start_stage3(self, cfg: dict | None = None) -> dict:
        cfg = cfg or {}
        with self.lock:
            if self.bundle is None:
                raise ValueError('Stage 1 snapshot missing on Edge Node')
            retained = cfg.get('retained') or self.stage2_retained
            if retained is None and (self.runtime_dir / 'stage2_retained.json').is_file():
                retained = json.loads((self.runtime_dir / 'stage2_retained.json').read_text(encoding='utf-8'))
            retained = retained or dict(robots=[asdict(s) for s in self._ordered_states()],
                                        assignments=[], rescues=[])
            if cfg.get('initial_robots'):
                self._update_states(cfg['initial_robots'])
            elif retained.get('robots'):
                self._update_states(retained['robots'])

            planner = ParkingPlanner(self.bundle, float(cfg.get('global_planner_radius_m', 0.30)))
            normals = {t['id']: tuple(t['normal']) for t in self.bundle['targets']}
            self.stage3 = DynamicStage3Engine(
                planner,
                retained,
                normals=normals,
                hold_tolerances=cfg.get('hold_tolerances'),
                center_offset_x=float(cfg.get('center_offset_x', 0.0)),
                headway_s=float(cfg.get('cooperative_headway_s', 8.0)),
                max_attempts=int(cfg.get('max_target_attempts', 3)),
            )
            self.stage = 'stage3'
            self.stage_started_wall_s = time.monotonic()
            self.latest_now_s = 0.0
            return dict(
                ok=True,
                stage=self.stage,
                targets=self.stage3.target_summaries,
                map_bounds_m=self.stage3.map_bounds_m,
            )

    def _get_interpreter(self):
        if self._injected_interpreter is not None:
            return self._injected_interpreter
        return EdgeLLMInterpreter(url=self.llm_url, model=self.llm_model)

    def instruct_stage3(self, payload: dict) -> dict:
        with self.llm_lock:
            with self.lock:
                if self.stage3 is None or self.stage != 'stage3':
                    raise ValueError('Stage 3 has not been started on Edge Node')
                stage3 = self.stage3
                english = payload.get('english', '')
                event_id = payload.get('event_id')
                now_s = float(payload.get('now_s', self.latest_now_s))
                if payload.get('robots'):
                    self._update_states(payload['robots'])
                states = self._ordered_states()
                interpreter = self._get_interpreter()
            # Run LLM inference outside self.lock so 20 Hz /stage3/step telemetry never blocks!
            res = stage3.submit_instruction(
                english, interpreter, states, now_s,
                event_id=event_id, state_lock=self.lock,
                now_fn=lambda: max(now_s, self.latest_now_s),
                still_active=lambda: self.stage == 'stage3' and self.stage3 is stage3,
            )
            with self.lock:
                if self.stage == 'stage3' and self.stage3 is stage3:
                    stage3.export(self.runtime_dir / 'stage3_export', self._ordered_states())
            return dict(ok=(res['status'] != 'rejected'), **res)

    def step_stage3(self, payload: dict) -> dict:
        with self.lock:
            if self.stage3 is None:
                raise ValueError('Stage 3 has not been started on Edge Node')
            now_s = float(payload['now_s'])
            self.latest_now_s = now_s
            states = self._update_states(payload.get('robots') or [])
            return self.stage3.step(now_s, states, payload.get('events') or [])

    def finish_stage3(self, payload: dict | None = None) -> dict:
        payload = payload or {}
        with self.lock:
            if self.stage3 is None:
                raise ValueError('Stage 3 is not initialized')
            if payload.get('robots'):
                self._update_states(payload['robots'])
            states = self._ordered_states()
            out_dir = self.runtime_dir / 'stage3_export'
            info = self.stage3.export(out_dir, states)
            self.stage = 'stage3_done'
            return dict(
                ok=True,
                stage=self.stage,
                export=info,
                instructions=json.loads((out_dir / 'instructions.json').read_text(encoding='utf-8')),
                llm_outputs=json.loads((out_dir / 'llm_outputs.json').read_text(encoding='utf-8')),
                task_updates=json.loads((out_dir / 'task_updates.json').read_text(encoding='utf-8')),
                completed=list(self.stage3.completed_records),
            )

    def robot_step(self, payload: dict) -> dict:
        """Single-robot polling endpoint for physical robots (Bashful/Grumpy/etc.)."""
        with self.lock:
            now_s = float(payload['now_s'])
            self.latest_now_s = max(self.latest_now_s, now_s)
            rdict = payload['robot']
            rid = rdict['robot_id']
            states = self._update_states([rdict])
            events = payload.get('events') or []
            if self.stage == 'stage2' and self.stage2 is not None:
                tick_res = self.stage2.step(self.latest_now_s, states, events)
                if tick_res['all_completed']:
                    return dict(stage='stage2', stage_done=True, completed=tick_res['completed'])
                active_list = tick_res['active']
            elif self.stage == 'stage3' and self.stage3 is not None:
                tick_res = self.stage3.step(self.latest_now_s, states, events)
                active_list = tick_res['active']
            else:
                return dict(stage=self.stage, stage_done=(self.stage in ('stage2_done', 'stage3_done')),
                            command=dict(action='idle'))

            for job in active_list:
                if rid in job['robots']:
                    rank = job['robots'].index(rid)
                    slot = job['slots'][rank]
                    return dict(
                        stage=self.stage,
                        stage_done=False,
                        command=dict(
                            action='navigate',
                            assignment_id=job['assignment_id'],
                            goal_pose=slot['pose'],
                            approach_pose=slot['approach'],
                            waypoints=job.get('waypoints', []),
                        ),
                    )
            return dict(stage=self.stage, stage_done=False, command=dict(action='idle'))


def make_http_handler(runtime: EdgeCoordinatorRuntime):
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt, *args):
            return  # Keep HTTP polling quiet and low-overhead

        def _send_json(self, code: int, body: dict):
            raw = json.dumps(body, allow_nan=False).encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(raw)))
            self.end_headers()
            self.wfile.write(raw)

        def do_GET(self):
            if self.path.rstrip('/') in ('', '/status', '/health'):
                self._send_json(200, runtime.status())
            else:
                self._send_json(404, dict(ok=False, error=f'Unknown GET endpoint {self.path}'))

        def do_POST(self):
            length = int(self.headers.get('Content-Length', '0'))
            raw = self.rfile.read(length) if length > 0 else b'{}'
            try:
                payload = json.loads(raw.decode('utf-8')) if raw else {}
                route = self.path.rstrip('/')
                if route == '/stage1/upload':
                    resp = runtime.upload_stage1(payload)
                elif route == '/stage2/start':
                    resp = runtime.start_stage2(payload)
                elif route == '/stage2/step':
                    resp = runtime.step_stage2(payload)
                elif route == '/stage2/finish':
                    resp = runtime.finish_stage2(payload)
                elif route == '/stage3/start':
                    resp = runtime.start_stage3(payload)
                elif route == '/stage3/instruct':
                    resp = runtime.instruct_stage3(payload)
                elif route == '/stage3/step':
                    resp = runtime.step_stage3(payload)
                elif route == '/stage3/finish':
                    resp = runtime.finish_stage3(payload)
                elif route == '/robot/step':
                    resp = runtime.robot_step(payload)
                else:
                    self._send_json(404, dict(ok=False, error=f'Unknown POST endpoint {route}'))
                    return
                self._send_json(200, resp)
            except Exception as err:
                self._send_json(400, dict(ok=False, error=str(err), traceback=traceback.format_exc()))

    return Handler


def start_server_in_thread(runtime: EdgeCoordinatorRuntime, host: str = '127.0.0.1', port: int = 0):
    server = ThreadingHTTPServer((host, port), make_http_handler(runtime))
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    actual_port = server.server_address[1]
    return server, f'http://{host}:{actual_port}'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=18995)
    parser.add_argument('--runtime-dir', type=Path, default=Path.home() / 'zyq_edge_runtime')
    parser.add_argument('--llm-url', default=DEFAULT_LLM_URL)
    parser.add_argument('--llm-model', default='edgeai-qwen3')
    args = parser.parse_args()

    runtime = EdgeCoordinatorRuntime(
        args.runtime_dir, llm_url=args.llm_url, llm_model=args.llm_model
    )
    server = ThreadingHTTPServer((args.host, args.port), make_http_handler(runtime))
    print(f'R1 Edge Coordinator listening on http://{args.host}:{args.port} '
          f'(runtime={args.runtime_dir}, llm={args.llm_url})', flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        server.server_close()


if __name__ == '__main__':
    main()

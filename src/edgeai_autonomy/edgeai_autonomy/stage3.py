"""Stage 3 instruction adapters and dynamic multi-task Edge planner.

Preserves `FixtureInterpreter` and single-task `Mission` for historical unit tests,
while adding `DynamicStage3Engine` for full Rulebook Stage 3 live LLM operation on R1.
"""
from copy import copy, deepcopy
from dataclasses import asdict, dataclass, replace
import json
import math
from pathlib import Path
import re
from typing import Protocol

import numpy as np

from .edge_io import write_csv_atomic, write_robots_csv
from .stage2_policy import DWELL, SharedHold


ALL_ROBOT_IDS = ('robot_1', 'robot_2', 'robot_3', 'robot_4')


class Interpreter(Protocol):
    def interpret(self, english_text, mission_snapshot) -> dict: ...


class FixtureInterpreter:
    is_live_llm = False

    def __init__(self, event):
        self.event = event

    def interpret(self, english_text, mission_snapshot):
        if self.event['english'] != english_text:
            raise ValueError('Fixture input mismatch')
        return self.event['test_output']


@dataclass(frozen=True)
class RescueRequest:
    target_id: str
    x_m: float
    y_m: float
    required_robots: int
    marker_id: int | None = None

    @property
    def kind(self):
        return 'normal' if self.required_robots == 1 else 'cooperative'


def point(xy):
    if not isinstance(xy, list) or len(xy) != 2 or not all(
            type(x) in (float, int) and math.isfinite(x) for x in xy):
        raise ValueError('Expected finite map coordinates')
    return [float(xy[0]), float(xy[1])]


def build_target_aliases(targets) -> tuple[dict[str, str], list[dict]]:
    """Map marker IDs and S1..Sn / C1..Cn labels to canonical target_ids."""
    alias_map: dict[str, str] = {}
    normals = sorted((t for t in targets if t.kind == 'normal'),
                     key=lambda t: (t.marker_id if t.marker_id is not None else 9999, t.target_id))
    coops = sorted((t for t in targets if t.kind == 'cooperative'),
                   key=lambda t: (t.marker_id if t.marker_id is not None else 9999, t.target_id))
    aliases_by_tid: dict[str, list[str]] = {t.target_id: [] for t in targets}

    for idx, t in enumerate(normals, 1):
        label = f'S{idx}'
        aliases_by_tid[t.target_id].append(label)
        for key in (label, label.lower(), f'single_{idx}', f'normal_{idx}'):
            alias_map[key] = t.target_id
    for idx, t in enumerate(coops, 1):
        label = f'C{idx}'
        aliases_by_tid[t.target_id].append(label)
        for key in (label, label.lower(), f'coop_{idx}', f'cooperative_{idx}'):
            alias_map[key] = t.target_id
    for t in targets:
        alias_map[t.target_id] = t.target_id
        alias_map[t.target_id.lower()] = t.target_id
        if t.marker_id is not None:
            for key in (str(t.marker_id), f'marker_{t.marker_id}', f'target_{t.marker_id}',
                        f'id_{t.marker_id}', f'aruco_{t.marker_id}'):
                alias_map[key] = t.target_id
                alias_map[key.upper()] = t.target_id

    summaries = [
        dict(
            target_id=t.target_id,
            marker_id=t.marker_id,
            aliases=aliases_by_tid[t.target_id],
            kind=t.kind,
            required_robots=t.required_robots,
            x_m=round(float(t.x_m), 4),
            y_m=round(float(t.y_m), 4),
        )
        for t in targets
    ]
    return alias_map, summaries


class Mission:
    """One running team. Validate replacements before interrupting the old motion."""
    def __init__(self, planner, retained):
        self.planner = planner
        self.retained = retained
        self.locations = {t.target_id: (t.x_m, t.y_m) for t in planner.targets}
        self.normals = {}
        self.completed = set()
        self.active = None
        self.instructions, self.outputs, self.updates = [], [], []
        self.seen = {}

    def prepare(self, event_id, english, interpreter: Interpreter, states, now):
        if self.seen.get(event_id) == english:
            return None
        record = dict(event_id=event_id, time_s=now)
        self.instructions.append(dict(record, english=english))
        try:
            if event_id in self.seen or not isinstance(english, str) or not english.strip():
                raise ValueError('Conflicting event ID or empty instruction')
            self.seen[event_id] = english
            snapshot = dict(stage2=self.retained, locations=self.locations, active=self.active,
                            completed=sorted(self.completed), robots=list(map(asdict, states)))
            output = interpreter.interpret(english, deepcopy(snapshot))
            json.dumps(output, allow_nan=False)
            live_llm = bool(getattr(interpreter, 'is_live_llm', False))
            out_row = dict(record, output=output, interpreter=type(interpreter).__name__,
                           llm_inference=live_llm)
            if getattr(interpreter, 'last_meta', None):
                out_row['meta'] = interpreter.last_meta
            self.outputs.append(out_row)
            change = self.resolve(output)
            plan = self.allocate(change, states, now)
            return dict(record, **change), plan
        except Exception as error:
            self.updates.append(dict(record, status='rejected', reason=str(error)))
            return None

    def resolve(self, out):
        allowed = {'op', 'task', 'map_xy', 'relative_to', 'offset_m', 'target', 'count', 'robots', 'after', 'waypoints'}
        if not isinstance(out, dict) or set(out) - allowed:
            raise ValueError('Unsupported instruction fields')
        task = out['task']
        if not isinstance(task, str) or not task.startswith('s3-') or task in self.completed:
            raise ValueError('Expected a new Stage 3 ID')
        old = self.active
        if old is None:
            if out['op'] != 'create' or task in self.locations:
                raise ValueError('No matching active task')
        elif old['task'] != task or out['op'] not in ('update', 'reassign'):
            raise ValueError('Task order conflict')
        if 'after' in out and out['after'] not in self.completed:
            raise ValueError('Unfinished predecessor')
        location = set(out) & {'map_xy', 'relative_to', 'offset_m', 'target'}
        if location == {'map_xy'}:
            xy = point(out['map_xy'])
            marker = None
        elif location == {'relative_to', 'offset_m'}:
            xy = [a + b for a, b in zip(self.locations[out['relative_to']], point(out['offset_m']))]
            marker = None
        elif location == {'target'}:
            xy = list(self.locations[out['target']])
            marker = next((t.marker_id for t in self.planner.targets if t.target_id == out['target']), None)
        elif not location and old:
            xy, marker = old['xy'], old['marker']
        else:
            raise ValueError('Ambiguous or missing location')
        count = out.get('count', old and old['count'])
        if type(count) is not int or count not in (1, 2):
            raise ValueError('Local hold rules support one or two robots')
        if out['op'] == 'reassign' and (location or count != old['count'] or not out.get('robots')):
            raise ValueError('Invalid reassignment')
        robots = out.get('robots', old['robots'] if old else [])
        if not isinstance(robots, list) or len(set(robots)) != len(robots) or len(robots) > count:
            raise ValueError('Conflicting robot selection')
        cell = self.planner.cell(xy)
        if marker is None and (cell is None or self.planner.grid[cell] != 0):
            raise ValueError('Unknown or obstructed virtual position')
        waypoints = [point(w) for w in out.get('waypoints', old.get('waypoints', []) if old else [])]
        for wp in waypoints:
            wcell = self.planner.cell(wp)
            if wcell is None or self.planner.grid[wcell] != 0:
                raise ValueError('Unknown or obstructed waypoint')
        return dict(task=task, version=old['version'] + 1 if old else 1, xy=xy,
                    marker=marker, count=count, robots=robots, waypoints=waypoints)

    def allocate(self, change, states, now):
        target = RescueRequest(change['task'], *change['xy'], change['count'], change['marker'])
        required = set(change['robots'])
        moving = self.active['assigned'] if self.active else []
        # Predict only the team's own availability after confirmed cancellation.
        candidates = [replace(s, status='idle') if s.robot_id in moving and s.usable(now, .6)
                      else s for s in states]
        if not required <= {s.robot_id for s in candidates if s.status == 'idle' and s.usable(now, .6)}:
            raise ValueError('Requested robot unavailable')
        planner = copy(self.planner)
        planner.targets = [target]
        planner.slots = {target.target_id: planner.parking(target, self.normals.get(target.marker_id, (1., 0.)))}
        for plan in planner.plans(candidates, now, required=required):
            return plan
        raise ValueError('No reachable parking team')

    def activate(self, change, plan, states, now):
        if self.active is not None or any(states[i].status != 'idle' or not states[i].usable(now, .6)
                                          for i in plan.robots):
            raise ValueError('Stop acknowledgement required')
        assignment = f"{change['task']}-v{change['version']}"
        self.active = dict(change, assignment=assignment, assigned=[states[i].robot_id for i in plan.robots])
        self.locations[change['task']] = change['xy']
        self.updates.append(dict(self.active, status='assigned', assigned_s=now,
                                 slots=list(map(asdict, plan.slots))))
        return assignment

    def finish(self, assignment, status, now):
        if not self.active or self.active['assignment'] != assignment:
            return False
        if status == 'completed':
            self.completed.add(self.active['task'])
        self.updates.append(dict(self.active, status=status, ended_s=now))
        self.active = None
        return True

    def export(self, directory):
        any_live = any(o.get('llm_inference') for o in self.outputs)
        for name, rows in [('instructions', self.instructions), ('llm_outputs', self.outputs),
                           ('task_updates', self.updates)]:
            (directory / (name + '.json')).write_text(json.dumps(
                dict(test_only=not any_live, llm_inference=any_live, records=rows), indent=2) + '\n')


def _leading_robot_pair(english: str | None) -> set[str]:
    """Recognize a bare pair only when it is the subject of a rescue command."""
    match = re.match(r'^\s*(\d+)\s*(?:&|and)\s*(\d+)\s+(?:go|rescue|perform|navigate)\b',
                     english or '', re.I)
    if not match:
        return set()
    pair = {f'robot_{int(n)}' for n in match.groups()}
    if len(pair) != 2:
        raise ValueError('A cooperative rescue requires two distinct robots.')
    return pair


def _mentioned_robots(english: str | None) -> set[str]:
    groups = re.findall(r'\brobots?[\s_#-]*(\d+\b(?:\s*(?:&|and|,\s*(?:and)?)\s*\d+\b)*)', english or '', re.I)
    return _leading_robot_pair(english) | {
        f'robot_{int(n)}' for group in groups for n in re.findall(r'\d+', group)
    }


def validate_references(english, markers):
    robots = _mentioned_robots(english)
    if robots - set(ALL_ROBOT_IDS):
        raise ValueError('Unknown robot. Choose robots 1 to 4.')
    ids = {int(n) for n in re.findall(r'\b(?:marker|target|(?<!robot )id)[\s_#-]*(\d+)\b', english or '', re.I)}
    unknown = ids - set(markers)
    if unknown:
        raise ValueError(f'Unknown marker {min(unknown)}. Available IDs: {sorted(markers)}.')
    return ids


class DynamicStage3Engine:
    """Multi-task, composite-instruction, waypoint & availability-aware Stage 3 Edge planner."""
    def __init__(self, planner, retained: dict, *, normals: dict | None = None,
                 hold_tolerances: dict | None = None, center_offset_x: float = 0.0,
                 headway_s: float = 8.0, max_attempts: int = 3):
        self.planner = planner
        self.retained = deepcopy(retained or {})
        self.normals = dict(normals or {})
        self.hold_tolerances = dict(hold_tolerances or dict(max_age=.25, max_gap=.25, linear=.02, angular=.03))
        self.center_offset_x = float(center_offset_x)
        self.headway_s = float(headway_s)
        self.max_attempts = int(max_attempts)

        self.alias_map, self.target_summaries = build_target_aliases(planner.targets)
        self.target_by_id = {t.target_id: t for t in planner.targets}
        self.locations: dict[str, tuple[float, float]] = {
            t.target_id: (float(t.x_m), float(t.y_m)) for t in planner.targets
        }

        free_y, free_x = np.where(planner.grid == 0)
        if len(free_x):
            xs = planner.origin[0] + (free_x + 0.5) * planner.res
            ys = planner.origin[1] + (free_y + 0.5) * planner.res
            self.map_bounds_m = dict(
                min_x=round(float(xs.min()), 3), max_x=round(float(xs.max()), 3),
                min_y=round(float(ys.min()), 3), max_y=round(float(ys.max()), 3),
            )
        else:
            self.map_bounds_m = {}

        self.disabled_robots: set[str] = set()
        self.tasks: dict[str, dict] = {}
        self.task_order: list[str] = []
        self.active_runs: dict[str, dict] = {}
        self.excluded_teams: dict[str, set[tuple[int, ...]]] = {}
        self.attempts: dict[str, int] = {}

        self.instructions: list[dict] = []
        self.outputs: list[dict] = []
        self.updates: list[dict] = []
        self.completed_records: list[dict] = []
        self.seen_events: dict[str, str] = {}
        self._auto_id_seq = 0

    def _next_task_id(self, existing_keys: set[str]) -> str:
        while True:
            self._auto_id_seq += 1
            cand = f's3-{self._auto_id_seq}'
            if cand not in existing_keys and cand not in self.locations:
                return cand

    def resolve_target_ref(self, ref: str, extra_locations: dict[str, tuple[float, float]] | None = None) -> tuple[str, list[float], int | None, int | None]:
        """Return (canonical_id, [x, y], marker_id_or_None, default_count_or_None)."""
        if not isinstance(ref, str) or not ref.strip():
            raise ValueError('Target reference must be a non-empty string')
        key = ref.strip()
        canonical = self.alias_map.get(key) or self.alias_map.get(key.lower()) or self.alias_map.get(key.upper())
        if canonical and canonical in self.target_by_id:
            t = self.target_by_id[canonical]
            return canonical, [float(t.x_m), float(t.y_m)], t.marker_id, t.required_robots
        locs = dict(self.locations)
        if extra_locations:
            locs.update(extra_locations)
        if key in locs:
            xy = locs[key]
            return key, [float(xy[0]), float(xy[1])], None, None
        raise ValueError(f'Unknown target reference: {ref!r}')

    def snapshot(self, states) -> dict:
        busy = {r for run in self.active_runs.values() for r in run['assigned']}
        robots_summary = []
        for s in states:
            avail = (
                s.robot_id not in self.disabled_robots
                and s.status not in ('fault', 'offline', 'unlocalized')
                and s.localized
            )
            robots_summary.append(dict(
                robot_id=s.robot_id,
                status=s.status,
                available=avail,
                currently_busy=s.robot_id in busy,
                x_m=round(float(s.x_m), 4) if s.x_m is not None else None,
                y_m=round(float(s.y_m), 4) if s.y_m is not None else None,
                yaw_rad=round(float(s.yaw_rad), 4) if s.yaw_rad is not None else None,
                task_id=s.task_id,
            ))
        stage3_tasks = []
        for tid in self.task_order:
            t = self.tasks[tid]
            run = self.active_runs.get(tid)
            stage3_tasks.append(dict(
                task=tid,
                version=t['version'],
                status=t['status'],
                xy=[round(t['xy'][0], 4), round(t['xy'][1], 4)],
                marker=t['marker'],
                count=t['count'],
                requested_robots=t['robots'],
                assigned_robots=run['assigned'] if run else [],
                waypoints=t['waypoints'],
                after=t['after'],
            ))
        return dict(
            map_bounds_m=self.map_bounds_m,
            targets=self.target_summaries,
            robots=robots_summary,
            unavailable_robots=sorted(self.disabled_robots),
            stage2_completed_rescues=self.retained.get('rescues', []),
            stage3_tasks=stage3_tasks,
        )

    def _validate_waypoint(self, wp) -> list[float]:
        xy = point(wp)
        cell = self.planner.cell(xy)
        if cell is None or self.planner.grid[cell] != 0:
            raise ValueError(f'Waypoint {xy} lies outside free map space')
        # Snap waypoint slightly into planner-clear region if right next to wall inflation
        if not self.planner.free[cell]:
            fy, fx = np.where(self.planner.free)
            if not len(fx):
                raise ValueError(f'No navigable free space near waypoint {xy}')
            cxs = self.planner.origin[0] + (fx + 0.5) * self.planner.res
            cys = self.planner.origin[1] + (fy + 0.5) * self.planner.res
            d2 = (cxs - xy[0]) ** 2 + (cys - xy[1]) ** 2
            idx = int(np.argmin(d2))
            if float(d2[idx]) > 0.22 ** 2:
                raise ValueError(f'Waypoint {xy} is obstructed / too narrow for robot clearance')
            return [float(cxs[idx]), float(cys[idx])]
        return xy

    def _parse_and_validate_ops(self, output: dict, states, *, english: str | None = None) -> list[dict]:
        if not isinstance(output, dict):
            raise ValueError('LLM output must be a JSON object')
        raw_ops = output.get('ops') if 'ops' in output else [output]
        if not isinstance(raw_ops, list) or not raw_ops:
            raise ValueError('Expected at least one Stage 3 operation')

        ids = validate_references(english, [t.marker_id for t in self.target_by_id.values()])
        mentioned = _mentioned_robots(english)
        named_pair = _leading_robot_pair(english)
        if named_pair and (len(raw_ops) != 1 or not isinstance(raw_ops[0], dict)
                           or raw_ops[0].get('op') != 'create'):
            raise ValueError('Expected one rescue task for the named pair.')
        sim_disabled = set(self.disabled_robots)
        sim_tasks = deepcopy(self.tasks)
        sim_locations = dict(self.locations)
        faulted = {s.robot_id for s in states if s.status in ('fault', 'offline', 'unlocalized')}
        resolved_ops = []

        for raw_item in raw_ops:
            if not isinstance(raw_item, dict) or 'op' not in raw_item:
                raise ValueError('Each operation must be an object with an "op" field')
            # Strip null / empty-string optional fields frequently emitted by structured LLMs
            raw = {k: v for k, v in raw_item.items() if v is not None and v != ''}
            if 'wait_for' in raw:
                wf = raw.pop('wait_for')
                raw.setdefault('after', wf)
            if 'relative_to' in raw and 'offset_m' in raw and raw.get('target') == raw.get('relative_to'):
                raw.pop('target', None)
            if 'map_xy' in raw and raw.get('target') == raw.get('task'):
                raw.pop('target', None)
            op = raw['op']
            if op == 'set_availability':
                allowed = {'op', 'unavailable_robots', 'available_robots'}
                if set(raw) - allowed:
                    raise ValueError(f'Unsupported fields in set_availability: {set(raw) - allowed}')
                unavail = list(raw.get('unavailable_robots') or [])
                avail = list(raw.get('available_robots') or [])
                for r in unavail + avail:
                    if r not in ALL_ROBOT_IDS:
                        raise ValueError(f'Unknown robot_id: {r!r}')
                if set(unavail) & set(avail):
                    raise ValueError('Robot cannot be both available and unavailable')
                sim_disabled.update(unavail)
                sim_disabled.difference_update(avail)
                resolved_ops.append(dict(op='set_availability',
                                         unavailable_robots=unavail,
                                         available_robots=avail))
                continue

            if op == 'cancel':
                allowed = {'op', 'task'}
                if set(raw) - allowed:
                    raise ValueError(f'Unsupported fields in cancel: {set(raw) - allowed}')
                tid = raw.get('task')
                live_ids = [k for k, v in sim_tasks.items() if v['status'] in ('queued', 'active', 'cancelling')]
                if tid is None and len(live_ids) == 1:
                    tid = live_ids[0]
                if not isinstance(tid, str) or tid not in sim_tasks or sim_tasks[tid]['status'] in ('completed', 'cancelled'):
                    raise ValueError(f'Cannot cancel unknown or finished task: {tid!r}')
                sim_tasks[tid]['status'] = 'cancelled'
                resolved_ops.append(dict(op='cancel', task=tid))
                continue

            if op not in ('create', 'update', 'reassign'):
                raise ValueError(f'Unsupported Stage 3 operation: {op!r}')

            allowed = {
                'op', 'task', 'map_xy', 'relative_to', 'offset_m', 'target',
                'count', 'robots', 'exclude_robots', 'waypoints', 'after',
            }
            if set(raw) - allowed:
                raise ValueError(f'Unsupported instruction fields: {set(raw) - allowed}')

            tid = raw.get('task')
            if op == 'create':
                if tid is None:
                    tid = self._next_task_id(set(sim_tasks))
                if not isinstance(tid, str) or not tid.startswith('s3-'):
                    raise ValueError(f'Stage 3 task ID must start with "s3-": {tid!r}')
                if tid in sim_tasks or tid in self.target_by_id:
                    raise ValueError(f'Duplicate Stage 3 task ID: {tid!r}')
                old = None
            else:
                live_ids = [k for k, v in sim_tasks.items() if v['status'] in ('queued', 'active', 'cancelling')]
                if tid is None and len(live_ids) == 1:
                    tid = live_ids[0]
                if not isinstance(tid, str) or tid not in sim_tasks:
                    raise ValueError(f'No existing Stage 3 task matching {tid!r}')
                old = sim_tasks[tid]
                if old['status'] in ('completed', 'cancelled'):
                    raise ValueError(f'Cannot modify finished Stage 3 task {tid!r}')

            loc_fields = set(raw) & {'map_xy', 'relative_to', 'offset_m', 'target'}
            default_count = None
            if loc_fields == {'map_xy'}:
                xy = point(raw['map_xy'])
                marker = None
            elif loc_fields == {'relative_to', 'offset_m'}:
                _, ref_xy, _, _ = self.resolve_target_ref(raw['relative_to'], sim_locations)
                off = point(raw['offset_m'])
                xy = [ref_xy[0] + off[0], ref_xy[1] + off[1]]
                marker = None
            elif loc_fields == {'target'}:
                _, xy, marker, default_count = self.resolve_target_ref(raw['target'], sim_locations)
            elif not loc_fields and old is not None:
                xy, marker = list(old['xy']), old['marker']
            else:
                raise ValueError(f'Ambiguous or missing location fields: {sorted(loc_fields)}')

            if len(raw_ops) == 1 and ids and loc_fields == {'target'} and marker not in ids:
                raise ValueError('Interpreted target differs from the requested marker.')
            cell = self.planner.cell(xy)
            if marker is None and (cell is None or self.planner.grid[cell] != 0):
                raise ValueError(f'Virtual target position {xy} is outside free map space')

            robots_in = raw.get('robots')
            exclude_in = list(raw.get('exclude_robots') or (old['exclude_robots'] if old else []))
            for r in exclude_in:
                if r not in ALL_ROBOT_IDS:
                    raise ValueError(f'Unknown robot_id in exclude_robots: {r!r}')

            if 'count' in raw and raw['count'] is not None:
                count = raw['count']
            elif old is not None:
                count = old['count']
            elif default_count is not None:
                count = default_count
            elif isinstance(robots_in, list) and len(robots_in) == 2:
                count = 2
            else:
                count = 1
            if type(count) is not int or count not in (1, 2):
                raise ValueError(f'Rescue count must be 1 or 2, got {count!r}')

            if op == 'reassign':
                if loc_fields or ('count' in raw and raw['count'] != old['count']):
                    raise ValueError('reassign cannot alter target location or count (use update)')
                if robots_in is None:
                    robots = []
                else:
                    robots = list(robots_in)
                if not robots:
                    prev_assigned = (self.active_runs[tid]['assigned']
                                     if tid in self.active_runs else old['robots'])
                    exclude_in = sorted(set(exclude_in) | set(prev_assigned))
            else:
                if robots_in is not None:
                    robots = list(robots_in)
                    # Per Rulebook §4.2, unless the English instruction explicitly names
                    # specific robot(s) for a new task, auto-select using map & fleet state.
                    if op == 'create' and english is not None:
                        robots = [r for r in robots if r in mentioned and r not in sim_disabled]
                elif old is not None:
                    # Keep previously requested robots that are still available if count >= len
                    kept = [r for r in old['robots'] if r not in sim_disabled and r not in exclude_in]
                    robots = kept[:count]
                else:
                    robots = []

            if named_pair:
                if count != 2 or set(robots) != named_pair:
                    raise ValueError('The rescue must use both robots named in the instruction.')
            if (not isinstance(robots, list) or len(set(robots)) != len(robots)
                    or len(robots) > count or any(r not in ALL_ROBOT_IDS for r in robots)):
                raise ValueError(f'Invalid robot list {robots!r} for count={count}')
            if set(robots) & (sim_disabled | faulted | set(exclude_in)):
                bad = sorted(set(robots) & (sim_disabled | faulted | set(exclude_in)))
                raise ValueError(f'Requested robot(s) unavailable or faulted: {bad}')

            avail_pool = [r for r in ALL_ROBOT_IDS if r not in sim_disabled and r not in faulted and r not in exclude_in]
            if len(avail_pool) < count:
                raise ValueError(f'Only {len(avail_pool)} robot(s) available, need {count}')

            after = raw.get('after', old['after'] if old else None)
            if after is not None:
                valid_preds = sorted(set(sim_tasks.keys()) - {tid})
                if not isinstance(after, str) or after == tid or after not in sim_tasks:
                    raise ValueError(
                        f'Invalid wait_for/after={after!r} on task {tid!r}: wait_for must be an existing '
                        f'earlier task ID in {valid_preds}. Put wait_for ONLY on the later task, never on the earlier task!'
                    )

            if 'waypoints' in raw and raw['waypoints'] is not None:
                if not isinstance(raw['waypoints'], list):
                    raise ValueError('waypoints must be a list of [x, y] pairs')
                waypoints = [self._validate_waypoint(w) for w in raw['waypoints']]
            elif old is not None:
                waypoints = deepcopy(old['waypoints'])
            else:
                waypoints = []

            # Verify at least one geometric parking combination exists on the map
            req_target = RescueRequest(tid, xy[0], xy[1], count, marker)
            test_slots = self.planner.parking(req_target, self.normals.get(marker, (1., 0.)))
            if not test_slots:
                raise ValueError(f'No collision-free parking slot exists near {xy}')

            spec = dict(
                op=op,
                task=tid,
                xy=xy,
                marker=marker,
                count=count,
                robots=robots,
                exclude_robots=sorted(set(exclude_in)),
                waypoints=waypoints,
                after=after,
            )
            sim_tasks[tid] = dict(spec, version=(old['version'] + 1 if old else 1), status='queued')
            sim_locations[tid] = (xy[0], xy[1])
            resolved_ops.append(spec)

        return resolved_ops

    def submit_instruction(self, english: str, interpreter: Interpreter, states, now_s: float,
                           *, event_id: str | None = None, state_lock=None, now_fn=None,
                           still_active=None) -> dict:
        def _lock_enter():
            if state_lock is not None:
                state_lock.acquire()

        def _lock_exit():
            if state_lock is not None:
                state_lock.release()

        _lock_enter()
        try:
            if event_id is None:
                event_id = f'inst-{len(self.instructions) + 1}'
            if self.seen_events.get(event_id) == english:
                return dict(status='duplicate', event_id=event_id)
            record = dict(event_id=event_id, time_s=round(float(now_s), 4))
            self.instructions.append(dict(record, english=english))
            if event_id in self.seen_events or not isinstance(english, str) or not english.strip():
                err_msg = 'Conflicting event_id or empty instruction'
                self.updates.append(dict(record, status='rejected', reason=err_msg))
                return dict(status='rejected', event_id=event_id, reason=err_msg)
            self.seen_events[event_id] = english
            snap = self.snapshot(states)
        finally:
            _lock_exit()

        prev_validator = getattr(interpreter, 'validator', None)
        try:
            if hasattr(interpreter, 'validator'):
                def _threadsafe_validate(parsed):
                    _lock_enter()
                    try:
                        return self._parse_and_validate_ops(parsed, states, english=english)
                    finally:
                        _lock_exit()
                interpreter.validator = _threadsafe_validate
            # Run LLM HTTP inference WITHOUT holding state_lock so 20 Hz /stage3/step never stalls!
            output = interpreter.interpret(english, snap)
            json.dumps(output, allow_nan=False)
            live_llm = bool(getattr(interpreter, 'is_live_llm', False))

            _lock_enter()
            try:
                if still_active is not None and not still_active():
                    return dict(status='rejected', event_id=event_id, reason='Stage already frozen')
                apply_now = float(now_fn()) if now_fn is not None else float(now_s)
                out_entry = dict(
                    event_id=event_id,
                    time_s=round(apply_now, 4),
                    output=output,
                    interpreter=type(interpreter).__name__,
                    llm_inference=live_llm,
                )
                if getattr(interpreter, 'last_meta', None):
                    out_entry['meta'] = interpreter.last_meta
                self.outputs.append(out_entry)
                ops = self._parse_and_validate_ops(output, states, english=english)
                applied = self._apply_ops(ops, apply_now, event_id)
                return dict(status='accepted', event_id=event_id, applied=applied, output=output)
            finally:
                _lock_exit()
        except Exception as err:
            _lock_enter()
            try:
                err_now = float(now_fn()) if now_fn is not None else float(now_s)
                self.updates.append(dict(event_id=event_id, time_s=round(err_now, 4),
                                         status='rejected', reason=str(err)))
                return dict(status='rejected', event_id=event_id, reason=str(err))
            finally:
                _lock_exit()
        finally:
            if hasattr(interpreter, 'validator'):
                interpreter.validator = prev_validator

    def _apply_ops(self, ops: list[dict], now_s: float, event_id: str) -> list[dict]:
        explicitly_touched = {o['task'] for o in ops if o['op'] in ('update', 'reassign', 'cancel')}
        applied_summary = []

        for op_spec in ops:
            kind = op_spec['op']
            if kind == 'set_availability':
                newly_unavail = set(op_spec['unavailable_robots']) - self.disabled_robots
                self.disabled_robots.update(op_spec['unavailable_robots'])
                self.disabled_robots.difference_update(op_spec['available_robots'])
                upd = dict(
                    event_id=event_id,
                    time_s=now_s,
                    status='availability_updated',
                    unavailable_robots=sorted(self.disabled_robots),
                )
                self.updates.append(upd)
                applied_summary.append(upd)
                # Auto-reallocate any active/queued task using newly disabled robots
                if newly_unavail:
                    for tid, task in list(self.tasks.items()):
                        if tid in explicitly_touched or task['status'] not in ('queued', 'active'):
                            continue
                        run = self.active_runs.get(tid)
                        using = set(run['assigned'] if run else task['robots'])
                        if using & newly_unavail:
                            new_robots = [r for r in task['robots'] if r not in self.disabled_robots]
                            new_excl = sorted(set(task['exclude_robots']) | newly_unavail)
                            replacement = dict(task, robots=new_robots, exclude_robots=new_excl, time_s=now_s)
                            self._schedule_or_replace(tid, replacement, now_s, event_id)
                continue

            tid = op_spec['task']
            if kind == 'cancel':
                task = self.tasks[tid]
                if tid in self.active_runs:
                    run = self.active_runs[tid]
                    task['status'] = 'cancelling'
                    run['cancelling'] = True
                    run['cancel_requested_s'] = now_s
                    run['stationary_since_s'] = None
                    run['pending_spec'] = None
                    applied_summary.append(dict(task=tid, action='cancelling', assignment=run['assignment']))
                else:
                    task['status'] = 'cancelled'
                    upd = dict(event_id=event_id, task=tid, version=task['version'],
                               status='cancelled', time_s=now_s, ended_s=now_s)
                    self.updates.append(upd)
                    applied_summary.append(upd)
                continue

            if kind == 'create':
                spec = dict(
                    task=tid,
                    version=1,
                    xy=op_spec['xy'],
                    marker=op_spec['marker'],
                    count=op_spec['count'],
                    robots=op_spec['robots'],
                    exclude_robots=op_spec['exclude_robots'],
                    waypoints=op_spec['waypoints'],
                    after=op_spec['after'],
                    status='queued',
                    created_s=now_s,
                    time_s=now_s,
                    event_id=event_id,
                )
                self.tasks[tid] = spec
                self.task_order.append(tid)
                self.locations[tid] = (spec['xy'][0], spec['xy'][1])
                self.excluded_teams.setdefault(tid, set())
                self.attempts.setdefault(tid, 0)
                upd = dict(
                    event_id=event_id, task=tid, version=1, status='queued', time_s=now_s,
                    xy=spec['xy'], marker=spec['marker'], count=spec['count'],
                    robots=spec['robots'], waypoints=spec['waypoints'], after=spec['after'],
                )
                self.updates.append(upd)
                applied_summary.append(upd)
                continue

            # update or reassign
            old = self.tasks[tid]
            next_spec = dict(
                old,
                xy=op_spec['xy'],
                marker=op_spec['marker'],
                count=op_spec['count'],
                robots=op_spec['robots'],
                exclude_robots=op_spec['exclude_robots'],
                waypoints=op_spec['waypoints'],
                after=op_spec['after'],
                time_s=now_s,
                event_id=event_id,
            )
            self.locations[tid] = (next_spec['xy'][0], next_spec['xy'][1])
            info = self._schedule_or_replace(tid, next_spec, now_s, event_id)
            applied_summary.append(info)

        return applied_summary

    def _schedule_or_replace(self, tid: str, next_spec: dict, now_s: float, event_id: str) -> dict:
        if tid in self.active_runs:
            run = self.active_runs[tid]
            if not run.get('cancelling'):
                run['cancelling'] = True
                run['cancel_requested_s'] = now_s
                run['stationary_since_s'] = None
            next_version = run['version'] + 1
            pending = dict(next_spec, version=next_version, status='queued', time_s=now_s)
            run['pending_spec'] = pending
            self.tasks[tid]['status'] = 'cancelling'
            return dict(event_id=event_id, task=tid, status='cancelling_for_update',
                        old_assignment=run['assignment'], next_version=next_version, time_s=now_s)
        # Task is still queued and has never been dispatched yet: update queued spec in-place
        updated = dict(next_spec, status='queued')
        self.tasks[tid] = updated
        self.excluded_teams[tid] = set()
        upd = dict(
            event_id=event_id, task=tid, version=updated['version'], status='queued_updated',
            time_s=now_s, xy=updated['xy'], count=updated['count'],
            robots=updated['robots'], waypoints=updated['waypoints'], after=updated['after'],
        )
        self.updates.append(upd)
        return upd

    def _allocate_task(self, task: dict, states, now_s: float, busy_robots: set[str]):
        req = RescueRequest(task['task'], task['xy'][0], task['xy'][1], task['count'], task['marker'])
        eligible = tuple(
            s.robot_id for s in states
            if s.robot_id not in self.disabled_robots
            and s.robot_id not in busy_robots
            and s.robot_id not in task['exclude_robots']
            and s.status == 'idle'
            and s.usable(now_s, .6)
        )
        required = set(task['robots'])
        if not required <= set(eligible) or len(eligible) < task['count']:
            return None
        planner = copy(self.planner)
        planner.targets = [req]
        planner.slots = {req.target_id: planner.parking(req, self.normals.get(req.marker_id, (1., 0.)))}
        excluded = {(req.marker_id, team) for team in self.excluded_teams.get(task['task'], set())}
        plans = planner.plans(states, now_s, excluded=excluded, required=required, eligible=eligible)
        if not plans and excluded:
            self.excluded_teams[task['task']].clear()
            plans = planner.plans(states, now_s, required=required, eligible=eligible)
        return plans[0] if plans else None

    def step(self, now_s: float, states: list, events: list[dict] = ()) -> dict:
        now_s = float(now_s)
        by_id = {s.robot_id: s for s in states}

        # 1. Process incoming execution events from robot/sim clients
        for ev in events or ():
            aid = ev.get('assignment_id')
            etype = ev.get('event')
            rid = ev.get('robot_id')
            run = next((r for r in self.active_runs.values() if r['assignment'] == aid), None)
            if run is None or run.get('cancelling'):
                continue
            tid = run['task']
            if etype == 'waypoint_reached' and rid:
                idx = int(ev.get('waypoint_index', 0))
                run['waypoint_progress'][rid] = max(run['waypoint_progress'].get(rid, 0), idx + 1)
                self.updates.append(dict(
                    task=tid, assignment=aid, robot_id=rid,
                    status='waypoint_reached', waypoint_index=idx, time_s=now_s,
                ))
            elif etype == 'arrived' and rid:
                run['arrived_robots'].add(rid)
                run['waypoint_progress'][rid] = len(run['waypoints'])
            elif etype == 'nav_failed':
                self.attempts[tid] = self.attempts.get(tid, 0) + 1
                self.excluded_teams.setdefault(tid, set()).add(tuple(run['plan'].robots))
                if self.attempts[tid] < self.max_attempts:
                    # Cleanly stop and retry with an alternate slot/team
                    run['cancelling'] = True
                    run['cancel_requested_s'] = now_s
                    run['stationary_since_s'] = None
                    retry_spec = dict(self.tasks[tid], version=run['version'] + 1, status='queued', time_s=now_s)
                    run['pending_spec'] = retry_spec
                    self.tasks[tid]['status'] = 'cancelling'
                else:
                    self.updates.append(dict(
                        task=tid, version=run['version'], assignment=aid,
                        assigned=run['assigned'], status='failed',
                        time_s=run['time_s'], assigned_s=run['assigned_s'], ended_s=now_s,
                    ))
                    self.tasks[tid]['status'] = 'failed'
                    del self.active_runs[tid]

        # 2. Check cancelling tasks for confirmed physical stop (>= 0.45 s fresh stationary odom)
        for tid, run in list(self.active_runs.items()):
            if not run.get('cancelling'):
                continue
            cancel_t = run['cancel_requested_s']
            team_states = [by_id[r] for r in run['assigned'] if r in by_id]
            all_still = (
                len(team_states) == len(run['assigned'])
                and all(
                    s.status == 'idle'
                    and s.usable(now_s, .25)
                    and s.sample_s is not None
                    and s.sample_s > cancel_t
                    for s in team_states
                )
            )
            if not all_still:
                run['stationary_since_s'] = None
                continue
            if run['stationary_since_s'] is None:
                run['stationary_since_s'] = now_s
            min_sample = min(s.sample_s for s in team_states)
            if min_sample - run['stationary_since_s'] >= 0.45:
                self.updates.append(dict(
                    task=tid,
                    version=run['version'],
                    assignment=run['assignment'],
                    assigned=run['assigned'],
                    xy=run['xy'],
                    marker=run['marker'],
                    count=run['count'],
                    status='cancelled',
                    time_s=run['time_s'],
                    assigned_s=run['assigned_s'],
                    ended_s=now_s,
                ))
                pending = run.get('pending_spec')
                del self.active_runs[tid]
                if pending is not None:
                    self.tasks[tid] = pending
                else:
                    self.tasks[tid]['status'] = 'cancelled'

        # 3. Update SharedHold monitors on R1 for all active (non-cancelling) assignments
        for tid, run in list(self.active_runs.items()):
            if run.get('cancelling'):
                continue
            wps_needed = len(run['waypoints'])
            wps_done = all(run['waypoint_progress'].get(r, 0) >= wps_needed for r in run['assigned'])
            if not wps_done:
                continue
            team_states = [by_id[r] for r in run['assigned'] if r in by_id]
            done = run['hold'].update(now_s, run['assignment'], team_states)
            if done and run['hold'].since is not None and now_s - run['hold'].since >= DWELL + 0.35:
                rec = dict(
                    target_id=tid,
                    marker_id=run['marker'] if run['marker'] is not None else '',
                    kind='cooperative' if run['count'] == 2 else 'normal',
                    assignment_id=run['assignment'],
                    robots=','.join(run['assigned']),
                    since_s=round(float(run['hold'].since), 4),
                    completed_s=round(float(now_s), 4),
                )
                self.completed_records.append(rec)
                self.updates.append(dict(
                    task=tid,
                    version=run['version'],
                    assignment=run['assignment'],
                    assigned=run['assigned'],
                    xy=run['xy'],
                    marker=run['marker'],
                    count=run['count'],
                    waypoints=run['waypoints'],
                    status='completed',
                    time_s=run['time_s'],
                    assigned_s=run['assigned_s'],
                    since_s=rec['since_s'],
                    ended_s=now_s,
                ))
                self.tasks[tid]['status'] = 'completed'
                del self.active_runs[tid]

        # 4. Dispatch queued tasks whose ordering constraints (`after`) and robot availability are met
        busy_robots = {r for run in self.active_runs.values() for r in run['assigned']}
        any_holding_timer = any(
            not r.get('cancelling') and r['hold'].since is not None
            for r in self.active_runs.values()
        )
        dispatched = []
        for tid in ([] if any_holding_timer else self.task_order):
            task = self.tasks[tid]
            if task['status'] != 'queued':
                continue
            pred = task.get('after')
            if pred is not None and self.tasks.get(pred, {}).get('status') != 'completed':
                continue
            plan = self._allocate_task(task, states, now_s, busy_robots)
            if plan is None:
                continue
            assignment = f"{tid}-v{task['version']}"
            assigned_ids = [states[i].robot_id for i in plan.robots]
            req = plan.target
            hold = SharedHold(req, **self.hold_tolerances, center_offset_x=self.center_offset_x)
            slots_dicts = [dict(pose=list(s.pose), approach=list(s.approach)) for s in plan.slots]
            run = dict(
                task=tid,
                version=task['version'],
                assignment=assignment,
                plan=plan,
                assigned=assigned_ids,
                robot_indices=list(plan.robots),
                slots=slots_dicts,
                xy=list(task['xy']),
                marker=task['marker'],
                count=task['count'],
                waypoints=deepcopy(task['waypoints']),
                waypoint_progress={r: 0 for r in assigned_ids},
                arrived_robots=set(),
                time_s=task['time_s'],
                assigned_s=now_s,
                release_headway_s=self.headway_s if self.attempts.get(tid, 0) == 0 else math.inf,
                hold=hold,
                cancelling=False,
            )
            self.active_runs[tid] = run
            task['status'] = 'active'
            busy_robots.update(assigned_ids)
            self.updates.append(dict(
                task=tid,
                version=task['version'],
                assignment=assignment,
                assigned=assigned_ids,
                xy=run['xy'],
                marker=run['marker'],
                count=run['count'],
                robots=task['robots'],
                waypoints=run['waypoints'],
                after=task['after'],
                status='assigned',
                time_s=task['time_s'],
                assigned_s=now_s,
                slots=slots_dicts,
            ))
            dispatched.append(self._serialize_run(run))

        active_serialized = [self._serialize_run(r) for r in self.active_runs.values() if not r.get('cancelling')]
        cancelling_ids = [r['assignment'] for r in self.active_runs.values() if r.get('cancelling')]
        all_done = (
            bool(self.task_order)
            and not self.active_runs
            and all(self.tasks[t]['status'] in ('completed', 'cancelled', 'failed') for t in self.task_order)
        )
        return dict(
            now_s=now_s,
            dispatched=dispatched,
            active=active_serialized,
            cancel_assignments=cancelling_ids,
            completed=list(self.completed_records),
            all_tasks_terminal=all_done,
        )

    @staticmethod
    def _serialize_run(run: dict) -> dict:
        headway = run['release_headway_s']
        return dict(
            task=run['task'],
            version=run['version'],
            assignment_id=run['assignment'],
            target=dict(
                target_id=run['task'],
                marker_id=run['marker'],
                kind='cooperative' if run['count'] == 2 else 'normal',
                x_m=run['xy'][0],
                y_m=run['xy'][1],
                required_robots=run['count'],
            ),
            robots=run['assigned'],
            robot_indices=run['robot_indices'],
            slots=run['slots'],
            waypoints=run['waypoints'],
            # Same wire convention as Stage 2: wait for the lead robot to dock.
            release_headway_s=headway if math.isfinite(headway) else 1e9,
            assigned_s=run['assigned_s'],
        )

    def export(self, directory: Path, final_states: list) -> dict:
        directory = Path(directory).resolve()
        directory.mkdir(parents=True, exist_ok=True)
        any_live = any(o.get('llm_inference') for o in self.outputs)
        meta_wrap = lambda rows: dict(test_only=not any_live, llm_inference=any_live, records=rows)
        for name, rows in (
            ('instructions', self.instructions),
            ('llm_outputs', self.outputs),
            ('task_updates', self.updates),
        ):
            (directory / f'{name}.json').write_text(
                json.dumps(meta_wrap(rows), indent=2, allow_nan=False) + '\n',
                encoding='utf-8',
            )
        write_csv_atomic(
            directory / 'rescue_results.csv',
            ['target_id', 'marker_id', 'kind', 'assignment_id', 'robots', 'since_s', 'completed_s'],
            self.completed_records,
        )
        write_robots_csv(directory / 'robots.csv', final_states)
        return dict(
            directory=str(directory),
            test_only=not any_live,
            llm_inference=any_live,
            instruction_count=len(self.instructions),
            completed_count=len(self.completed_records),
            files=['instructions.json', 'llm_outputs.json', 'task_updates.json',
                   'rescue_results.csv', 'robots.csv'],
        )

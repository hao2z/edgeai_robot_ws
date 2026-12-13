"""Local Stage 3 instruction adapter. Test fixtures never count as LLM inference."""
from copy import copy, deepcopy
from dataclasses import asdict, dataclass, replace
import json
import math
from typing import Protocol


class Interpreter(Protocol):
    def interpret(self, english_text, mission_snapshot) -> dict: ...


class FixtureInterpreter:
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
    return xy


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
            self.outputs.append(dict(record, output=output, interpreter=type(interpreter).__name__))
            change = self.resolve(output)
            plan = self.allocate(change, states, now)
            return dict(record, **change), plan
        except Exception as error:
            self.updates.append(dict(record, status='rejected', reason=str(error)))
            return None

    def resolve(self, out):
        allowed = {'op','task','map_xy','relative_to','offset_m','target','count','robots','after'}
        if not isinstance(out, dict) or set(out)-allowed:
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
        location = set(out) & {'map_xy','relative_to','offset_m','target'}
        if location == {'map_xy'}:
            xy = point(out['map_xy'])
            marker = None
        elif location == {'relative_to','offset_m'}:
            xy = [a+b for a,b in zip(self.locations[out['relative_to']], point(out['offset_m']))]
            marker = None
        elif location == {'target'}:
            xy = self.locations[out['target']]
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
        return dict(task=task, version=old['version']+1 if old else 1, xy=xy,
                    marker=marker, count=count, robots=robots)

    def allocate(self, change, states, now):
        target = RescueRequest(change['task'], *change['xy'], change['count'], change['marker'])
        required = set(change['robots'])
        moving = self.active['assigned'] if self.active else []
        # Predict only the team's own availability after confirmed cancellation.
        candidates = [replace(s, status='idle') if s.robot_id in moving and s.usable(now,.6)
                      else s for s in states]
        if not required <= {s.robot_id for s in candidates if s.status == 'idle' and s.usable(now,.6)}:
            raise ValueError('Requested robot unavailable')
        planner = copy(self.planner)
        planner.targets = [target]
        planner.slots = {target.target_id: planner.parking(target, self.normals.get(target.marker_id, (1.,0.)))}
        for plan in planner.plans(candidates, now, required=required):
            return plan
        raise ValueError('No reachable parking team')

    def activate(self, change, plan, states, now):
        if self.active is not None or any(states[i].status != 'idle' or not states[i].usable(now,.6)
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
        for name, rows in [('instructions', self.instructions), ('llm_outputs', self.outputs),
                           ('task_updates', self.updates)]:
            (directory/(name+'.json')).write_text(json.dumps(
                dict(test_only=True, llm_inference=False, records=rows), indent=2)+'\n')

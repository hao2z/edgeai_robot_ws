"""Local competition interfaces. SI units, stage-relative seconds, chassis in map."""
from dataclasses import dataclass, replace
import math
import time


def _id(value):
    if not isinstance(value, str) or not value.strip() or value != value.strip():
        raise ValueError('Expected a nonempty ID')


def _number(*values):
    if not all(type(v) in (float, int) and math.isfinite(v) for v in values):
        raise ValueError('Expected finite numeric values')


def _seconds(value):
    _number(value)
    if value < 0:
        raise ValueError('Negative time')


class StageClock:
    """One start per stage. Inject ROS time for simulation, monotonic for hardware."""
    def __init__(self, budget=360., now=time.monotonic):
        _seconds(budget)
        if not budget:
            raise ValueError('Empty stage budget')
        self.budget, self.now, self.start = budget, now, None

    def begin(self, stamp=None):
        stamp = self.now() if stamp is None else stamp
        _seconds(stamp)
        if self.start is not None and self.start != stamp:
            raise ValueError('Stage already started')
        self.start = stamp

    def elapsed(self):
        if self.start is None:
            raise RuntimeError('Waiting for start')
        value = self.now() - self.start
        _seconds(value)
        return value


@dataclass(frozen=True)
class RobotState:
    robot_id: str
    source: str
    status: str = 'offline'
    sample_s: float | None = None
    localized: bool = False
    x_m: float | None = None
    y_m: float | None = None
    yaw_rad: float | None = None
    linear_mps: float | None = None
    angular_radps: float | None = None
    task_id: str | None = None
    frame_id: str = 'map'

    def __post_init__(self):
        _id(self.robot_id)
        _id(self.source)
        if self.task_id is not None:
            _id(self.task_id)
        if self.frame_id != 'map' or type(self.localized) is not bool or self.status not in (
                'offline', 'unlocalized', 'idle', 'executing', 'holding', 'fault'):
            raise ValueError('Invalid robot frame/status')
        if self.sample_s is not None:
            _seconds(self.sample_s)
        elif self.status != 'offline':
            raise ValueError('Missing sample time')
        if self.status in ('offline', 'unlocalized') and self.localized:
            raise ValueError('Unavailable localization')
        if self.status in ('idle', 'executing', 'holding'):
            if not self.localized:
                raise ValueError('Active robot requires localization')
            _number(self.linear_mps, self.angular_radps)
        if self.localized:
            _number(self.x_m, self.y_m, self.yaw_rad)
        elif any(v is not None for v in (self.x_m, self.y_m, self.yaw_rad)):
            raise ValueError('Unexpected pose without localization')
        for v in (self.linear_mps, self.angular_radps):
            if v is not None:
                _number(v)

    def usable(self, at, max_age):
        _seconds(at)
        _seconds(max_age)
        return (self.status in ('idle', 'executing', 'holding') and
                0 <= at - self.sample_s <= max_age)


class Fleet:
    def __init__(self, ids, max_age=1.):
        _seconds(max_age)
        self.max_age = max_age
        self.states = {name: RobotState(name, 'no_telemetry') for name in ids}
        if len(ids) != 4 or len(self.states) != 4:
            raise ValueError('Expected four distinct robots')

    def update(self, sample, at):
        _seconds(at)
        old = self.states.get(sample.robot_id)
        if old is None or sample.sample_s is None or sample.sample_s > at:
            raise ValueError('Unknown robot or invalid timestamp')
        if old.sample_s is None or sample.sample_s > old.sample_s:
            self.states[sample.robot_id] = sample

    def snapshot(self, at):
        _seconds(at)
        return [s if s.sample_s is None or 0 <= at-s.sample_s <= self.max_age
                else RobotState(s.robot_id, 'stale/'+s.source, sample_s=s.sample_s)
                for s in self.states.values()]


@dataclass(frozen=True)
class Target:
    target_id: str
    marker_id: int | None
    kind: str
    x_m: float
    y_m: float
    required_robots: int
    frame_id: str = 'map'

    def __post_init__(self):
        _id(self.target_id)
        _number(self.x_m, self.y_m)
        if self.marker_id is not None and (type(self.marker_id) is not int or self.marker_id < 0):
            raise ValueError('Invalid marker ID')
        if self.frame_id != 'map' or type(self.required_robots) is not int or not 1 <= self.required_robots <= 4:
            raise ValueError('Invalid target frame/count')
        if self.kind not in ('normal', 'cooperative', 'virtual') or (
                self.kind == 'virtual') != (self.marker_id is None):
            raise ValueError('Invalid target kind/marker')

    @classmethod
    def from_marker(cls, row):
        return cls(f"marker_{row['id']}", row['id'], row['type'], *row['position'][:2],
                   2 if row['type'] == 'cooperative' else 1, row['frame_id'])


@dataclass(frozen=True)
class Action:
    task_id: str
    stage: int
    target_id: str
    version: int
    assignment_id: str
    robot_id: str
    command: str
    time_s: float
    status: str = 'requested'
    goal_map: tuple | None = None

    def __post_init__(self):
        for value in (self.task_id, self.target_id, self.assignment_id, self.robot_id):
            _id(value)
        _seconds(self.time_s)
        if type(self.stage) is not int or self.stage not in (1, 2, 3) or type(self.version) is not int or self.version < 1:
            raise ValueError('Invalid stage/version')
        if self.command not in ('navigate', 'cancel', 'stop') or self.status not in (
                'requested', 'accepted', 'stopped', 'succeeded', 'failed'):
            raise ValueError('Unknown command/status')
        if self.command == 'navigate':
            if not isinstance(self.goal_map, (tuple, list)) or len(self.goal_map) != 3:
                raise ValueError('Expected map chassis goal x_m, y_m, yaw_rad')
            _number(*self.goal_map)
            object.__setattr__(self, 'goal_map', tuple(self.goal_map))
        elif self.goal_map is not None:
            raise ValueError('Unexpected navigation goal')

    @property
    def key(self):
        return self.stage, self.task_id, self.version, self.assignment_id, self.robot_id, self.command


class LocalExecutor:
    """In-process test double. Stop/cancel acknowledge synchronously."""
    def __init__(self, fleet):
        self.fleet, self.active, self.replies, self.versions = fleet, {}, {}, {}

    def send(self, request):
        if request.status != 'requested':
            raise ValueError('Expected request')
        key, robot = request.key, request.robot_id
        if key in self.replies:
            if self.replies[key].goal_map != request.goal_map:
                raise ValueError('Conflicting duplicate')
            return self.replies[key]
        owner = self.active.get(robot)
        version_key = (request.stage, request.task_id, robot)
        if robot not in self.fleet.states or request.version < self.versions.get(version_key, 0):
            raise ValueError('Unknown robot or stale assignment')
        if request.command == 'navigate':
            state = self.fleet.states[robot]
            if any(k[:-1] == key[:-1] and k[-1] in ('cancel', 'stop') for k in self.replies):
                raise ValueError('Assignment already stopped')
            if owner or state.status != 'idle' or not state.usable(request.time_s, self.fleet.max_age):
                raise ValueError('Robot busy or unavailable')
            self.active[robot] = request
            status = 'accepted'
        else:
            if owner and (owner.key[:-1] != key[:-1] or request.time_s < owner.time_s):
                raise ValueError('Wrong motion owner')
            if owner:
                self.replies[owner.key] = replace(owner, status='stopped', time_s=request.time_s)
                del self.active[robot]
            status = 'stopped'
        self.versions[version_key] = request.version
        self.replies[key] = replace(request, status=status)
        return self.replies[key]

    def receive(self, reply):
        owner = self.active.get(reply.robot_id)
        if (not owner or owner.key != reply.key or reply.time_s < owner.time_s
                or owner.goal_map != reply.goal_map or reply.status not in ('succeeded', 'failed', 'stopped')):
            return False
        self.replies[reply.key] = reply
        del self.active[reply.robot_id]
        return True

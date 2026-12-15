"""One local four-robot coordinator. Only frozen observations and live ROS estimates."""
import argparse
import csv
from dataclasses import asdict, fields
import json
import math
from pathlib import Path
import threading
import time

import rclpy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import LaserScan
from .fleet import fleet_scan
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty, Float64, String
import yaml

from .edge_io import PersistentEdgeClient, http_json, pack_stage1_bundle
from .midterm_rescue import Rescue
from .midterm_policy import footprint_clear
from .stage2_benchmark import load_assignments, validate_assignments
from .stage3 import FixtureInterpreter, Mission, RescueRequest
from .stage_contract import RobotState, StageClock, Target
from .stage2_policy import ParkingPlanner, Plan, RADIUS, SharedHold, Slot, DWELL, turn_exit, dock_entry_clear, departure_peer_clear, parking_exit, departure_pose
from .task2a_rescue import Task2ARescue, TaskBudgetExpired


def task_key(target):
    return target.target_id if isinstance(target, RescueRequest) else target.marker_id


def write_csv(path, columns, rows):
    with path.open('x', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)


class Stage2Rescue(Task2ARescue):
    label = 'stage2'

    def __init__(self, handover, config):
        super().__init__(handover, config, robot_count=4, allow_partial=True)
        self.planner = ParkingPlanner(self.bundle, config['global_planner_radius_m'])
        self.headway = float(config['cooperative_headway_s'])
        if not math.isfinite(self.headway) or self.headway < 0:
            raise ValueError('Invalid departure delay')
        self.clock = StageClock(config['task_timeout_sim_seconds'], self.now)
        self.allocations = []
        self.end_requested = False
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.start_pub = self.create_publisher(Float64, '/stage2/start', qos)
        self.halt_pub = self.create_publisher(Empty, '/stage2/halt', qos)
        self.create_subscription(Empty, '/stage2/end', self.request_end, 10)
        self.live_plan = self.live_packet = None
        if config.get('r1_assignment_topic'):
            self.create_subscription(String, config['r1_assignment_topic'],
                                     self.receive_coordinator_plan, qos)

    def receive_coordinator_plan(self, message):
        try:
            packet = json.loads(message.data)
            plan = validate_assignments(packet, self.bundle, self.config['comparison_robots'])
            if plan[0] != self.config['r1_session']:
                raise ValueError('Unexpected R1 coordinator session')
            if self.live_plan is not None:
                if packet != self.live_packet:
                    self.end_requested = True
                    raise ValueError('R1 replaced an immutable comparison plan')
                return
            self.live_plan, self.live_packet = plan, packet
        except (ValueError, KeyError, TypeError) as error:
            self.event('coordinator_plan_rejected', reason=str(error))

    def request_end(self, _):
        self.end_requested = True

    def tick(self):
        Rescue.tick(self)
        if self.safe_mode:
            return
        started = self.clock.start is not None
        if self.end_requested or (started and self.clock.elapsed() >= self.clock.budget):
            self.safe_mode = True
            self.halt_pub.publish(Empty())
            raise TaskBudgetExpired('time_limit' if started and self.clock.elapsed() >= self.clock.budget else 'referee_stop')
        if started and time.monotonic()-self.wall_started >= self.config['task_timeout_wall_seconds']:
            self.safe_mode = True
            raise RuntimeError('Stage 2 wall watchdog expired')

    def states(self, indices=range(4), task=None, holding_tasks=None):
        states = []
        for i in indices:
            robot = self.robots[i]
            name = f'robot_{i+1}'
            sample = robot.sample()
            if not sample or self.clock.start is None:
                states.append(RobotState(name, 'no_telemetry'))
                continue
            elapsed = self.clock.elapsed()
            t = elapsed-max(sample['odom_age_s'], sample['tf_age_s'], 0.)
            if not sample['valid'] or t < 0:
                states.append(RobotState(name, 'ros_amcl', 'unlocalized', elapsed))
                continue
            v = robot.odom.twist.twist
            r_task = task if task is not None else (holding_tasks.get(i) if holding_tasks else None)
            status = ('holding' if (r_task and sample['stationary'])
                      else 'idle' if sample['stationary'] else 'executing')
            states.append(RobotState(name, 'ros_amcl', status, t, True, sample['x'], sample['y'],
                                     sample['yaw'], math.hypot(v.linear.x,v.linear.y), v.angular.z, r_task))
        return states

    def stopped(self):
        return all(s.status == 'idle' and s.usable(self.clock.elapsed(), .4) for s in self.states())

    def hold_team_gen(self, plan, assignment):
        target = plan.target
        rule = SharedHold(target, **self.config['hold_tolerances'])
        start = self.clock.elapsed()
        self.event('holding', assignment=assignment, target_id=task_key(target), robots=[i+1 for i in plan.robots])
        while self.clock.elapsed()-start < DWELL+15.:
            yield
            now = self.clock.elapsed()
            # Rescue.tick already holds every parked car at zero velocity.
            assigned = self.states(plan.robots, assignment)
            done = rule.update(now, assignment, assigned)
            # Leave enough margin for independent sampling at the start and end.
            if done and now-rule.since >= DWELL+.35:
                record = dict(target_id=target.target_id, marker_id=target.marker_id,
                              kind=target.kind, assignment_id=assignment,
                              robots=','.join(s.robot_id for s in assigned),
                              since_s=rule.since, completed_s=now)
                self.completed[task_key(target)] = record
                self.event('rescue_completed', **record)
                return True
        self.event('hold_failed', assignment=assignment)
        return False

    def hold_team(self, plan, assignment):
        gen = self.hold_team_gen(plan, assignment)
        next_sample = self.clock.elapsed()
        try:
            while True:
                self.tick()
                if self.clock.elapsed() < next_sample:
                    continue
                next_sample = self.clock.elapsed()+.05
                next(gen)
        except StopIteration as finished:
            return bool(finished.value)
        finally:
            gen.close()

    def clear_turn_space(self, index, goal, *, prefer_reverse=False):
        robot = self.robots[index]
        wait_start = self.now()
        sample = robot.sample()
        while (not sample or not sample['valid']) and self.now() - wait_start < 1.5:
            yield
            sample = robot.sample()
        if not sample or not sample['valid']:
            return False
        pose = sample['x'],sample['y'],sample['yaw']
        def peer_poses():
            return [(s['x'], s['y'], s['yaw']) for j, other in enumerate(self.robots)
                    if j != index and (s := other.sample()) and s['valid']]
        peers = peer_poses()
        distance = turn_exit(self.map_data, self.bundle['resolution'], self.map_origin,
                             pose, goal, peers, prefer_reverse=prefer_reverse)
        if not distance:
            return True
        self.parked.discard(index)
        start = self.now()
        velocity = .09 if distance>0 else -.065
        self.event('turn_exit',robot=index+1,distance_m=distance)
        c,s = math.cos(pose[2]),math.sin(pose[2])
        try:
            while self.now()-start < distance/velocity+4.:
                yield  # Rescue.drive owns the clock for both cars.
                sample = robot.sample()
                if not sample or not sample['valid']:
                    robot.stop.publish(Twist())
                    continue
                x,y,a = sample['x'],sample['y'],sample['yaw']
                progress = c*(x-pose[0])+s*(y-pose[1])
                lateral = c*(y-pose[1])-s*(x-pose[0])
                if abs(lateral)>.075 or abs(math.remainder(a-pose[2],math.tau))>.15:
                    return False
                if progress/distance >= 1.:
                    return True
                preview = x+velocity*math.cos(a),y+velocity*math.sin(a),a
                if not (footprint_clear(self.map_data,self.bundle['resolution'],self.map_origin,preview)
                        and departure_peer_clear(preview, peer_poses())):
                    return False
                command = Twist()
                command.linear.x = velocity
                robot.stop.publish(command)
            return False
        finally:
            robot.stop.publish(Twist())
            self.event('turn_exit_stop',robot=index+1,sample=robot.sample())

    def reach_slot(self, plan, rank, release, docked, *, prepared=False):
        """Overlap the long Nav2 legs, keeping final entries in reservation order."""
        i, slot, target = plan.robots[rank], plan.slots[rank], plan.target
        while len(docked) < rank and self.now() < release:
            yield
        if not prepared and not (yield from self.clear_turn_space(i, slot.approach)):
            return False
        staging = dict(name=target.target_id+'/entry', type='normal', precise_parking=True,
                       center=slot.approach[:2], radius=.18)
        arrived = yield from self.navigate_task(i, slot.approach, staging)
        self.parked.add(i)
        if not arrived and not dock_entry_clear(self.map_data, self.bundle['resolution'], self.map_origin,
                                                self.robots[i].sample(), slot):
            self.event('entry_blocked', robot=i+1)
            return False
        while len(docked) < rank:
            yield
        if not dock_entry_clear(self.map_data, self.bundle['resolution'], self.map_origin,
                                self.robots[i].sample(), slot):
            self.event('entry_blocked', robot=i+1)
            return False
        if not arrived:
            self.event('entry_revalidated', robot=i+1)
        region = dict(name=target.target_id, type='normal', precise_parking=True,
                      center=[target.x_m, target.y_m], radius=RADIUS[target.kind])
        if not (yield from self.dock_task(i, slot.pose, region)):
            return False
        docked.append(i)
        return True

    def execute(self, plan, assignment):
        key = task_key(plan.target)
        self.event('assigned', assignment=assignment, target_id=key,
                   robots=[i+1 for i in plan.robots], slots=[asdict(s) for s in plan.slots])
        # A retry returns to sequential entry if the shared route proved congested.
        release = self.now()+self.headway if self.attempts[key] == 1 else math.inf
        docked = []
        tasks = [self.reach_slot(plan, rank, release, docked) for rank in range(len(plan.robots))]
        return all(self.drive(tasks)) and self.hold_team(plan, assignment)

    def record_execution(self, plan, assignment, now, states):
        key = task_key(plan.target)
        self.attempts[key] += 1
        allocation = dict(assignment_id=assignment, target_id=plan.target.target_id,
                          attempt=self.attempts[key], assigned_s=now,
                          robots=','.join(states[i].robot_id for i in plan.robots), status='interrupted')
        self.allocations.append(allocation)
        try:
            succeeded = self.execute(plan, assignment)
            allocation['status'] = 'completed' if succeeded else 'failed'
            return succeeded
        finally:
            allocation['ended_s'] = min(self.clock.budget, self.clock.elapsed())
            for i in plan.robots:
                self.robots[i].stop.publish(Twist())
                self.parked.add(i)

    def dispatch_captured(self, path):
        allowed = self.config['comparison_robots']
        session, assignments = load_assignments(path, self.bundle, allowed)
        self.dispatch_fixed(session, assignments)

    def dispatch_fixed(self, session, assignments):
        self.event('coordinator_plan_loaded', session=session, assignments=list(map(asdict,assignments)))
        marker_ids = set(self.attempts)
        for job in assignments:
            self.wait(self.stopped, 10., 'stationary fleet before assignment')
            now, states = self.clock.elapsed(), self.states()
            plans = self.planner.plans(states, now, marker_ids-{job.marker_id}, required=job.robots)
            plan = next((p for p in plans if tuple(states[i].robot_id for i in p.robots) == job.robots), None)
            if plan is None:
                raise RuntimeError(f'No safe parking for fixed assignment {job.assignment_id}')
            if not self.record_execution(plan, job.assignment_id, now, states):
                raise RuntimeError(f'Fixed assignment {job.assignment_id} failed')

    def job_gen(self, plan, assignment, allocation):
        key = task_key(plan.target)
        self.event('assigned', assignment=assignment, target_id=key,
                   robots=[i+1 for i in plan.robots], slots=[asdict(s) for s in plan.slots])
        release = self.now()+self.headway if self.attempts[key] == 1 else math.inf
        docked = []
        tasks = [self.reach_slot(plan, rank, release, docked) for rank in range(len(plan.robots))]
        active = dict(enumerate(tasks))
        succeeded = False
        try:
            while active:
                yield
                for idx, task in list(active.items()):
                    try:
                        next(task)
                    except StopIteration as finished:
                        del active[idx]
                        if not finished.value:
                            return False
            succeeded = yield from self.hold_team_gen(plan, assignment)
            return succeeded
        finally:
            for task in active.values():
                task.close()
            allocation['ended_s'] = min(self.clock.budget, self.clock.elapsed())
            for i in plan.robots:
                self.robots[i].stop.publish(Twist())
                self.parked.add(i)

    def dispatch(self):
        if self.live_plan is not None:
            return self.dispatch_fixed(*self.live_plan)
        if self.config.get('captured_assignments'):
            return self.dispatch_captured(self.config['captured_assignments'])
        excluded = set()
        eligible_all = tuple(self.config.get('comparison_robots') or [f'robot_{i+1}' for i in range(4)])
        active_jobs = []
        busy_robots = set()
        active_targets = set()
        next_step = 0.
        needs_schedule = True
        try:
            while len(self.completed) < len(self.targets):
                exhausted = {k for k, v in self.attempts.items() if v >= self.config['max_target_attempts']}
                if not active_jobs and len(set(self.completed) | exhausted) >= len(self.targets):
                    raise RuntimeError('No remaining reachable team and parking combination')
                # Only run Dijkstra scheduling when the fleet state changes (startup or job completion)
                # so active docking/holding jobs never exceed their 0.25 s telemetry gap.
                pending_done = set(self.completed) | exhausted | active_targets
                if needs_schedule and len(pending_done) < len(self.targets):
                    needs_schedule = False
                    now = self.clock.elapsed()
                    states = self.states()
                    free_eligible = tuple(
                        f'robot_{i+1}' for i in range(4)
                        if i not in busy_robots and f'robot_{i+1}' in eligible_all
                        and states[i].status == 'idle' and states[i].usable(now, .4))
                    if free_eligible:
                        plans = self.planner.plans(states, now, pending_done, excluded, eligible=free_eligible)
                        if not plans and excluded and not active_jobs:
                            plans = self.planner.plans(states, now, pending_done, eligible=free_eligible)
                        # Drain ROS telemetry queues after Dijkstra planning before starting motion.
                        refresh_until = time.monotonic() + 2.0
                        while time.monotonic() < refresh_until:
                            self.tick()
                            if all((s := r.sample()) and s['valid'] for r in self.robots):
                                break
                        now = self.clock.elapsed()
                        for plan in plans:
                            key = task_key(plan.target)
                            if key in active_targets or key in self.completed or key in exhausted:
                                continue
                            if busy_robots.intersection(plan.robots):
                                continue
                            # Avoid launching a long cross-arena solo leg while another robot is in transit.
                            if active_jobs and plan.cost > 7.0:
                                continue
                            self.attempts[key] += 1
                            assignment = f's2-{key}-{self.attempts[key]}'
                            allocation = dict(assignment_id=assignment, target_id=plan.target.target_id,
                                              attempt=self.attempts[key], assigned_s=now,
                                              robots=','.join(states[i].robot_id for i in plan.robots), status='interrupted')
                            self.allocations.append(allocation)
                            gen = self.job_gen(plan, assignment, allocation)
                            active_jobs.append(dict(plan=plan, assignment=assignment, key=key,
                                                    allocation=allocation, gen=gen))
                            busy_robots.update(plan.robots)
                            active_targets.add(key)
                if not active_jobs:
                    self.wait(self.stopped, 10., 'stationary fleet before assignment')
                    now, states = self.clock.elapsed(), self.states()
                    pending_done = set(self.completed) | exhausted
                    if not self.planner.plans(states, now, pending_done, eligible=eligible_all):
                        raise RuntimeError('No remaining reachable team and parking combination')
                    needs_schedule = True
                    continue
                self.tick()
                if self.now() < next_step:
                    continue
                next_step = self.now() + .05
                for job in list(active_jobs):
                    try:
                        next(job['gen'])
                    except StopIteration as finished:
                        succeeded = bool(finished.value)
                        job['allocation']['status'] = 'completed' if succeeded else 'failed'
                        active_jobs.remove(job)
                        busy_robots.difference_update(job['plan'].robots)
                        active_targets.discard(job['key'])
                        needs_schedule = True
                        if succeeded:
                            excluded.clear()
                        else:
                            excluded.add((job['key'], job['plan'].robots))
                            self.event('task_retry', assignment=job['assignment'])
        finally:
            for job in active_jobs:
                job['gen'].close()

    def run(self):
        result = dict(status='failed')
        self.create_timer(.1, self.check_console_stop)
        try:
            self.ready(task=self.label)
            if self.config.get('r1_assignment_topic'):
                self.wait(lambda: self.live_plan is not None, 45., 'validated R1 coordinator plan')
                (self.output/'r1_assignment_packet.json').write_text(json.dumps(self.live_packet,indent=2)+'\n')
                self.task_started = self.now()
                self.wall_started = time.monotonic()
            self.clock.begin(self.task_started)
            self.start_pub.publish(Float64(data=self.task_started))
            self.parked.update(range(4))
            self.dispatch()
            result['status'] = 'completed'
        except TaskBudgetExpired as exc:
            result['status'] = str(exc)
        except (Exception, KeyboardInterrupt) as exc:
            result['error'] = str(exc) or 'Interrupted'
            self.event('failed', reason=result['error'])
        finally:
            self.halt_pub.publish(Empty())
            elapsed = min(self.clock.elapsed(), self.clock.budget) if self.clock.start is not None else 0.
            result.update(start_sim_s=self.clock.start, elapsed_s=elapsed, attempts=self.attempts,
                          completed=list(self.completed.values()))
            try:
                self.enter_safe_mode()
                if not self.stopped() or not all(r.guard_detail.get('reason') == 'stage_stopped' for r in self.robots):
                    raise RuntimeError('Stationary guard and odometry confirmation missing')
                result['safe_mode'] = True
            except Exception as exc:
                result.update(status='failed', safe_mode=False, stop_error=str(exc))
            write_csv(self.output/'task_allocation.csv',
                      ['assignment_id','target_id','attempt','assigned_s','robots','status','ended_s'], self.allocations)
            write_csv(self.output/'rescue_results.csv',
                      ['target_id','marker_id','kind','assignment_id','robots','since_s','completed_s'],result['completed'])
            write_csv(self.output/'robots.csv',[f.name for f in fields(RobotState)],map(asdict,self.states()))
            (self.output/(self.label+'_rescue.json')).write_text(json.dumps(result, indent=2)+'\n')
        return result['status'] == 'completed'

    def check_console_stop(self):
        if (self.output/'stop.request').exists():
            self.end_requested = True


class ReplaceMotion(Exception):
    """Unwind drive() so Nav2 acknowledges cancellation before a new goal."""


class Stage3FixtureRescue(Stage2Rescue):
    label = 'stage3'

    def __init__(self, handover, config):
        super().__init__(handover, config)
        test = config['stage3_test']
        self.mission = Mission(self.planner, test['retained'])
        self.mission.normals = {t['id']:t['normal'] for t in self.targets}
        self.queue = list(test['events'])
        self.interruptible = False
        self.attempts = {}
        self.targets = []

    def next_change(self):
        event = self.queue.pop(0)
        return self.mission.prepare(event['id'], event['english'], FixtureInterpreter(event),
                                    self.states(), self.clock.elapsed())

    def tick(self):
        super().tick()
        if (self.interruptible and self.queue and not getattr(self,'pending_goal',None)
                and self.clock.elapsed() >= self.queue[0]['at_s']):
            update = self.next_change()
            if update:
                self.interruptible = False
                raise ReplaceMotion(update[0])

    def confirm_cancel(self, indices):
        # A terminal Nav2 action can precede physical braking. Demand new odometry.
        cancelled = self.clock.elapsed()
        since = None
        while self.clock.elapsed()-cancelled < 5.:
            self.tick()
            now = self.clock.elapsed()
            team = self.states(indices)
            if not all(s.status == 'idle' and s.usable(now,.25) and s.sample_s > cancelled for s in team):
                since = None
                continue
            if since is None:
                since = now
            if min(s.sample_s for s in team)-since >= .4:
                return
        raise RuntimeError('No fresh stationary odometry after cancellation')

    def dispatch(self):
        replacement = None
        try:
            while self.queue or replacement:
                self.wait(self.stopped, 10., 'stationary fleet before assignment')
                if replacement:
                    change = replacement
                    replacement = None
                    plan = self.mission.allocate(change, self.states(), self.clock.elapsed())
                else:
                    while self.clock.elapsed() < self.queue[0]['at_s']:
                        self.tick()
                    update = self.next_change()
                    if not update:
                        continue
                    change, plan = update
                assignment = self.mission.activate(change, plan, self.states(), self.clock.elapsed())
                key = change['task']
                self.targets = [{'id':key}]
                self.attempts[key] = 1
                self.interruptible = True
                try:
                    success = self.execute(plan, assignment)
                    status = 'completed' if success else 'failed'
                except ReplaceMotion as update:
                    replacement = update.args[0]
                    status = 'cancelled'
                finally:
                    self.interruptible = False
                    for i in plan.robots:
                        self.robots[i].stop.publish(Twist())
                        self.parked.add(i)
                if replacement:
                    self.confirm_cancel(plan.robots)
                self.wait(self.stopped, 10., 'shutdown of previous motion')
                self.mission.finish(assignment, status, self.clock.elapsed())
                if status == 'failed':
                    raise RuntimeError('Failed assignment '+assignment)
        finally:
            self.mission.export(self.output)


def _plan_from_edge_job(job: dict, *, stage: int) -> Plan:
    t = job['target']
    if stage == 2 and t.get('marker_id') is not None:
        target_obj = Target(
            t['target_id'], int(t['marker_id']), t['kind'],
            float(t['x_m']), float(t['y_m']), int(t['required_robots']), 'map'
        )
    else:
        target_obj = RescueRequest(
            t['target_id'], float(t['x_m']), float(t['y_m']),
            int(t['required_robots']), t.get('marker_id')
        )
    slots = tuple(Slot(tuple(s['pose']), tuple(s['approach'])) for s in job['slots'])
    return Plan(target_obj, tuple(job['robot_indices']), slots, 0.0)


class _EdgeMotionMixin:
    """Shared ROS/Nav2 low-level actuator bridge driven by R1 Edge Node commands."""
    def edge_rpc(self, client: PersistentEdgeClient, path: str, payload: dict | None = None) -> dict:
        """Execute an R1 HTTP Keep-Alive RPC while continuously draining ROS callbacks."""
        box: dict = {}

        def _worker():
            try:
                box['res'] = client.request(path, payload)
            except Exception as exc:
                box['err'] = exc

        th = threading.Thread(target=_worker, daemon=True)
        th.start()
        while th.is_alive():
            self.tick()
        th.join()
        if 'err' in box:
            raise box['err']
        return box['res']

    def reach_waypoints_and_slot(self, plan: Plan, rank: int, release: float, docked: list,
                                 waypoints: list, assignment_id: str, pending_events: list, *, prepared=False):
        i = plan.robots[rank]
        robot_id = f'robot_{i+1}'
        if waypoints:
            while len(docked) < rank and self.now() < release:
                yield
            for wi, wp in enumerate(waypoints):
                sample = self.robots[i].sample()
                heading = (math.atan2(wp[1] - sample['y'], wp[0] - sample['x'])
                           if sample and sample['valid'] else plan.slots[rank].approach[2])
                wp_pose = (float(wp[0]), float(wp[1]), float(heading))
                if not (prepared and wi == 0) and not (yield from self.clear_turn_space(i, wp_pose)):
                    return False
                wp_region = dict(name=f'{assignment_id}/wp{wi}', type='normal',
                                 precise_parking=False, center=[wp[0], wp[1]], radius=.24)
                if not (yield from self.navigate_task(i, wp_pose, wp_region)):
                    return False
                pending_events.append(dict(
                    assignment_id=assignment_id, robot_id=robot_id,
                    event='waypoint_reached', waypoint_index=wi,
                ))
        ok = yield from self.reach_slot(plan, rank, release, docked, prepared=prepared and not waypoints)
        if ok:
            self.parked.add(i)
            pending_events.append(dict(
                assignment_id=assignment_id, robot_id=robot_id, event='arrived'
            ))
        return ok


class EdgeStage2Rescue(_EdgeMotionMixin, Stage2Rescue):
    """4-robot Gazebo Stage 2 execution driven 100% by the remote R1 Edge Node."""
    def __init__(self, handover, config):
        super().__init__(handover, config)
        self.leader_slots = {}
        self.planning_scans = [self.create_publisher(LaserScan, f'/robot{i+1}/planning_peers', 1)
                               for i in range(len(self.robots))]

    def publish_peers(self, samples, stamp):
        # The velocity guards always receive every peer's measured pose.
        super().publish_peers(samples, stamp)
        for i, publisher in enumerate(self.planning_scans):
            planning = samples
            if i in self.leader_slots:
                # The second path was allocated with the first car parked at
                # its destination. Keep the same reservation in Nav2.
                leader, (x, y, yaw) = self.leader_slots[i]
                planning = samples.copy()
                planning[leader] = dict(x=x, y=y, yaw=yaw)
            publisher.publish(fleet_scan(planning, i, stamp, rays=1080))

    def reach_slot(self, plan, rank, release, docked, *, prepared=False):
        index = plan.robots[rank]
        if rank:
            self.leader_slots[index] = (plan.robots[0], plan.slots[0].pose)
        try:
            return (yield from super().reach_slot(plan, rank, release, docked, prepared=prepared))
        finally:
            self.leader_slots.pop(index, None)

    def dispatch(self):
        edge_url = self.config['edge_url'].rstrip('/')
        client = PersistentEdgeClient(edge_url, timeout=45.0)
        local_jobs: dict[str, dict] = {}
        holding_by_index: dict[int, str] = {}
        pending_events: list[dict] = []
        next_step = 0.0
        try:
            self.edge_rpc(client, '/stage1/upload', pack_stage1_bundle(self.bundle['directory']))
            self.wait(self.stopped, 10., 'stationary fleet before R1 Stage 2 start')
            self.edge_rpc(client, '/stage2/start', dict(
                global_planner_radius_m=self.config['global_planner_radius_m'],
                cooperative_headway_s=self.headway,
                max_target_attempts=self.config['max_target_attempts'],
                comparison_robots=self.config.get('comparison_robots'),
                hold_tolerances=self.config['hold_tolerances'],
                initial_robots=[asdict(s) for s in self.states()],
            ))
            self.event('edge_stage2_started', edge_url=edge_url)

            while True:
                self.tick()
                if not local_jobs:
                    self.wait(self.stopped, 10., 'stationary localized fleet before R1 wave')
                if self.now() < next_step:
                    continue
                next_step = self.now() + 0.05
                now_s = self.clock.elapsed()
                states = self.states(holding_tasks=holding_by_index)
                resp = self.edge_rpc(client, '/stage2/step', dict(
                    now_s=now_s,
                    robots=[asdict(s) for s in states],
                    events=pending_events,
                ))
                pending_events = []

                active_ids = {j['assignment_id'] for j in resp.get('active', [])}
                # Clean up jobs that R1 completed
                for aid in list(local_jobs):
                    if aid not in active_ids:
                        job = local_jobs.pop(aid)
                        for g in job['gens'].values():
                            g.close()
                        for idx in job['plan'].robots:
                            holding_by_index.pop(idx, None)
                            self.robots[idx].stop.publish(Twist())
                            self.parked.add(idx)

                if resp.get('dispatched'):
                    for job_data in resp['dispatched']:
                        aid = job_data['assignment_id']
                        if aid in local_jobs or aid not in active_ids:
                            continue
                        plan = _plan_from_edge_job(job_data, stage=2)
                        headway = float(job_data.get('release_headway_s', self.headway))
                        release = self.now() + headway if headway < 1e8 else math.inf
                        docked = []
                        gens = {
                            rank: self.reach_waypoints_and_slot(
                                plan, rank, release, docked,
                                job_data.get('waypoints') or [], aid, pending_events,
                            )
                            for rank in range(len(plan.robots))
                        }
                        local_jobs[aid] = dict(plan=plan, gens=gens)
                        self.event('edge_assigned', assignment=aid,
                                   target_id=plan.target.marker_id,
                                   robots=[i+1 for i in plan.robots])

                if resp.get('all_completed'):
                    for rec in resp.get('completed', []):
                        self.completed[rec['marker_id']] = rec
                    break
                if resp.get('unsolvable'):
                    raise RuntimeError('R1 Edge Coordinator found no remaining reachable team')

                # Step active local motion generators
                for aid, job in list(local_jobs.items()):
                    plan = job['plan']
                    failed = False
                    for rank, gen in list(job['gens'].items()):
                        try:
                            next(gen)
                        except StopIteration as fin:
                            del job['gens'][rank]
                            idx = plan.robots[rank]
                            if fin.value:
                                holding_by_index[idx] = aid
                                self.robots[idx].stop.publish(Twist())
                                self.parked.add(idx)
                            else:
                                failed = True
                                break
                    if failed:
                        for g in job['gens'].values():
                            g.close()
                        for idx in plan.robots:
                            holding_by_index.pop(idx, None)
                            self.robots[idx].stop.publish(Twist())
                            self.parked.add(idx)
                        del local_jobs[aid]
                        pending_events.append(dict(assignment_id=aid, event='nav_failed'))
        finally:
            for job in local_jobs.values():
                for g in job['gens'].values():
                    g.close()
            try:
                self.wait(self.stopped, 10., 'stationary fleet at Stage 2 completion')
                fin_resp = self.edge_rpc(client, '/stage2/finish', dict(
                    elapsed_s=min(self.clock.budget, self.clock.elapsed()),
                    robots=[asdict(s) for s in self.states()],
                ))
                summary = fin_resp['summary']
                self.allocations = summary['allocations']
                self.attempts = {int(k): v for k, v in summary['attempts'].items()}
                self.completed = {rec['marker_id']: rec for rec in summary['completed']}
                (self.output / 'edge_stage2_sync.json').write_text(
                    json.dumps(fin_resp, indent=2) + '\n', encoding='utf-8'
                )
            finally:
                client.close()


class EdgeStage3Rescue(_EdgeMotionMixin, Stage2Rescue):
    """4-robot Gazebo Stage 3 execution driven by live R1 Qwen3 LLM + R1 Edge Coordinator."""
    label = 'stage3'

    def already_in_region(self, plan, waypoints):
        """A new assignment always gets a new SharedHold, even if nobody must move."""
        if waypoints:
            return False
        target = plan.target
        for i in plan.robots:
            sample = self.robots[i].sample()
            if not sample or not sample['valid'] or not sample['stationary']:
                return False
            margin = max(.08, 2*sample.get('position_sigma_m', 0.))
            if math.hypot(sample['x']-target.x_m, sample['y']-target.y_m) > RADIUS[target.kind]-margin:
                return False
        return True

    def reach_slot(self, plan, rank, release, docked, *, prepared=False):
        index, slot, target = plan.robots[rank], plan.slots[rank], plan.target
        while len(docked) < rank and self.now() < release:
            yield

        def in_rescue_region(sample):
            if not sample or not sample['valid']:
                return False
            pose = sample['x'], sample['y'], sample['yaw']
            margin = max(.08, 2*sample.get('position_sigma_m', 0.))
            if math.dist(pose[:2], (target.x_m, target.y_m)) > RADIUS[target.kind]-margin:
                return False
            if not footprint_clear(self.map_data, self.bundle['resolution'], self.map_origin, pose):
                return False
            if len(plan.robots) == 1:
                return True
            peer_rank = 1-rank
            peer = self.robots[plan.robots[peer_rank]].sample()
            if not peer or not peer['valid']:
                return False
            other = peer['x'], peer['y'], peer['yaw']
            if math.dist(pose[:2], other[:2]) < .59 or not departure_peer_clear(pose, [other]):
                return False
            if plan.robots[peer_rank] in docked:
                return True
            peer_slot = plan.slots[peer_rank]
            # Leave the partner's final entry segment open until it parks.
            for step in range(9):
                f = step/8
                reserved = tuple(a+(b-a)*f for a,b in zip(peer_slot.approach,peer_slot.pose))
                if not departure_peer_clear(pose, [reserved]):
                    return False
            return math.dist(pose[:2], peer_slot.pose[:2]) >= .59

        robot = self.robots[index]
        region = dict(name=target.target_id, type='normal', center=[target.x_m,target.y_m],
                      radius=RADIUS[target.kind], accept_position=in_rescue_region)
        if not in_rescue_region(robot.sample()):
            if not prepared and not (yield from self.clear_turn_space(index, slot.approach)):
                return False
            approach = dict(name=target.target_id+'/entry', type='normal', precise_parking=True,
                            center=slot.approach[:2], radius=.18)
            # If we already enter a valid hold on the way, cancel Nav2 before it turns.
            from .midterm_policy import rescue_arrival

            def accept_approach(sample):
                return in_rescue_region(sample) or rescue_arrival(sample, approach, slot.approach)

            approach['accept_position'] = accept_approach
            yield from self.navigate_task(index, slot.approach, approach)
            self.parked.add(index)
        if not in_rescue_region(robot.sample()):
            while len(docked) < rank:
                yield
            if not (in_rescue_region(robot.sample()) or
                    dock_entry_clear(self.map_data, self.bundle['resolution'], self.map_origin,
                                     robot.sample(), slot)):
                self.event('entry_blocked', robot=index+1)
                return False
            if not (yield from self.dock_task(index, slot.pose, region)):
                return False
        robot.stop.publish(Twist())
        docked.append(index)
        self.event('rescue_region_stop', robot=index+1, target=target.target_id, sample=robot.sample())
        return True

    def __init__(self, handover, config):
        super().__init__(handover, config)
        s3_cfg = config['stage3_edge']
        self.retained = s3_cfg['retained']
        self.prompt_queue = list(s3_cfg.get('prompts') or [])
        self.interactive_only = not bool(self.prompt_queue)
        self.attempts = {}

    def undock_arc(self, index, pose, travel, curvature):
        robot = self.robots[index]
        velocity = math.copysign(.065, travel)
        angular = velocity*curvature
        goal = departure_pose(pose, travel, curvature)
        start = self.now()
        blocked_since = None
        sample = None
        self.parked.discard(index)
        self.event('parking_exit', robot=index+1, travel_m=travel,
                   curvature=curvature, goal=list(goal))
        try:
            while self.now()-start < abs(travel)/abs(velocity)+3.:
                sample = robot.sample()
                peers = [other.sample() for j,other in enumerate(self.robots) if j != index]
                if not sample or not sample['valid'] or not all(p and p['valid'] for p in peers):
                    return False
                current = sample['x'], sample['y'], sample['yaw']
                if (math.dist(current[:2], goal[:2]) <= .03
                        and abs(math.remainder(current[2]-goal[2], math.tau)) <= .12):
                    return True
                preview = departure_pose(current, math.copysign(.05, travel), curvature)
                if not (footprint_clear(self.map_data, self.bundle['resolution'], self.map_origin, preview, margin=.03)
                        and departure_peer_clear(preview, [(p['x'],p['y'],p['yaw']) for p in peers])):
                    return False
                guard = robot.guard_detail
                if guard.get('reason') in ('peer_wait', 'predicted_collision'):
                    if blocked_since is None:
                        blocked_since = self.now()
                    elif self.now()-blocked_since > .9:
                        return False
                else:
                    blocked_since = None
                command = Twist()
                command.linear.x, command.angular.z = velocity, angular
                robot.stop.publish(command)
                yield
            return False
        finally:
            robot.stop.publish(Twist())
            self.event('parking_exit_stop', robot=index+1, sample=sample, guard=robot.guard_detail)
            self.parked.add(index)

    def separate_parked_pair(self, plan, waypoints, departure):
        for _ in range(2):
            samples = [robot.sample() for robot in self.robots]
            if not all(s and s['valid'] and s['stationary'] for s in samples):
                return False
            poses = [(s['x'],s['y'],s['yaw']) for s in samples]
            i, j = plan.robots
            if math.dist(poses[i][:2], poses[j][:2]) >= .9:
                return True
            options = []
            for index, slot in zip(plan.robots, plan.slots):
                goal = waypoints[0] if waypoints else slot.approach
                peers = [p for k,p in enumerate(poses) if k != index]
                route = parking_exit(self.map_data, self.bundle['resolution'], self.map_origin,
                                     poses[index], goal, peers)
                if route and route[0]:
                    options.append((route[0] > 0, abs(route[0]), index, route))
            if not options:
                self.event('parking_exit_unavailable', robots=[i+1,j+1])
                break
            for _, _, index, route in sorted(options):
                moved = yield from self.undock_arc(index, poses[index], *route)
                deadline = self.now()+2.
                while self.now() < deadline:
                    current = self.robots[index].sample()
                    if current and current['valid'] and current['stationary']:
                        break
                    yield
                else:
                    return False
                if moved or math.dist((current['x'],current['y']),poses[index][:2]) > .04:
                    departure['moved'] = True
                    break
            else:
                return False
        return True

    def leave_cooperative_parking(self, plan, rank, release, docked, waypoints,
                                  assignment_id, events, departure):
        # Keep the second robot parked until both straight exits have been assessed.
        if rank == 0:
            remaining_headway = max(0., release - self.now())
            try:
                departure['moved'] = False
                if not (yield from self.separate_parked_pair(plan, waypoints, departure)):
                    return False
                departure.update(ready=True, release=self.now() + remaining_headway)
            finally:
                departure.setdefault('ready', False)
        else:
            while 'ready' not in departure:
                yield
            if not departure['ready']:
                return False
        return (yield from self.reach_waypoints_and_slot(
            plan, rank, departure['release'], docked, waypoints, assignment_id, events,
            prepared=departure['moved']))

    def dispatch(self):
        edge_url = self.config['edge_url'].rstrip('/')
        client = PersistentEdgeClient(edge_url, timeout=45.0)
        local_jobs: dict[str, dict] = {}
        holding_by_index: dict[int, str] = {}
        pending_events: list[dict] = []
        inflight_lock = threading.Lock()
        inflight_state = dict(busy=False, error=None)
        next_step = 0.0

        def _send_prompt_async(item: dict, now_val: float, snap_robots: list[dict]):
            try:
                res = http_json(edge_url + '/stage3/instruct', dict(
                    event_id=item.get('id'),
                    english=item['english'],
                    now_s=now_val,
                    robots=snap_robots,
                ), timeout=90.0)
                if not res.get('ok', False):
                    with inflight_lock:
                        inflight_state['error'] = f"R1 Stage 3 rejected prompt {item.get('id')}: {res.get('reason')}"
            except Exception as exc:
                with inflight_lock:
                    inflight_state['error'] = str(exc)
            finally:
                with inflight_lock:
                    inflight_state['busy'] = False

        try:
            self.edge_rpc(client, '/stage1/upload', pack_stage1_bundle(self.bundle['directory']))
            self.wait(self.stopped, 10., 'stationary fleet before R1 Stage 3 start')
            self.edge_rpc(client, '/stage3/start', dict(
                global_planner_radius_m=self.config['global_planner_radius_m'],
                cooperative_headway_s=self.headway,
                max_target_attempts=self.config['max_target_attempts'],
                hold_tolerances=self.config['hold_tolerances'],
                retained=self.retained,
                initial_robots=[asdict(s) for s in self.states()],
            ))
            self.event('edge_stage3_started', edge_url=edge_url)

            while True:
                self.tick()
                with inflight_lock:
                    if inflight_state['error']:
                        raise RuntimeError(inflight_state['error'])
                    busy_llm = inflight_state['busy']

                now_s = self.clock.elapsed()
                if self.prompt_queue and not busy_llm and now_s >= float(self.prompt_queue[0].get('at_s', 0.0)):
                    prompt_item = self.prompt_queue.pop(0)
                    with inflight_lock:
                        inflight_state['busy'] = True
                        busy_llm = True
                    snap_robots = [asdict(s) for s in self.states(holding_tasks=holding_by_index)]
                    self.event('stage3_prompt_sent', event_id=prompt_item.get('id'),
                               english=prompt_item['english'], now_s=now_s)
                    threading.Thread(
                        target=_send_prompt_async,
                        args=(prompt_item, now_s, snap_robots),
                        daemon=True,
                    ).start()

                if self.now() < next_step:
                    continue
                next_step = self.now() + 0.05
                now_s = self.clock.elapsed()
                states = self.states(holding_tasks=holding_by_index)
                resp = self.edge_rpc(client, '/stage3/step', dict(
                    now_s=now_s,
                    robots=[asdict(s) for s in states],
                    events=pending_events,
                ))
                pending_events = []

                cancel_set = set(resp.get('cancel_assignments') or [])
                active_ids = {j['assignment_id'] for j in resp.get('active', [])}
                for aid in list(local_jobs):
                    if aid in cancel_set or aid not in active_ids:
                        job = local_jobs.pop(aid)
                        for g in job['gens'].values():
                            g.close()
                        for idx in job['plan'].robots:
                            holding_by_index.pop(idx, None)
                            self.robots[idx].stop.publish(Twist())
                            self.parked.add(idx)
                        if aid in cancel_set:
                            self.event('edge_assignment_cancelling', assignment=aid)

                if resp.get('dispatched'):
                    for job_data in resp['dispatched']:
                        aid = job_data['assignment_id']
                        if aid in local_jobs or aid not in active_ids:
                            continue
                        plan = _plan_from_edge_job(job_data, stage=3)
                        headway = 0.
                        if len(plan.robots) == 2:
                            samples = [self.robots[i].sample() for i in plan.robots]
                            close = (not all(s and s['valid'] for s in samples)
                                     or math.hypot(samples[0]['x']-samples[1]['x'],
                                                   samples[0]['y']-samples[1]['y']) < 1.25)
                            configured = float(job_data.get('release_headway_s', self.headway))
                            headway = (self.headway if configured < 1e8 else self.headway+4.) if close else 0.
                        release = self.now() + headway
                        docked = []
                        wps = job_data.get('waypoints') or []
                        if self.already_in_region(plan, wps):
                            for idx in plan.robots:
                                self.robots[idx].stop.publish(Twist())
                                self.parked.add(idx)
                                holding_by_index[idx] = aid
                                pending_events.append(dict(assignment_id=aid, event='arrived',
                                                           robot_id=f'robot_{idx+1}'))
                            gens = {}
                            self.event('fresh_hold_in_place', assignment=aid, robots=job_data['robots'])
                        else:
                            departure = {}
                            if len(plan.robots) == 2:
                                gens = {rank: self.leave_cooperative_parking(
                                            plan, rank, release, docked, wps, aid, pending_events, departure)
                                        for rank in range(2)}
                            else:
                                gens = {0: self.reach_waypoints_and_slot(
                                    plan, 0, release, docked, wps, aid, pending_events)}
                        local_jobs[aid] = dict(plan=plan, gens=gens)
                        self.attempts[job_data['task']] = self.attempts.get(job_data['task'], 0) + 1
                        self.event('edge_stage3_assigned', assignment=aid,
                                   task=job_data['task'], robots=job_data['robots'], waypoints=wps,
                                   headway_s=headway)

                for aid, job in list(local_jobs.items()):
                    plan = job['plan']
                    failed = False
                    for rank, gen in list(job['gens'].items()):
                        try:
                            next(gen)
                        except StopIteration as fin:
                            del job['gens'][rank]
                            idx = plan.robots[rank]
                            if fin.value:
                                holding_by_index[idx] = aid
                                self.robots[idx].stop.publish(Twist())
                                self.parked.add(idx)
                            else:
                                failed = True
                                break
                    if failed:
                        for g in job['gens'].values():
                            g.close()
                        for idx in plan.robots:
                            holding_by_index.pop(idx, None)
                            self.robots[idx].stop.publish(Twist())
                            self.parked.add(idx)
                        del local_jobs[aid]
                        pending_events.append(dict(assignment_id=aid, event='nav_failed'))

                with inflight_lock:
                    busy_now = inflight_state['busy']
                if (self.interactive_only and (self.output/'finish.request').exists()
                        and resp.get('all_tasks_terminal')):
                    break
                if (not self.interactive_only and not self.prompt_queue
                        and not busy_now and resp.get('all_tasks_terminal')):
                    for rec in resp.get('completed', []):
                        self.completed[rec['target_id']] = rec
                    break
        finally:
            for job in local_jobs.values():
                for g in job['gens'].values():
                    g.close()
            try:
                self.wait(self.stopped, 10., 'stationary fleet at Stage 3 completion')
                fin_resp = self.edge_rpc(client, '/stage3/finish', dict(
                    robots=[asdict(s) for s in self.states()],
                ))
                for rec in fin_resp.get('completed', []):
                    self.completed[rec['target_id']] = rec
                history = fin_resp['task_updates']['records']
                self.allocations = [
                    dict(assignment_id=r['assignment'], target_id=r['task'], attempt=r['version'],
                         assigned_s=r['assigned_s'], robots=','.join(r['assigned']),
                         status=r['status'], ended_s=r['ended_s']) for r in history
                    if r.get('assignment') and r.get('status') in ('completed','cancelled','failed')
                    and 'assigned_s' in r and 'ended_s' in r]
                for name in ('instructions', 'llm_outputs', 'task_updates'):
                    (self.output / f'{name}.json').write_text(
                        json.dumps(fin_resp[name], indent=2) + '\n', encoding='utf-8'
                    )
                (self.output / 'edge_stage3_sync.json').write_text(
                    json.dumps(fin_resp['export'], indent=2) + '\n', encoding='utf-8'
                )
            finally:
                client.close()


def main():
    parser = argparse.ArgumentParser()
    for flag in ('handover','config','output'):
        parser.add_argument('--'+flag, type=Path, required=True)
    args = parser.parse_args()
    rclpy.init(args=['--ros-args','-p',f'output:={args.output}'],
               signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = None
    try:
        config = yaml.safe_load(args.config.read_text())
        if 'stage3_edge' in config:
            controller = EdgeStage3Rescue
        elif 'stage3_test' in config:
            controller = Stage3FixtureRescue
        elif config.get('edge_url'):
            controller = EdgeStage2Rescue
        else:
            controller = Stage2Rescue
        node = controller(args.handover, config)
        success = node.run()
    finally:
        if node is not None:
            for robot in node.robots:
                robot.destroy_node()
            node.destroy_node()
        rclpy.shutdown()
    raise SystemExit(0 if success else 1)


if __name__ == '__main__':
    main()

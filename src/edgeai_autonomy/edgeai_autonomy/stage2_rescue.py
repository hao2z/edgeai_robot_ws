"""One local four-robot coordinator. Only frozen observations and live ROS estimates."""
import argparse
import csv
from dataclasses import asdict, fields
import json
import math
from pathlib import Path
import time

import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import Empty, Float64, String
import yaml

from .midterm_rescue import Rescue
from .midterm_policy import footprint_clear
from .stage2_benchmark import load_assignments, validate_assignments
from .stage3 import FixtureInterpreter, Mission, RescueRequest
from .stage_contract import RobotState, StageClock
from .stage2_policy import ParkingPlanner, RADIUS, SharedHold, DWELL, turn_exit, dock_entry_clear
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
            raise TaskBudgetExpired('referee_stop' if self.end_requested else 'time_limit')
        if started and time.monotonic()-self.wall_started >= self.config['task_timeout_wall_seconds']:
            self.safe_mode = True
            raise RuntimeError('Stage 2 wall watchdog expired')

    def states(self, indices=range(4), task=None):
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
            status = 'holding' if task else 'idle' if sample['stationary'] else 'executing'
            states.append(RobotState(name, 'ros_amcl', status, t, True, sample['x'], sample['y'],
                                     sample['yaw'], math.hypot(v.linear.x,v.linear.y), v.angular.z, task))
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

    def clear_turn_space(self, index, goal):
        robot = self.robots[index]
        wait_start = self.now()
        sample = robot.sample()
        while (not sample or not sample['valid']) and self.now() - wait_start < 1.5:
            yield
            sample = robot.sample()
        if not sample or not sample['valid']:
            return False
        pose = sample['x'],sample['y'],sample['yaw']
        peers = [(s['x'],s['y'],s['yaw']) for j, other in enumerate(self.robots)
                 if j != index and (s := other.sample()) and s['valid']]
        distance = turn_exit(self.map_data,self.bundle['resolution'],self.map_origin,pose,goal,peers)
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
                if not footprint_clear(self.map_data,self.bundle['resolution'],self.map_origin,preview):
                    return False
                command = Twist()
                command.linear.x = velocity
                robot.stop.publish(command)
            return False
        finally:
            robot.stop.publish(Twist())
            self.event('turn_exit_stop',robot=index+1,sample=robot.sample())

    def reach_slot(self, plan, rank, release, docked):
        """Overlap the long Nav2 legs, keeping final entries in reservation order."""
        i, slot, target = plan.robots[rank], plan.slots[rank], plan.target
        while len(docked) < rank and self.now() < release:
            yield
        if not (yield from self.clear_turn_space(i, slot.approach)):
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
        controller = Stage3FixtureRescue if 'stage3_test' in config else Stage2Rescue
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

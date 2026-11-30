"""Task 2A rolling dispatch. One owner for single and paired rescue slots."""
import json
import math
import time

from edgeai_nav.fleet_config import parking_geometry
from edgeai_tasks.cooperative_policy import footprint_clear, parking_pairs
from edgeai_tasks.fleet_assignment import distance, rescue_approach_score
from edgeai_tasks.fleet_rescue import FleetRescueUnits
from edgeai_tasks.rescue_policy import select_goal
import yaml


class MixedRescueUnits(FleetRescueUnits):
    task_name = 'fleet_rescue'
    result_name = 'fleet-rescue-result.json'
    def __init__(self, config, unit_factory, *, accept_late_targets=True):
        self.accept_late_targets = accept_late_targets
        super().__init__(config, unit_factory)
        self.deadline = time.monotonic() + config['task_wall_timeout_s']['fleet_rescue']
        self.work_deadline = self.deadline - 10.
        for child in self.children.values():
            child.node.deadline = self.deadline
        self.required = {t['id']: t['type'] for t in config['required_targets']}
        self.requested = set(config['requested_target_ids'])
        self.cooperative_ids = sorted(i for i in self.requested if self.required[i] == 'cooperative')
        self.cooperative_goals = {}
        self.cooperative_arrivals = set()
        self.cooperative_failures = {}
        self.cooperative_retry_at = {}
        self.parking_recovery = {}
        self.retried_parking = set()
        self.reposition_clients = {}
        self.cooperative_navigation_failures = {}
        self.cooperative_repairs = 0
        self.preempted_robot = None
        self.assignment_deadline = None
        self.joint_started = False
        self.cooperative_id = None
        self.joint = None
        handover = self.directory/'handover-targets.json'
        self.map_binding = json.loads(handover.read_text()).get('map_binding', {}) if handover.is_file() else {}
        if self.cooperative_ids:
            from nav2_msgs.action import NavigateToPose
            from rclpy.action import ActionClient
            self.reposition_clients = {
                r:ActionClient(self.node, NavigateToPose, '/'+r+'/navigation/yield_to_pose')
                for r in self.robots}
            self.joint = unit_factory('cooperative_rescue',
                                    dict(config, requested_target_ids=self.cooperative_ids[:1]))
            node = self.joint.node
            node.deadline = self.deadline
            node.targets = json.loads((self.directory/'cooperative-targets.json').read_text())
            navigation = yaml.safe_load((self.directory/'nav2-runtime.yaml').read_text())
            node.footprint = parking_geometry(navigation, node.c)
            self.data_nodes.append(node)
            node.pump_peers = lambda: self._pump_except(node)

    def acquire(self):
        result = super().acquire()
        if self.joint:
            self.joint.node.sequences = dict(self.expected)
            self.joint.has_control = True
        return result

    def select_targets(self):
        requested = self.c['requested_target_ids']
        self.c['requested_target_ids'] = [i for i in requested if self.required[i] == 'normal']
        try:
            return super().select_targets()
        finally:
            self.c['requested_target_ids'] = requested

    def discover_single_targets(self):
        first = self.children[self.robots[0]].node
        live = first.target_registry
        if not live or time.monotonic()-first.target_received >= 2.5 or live.get('frame_id') != 'map':
            return
        frozen = first.read_target_registry(allow_handover=True) or {}
        binding = self.map_binding
        current = live.get('map_binding', {})
        if not (binding.get('finalized') and current.get('finalized') and
                current.get('mode') == 'fixed_map' and current.get('epoch') == binding.get('epoch')):
            return
        for row in live.get('targets', []):
            marker = row.get('id')
            if (self.required.get(marker) != 'normal' or marker in self.remaining
                    or marker in self.completed
                    or (marker in self.skipped and self.skipped[marker]['category'] != 'not_localized')
                    or (self.directory/f'rescue-target-{marker}.json').is_file()):
                continue
            try:
                goal = select_goal(dict(first.c, target_id=marker), live)
            except ValueError:
                continue
            self.skipped.pop(marker, None)
            self.remaining[marker] = goal
            for child in self.children.values():
                node = child.node
                registry = node.read_target_registry(allow_handover=True) or frozen
                if not any(t['id'] == marker for t in registry.get('targets', [])):
                    node.rescue_target_registry = dict(registry, targets=[*registry.get('targets', []), row])
            self.event('LATE_TARGET_AVAILABLE', target_id=marker)

    def ready_for_rescue(self, robot):
        return (robot not in self.cooperative_goals and robot not in self.pending
                and super().ready_for_rescue(robot))

    def rescue_options(self, robot, goal, poses, **kwargs):
        options = super().rescue_options(robot, goal, poses, **kwargs)
        return [p for p in options if all(self.compatible(p, reserved)
                                         for peer,reserved in self.cooperative_goals.items() if peer != robot)]

    def navigation_client(self, robot, goal):
        if goal.get('reposition'):
            return self.reposition_clients[robot]
        return self.joint.node.nav[robot] if goal.get('cooperative') else super().navigation_client(robot, goal)

    def action_succeeded(self, robot, entry):
        if entry['goal'].get('reposition'):
            self.event('COOPERATIVE_REPOSITIONED', robot=robot, target_id=self.cooperative_id)
        elif entry['goal'].get('cooperative'):
            self.cooperative_arrivals.add(robot)
            if self.cooperative_arrivals == set(self.robots):
                self.joint.navigation_after = self.now_ns()/1e9
                self.joint.joint_check_started = None
                self.joint.reset_dwell()
        else:
            super().action_succeeded(robot, entry)

    def _failure(self, robot, entry, reason):
        if entry['goal'].get('reposition'):
            recovery = self.parking_recovery.get(robot)
            if recovery is not None:
                recovery['repositioned'] = True
            self.cooperative_retry_at[robot] = time.monotonic()+self.settings['settle_s']
            entry['record'].update(state='FAILED', reason=reason)
            self.event('COOPERATIVE_REPOSITION_FAILED', robot=robot, reason=reason)
            return
        if not entry['goal'].get('cooperative'):
            return super()._failure(robot, entry, reason)
        goal = self.cooperative_goals.pop(robot, None)
        self.cooperative_arrivals.discard(robot)
        now = time.monotonic()
        code = entry['record'].get('error_code')
        self.cooperative_retry_at[robot] = now+self.settings['settle_s']
        self.cooperative_navigation_failures[robot] = self.cooperative_navigation_failures.get(robot,0)+1
        if goal is not None:
            key = (robot, goal['x'], goal['y'])
            # Planner/controller setup, TF and start failures do not prove
            # that the reserved destination is bad.
            start_fault = code in (101,102,201,202,203,205)
            if code in (204,206) or (not start_fault and key in self.retried_parking):
                self.reject_parking(robot, goal)
            else:
                self.parking_recovery[robot] = dict(goal=goal, code=code, deadline=None, repositioned=False)
        entry['record'].update(state='FAILED', reason=reason)
        self.event('COOPERATIVE_PARKING_FAILED', robot=robot, goal=goal, error_code=code, reason=reason)

    def reject_parking(self, robot, goal):
        self.parking_recovery.pop(robot, None)
        self.cooperative_failures.setdefault(robot, []).append(goal)
        self.event('COOPERATIVE_PARKING_REJECTED', robot=robot, goal=goal)

    @staticmethod
    def nearby_blocker(start, goal, peer, radius, clearance):
        length = distance(start, goal)
        if distance(start, peer) > radius:
            return False
        if length < 1e-6:
            return distance(start, peer) < clearance
        dx, dy = (goal['x']-start['x'])/length, (goal['y']-start['y'])/length
        along = max(0., min(length, radius, (peer['x']-start['x'])*dx+(peer['y']-start['y'])*dy))
        return math.hypot(peer['x']-start['x']-along*dx, peer['y']-start['y']-along*dy) < clearance

    def reposition_for_parking(self, robot, position, peer, settings):
        if not self.reposition_clients[robot].server_is_ready():
            return False
        yaw = math.atan2(position['y']-peer['y'], position['x']-peer['x'])
        for offset in (0., .6, -.6, 1.2, -1.2):
            step = settings['self_yield_distance_m']
            heading = yaw+offset
            goal = dict(x=position['x']+step*math.cos(heading),
                        y=position['y']+step*math.sin(heading), yaw=position['yaw'],
                        target_id=self.cooperative_id, reposition=True)
            if (distance(goal, peer) <= distance(position, peer) or not self.compatible(goal, peer)
                    or not footprint_clear(self.map, self.pose_values(goal), self.footprint, self.padding)):
                continue
            self._send(robot, goal, position, 'cooperative_reposition')
            self.event('COOPERATIVE_SELF_YIELD', robot=robot, goal=goal)
            return True
        return False

    def recover_parking(self, now):
        if self.map is None:
            return
        settings = dict(nearby_radius_m=1.4, corridor_half_width_m=.55,
                        busy_peer_wait_s=4., self_yield_distance_m=.4)
        settings.update(self.joint.node.c.get('parking_recovery', {}))
        for robot, state in self.parking_recovery.copy().items():
            if robot in self.held_assignments or not self.ready_for_rescue(robot):
                continue
            if now < self.cooperative_retry_at.get(robot,0.):
                continue
            position = self.pose(robot)
            if position is None or not self.joint.node.nav[robot].server_is_ready():
                continue
            goal = state['goal']
            if any(not self.compatible(goal, assignment['goal']) for assignment in self.held_assignments.values()):
                continue
            peer = next(r for r in self.robots if r != robot)
            other = self.pose(peer)
            probable = (state['code'] in (104,105,106,107,208) and not state['repositioned']
                        and other is not None and self.nearby_blocker(
                            position, goal, other, settings['nearby_radius_m'], settings['corridor_half_width_m']))
            if probable:
                peer_busy = (peer in self.held_assignments or peer in self.pending
                             or self.states.get(peer,{}).get('phase') != 'IDLE')
                if peer_busy:
                    if state['deadline'] is None:
                        state['deadline'] = now+settings['busy_peer_wait_s']
                        self.event('COOPERATIVE_WAIT_FOR_PEER', robot=robot, peer=peer,
                                   wait_s=settings['busy_peer_wait_s'])
                    if now < state['deadline']:
                        continue
                    if self.reposition_for_parking(robot, position, other, settings):
                        state['repositioned'] = True
                        continue
                else:
                    self.event('COOPERATIVE_RETRY_FOR_NAV2_YIELD', robot=robot, peer=peer, goal=goal)
            self.parking_recovery.pop(robot)
            self.retried_parking.add((robot, goal['x'], goal['y']))
            self._send(robot, goal, position, 'cooperative_parking')
            self.cooperative_goals[robot] = goal

    def preempt_for_singles(self):
        if self.joint_started or not self.cooperative_goals:
            return
        active = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
        waiting = [goal for marker, goal in self.remaining.items() if marker not in active]
        if not waiting or self.preempted_robot in self.held_assignments:
            self.preempted_robot = None
        if (not waiting or self.preempted_robot is not None
                or any(r not in self.held_assignments and self.ready_for_rescue(r) for r in self.robots)
                or self.map is None):
            return
        poses = {r:self.pose(r) for r in self.robots}
        if any(p is None for p in poses.values()):
            return
        choices = []
        for robot in self.cooperative_goals:
            entry = self.pending.get(robot)
            if entry is not None and entry['cancel_reason'] is not None:
                return  # Wait for the confirmed terminal result before any second preemption.
            options = [g for target in waiting if self.policy.eligibility(robot, target, time.monotonic()) == 'eligible'
                       for g in self.rescue_options(robot, target, poses)]
            if options:
                choices.append((min(distance(poses[robot],g) for g in options),
                                robot in self.cooperative_arrivals, robot))
        if not choices:
            return
        robot = min(choices)[2]
        self.preempted_robot = robot
        if robot in self.pending:
            self._cancel(self.pending[robot], 'target_updated')
        else:
            self.cooperative_goals.pop(robot)
            self.cooperative_arrivals.discard(robot)
        self.event('COOPERATIVE_PREEMPTED', robot=robot, target_id=self.cooperative_id)

    def start_cooperative_target(self, now):
        self.cooperative_id = self.cooperative_ids.pop(0)
        joint = self.joint
        node = joint.node
        node.c['target_id'] = self.cooperative_id
        node.target = joint.joint_target(node.targets)
        node.target_observation_floor = node.targets.get('stamp_ns', 0)
        node.refresh_target(force=True)
        self.assignment_deadline = min(self.work_deadline, now+node.c['wall_timeout_s'])
        self.event('COOPERATIVE_TARGET_SELECTED', target_id=self.cooperative_id)
        self.cooperative_failures.clear()
        self.cooperative_retry_at.clear()
        self.parking_recovery.clear()
        self.retried_parking.clear()
        self.cooperative_navigation_failures.clear()
        self.cooperative_repairs = 0
        joint.joint_check_started = None
        joint.alignment_started = None
        joint.joint_corrections = []
        joint.reset_dwell()

    def park_cooperative_robots(self, now):
        joint = self.joint
        if not joint or (not self.cooperative_ids and self.cooperative_id is None):
            return
        active = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
        if self.remaining.keys() - active or self.map is None:
            return
        poses = {}
        for robot in self.robots:
            if (robot in self.held_assignments or robot in self.parking_recovery or not self.ready_for_rescue(robot)
                    or now < self.cooperative_retry_at.get(robot, 0.)
                    or not joint.node.nav[robot].server_is_ready()):
                continue
            pose = self.pose(robot)
            if pose is not None:
                poses[robot] = pose
        if not poses:
            return
        if self.cooperative_id is None:
            self.start_cooperative_target(now)
        try:
            pairs = parking_pairs(self.map, joint.node.target, joint.node.footprint, joint.node.c)
        except ValueError:
            return
        ranked = []
        locked = self.cooperative_goals | {r:state['goal'] for r,state in self.parking_recovery.items()}
        for a, b in pairs:
            for pair in ((a,b),(b,a)):
                goals = {r: dict(x=p[0], y=p[1], yaw=p[2], target_id=self.cooperative_id,
                                 cooperative=True) for r,p in zip(self.robots,pair)}
                if any(any(distance(g,old)<.04 for old in self.cooperative_failures.get(r, []))
                       for r,g in goals.items()):
                    continue
                if any(distance(goals[r], p)>1e-6 or
                       abs(math.remainder(goals[r]['yaw']-p['yaw'], 2*math.pi))>1e-6
                       for r,p in locked.items()):
                    continue
                for r,p in locked.items():
                    goals[r] = p
                # Keep in-flight single-rescue reservations clear of the parking robot.
                safe = [r for r in poses if all(
                    self.compatible(goals[r], entry['goal']) for entry in self.held_assignments.values())]
                if not safe:
                    continue
                # The unused slot only proves that a compatible second parking
                # pose exists. Score approaches that can be dispatched now.
                costs = [distance(poses[r], goals[r]) for r in safe]
                ranked.append((rescue_approach_score(costs), goals, safe))
        if not ranked:
            if self.cooperative_arrivals and not self.pending:
                # Locked pairing is exhausted. Release the stopped parking slot
                # so the next dispatch may choose a different pair.
                for robot in list(self.cooperative_arrivals):
                    self.cooperative_goals.pop(robot)
                self.cooperative_arrivals.clear()
            return
        _, goals, robots = min(ranked, key=lambda item: item[0])
        for robot in robots:
            goal = goals[robot]
            self._send(robot, goal, poses[robot], 'cooperative_parking')
            self.cooperative_goals[robot] = goal

    def check_joint_rescue(self, now):
        if self.cooperative_id is None:
            return
        joint = self.joint
        exhausted = (any(count > joint.node.c.get('navigation_retries',2)
                         for count in self.cooperative_navigation_failures.values())
                     or self.cooperative_repairs > joint.node.c.get('rescue_repair_rounds',3))
        if exhausted or now >= self.assignment_deadline:
            for entry in self.pending.values():
                if entry['goal'].get('cooperative') or entry['goal'].get('reposition'):
                    self._cancel(entry, 'target_updated')
            if any(e['goal'].get('cooperative') or e['goal'].get('reposition') for e in self.pending.values()):
                return
            reason = 'Cooperative rescue retry budget exhausted' if exhausted else 'Cooperative rescue time budget exhausted'
            self.skip(self.cooperative_id, reason)
        elif self.cooperative_arrivals == set(self.robots):
            joint.selected = [self.pose_values(self.cooperative_goals[r]) for r in self.robots]
            try:
                state = joint.invoke('check_rescue')
                self.joint_started = self.joint_started or joint.dwell.start is not None
                if state['complete']:
                    joint.result_path = self.directory/f'cooperative-target-{self.cooperative_id}.json'
                    joint.invoke('record_success')
                    self.completed[self.cooperative_id] = json.loads(joint.result_path.read_text())
                elif state.get('needs_correction'):
                    joint.invoke('correct')
                    return
                else:
                    return
            except Exception as error:
                if getattr(error, 'category', '') in ('fatal', 'budget_exhausted'):
                    raise
                # Preserve the car still inside tolerance and retry only rejected parking slots.
                self.cooperative_repairs += 1
                self.event('COOPERATIVE_CHECK_FAILED', target_id=self.cooperative_id, reason=str(error))
                failed = set(joint.failed_parking) & set(self.cooperative_goals)
                for robot in failed or set(self.cooperative_goals):
                    self.cooperative_failures.setdefault(robot, []).append(self.cooperative_goals.pop(robot))
                    self.cooperative_arrivals.discard(robot)
                joint.failed_parking.clear()
                joint.joint_check_started = None
                joint.alignment_started = None
                joint.reset_dwell()
                self.joint_started = False
                return
        else:
            return
        self.cooperative_goals.clear()
        self.cooperative_arrivals.clear()
        self.parking_recovery.clear()
        self.cooperative_id = None
        self.joint_started = False

    def advance_rescues(self):
        if self.accept_late_targets:
            self.discover_single_targets()
        super().advance_rescues()
        for robot in set(self.cooperative_goals) - self.cooperative_arrivals - self.pending.keys():
            # Confirmed cancellation of a preempted parking goal freed this slot.
            self.cooperative_goals.pop(robot)
        for robot in list(self.cooperative_arrivals):
            state = self.states.get(robot, {})
            if state.get('phase') != 'IDLE' and state.get('arrival_policy') == 'position':
                # A peer yield moved a car previously marked parked. Its
                # existing authority action owns the slot until it ends.
                self.cooperative_arrivals.remove(robot)
                self.cooperative_goals.pop(robot, None)
                self.event('COOPERATIVE_PARKING_RELEASED_FOR_YIELD', robot=robot)
        self.check_joint_rescue(time.monotonic())
        return dict(complete=False)

    def dispatch_rescues(self):
        now = time.monotonic()
        if now < self.work_deadline:
            super().dispatch_rescues()
            self.preempt_for_singles()
            active = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
            if self.parking_recovery and not self.remaining.keys() - active:
                self.recover_parking(now)
            self.park_cooperative_robots(now)
        else:
            for marker in self.cooperative_ids:
                self.skip(marker, 'Fleet rescue budget exhausted')
            self.cooperative_ids.clear()
        return dict(complete=False)

    def check_complete(self):
        return dict(complete=not (self.remaining or self.cooperative_ids or
                                  self.cooperative_id is not None or self.pending))

    def close(self):
        try:
            super().close()
        finally:
            if self.joint is not None:
                self.joint.node.destroy_node()

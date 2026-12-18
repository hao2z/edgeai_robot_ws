"""Task 2A rolling dispatch. One owner for single and paired rescue slots."""
import json
from itertools import combinations, permutations
import math
import time
from contextlib import contextmanager
from copy import deepcopy

from edgeai_nav.fleet_config import parking_geometry
from edgeai_tasks.cooperative_policy import parking_pairs
from edgeai_tasks.fleet_assignment import distance, rescue_approach_score
from edgeai_tasks.fleet_rescue import FleetRescueUnits
from edgeai_tasks.rescue_policy import select_goal
from edgeai_tasks.live_instructions import LiveInstructions
from edgeai_tasks.single_rescue import live_graph_registry
import yaml


class MixedRescueUnits(LiveInstructions, FleetRescueUnits):
    task_name = 'fleet_rescue'
    result_name = 'fleet-rescue-result.json'
    target_fields = ('cooperative_goals', 'cooperative_arrivals', 'cooperative_failures',
        'cooperative_retry_at', 'retried_parking',
        'cooperative_navigation_failures', 'cooperative_repairs', 'cooperative_check_retry_at',
        'preempted_robot', 'assignment_deadline', 'joint_started', 'cooperative_id', 'joint',
        'parking_block_reason')
    def __init__(self, config, unit_factory, *, accept_late_targets=True):
        self.accept_late_targets = accept_late_targets
        super().__init__(config, unit_factory)
        config = self.c
        self.unit_factory=unit_factory
        self.instruction_revision=config.get('instruction_options',{}).get('revision',0)
        self.deadline = self.now() + config['task_timeout_s']['fleet_rescue']
        self.work_deadline = self.deadline - 10.
        for child in self.children.values():
            child.node.deadline = self.deadline
        self.required = {t['id']: t['type'] for t in config['required_targets']}
        self.requested = set(config['requested_target_ids'])
        self.cooperative_ids = sorted(i for i in self.requested
                                      if self.required[i] == 'cooperative' and i not in self.completed_target_ids())
        self.cooperative_goals = {}
        self.cooperative_arrivals = set()
        self.cooperative_failures = {}
        self.cooperative_retry_at = {}
        self.retried_parking = set()
        self.cooperative_navigation_failures = {}
        self.cooperative_repairs = 0
        self.cooperative_check_retry_at = 0.
        self.preempted_robot = None
        self.assignment_deadline = None
        self.joint_started = False
        self.cooperative_id = None
        self.joint = None
        self.parking_block_reason = None
        handover = self.directory/'handover-targets.json'
        self.map_binding = (json.loads(handover.read_text()).get('map_binding', {})
                            if not config.get('mapping', {}).get('continuous') and handover.is_file() else {})
        self.cooperative_targets = {}
        # Parking arrival uses the same tolerance as the Nav2 cooperative goal checker.
        navigation = yaml.safe_load((self.directory/'nav2-runtime.yaml').read_text())
        checker = navigation['controller_server']['ros__parameters'].get('cooperative_goal_checker', {})
        self.parking_tolerance = (float(checker.get('xy_goal_tolerance', .1)),
                                  float(checker.get('yaw_goal_tolerance', .2)))
        # Last start fault per (robot, target, parking x, parking y): the robot pose then.
        self.start_fault_poses = {}
        for marker in self.cooperative_ids:
            self.add_cooperative_context(marker)

    def add_cooperative_context(self, marker):
            config=self.c
            fleet = dict(config['fleet'], task_robots=dict(config['fleet']['task_robots'],
                         cooperative_rescue=list(self.robots)))
            joint = self.unit_factory('cooperative_rescue',
                                dict(config, fleet=fleet, requested_target_ids=[marker],
                                     cooperative_instance='cooperative_rescue_'+str(marker)))
            node = joint.node
            node.deadline = self.deadline
            node.targets = config.get('instruction_registry') or json.loads((self.directory/'cooperative-targets.json').read_text())
            navigation = yaml.safe_load((self.directory/'nav2-runtime.yaml').read_text())
            node.footprint = parking_geometry(navigation, node.c)
            spec=config.get('instruction_tasks',{}).get(str(marker),{})
            node.c.update({k:v for k,v in spec.items() if k in ('radius_m','dwell_s')})
            node.c['required_robot_count']=spec.get('robot_count',2)
            joint.reset_dwell()
            self.data_nodes.append(node)
            if self.node.executor is not None:
                self.node.executor.add_node(node)
            node.pump_peers = lambda node=node: self._pump_except(node)
            self.cooperative_targets[marker] = dict(cooperative_goals={},cooperative_arrivals=set(),
                cooperative_failures={},cooperative_retry_at={},retried_parking=set(),
                cooperative_navigation_failures={},cooperative_repairs=0,cooperative_check_retry_at=0.,
                preempted_robot=None,assignment_deadline=None,joint_started=False,cooperative_id=None,joint=joint,
                parking_block_reason=None)

    def cooperative_count(self):
        return self.joint.node.c.get('required_robot_count',2)

    @contextmanager
    def target_context(self, marker):
        """Reuse the same parking/check policy with independent per-target state."""
        previous = {key:getattr(self, key) for key in self.target_fields}
        for key, value in self.cooperative_targets[marker].items():
            setattr(self, key, value)
        previous_marker = getattr(self, 'context_target', None)
        self.context_target = marker
        try:
            yield
        finally:
            self.cooperative_targets[marker].update({key:getattr(self, key) for key in self.target_fields})
            for key, value in previous.items():setattr(self, key, value)
            self.context_target = previous_marker

    def reserved_cooperative(self):
        goals = {}
        for marker, context in self.cooperative_targets.items():
            if marker == getattr(self, 'context_target', None):
                goals.update(self.cooperative_goals)
            else:
                goals.update(context['cooperative_goals'])
        return goals

    def member_removed(self, robot):
        for marker in self.cooperative_targets:
            with self.target_context(marker):
                affected = robot in self.cooperative_goals
                self.cooperative_goals.pop(robot, None)
                self.cooperative_arrivals.discard(robot)
                self.joint.node.sequences.pop(robot, None)
                if affected:
                    self.joint.reset_dwell()
                    self.joint.joint_check_started = None
                    self.joint_started = False
                    self.event('COOPERATIVE_MEMBER_RELEASED', robot=robot, target_id=marker)

    def acquire(self):
        result = super().acquire()
        for context in self.cooperative_targets.values():
            context['joint'].node.sequences = dict(self.expected)
            context['joint'].has_control = True
        return result

    def select_targets(self):
        requested = self.c['requested_target_ids']
        self.c['requested_target_ids'] = [i for i in requested if self.required[i] == 'single']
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
        continuous = self.c.get('mapping', {}).get('continuous', False)
        if continuous:
            if not live_graph_registry(live, frozen.get('map_binding') or binding):
                return
            live = frozen
        elif not (binding.get('finalized') and current.get('finalized') and
                current.get('mode') == 'fixed_map' and current.get('epoch') == binding.get('epoch')):
            return
        instructed = self.c.get('instruction_tasks')
        for row in live.get('targets', []):
            marker = row.get('id')
            # Task 2B executes only instructed targets. A resumed session has no
            # local rescue record for earlier 2A targets; admitting them here made
            # dispatch look up instruction_tasks[str(marker)] and stall (KeyError '8').
            if instructed and str(marker) not in instructed:
                continue
            if (self.required.get(marker) != 'single' or marker in self.remaining
                    or marker in self.completed_target_ids()
                    or (marker in self.skipped and self.skipped[marker]['category'] != 'not_localized')
                    or (self.directory/f'rescue-target-{marker}.json').is_file()):
                continue
            try:
                goal = select_goal(dict(first.c, target_id=marker), live)
            except ValueError:
                continue
            self.skipped.pop(marker, None)
            self.remaining[marker] = goal
            for child in (() if continuous else self.children.values()):
                node = child.node
                registry = node.read_target_registry(allow_handover=True) or frozen
                if not any(t['id'] == marker for t in registry.get('targets', [])):
                    node.rescue_target_registry = dict(registry, targets=[*registry.get('targets', []), row])
            self.event('LATE_TARGET_AVAILABLE', target_id=marker)

    def ready_for_rescue(self, robot):
        return (robot not in self.reserved_cooperative() and robot not in self.pending
                and super().ready_for_rescue(robot))

    def rescue_options(self, robot, goal, poses, **kwargs):
        options = super().rescue_options(robot, goal, poses, **kwargs)
        return [p for p in options if all(self.compatible(p, reserved)
                                         for peer,reserved in self.reserved_cooperative().items() if peer != robot)]

    def navigation_client(self, robot, goal):
        return (self.cooperative_targets[goal['target_id']]['joint'].node.nav[robot]
                if goal.get('cooperative') else super().navigation_client(robot, goal))

    def action_succeeded(self, robot, entry):
        self.finish_navigation_window(robot,entry)
        if robot in getattr(self,'quarantined',{}):return
        if entry['goal'].get('cooperative'):
            with self.target_context(entry['goal']['target_id']):
                return self.cooperative_action_succeeded(robot, entry)
        return super().action_succeeded(robot, entry)

    def cooperative_action_succeeded(self, robot, entry):
        if entry['goal'].get('cooperative'):
            self.cooperative_arrivals.add(robot)
            self.cooperative_navigation_failures[robot] = 0
            if len(self.cooperative_arrivals) == self.cooperative_count():
                self.joint.navigation_after = self.now_ns()/1e9
                self.joint.joint_check_started = None
                self.joint.reset_dwell()
        else:
            super().action_succeeded(robot, entry)

    def _failure(self, robot, entry, reason):
        self.finish_navigation_window(robot,entry)
        if not entry['goal'].get('cooperative'):
            return super()._failure(robot, entry, reason)
        with self.target_context(entry['goal']['target_id']):
            return self.cooperative_failure(robot, entry, reason)

    def parked_in_place(self, robot, goal):
        """Parking pose the robot already satisfies, or None.

        Matches the Nav2 goal checker. When heading is not a rescue condition, a
        robot inside the position tolerance also counts if its actual footprint
        stays compatible with the other reserved parking slots; the slot is then
        moved to the actual pose so later pairing checks use real geometry.
        """
        pose = self.pose(robot) if goal is not None else None
        if pose is None or pose.get('yaw') is None:
            return None
        xy, yaw = getattr(self, 'parking_tolerance', (.1, .2))
        if distance(pose, goal) > xy:
            return None
        if abs(math.remainder(pose['yaw']-goal['yaw'], 2*math.pi)) <= yaw:
            return goal
        if self.joint.node.c.get('heading_required', True):
            return None
        actual = dict(goal, x=pose['x'], y=pose['y'], yaw=pose['yaw'])
        others = [g for peer, g in self.reserved_cooperative().items() if peer != robot]
        others += [e['goal'] for peer, e in self.held_assignments.items() if peer != robot]
        return actual if all(self.compatible(actual, other) for other in others) else None

    def mark_parked(self, robot, goal, reason):
        self.cooperative_goals[robot] = goal
        self.cooperative_navigation_failures[robot] = 0
        self.cooperative_arrivals.add(robot)
        if len(self.cooperative_arrivals) == self.cooperative_count():
            self.joint.navigation_after = self.now_ns()/1e9
            self.joint.joint_check_started = None
            self.joint.reset_dwell()
        self.settle_until[robot] = self.now_ns()+int(self.settings['settle_s']*1e9)
        self.event('COOPERATIVE_PARKED_IN_PLACE', robot=robot, goal=goal, reason=reason)

    def cooperative_failure(self, robot, entry, reason):
        code = entry['record'].get('error_code')
        start_fault = code in (101,102,201,202,203,205)
        if start_fault and (parked := self.parked_in_place(robot, self.cooperative_goals.get(robot))):
            # Typical case: Start occupied right at the parking pose. The robot
            # already satisfies the slot; navigating again cannot improve it.
            entry['record'].update(state='SUCCEEDED', reason='already inside parking tolerance')
            self.mark_parked(robot, parked, f'start fault {code} inside parking tolerance')
            return
        goal = self.cooperative_goals.pop(robot, None)
        self.cooperative_arrivals.discard(robot)
        # A terminal navigation failure frees this slot, including start faults.
        # Preserve the partner's arrival, but let another idle car take over.
        self.joint_started = False
        self.joint.reset_dwell()
        now = self.now()
        # A start fault needs time for the local costmap/peer to change; an
        # immediate identical resend fails again within a second.
        delay = self.settings.get('start_fault_retry_s', 3.) if start_fault else self.settings['settle_s']
        self.cooperative_retry_at[robot] = now+max(delay, self.settings['settle_s'])
        self.cooperative_navigation_failures[robot] = self.cooperative_navigation_failures.get(robot,0)+1
        if goal is not None:
            key = (robot, goal['x'], goal['y'])
            # Planner/controller setup, TF and start failures do not prove
            # that the reserved destination is bad -- unless the same start
            # fault repeats without the robot moving (BT recovery found no safe
            # motion). Then choose another slot instead of resending this one.
            stuck = False
            if start_fault and (pose := self.pose(robot)) is not None:
                poses = self.__dict__.setdefault('start_fault_poses', {})
                fault_key = (robot, self.cooperative_id, goal['x'], goal['y'])
                previous = poses.get(fault_key)
                stuck = (previous is not None and
                         distance(pose, previous) < self.settings.get('start_fault_same_pose_m', .05))
                poses[fault_key] = pose
            if (not self.cooperative_available(robot) or code in (204,206) or stuck
                    or (not start_fault and key in self.retried_parking)):
                self.reject_parking(robot, goal)
        entry['record'].update(state='FAILED', reason=reason)
        self.event('COOPERATIVE_PARKING_FAILED', robot=robot, goal=goal, error_code=code, reason=reason)
        self.event('COOPERATIVE_SLOT_RELEASED', robot=robot, target_id=self.cooperative_id,
                   reason='Navigation ended unsuccessfully; replacement may be assigned')

    def reject_parking(self, robot, goal):
        self.cooperative_failures.setdefault(robot, []).append(goal)
        self.event('COOPERATIVE_PARKING_REJECTED', robot=robot, goal=goal)

    def cooperative_available(self, robot):
        return self.cooperative_navigation_failures.get(robot,0) <= self.joint.node.c.get('navigation_retries',2)

    def preempt_for_singles(self):
        if self.joint_started or not self.cooperative_goals:
            return
        active = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
        waiting = [goal for marker, goal in self.remaining.items() if marker not in active and self.target_ready(marker)]
        if not waiting or self.preempted_robot in self.held_assignments:
            self.preempted_robot = None
        if (not waiting or self.preempted_robot is not None
                or any(r not in self.held_assignments and self.ready_for_rescue(r) for r in self.robots)
                or self.map is None):
            return
        poses = {r:p for r in self.robots if (p:=self.pose(r)) is not None}
        choices = []
        for robot in self.cooperative_goals:
            if robot not in poses:
                continue
            entry = self.pending.get(robot)
            if entry is not None and entry['cancel_reason'] is not None:
                return  # Wait for the confirmed terminal result before any second preemption.
            options = [g for target in waiting if self.policy.eligibility(robot, target, self.now()) == 'eligible'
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
        self.cooperative_id = self.context_target
        self.cooperative_ids.remove(self.cooperative_id)
        joint = self.joint
        node = joint.node
        node.c['target_id'] = self.cooperative_id
        node.target = joint.joint_target(node.targets)
        node.target_observation_floor = node.targets.get('stamp_ns', 0)
        node.refresh_target(force=True)
        if node.c.get('continuous_mapping'):
            joint.parking_target = dict(node.target)
        self.assignment_deadline = min(self.work_deadline, now+node.c['execution_timeout_s'])
        self.parking_block_reason = None
        self.event('COOPERATIVE_TARGET_SELECTED', target_id=self.cooperative_id,
                   radius_m=node.c['radius_m'], dwell_s=node.c['dwell_s'],
                   robot_count=self.cooperative_count())
        self.cooperative_failures.clear()
        self.cooperative_retry_at.clear()
        self.retried_parking.clear()
        self.cooperative_navigation_failures.clear()
        self.cooperative_repairs = 0
        self.cooperative_check_retry_at = 0.
        joint.joint_check_started = None
        joint.alignment_started = None
        joint.joint_corrections = []
        joint.reset_dwell()

    def park_cooperative_robots(self, now):
        if self.context_target in getattr(self,'instruction_blocked_targets',set()):
            return
        joint = self.joint
        if not joint or (not self.cooperative_ids and self.cooperative_id is None):
            return
        # Only navigating and arrived robots own slots. A confirmed failure
        # releases its slot so another eligible robot can replace it.
        locked = self.cooperative_goals
        count=self.cooperative_count()
        if self.joint_started or len(locked) >= count:
            return
        active = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
        if (not self.c.get('instruction_tasks') and any(self.target_ready(marker) and marker not in active for marker in self.remaining)) or self.map is None:
            return
        if self.cooperative_id is None and (self.context_target not in self.cooperative_ids
                                           or not self.target_ready(self.context_target)):
            return
        if self.cooperative_id is None:
            if not any(self.ready_for_rescue(robot) for robot in self.robots):
                return
            self.start_cooperative_target(now)
        if joint.node.c.get('continuous_mapping') and (
                not joint.node.target_ready or any(
                    r in self.pending and self.pending[r]['cancel_reason'] is not None for r in locked)):
            return
        poses = {}
        allowed = self.c.get('instruction_tasks', {}).get(str(self.cooperative_id), {}).get('robots') or self.robots
        eligible = [r for r in self.robots if r in allowed and self.cooperative_available(r)]
        required=set(self.c.get('instruction_tasks',{}).get(str(self.cooperative_id),{}).get('required_robots',[]))
        eligible=[r for r in eligible if r in required or not any(
            r in spec.get('required_robots',[]) and int(marker)!=self.cooperative_id
            and int(marker) not in self.completed and int(marker) not in self.skipped
            and self.target_ready(int(marker)) for marker,spec in self.c.get('instruction_tasks',{}).items())]
        for robot in eligible:
            if (robot in self.held_assignments or not self.ready_for_rescue(robot)
                    or self.timeout_cooling(robot,self.cooperative_id)
                    or now < self.cooperative_retry_at.get(robot, 0.)
                    or not joint.node.nav[robot].server_is_ready()):
                continue
            pose = self.pose(robot)
            if pose is not None:
                poses[robot] = pose
        if not poses:
            return
        try:
            pairs = parking_pairs(self.map, joint.node.target, joint.node.footprint,
                dict(joint.node.c,retained_parking_poses=[self.pose_values(g) for g in locked.values()]))
        except ValueError as error:
            reason = str(error)
            if reason != getattr(self, 'parking_block_reason', None):
                self.event('COOPERATIVE_PARKING_UNAVAILABLE', target_id=self.cooperative_id,
                           reason=reason, radius_m=joint.node.c.get('radius_m'),
                           robot_count=count, eligible_robots=eligible)
            self.parking_block_reason = reason
            return
        self.parking_block_reason = None
        ranked = []
        for pair in pairs:
            for robots in permutations(eligible,count):
                required=set(self.c.get('instruction_tasks',{}).get(str(self.cooperative_id),{}).get('required_robots',[]))
                if not required<=set(robots):
                    continue
                if not locked.keys() <= set(robots) or not any(r in poses for r in robots):
                    continue
                goals = {r: dict(x=p[0], y=p[1], yaw=p[2], target_id=self.cooperative_id,
                                 cooperative=True) for r,p in zip(robots,pair)}
                # A failed slot excludes its neighbourhood: 5° ring steps put the next
                # candidate a few cm away, which repeated the same blocked approach
                # (real test 2026-12-15, target 10: A/B 5 cm apart for minutes).
                exclusion=joint.node.c.get('failed_slot_exclusion_m',.25)
                if any(any(distance(g,old)<exclusion for old in self.cooperative_failures.get(r, []))
                       for r,g in goals.items() if r not in locked):
                    continue
                if any(distance(goals[r], p)>1e-6 or
                       abs(math.remainder(goals[r]['yaw']-p['yaw'], 2*math.pi))>1e-6
                       for r,p in locked.items()):
                    continue
                for r,p in locked.items():
                    goals[r] = p
                # Keep in-flight single-rescue reservations clear of the parking robot.
                safe = [r for r in robots if r in poses and all(
                    self.compatible(goals[r], entry['goal']) for entry in self.held_assignments.values())
                    and all(self.compatible(goals[r], g) for peer,g in self.reserved_cooperative().items()
                            if peer != r and peer not in locked)]
                if not safe:
                    continue
                # The unused slot only proves that a compatible second parking
                # pose exists. Score approaches that can be dispatched now.
                costs = [distance(poses[r], goals[r]) for r in safe]
                # Prefer an available replacement over repeating a failed car;
                # distance still ranks equally reliable candidates.
                failures = sum(self.cooperative_navigation_failures.get(r, 0) for r in safe)
                # Prefer well separated slots: the closest pair let the first parked
                # robot block the partner's approach in a corner (2026-12-15).
                spread = min((distance(goals[u], goals[v]) for u,v in combinations(goals, 2)), default=0.)
                crowded = spread < joint.node.c.get('preferred_separation_m', .60)
                ranked.append(((failures, crowded, rescue_approach_score(costs)), goals, safe))
        if not ranked:
            if self.cooperative_arrivals and not self.pending:
                # Locked pairing is exhausted. Release the stopped parking slot
                # so the next dispatch may choose a different pair.
                for robot in list(self.cooperative_arrivals):
                    self.cooperative_goals.pop(robot)
                    self.event('COOPERATIVE_PARKING_RELEASED', robot=robot,
                               target_id=self.cooperative_id, reason='No compatible partner parking candidate')
                self.cooperative_arrivals.clear()
            return
        _, goals, robots = min(ranked, key=lambda item: item[0])
        for robot in robots:
            goal = goals[robot]
            if (parked := self.parked_in_place(robot, goal)):
                # Already satisfies this slot: Nav2 would only risk Start occupied.
                self.mark_parked(robot, parked, 'dispatched slot already satisfied')
                continue
            if self.cooperative_navigation_failures.get(robot, 0):
                self.retried_parking.add((robot, goal['x'], goal['y']))
            self._send(robot, goal, poses[robot], 'cooperative_parking')
            self.cooperative_goals[robot] = goal

    def check_joint_rescue(self, now):
        if self.cooperative_id is None:
            return
        joint = self.joint
        allowed = self.c.get('instruction_tasks', {}).get(str(self.cooperative_id), {}).get('robots') or self.robots
        exhausted = (sum(self.cooperative_available(r) for r in allowed) < self.cooperative_count()
                     or self.cooperative_repairs > joint.node.c.get('rescue_repair_rounds',3))
        if exhausted or now >= self.assignment_deadline:
            for entry in self.pending.values():
                if entry['goal'].get('cooperative'):
                    self._cancel(entry, 'target_updated')
            if any(e['goal'].get('cooperative') for e in self.pending.values()):
                return
            reason = 'Cooperative rescue retry budget exhausted' if exhausted else 'Cooperative rescue time budget exhausted'
            self.skip(self.cooperative_id, reason)
        elif len(self.cooperative_arrivals) == self.cooperative_count():
            if now < getattr(self, 'cooperative_check_retry_at', 0.):
                return
            joint.joint_robots = tuple(sorted(self.cooperative_arrivals))
            joint.selected = [self.pose_values(self.cooperative_goals[r]) for r in joint.joint_robots]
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
                if any(r not in self.enabled_robots for r in joint.joint_robots):
                    # An acknowledged runtime withdrawal invalidates this dwell,
                    # not the remaining fleet task. Release its slot next tick.
                    joint.fatal_reason = None
                    joint.reset_dwell()
                    self.joint_started = False
                    return
                if getattr(error, 'category', '') in ('fatal', 'budget_exhausted'):
                    for robot in joint.joint_robots:
                        self.quarantine(robot,'Cooperative check failed: '+str(error))
                    joint.fatal_reason=None
                    return
                # Preserve the car still inside tolerance and retry only rejected parking slots.
                self.cooperative_repairs += 1
                self.cooperative_check_retry_at = now+self.settings['settle_s']
                self.event('COOPERATIVE_CHECK_FAILED', target_id=self.cooperative_id, reason=str(error))
                failed = set(joint.failed_parking) & set(self.cooperative_goals)
                # Missing/stale evidence does not establish a bad parking slot.
                # Retry the check with the same pair unless it identifies a vehicle.
                for robot in failed:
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
        self.cooperative_id = None
        self.joint_started = False

    def advance_rescues(self):
        self.apply_live_instruction()
        if self.accept_late_targets:
            self.discover_single_targets()
        super().advance_rescues()
        for marker, spec in self.c.get('instruction_tasks', {}).items():
            marker = int(marker)
            if marker in self.completed or marker in self.skipped:
                continue
            if any(int(dep.removeprefix('target_')) in self.skipped for dep in spec['requires_success']):
                if marker in self.cooperative_ids:self.cooperative_ids.remove(marker)
                self.skip(marker, 'Prerequisite task failed', category='dependency_failed')
        for marker in self.cooperative_targets:
            if marker in getattr(self,'instruction_blocked_targets',set()):
                continue
            with self.target_context(marker):
                self.advance_cooperative()
        return dict(complete=False)

    def advance_cooperative(self):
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
        if self.cooperative_id is not None and self.joint.node.c.get('continuous_mapping'):
            joint = self.joint
            node = joint.node
            node.refresh_target()
            if not self.joint_started and node.target_ready:
                previous = joint.parking_target
                target = node.target
                shift = distance(previous, target)
                angle = abs(math.remainder(target['yaw']-previous['yaw'], 2*math.pi))
                if (shift >= node.c.get('target_update_distance_m', .10)
                        or angle >= node.c.get('target_update_yaw_rad', .25)):
                    for robot in list(self.cooperative_goals):
                        if robot in self.pending:
                            self._cancel(self.pending[robot], 'target_updated')
                        else:
                            self.cooperative_goals.pop(robot)
                            self.cooperative_arrivals.discard(robot)
                    joint.parking_target = dict(target)
                    joint.reset_dwell()
        self.check_joint_rescue(self.now())

    def dispatch_rescues(self):
        now = self.now()
        if now < self.work_deadline:
            for marker in self.cooperative_targets:
                with self.target_context(marker):
                    if self.c.get('instruction_tasks') and self.prefer_cooperative():
                        self.park_cooperative_robots(now)
            super().dispatch_rescues()
            # Each cooperative target owns exactly two independent slots. A third
            # free car may stage at another target while a pair is travelling.
            candidates = [m for m in self.cooperative_targets if m not in self.completed and m not in self.skipped]
            registry = next(iter(self.cooperative_targets.values()))['joint'].node.targets if candidates else {}
            targets = {t['id']:t for t in registry.get('targets', [])}
            def nearest(marker):
                allowed = self.c.get('instruction_tasks', {}).get(str(marker), {}).get('robots') or self.robots
                return min((distance(p, targets[marker]) for r in allowed
                            if self.ready_for_rescue(r) and (p:=self.pose(r)) is not None), default=math.inf)
            for marker in sorted(candidates, key=nearest):
                with self.target_context(marker):
                    if not self.c.get('instruction_tasks'):
                        self.preempt_for_singles()
                    self.park_cooperative_robots(now)
        else:
            for marker in self.cooperative_ids:
                self.skip(marker, 'Fleet rescue budget exhausted')
            self.cooperative_ids.clear()
        return dict(complete=False)

    def prefer_cooperative(self):
        """Compare ready work for free robots using mean approach distance."""
        if (self.cooperative_id is None and not self.cooperative_ids) or len(self.cooperative_goals)>=self.cooperative_count():
            return False
        poses={r:self.pose(r) for r in self.robots if self.ready_for_rescue(r)}
        poses={r:p for r,p in poses.items() if p is not None}
        specifications=self.c['instruction_tasks']
        single=[]
        for marker,goal in self.remaining.items():
            if not self.target_ready(marker):continue
            allowed=specifications.get(str(marker),{}).get('robots') or self.robots
            single.extend(distance(p,goal) for r,p in poses.items() if r in allowed)
        targets={t['id']:t for t in self.joint.node.targets['targets']} if self.joint else {}
        cooperative=[]
        for marker in [self.context_target]:
            if not self.target_ready(marker):continue
            allowed=specifications.get(str(marker),{}).get('robots') or self.robots
            costs=sorted(distance(p,targets[marker]) for r,p in poses.items() if r in allowed)
            needed=self.cooperative_count()-len(self.cooperative_goals)
            if costs:cooperative.append(sum(costs[:needed])/len(costs[:needed]))
        return bool(cooperative) and min(cooperative)<min(single,default=math.inf)

    def check_complete(self):
        return dict(complete=not (getattr(self,'instruction_blocked_targets',set()) or
                    getattr(self,'instruction_blocked_robots',set()) or
                    self.remaining or self.cooperative_ids or self.pending or self.held_assignments or
                    any(c['cooperative_id'] is not None for c in self.cooperative_targets.values())))

    def close(self):
        try:
            super().close()
        finally:
            for context in self.cooperative_targets.values():
                context['joint'].node.destroy_node()

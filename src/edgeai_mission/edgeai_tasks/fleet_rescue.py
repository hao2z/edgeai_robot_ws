"""Dispatch distinct single-robot targets concurrently using independent rescue checks."""
import json
import math
import time
from pathlib import Path

import yaml

from edgeai_tasks.exploration import ExplorationUnits
from edgeai_tasks.fleet_assignment import distance
from edgeai_tasks.rescue_approach import approaches
from edgeai_tasks.rescue_policy import select_goal
from edgeai_tasks.cooperative_policy import footprint_clear, separated
from edgeai_tasks.rescue_membership import RescueMembership

# Rejections that depend only on the (fixed) map, not on robot state or time.
STATIC_MAP_REJECTIONS = ('destination footprint intersects map obstacle or unknown cells',
                         'all approach footprints intersect map obstacle or unknown cells')


class FleetRescueUnits(RescueMembership, ExplorationUnits):
    task_name = 'single_rescue'
    result_name = 'rescue-result.json'
    event_prefix = 'FLEET_RESCUE_'
    operations = ('acquire', 'select_target', 'advance_rescues',
                  'dispatch_rescues', 'check_complete', 'record_success')

    def __init__(self, c, unit_factory):
        registry_path = Path(c['directory'])/'cooperative-targets.json'
        if c.get('required_targets') and (c.get('instruction_registry') or registry_path.is_file()):
            # Rescue resource requirements belong to the task, not marker geometry.
            registry = json.loads(json.dumps(c.get('instruction_registry') or json.loads(registry_path.read_text())))
            kinds = {t['id']:t['type'] for t in c['required_targets']}
            for target in registry.get('targets', []):
                target['type'] = kinds.get(target['id'], target.get('type'))
            c = dict(c, instruction_registry=registry)
        settings = yaml.safe_load((Path(c['directory'])/'rescue-config.yaml').read_text())
        fleet = c.get('fleet')
        if fleet:
            fleet = dict(fleet, mapping_robots=fleet['localization_robots'])
        super().__init__(dict(c, **({'fleet': fleet} if fleet else {}),
            exploration_timeout_s=settings['execution_timeout_s'],
            exploration_assignment=dict(c.get('exploration_assignment', {}),
                                        **c.get('single_rescue_assignment', {}))))
        self.children = {r:unit_factory('single_rescue', dict(c, robot=r)) for r in self.robots}
        self.setup_membership()
        self.data_nodes = [self.node]+[u.node for u in self.children.values()]
        self.navigation_windows = {}
        self.timeout_cooldowns = {}
        for key, fallback in (('assignment_navigation_timeout_s','navigation_timeout_s'),
                              ('timeout_robot_cooldown_s','failure_cooldown_s')):
            self.settings.setdefault(key,self.settings[fallback])
            if not math.isfinite(self.settings[key]) or self.settings[key] <= 0:
                raise ValueError('rescue_dispatch.'+key+' must be positive')
        self.held_assignments = {}
        self.scheduler_errors = {}
        self.remaining = {}
        self.completed = {}
        self.skipped = {}
        self.waiting_since = {}
        self.candidates = {r:[] for r in self.robots}
        self.work_deadline = self.deadline - min(10., settings['execution_timeout_s']/4)
        geometry = yaml.safe_load((self.directory/'nav2-runtime.yaml').read_text())[
            'global_costmap']['global_costmap']['ros__parameters']
        self.footprint = json.loads(geometry['footprint'])
        self.padding = float(geometry.get('footprint_padding', .01))
        self.pump_peers = lambda:self._pump_except(self.node)
        for u in self.children.values():
            u.node.deadline = self.deadline
            u.node.pump_peers = lambda node=u.node:self._pump_except(node)

    def _pump_except(self, active):
        import rclpy
        for node in self.data_nodes:
            if node is not active:
                for _ in range(8):rclpy.spin_once(node, timeout_sec=0.)
        if getattr(self.node, 'stop_requested', False):
            for u in self.children.values():u.node.stop_requested = True
            return
        # A synchronous terminal correction for one robot must not create a gap
        # in the other robot's stationary dwell samples.
        wall = time.monotonic()
        for robot, entry in self.held_assignments.items():
            child = self.children[robot]
            if (robot in getattr(self,'quarantined',{}) or self.closing or child.node is active or robot in self.pending or child.condition_complete
                    or entry['record']['state'] != 'CHECKING' or 'check_error' in entry
                    or wall < entry.get('next_peer_check', 0.)):
                continue
            entry['next_peer_check'] = wall + .1
            try:
                child.invoke('check_rescue')
            except Exception as error:
                entry['check_error'] = error

    def _save(self):
        path = self.directory/'single_rescue-assignment-result.json'
        tmp = path.with_suffix('.tmp')
        tmp.write_text(json.dumps(dict(success=self.success and not self.skipped, reason=self.fatal_reason,
            assignments=self.assignments, failures=self.failures, failure_history=self.policy.history,
            completed_targets=list(self.completed.values()), skipped_targets=list(self.skipped.values())), indent=2))
        tmp.replace(path)

    def snapshots(self):
        # Camera/search and frontier snapshots do not determine rescue completion.
        return getattr(self, 'candidates', {r:[] for r in self.robots})

    def completed_target_ids(self):
        # Earlier batches remain dependency evidence, never new dispatch work.
        return set(self.completed) | set(self.c.get('instruction_options', {}).get('completed_target_ids', []))

    def target_ready(self, target_id):
        if target_id in self.completed_target_ids():
            return False
        if target_id in getattr(self, 'instruction_blocked_targets', set()):
            return False
        spec = getattr(self, 'c', {}).get('instruction_tasks', {}).get(str(target_id), {})
        return all(int(dep.removeprefix('target_')) in self.completed_target_ids()
                   for dep in spec.get('requires_success', []))

    def pose(self, robot):
        from rclpy.time import Time
        from tf2_ros import TransformException
        pose = super().pose(robot)
        if pose is None:return None
        try:
            q = self.buffer.lookup_transform('map', robot+'/base_footprint', Time()).transform.rotation
            return dict(pose, yaw=math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
        except TransformException:
            return None

    def acquire(self):
        result = super().acquire()
        self._pump_except(self.node)
        for r in self.expected:
            u = self.children[r]
            u.has_control = True
            u.node.expected_sequence = self.expected[r]
            u.node.navigation_started = self.now_ns()/1e9
        return result

    def select_targets(self):
        self.check_owner()
        node = self.children[self.robots[0]].node
        completed = self.completed_target_ids()
        required = [marker for marker in self.c['requested_target_ids'] if marker not in completed]
        if node.c['goal_source'] == 'map_pose':
            goal = node.select_current_goal()
            for target_id in required:
                if target_id==goal['target_id']:
                    self.remaining[target_id] = goal
                else:
                    self.skip(target_id, 'No configured map pose for this target')
        else:
            registry = node.read_target_registry(allow_handover=True) or {}
            for target_id in required:
                try:
                    self.remaining[target_id] = select_goal(dict(node.c, target_id=target_id), registry)
                except ValueError as error:
                    self.skip(target_id, str(error), category='not_localized')
        for marker, spec in self.c.get('instruction_tasks', {}).items():
            if spec.get('operation') == 'navigate' and int(marker) not in completed:
                self.remaining[int(marker)] = dict(spec['map_goal'])
                self.skipped.pop(int(marker), None)
        return dict(target_ids=list(self.remaining))

    def skip(self, target_id, reason, *, category='rescue_incomplete'):
        self.remaining.pop(target_id, None)
        self.waiting_since.pop(target_id, None)
        self.skipped[target_id] = dict(target_id=target_id, reason=reason, category=category)
        self.event('TARGET_SKIPPED', target_id=target_id, reason=reason)

    @staticmethod
    def pose_values(goal):
        return [goal[k] for k in ('x', 'y', 'yaw')]

    def compatible(self, a, b):
        return separated(self.pose_values(a), self.pose_values(b), self.footprint, self.padding)

    def navigation_client(self, robot, goal):
        if self.c.get('instruction_tasks', {}).get(str(goal['target_id']), {}).get('operation') == 'navigate':
            return self.nav[robot]
        return self.children[robot].node.rescue_client

    def _send(self, robot, goal, pose, kind):
        # Refreshing a target/parking pose must not restart this robot's budget.
        key = (robot,goal['target_id'])
        windows = getattr(self,'navigation_windows',None)
        if windows is None:self.navigation_windows = windows = {}
        for previous in list(windows):
            if previous[0] == robot and previous != key:windows.pop(previous)
        start = windows.setdefault(key,self.now())
        super()._send(robot,goal,pose,kind)
        self.pending[robot]['rescue_navigation_started'] = start

    def timeout_cooling(self, robot, target_id):
        until = getattr(self,'timeout_cooldowns',{}).get((robot,target_id))
        return until is not None and self.now() < until

    def finish_navigation_window(self, robot, entry):
        key = (robot,entry['goal']['target_id'])
        getattr(self,'navigation_windows',{}).pop(key,None)
        if not entry.get('rescue_timeout') or entry.get('timeout_charged'):
            return
        entry['timeout_charged'] = True
        until = self.now()+self.settings.get('timeout_robot_cooldown_s',self.settings['failure_cooldown_s'])
        if not hasattr(self,'timeout_cooldowns'):self.timeout_cooldowns = {}
        self.timeout_cooldowns[key] = until
        self.event('RESCUE_REASSIGNMENT_READY',robot=robot,target_id=key[1],retry_after=until,
                   reason='Navigation timeout confirmed terminal; another robot may take over')

    def _advance(self):
        now = self.now()
        limit = self.settings.get('assignment_navigation_timeout_s',self.settings['navigation_timeout_s'])
        for robot,entry in list(self.pending.items()):
            if (entry['cancel_reason'] is not None or entry['handle'] is None
                    or (entry['result'] is not None and entry['result'].done())):
                continue
            started = entry.get('rescue_navigation_started',entry['record']['sent_ns']/1e9)
            if now-started >= limit:
                entry['rescue_timeout'] = True
                self.event('RESCUE_ASSIGNMENT_TIMEOUT',robot=robot,target_id=entry['goal']['target_id'],
                           elapsed_s=now-started,limit_s=limit)
                self._cancel(entry,'Rescue assignment navigation timeout')
        # Reservations remain held until the original action is confirmed terminal.
        super()._advance()

    def action_succeeded(self, robot, entry):
        self.finish_navigation_window(robot,entry)
        if robot in getattr(self,'quarantined',{}):return
        target_id = entry['goal']['target_id']
        if self.c.get('instruction_tasks', {}).get(str(target_id), {}).get('operation') == 'navigate':
            self.completed[target_id] = dict(success=True, target_id=target_id, robot=robot,
                                             operation='navigate', goal=entry['goal'])
            self.remaining.pop(target_id, None)
            self.held_assignments.pop(robot, None)
            self.event('TARGET_COMPLETED', robot=robot, target_id=target_id, operation='navigate')
            return
        child = self.children[robot]
        child.navigation_after = self.now_ns()/1e9
        child.reset_dwell()

    def _failure(self, robot, entry, reason):
        self.finish_navigation_window(robot,entry)
        super()._failure(robot, entry, reason)
        entry['failure_charged'] = True

    def release(self, robot, *, reason=None):
        entry = self.held_assignments[robot]
        child = self.children[robot]
        try:
            child.cancel_navigation(True, shutting_down=True)
        except Exception as error:
            self.quarantine(robot,f'rescue action terminal result unknown: {error}')
            return
        if reason and not entry.get('failure_charged'):
            self._failure(robot, entry, reason)
        getattr(self,'navigation_windows',{}).pop((robot,entry['goal']['target_id']),None)
        del self.held_assignments[robot]

    def navigation_faults(self, reasons):
        for reason in reasons:
            robot,_,detail=reason.partition(':')
            self.quarantine(robot,detail.strip())

    def _cancel(self, entry, reason):
        if reason in ('shutdown','robot_disabled'):
            getattr(self,'navigation_windows',{}).pop((entry['record']['robot'],entry['goal']['target_id']),None)
        try:return super()._cancel(entry,reason)
        except Exception as error:
            self.quarantine(entry['record']['robot'],'Cancellation request failed: '+str(error))

    def start_rescue(self, robot, goal, pose, options):
        child = self.children[robot]
        node = child.node
        spec=self.c.get('instruction_tasks',{}).get(str(goal['target_id']),{})
        defaults=getattr(self,'single_completion_defaults',None)
        if defaults is None:
            self.single_completion_defaults={k:node.c[k] for k in ('target_radius_m','dwell_s')}
            defaults=self.single_completion_defaults
        node.c.update(target_radius_m=spec.get('radius_m',defaults['target_radius_m']),
                      dwell_s=spec.get('dwell_s',defaults['dwell_s']))
        if self.c.get('instruction_tasks', {}).get(str(goal['target_id']), {}).get('operation') == 'navigate':
            child.goal = dict(goal)
            node.navigation_started = self.now_ns()/1e9
            self._send(robot, goal, pose, 'rescue')
            self.held_assignments[robot] = self.pending[robot]
            return
        retained = self.held_assignments.get(robot)
        child.goal = dict(goal)
        child.last = None
        child.reset_dwell()
        child.alignment_started = None
        if retained is None:
            node.navigation_started = self.now_ns()/1e9
        node.navigation_attempts = []
        node.alignment_attempts = []
        node.approach_round_start = len(node.approach_attempts)
        entry = dict(goal=dict(goal), record=dict(kind='rescue', state='SELECTED'))
        self.held_assignments[robot] = entry
        try:
            updated = node.latest_goal(goal)
            if node.goal_changed(goal, updated):
                if retained is None:
                    self.release(robot)
                else:
                    self.held_assignments[robot] = retained
                return
            child.node.rescue_goal = child.goal
            self._send(robot, dict(child.goal), pose, 'rescue')
            self.held_assignments[robot] = self.pending[robot]
            node.navigation_attempts.append(self.pending[robot]['record'])
            if retained is not None:
                self.event('TARGET_REPLANNED', robot=robot, goal=child.goal)
        except Exception as error:
            self.check_owner()
            if getattr(error, 'category', '') == 'fatal':
                self.quarantine(robot,str(error))
                return
            self.release(robot, reason=str(error))

    def ready_for_rescue(self, robot):
        return (robot not in getattr(self, 'instruction_blocked_robots', set())
                and robot not in getattr(self, 'instruction_stopped_robots', set())
                and self.member_ready(robot) and self.states[robot].get('phase') == 'IDLE'
                and self.now_ns() >= self.settle_until.get(robot, 0)
                and self.children[robot].node.rescue_client.server_is_ready())

    def rescue_options(self, robot, goal, poses, *, require_registry=False):
        def rejected(reason):
            if not hasattr(self,'assignment_rejections'):self.assignment_rejections={}
            self.assignment_rejections[(robot,goal['target_id'])]=reason
            return []
        if self.timeout_cooling(robot,goal['target_id']):
            return rejected('robot-target timeout handoff cooldown')
        spec = self.c.get('instruction_tasks', {}).get(str(goal['target_id']), {})
        required=spec.get('required_robots',[])
        if required and robot not in required:
            return rejected('not a required participant')
        if not required and any(robot in s.get('required_robots',[]) and int(marker)!=goal['target_id']
               and int(marker) not in self.completed and int(marker) not in self.skipped
               and self.target_ready(int(marker))
               for marker,s in self.c.get('instruction_tasks',{}).items()):
            return rejected('reserved for another required task')
        if spec.get('robots') and robot not in spec['robots']:
            return rejected('outside candidate robot pool')
        if spec.get('operation') == 'navigate':
            if not footprint_clear(self.map, self.pose_values(goal), self.footprint, self.padding):
                return rejected(STATIC_MAP_REJECTIONS[0])
            return [goal]
        node = self.children[robot].node
        try:
            nominal = node.latest_goal(goal, require_registry=require_registry)
        except ValueError as error:
            return rejected('target estimate unavailable: '+str(error))
        approach_config=node.c
        if spec.get('location'):
            approach_config=dict(node.c, approach_selection=dict(node.c.get('approach_selection', {}),
                angles_deg=list(range(0,360,30))))
        options = approaches(nominal, approach_config) if node.c.get('approach_selection', {}).get('enabled') else [nominal]
        clear=[g for g in options if footprint_clear(self.map,self.pose_values(g),self.footprint,self.padding)]
        # Current peer occupancy is transient; Nav2 owns avoidance and yielding.
        # Reserved task destinations are checked separately by the allocator.
        return clear or rejected(STATIC_MAP_REJECTIONS[1])

    def resume_updated_rescue(self, robot, entry):
        # A canceled action can become terminal before the owner publishes IDLE.
        now = self.now()
        wait_started = entry.setdefault('refresh_wait_started', now)
        if now - wait_started >= self.settings['assignment_timeout_s']:
            self.release(robot, reason='Could not redispatch updated rescue goal to its assigned robot before timeout')
            return
        node = self.children[robot].node
        node.check_navigation_budget(node.navigation_started)
        if self.map is None or not self.ready_for_rescue(robot):
            return
        poses = {r: self.pose(r) for r in self.robots}
        poses = {r:p for r,p in poses.items() if p is not None}
        nominal = self.remaining[entry['goal']['target_id']]
        other_goals = [other['goal'] for r, other in self.held_assignments.items() if r != robot]
        options = [g for g in self.rescue_options(robot, nominal, poses, require_registry=True)
                   if all(self.compatible(g, other) for other in other_goals)]
        if options:
            options.sort(key=lambda goal: distance(poses[robot], goal))
            self.start_rescue(robot, options[0], poses[robot], options)

    def dispatch_rescues(self):
        wall = self.now()
        reserved = {r: entry['goal'] for r, entry in self.held_assignments.items()}
        targets = [g for key, g in self.remaining.items()
                   if self.target_ready(key) and all(other['target_id'] != key for other in reserved.values())]
        if not targets:
            return
        poses = {r: self.pose(r) for r in self.robots}
        ready = {r: p for r, p in poses.items() if p is not None and r not in reserved
                 and self.ready_for_rescue(r)}
        candidates = {r: [] for r in self.robots}
        self.assignment_rejections={}
        poses = {r:p for r,p in poses.items() if p is not None}
        if self.map is not None:
            for r in ready:
                for goal in targets:
                    if self.policy.eligibility(r, goal, wall) == 'eligible':
                        candidates[r].extend(self.rescue_options(r, goal, poses))
                    else:
                        self.assignment_rejections[(r,goal['target_id'])]=self.policy.eligibility(r,goal,wall)
        self.candidates = candidates
        chosen = self.policy.allocate_rescues(candidates, ready, reserved, wall, self.compatible)
        for robot, goal in chosen.items():
            other_goals = [g for peer, g in (reserved | chosen).items() if peer != robot]
            options = [goal] + [g for g in candidates[robot] if g is not goal
                       and g['target_id'] == goal['target_id']
                       and all(self.compatible(g, other) for other in other_goals)]
            self.waiting_since.pop(goal['target_id'], None)
            self.start_rescue(robot, goal, ready[robot], options)
            # Reserve the approach selected for navigation.
            reserved[robot] = self.held_assignments.get(robot, {}).get('goal', goal)
            chosen[robot] = reserved[robot]
        assigned_ids = {entry['goal']['target_id'] for entry in self.held_assignments.values()}
        for goal in targets:
            target_id = goal['target_id']
            if target_id in assigned_ids:
                continue
            if self.enabled_robots and all(self.policy.eligibility(r, goal, wall) == 'exhausted' for r in self.enabled_robots):
                self.skip(target_id, 'All robots exhausted the rescue retry budget')
            elif (self.held_assignments or not self.enabled_robots
                  or any(self.timeout_cooling(r,target_id) for r in self.enabled_robots)):
                self.waiting_since.pop(target_id, None)
            else:
                reasons={r:self.assignment_rejections.get((r,target_id),
                    'pose unavailable' if poses.get(r) is None else
                    'robot not ready' if r not in ready else 'conflicts with another reserved destination')
                    for r in self.robots}
                # On a frozen map, "every approach footprint hits the map" for
                # every robot cannot change by waiting; skip without the timeout.
                static = (self.map is not None and not self.c.get('mapping', {}).get('continuous', False)
                          and all(reasons[r] in STATIC_MAP_REJECTIONS for r in self.robots))
                if static or wall - self.waiting_since.setdefault(target_id, wall) >= self.settings['assignment_timeout_s']:
                    self.event('ASSIGNMENT_UNAVAILABLE',target_id=target_id,robots=reasons,static_map=static)
                    self.skip(target_id, ('No feasible rescue approach on the fixed map: ' if static else
                        'No feasible available rescue assignment before timeout: ')+json.dumps(reasons))

    def advance_rescues(self):
        self._advance()
        self.check_owner()
        if self.now() >= self.work_deadline:
            self.cancel_all_navigation()
            for robot in list(self.held_assignments):
                self.release(robot)
            for target_id in list(self.remaining):
                self.skip(target_id, 'Normal rescue stage time budget exhausted')
        for robot, entry in list(self.held_assignments.items()):
            if robot in self.quarantined:continue
            if (entry['goal']['target_id'] in getattr(self,'instruction_blocked_targets',set())
                    or robot in getattr(self,'instruction_blocked_robots',set())):
                continue
            if robot not in self.enabled_robots or robot in self.retiring:
                continue
            child = self.children[robot]
            node = child.node
            try:
                if robot in self.pending:
                    if entry['cancel_reason'] is None:
                        try:
                            node.check_navigation_budget(node.navigation_started)
                        except RuntimeError as error:
                            self._cancel(entry, str(error))
                        else:
                            try:
                                updated = (child.goal if self.c.get('instruction_tasks', {}).get(
                                    str(child.goal['target_id']), {}).get('operation') == 'navigate'
                                    else node.latest_goal(child.goal))
                            except ValueError:
                                continue  # Keep the last valid estimate during a registry update.
                            if node.goal_changed(child.goal, updated):
                                self._cancel(entry, 'target_updated')
                    continue
                state = entry['record']['state']
                if state == 'CANCELED':
                    if entry['record'].get('reason') == 'target_updated':
                        self.resume_updated_rescue(robot, entry)
                    else:
                        self.release(robot)
                    continue
                if state == 'FAILED':
                    if entry.get('rescue_timeout'):
                        self.release(robot)
                        continue
                    if self.c.get('instruction_tasks', {}).get(str(entry['goal']['target_id']), {}).get('operation') == 'navigate':
                        self.release(robot)
                        continue
                    # A recovered navigation can abort after entering the region.
                    # Keep the rescue only if current measurements prove entry.
                    if str(entry['record'].get('reason', '')).endswith('Goal rejected'):
                        self.release(robot)
                        continue
                    try:
                        child.invoke('inside_rescue_region')
                    except Exception as error:
                        if getattr(error, 'category', '') == 'fatal':
                            raise
                        self.release(robot)
                        continue
                    child.navigation_after = self.now_ns()/1e9
                    child.reset_dwell()
                entry['record']['state'] = 'CHECKING'
                if 'check_error' in entry:
                    raise entry.pop('check_error')
                result = dict(complete=True) if child.condition_complete else child.invoke('check_rescue')
                if result['complete']:
                    target_id = child.goal['target_id']
                    child.result_path = self.directory/f'rescue-target-{target_id}.json'
                    child.invoke('record_success')
                    self.completed[target_id] = json.loads(child.result_path.read_text())
                    self.remaining.pop(target_id)
                    self.release(robot)
                    self.event('TARGET_COMPLETED', robot=robot, target_id=target_id)
                elif result.get('needs_correction'):
                    entry['record']['state'] = 'CORRECTING'
                    child.invoke('correct')
                    entry['record']['state'] = 'CHECKING'
            except Exception as error:
                self.check_owner()
                if robot not in self.enabled_robots:
                    continue
                if getattr(error, 'category', '') == 'fatal':
                    self.quarantine(robot,str(error))
                    continue
                if robot in self.pending:
                    self._cancel(entry, str(error))
                else:
                    self.release(robot, reason=str(error))
    def check_complete(self):
        return dict(complete=not self.remaining and not self.held_assignments and not self.pending,
                    inflight=len(self.held_assignments), isolated=sorted(self.quarantined),
                    rescued=len(self.completed), skipped=len(self.skipped))

    def record_success(self):
        if self.remaining or self.held_assignments:
            self.fail('Normal rescue targets or actions still outstanding')
        all_rescued = not self.skipped
        results = list(self.completed.values())
        summary = dict(results[0]) if len(results) == 1 else {}
        summary.update(success=all_rescued, stage_completed=True, target_results=results,
                       skipped_targets=list(self.skipped.values()))
        path = self.directory/self.result_name
        temporary = path.with_suffix('.tmp')
        temporary.write_text(json.dumps(summary, indent=2))
        temporary.replace(path)
        self.success = True
        self._save()
        self.event('COMPLETED', rescued=len(results), skipped=len(self.skipped))
        return dict(complete=True)

    def invoke(self, op):
        operations = dict(acquire=self.acquire, select_target=self.select_targets,
                          advance_rescues=self.advance_rescues, dispatch_rescues=self.dispatch_rescues,
                          check_complete=self.check_complete, record_success=self.record_success)
        try:
            if op in ('advance_rescues', 'dispatch_rescues', 'check_complete'):
                self.check_owner()
            result=operations[op]() or {}
            self.scheduler_errors.pop(op,None)
            return result
        except Exception as error:
            if (op not in ('advance_rescues','dispatch_rescues','check_complete') or
                    self.closing or getattr(self.node,'stop_requested',False) or
                    self.now()>=self.deadline):
                raise
            reason=f'{op}: {type(error).__name__}: {error}'
            if self.scheduler_errors.get(op)!=reason:
                self.event('SCHEDULER_RETRY',operation=op,reason=reason)
            self.scheduler_errors[op]=reason
            return dict(complete=False,degraded=True,reason=reason)

    def close(self):
        if self.closed:
            return
        errors = []
        for r, child in self.children.items():
            child.node.closing = True
            child.node.deadline = max(self.deadline, self.now()+self.settings['cancel_timeout_s'])
            try:
                child.cancel_navigation(True, shutting_down=True)
            except Exception as error:
                errors.append(f'{r}: {error}')
        try:
            if errors:
                self.success = False
                self.fatal_reason = 'Rescue adapter cleanup failed: '+'; '.join(errors)
            super().close()
        finally:
            for child in self.children.values():
                child.node.destroy_node()
        if errors:
            raise RuntimeError(self.fatal_reason)

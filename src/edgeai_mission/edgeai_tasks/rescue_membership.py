"""Live rescue membership, separate from registered interfaces and task history."""
import json
import time


class RescueMembership:
    def setup_membership(self):
        from rclpy.qos import QoSProfile, DurabilityPolicy
        from std_msgs.msg import String
        self.enabled_robots = set(self.c['fleet']['task_robots']['single_rescue'])
        self.membership_received = False
        self.joining = {}
        self.retiring = set()
        prefix = '/mapping/runtime' if self.c.get('coordinator_host') == 'r1' else '/mission/stages'
        self.subscriptions.append(self.node.create_subscription(
            String, prefix+'/state', self.runtime_membership,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)))

    def runtime_membership(self, message):
        try:
            data = json.loads(message.data)
            if data.get('session_id') != self.directory.name:
                return
            robots = data['robots']
            if any(r not in robots or type(robots[r].get('enabled')) is not bool for r in self.robots):
                return
            enabled = {r for r in self.robots if robots[r]['enabled']
                       and robots[r].get('phase') == 'ACTIVE' and not robots[r].get('error')}
        except (ValueError, KeyError, TypeError):
            return
        previous = self.enabled_robots
        self.enabled_robots = enabled
        self.membership_received = True
        if previous != enabled:
            self.event('MEMBERSHIP_CHANGED', enabled=sorted(enabled),
                       added=sorted(enabled-previous), removed=sorted(previous-enabled))

    def sync_membership(self):
        """Retire without charging navigation failures; join only after idle confirmation."""
        from std_srvs.srv import SetBool
        for robot in set(self.expected) - self.enabled_robots:
            self.expected.pop(robot, None)
            self.retiring.add(robot)
            self.member_removed(robot)
        for robot in list(self.retiring):
            if robot in self.pending:
                self._cancel(self.pending[robot], 'robot_disabled')
                continue
            entry = self.held_assignments.get(robot)
            if entry:
                child = self.children[robot]
                if getattr(child, 'pending', None):
                    child.cancel_navigation(True, shutting_down=True)
                self.held_assignments.pop(robot)
                entry['record'].update(state='RELEASED', reason='robot_disabled')
                self.event('ASSIGNMENT_RELEASED', robot=robot, goal=entry['goal'], reason='robot_disabled')
            self.retiring.remove(robot)
        for robot in self.enabled_robots - self.expected.keys() - self.retiring:
            if robot in self.joining or robot in self.pending or not self._fresh_state(robot):
                continue
            state = self.states[robot]
            if state.get('phase') != 'IDLE' or not self.manual[robot].service_is_ready():
                continue
            self.joining[robot] = (self.manual[robot].call_async(SetBool.Request(data=True)),
                                   time.monotonic(), state['command_sequence']+1)
        for robot, (future, started, requested_sequence) in list(self.joining.items()):
            if robot not in self.enabled_robots:
                del self.joining[robot]
                continue
            if future.done():
                result = future.result()
                state = self.states.get(robot, {})
                try:
                    requested_sequence = json.loads(result.message)['command_sequence']
                except (ValueError, KeyError, TypeError, AttributeError):
                    pass  # Existing deployed authorities return explanatory text.
                if not result.success:
                    self.event('MEMBERSHIP_JOIN_FAILED', robot=robot, reason=result.message)
                    del self.joining[robot]
                elif (self._fresh_state(robot) and state.get('mode') == 'MANUAL'
                      and state.get('command_sequence') == requested_sequence
                      and state.get('phase') == 'IDLE' and state.get('explorer_paused')):
                    self.expected[robot] = state['command_sequence']
                    child = self.children[robot]
                    child.has_control = True
                    child.fatal_reason = None
                    child.node.expected_sequence = self.expected[robot]
                    child.node.navigation_started = self.now()
                    for context in getattr(self, 'cooperative_targets', {}).values():
                        context['joint'].node.sequences[robot] = self.expected[robot]
                    del self.joining[robot]
                    self.event('MEMBERSHIP_JOINED', robot=robot, sequence=self.expected[robot])
            if robot in self.joining and time.monotonic()-started >= self.settings['acceptance_timeout_s']:
                self.event('MEMBERSHIP_JOIN_FAILED', robot=robot, reason='Control acquisition timed out')
                del self.joining[robot]

    def member_removed(self, robot):
        """Mixed rescue additionally invalidates its two-car dwell and parking slot."""

    def check_owner(self):
        if self.fatal_reason:
            self.fail(self.fatal_reason)
        if self.now() >= self.deadline:
            self.fail('Rescue task time budget exhausted')
        if getattr(self.node, 'stop_requested', False):
            self.fail('Rescue task canceled')
        self.sync_membership()
        for robot, sequence in self.expected.items():
            if not self._fresh_state(robot):
                continue  # Missing telemetry does not revoke an existing navigation.
            state = self.states[robot]
            if (state.get('command_sequence') != sequence or state.get('mode') != 'MANUAL'
                    or not state.get('explorer_paused') or state.get('phase') == 'UNKNOWN'):
                self.fail(robot+': navigation ownership changed or terminal state unknown')

    def acquire(self):
        # The runtime owner, rather than a task constructor, decides which cars are awake.
        self._wait(lambda: self.membership_received, self.c.get('stage_management', {}).get(
            'robot_activation_timeout_s', 90.))
        self.sync_membership()
        return {}

    def member_ready(self, robot):
        return (robot in self.enabled_robots and robot in self.expected
                and robot not in self.retiring and self._fresh_state(robot)
                and self.states[robot].get('command_sequence') == self.expected[robot])

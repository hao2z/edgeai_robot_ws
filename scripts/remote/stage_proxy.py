"""Edge-owned stage orchestration; robot runtime executes local lifecycle work."""
import json
from pathlib import Path
import threading
import time

from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.clock import Clock
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from edgeai_interfaces.action import ManageStage
from edgeai_runtime.runtime_resources import install
from edgeai_tasks.stage_runtime import OPERATIONS, StageRuntime


class StageProxy(Node):
    def __init__(self, config, config_path):
        super().__init__('edge_stage_manager')
        self.config = config
        self.directory = Path(config['directory'])
        self.runtime = StageRuntime(config, config_path)
        self.runtime.ros_now = lambda: self.get_clock().now().nanoseconds/1e9
        self.stopping = threading.Event()
        self.unconfirmed_terminal = None
        self.unconfirmed_acceptance = None
        self.reservation = threading.Lock()
        self.local_state = {}
        self.received = 0.
        self.group = ReentrantCallbackGroup()
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/mission/stages/state', qos)
        self.sub = self.create_subscription(String, '/mapping/runtime/state', self.receive, qos)
        self.client = ActionClient(self, ManageStage, '/mapping/runtime/manage', callback_group=self.group)
        self.snapshot_client = self.create_client(Trigger, '/mapping/runtime/snapshot', callback_group=self.group)
        self.server = ActionServer(self, ManageStage, '/mission/stages/manage', self.execute,
            goal_callback=self.accept, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=self.group)
        self.query = self.create_service(Trigger, '/mission/stages/status', self.status,
                                         callback_group=self.group)
        self.timer = self.create_timer(1., self.publish, clock=Clock())

    def receive(self, msg):
        try:
            data = json.loads(msg.data)
            if data.get('session_id') != self.directory.name:
                return
            self.local_state, self.received = data, time.monotonic()
            path = self.directory/'localization-state.json'
            temporary = path.with_suffix('.state-tmp')
            temporary.write_text(json.dumps(data.get('localization', {})))
            temporary.replace(path)
        except (ValueError, OSError) as error:
            self.get_logger().warning('Runtime state rejected: '+str(error))

    def state(self):
        data = dict(self.local_state)
        if time.monotonic()-self.received > 10.:
            data['health'] = dict(healthy=False, reason='Robot runtime state unavailable or stale')
        data['edge_operation'] = self.runtime.snapshot()
        return data

    def publish(self):
        self.pub.publish(String(data=json.dumps(self.state())))

    def status(self, _, response):
        response.success = bool(self.local_state)
        response.message = json.dumps(self.state())
        return response

    def accept(self, request):
        import math
        if self.unconfirmed_acceptance is not None:
            if not self.unconfirmed_acceptance.done():
                return GoalResponse.REJECT
            handle = self.unconfirmed_acceptance.result()
            if handle.accepted:
                self.unconfirmed_terminal = handle.get_result_async()
                handle.cancel_goal_async()
            self.unconfirmed_acceptance = None
        if self.unconfirmed_terminal is not None:
            if not self.unconfirmed_terminal.done():
                return GoalResponse.REJECT
            self.unconfirmed_terminal = None
        if (self.stopping.is_set() or request.operation not in OPERATIONS or
                not math.isfinite(request.timeout_sec) or request.timeout_sec < 0):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self.reservation.acquire(False) else GoalResponse.REJECT

    def wait(self, future, deadline, canceled=lambda: False, *, clock=time.monotonic):
        while not future.done():
            StageRuntime.check(canceled, deadline, clock)
            time.sleep(.02)
        return future.result()

    def synchronize(self, deadline, canceled=lambda: False):
        while not self.snapshot_client.service_is_ready():
            StageRuntime.check(canceled, deadline)
            time.sleep(.05)
        response = self.wait(self.snapshot_client.call_async(Trigger.Request()), deadline, canceled)
        if not response.success:
            raise RuntimeError(response.message)
        return install(json.loads(response.message), self.directory, self.config['project_root'])

    def execute(self, goal):
        result = ManageStage.Result()
        handle = terminal = pending = None
        def canceled():
            return goal.is_cancel_requested or self.stopping.is_set()
        def feedback(phase, data):
            goal.publish_feedback(ManageStage.Feedback(phase=phase, details_json=json.dumps(data)))
        try:
            op = goal.request.operation
            budget = self.runtime.timeout(op, goal.request.timeout_sec)
            deadline = time.monotonic()+budget
            if op in ('quiesce', 'supplement_mapping', 'resume_exploration'):
                data = self.runtime.execute(op, canceled, feedback, budget)
            else:
                while not self.client.server_is_ready():
                    StageRuntime.check(canceled, deadline)
                    time.sleep(.05)
                pending = self.client.send_goal_async(ManageStage.Goal(operation=op,
                    timeout_sec=budget), feedback_callback=lambda msg:
                    feedback(msg.feedback.phase, json.loads(msg.feedback.details_json or '{}')))
                # Wait for acceptance even on cancellation, so ownership never escapes cleanup.
                handle = self.wait(pending, deadline)
                if not handle.accepted:
                    raise RuntimeError('Robot runtime rejected stage '+op)
                terminal = handle.get_result_async()
                clock = self.runtime.operation_clock(op)
                wrapped = self.wait(terminal, clock()+budget, canceled, clock=clock)
                if not wrapped.result.success:
                    raise RuntimeError(wrapped.result.reason)
                data = json.loads(wrapped.result.details_json or '{}')
                if op in ('save_map', 'start_localization', 'export_targets'):
                    feedback('SYNCHRONIZING', dict(operation=op))
                    self.synchronize(time.monotonic()+self.config.get('stage_management',{}).get('response_grace_s',40.), canceled)
            result.success = True
            result.details_json = json.dumps(data)
            goal.succeed()
        except Exception as error:
            # Do not release the stage reservation while a robot-side action is still running.
            if handle is None and pending is not None:
                try:
                    handle = self.wait(pending, time.monotonic()+15.)
                except Exception:
                    self.unconfirmed_acceptance = pending
            if handle is not None and handle.accepted:
                terminal = terminal or handle.get_result_async()
                if not terminal.done():
                    handle.cancel_goal_async()
                    try:
                        self.wait(terminal, time.monotonic()+40.)
                    except Exception:
                        # Retain the old action until its terminal result arrives,
                        # then allow a later stage instead of permanently stopping.
                        self.unconfirmed_terminal = terminal
            result.reason = str(error)
            result.details_json = json.dumps(self.state())
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        finally:
            self.publish()
            self.reservation.release()
        return result

    def close(self):
        self.stopping.set()
        self.runtime.close()

"""Local stage/lifecycle owner, controlled through ROS by mission or operator."""
import argparse
from edgeai_runtime.clock_config import ros_time_argument
import fcntl
import json
import math
from pathlib import Path
import signal
import sys
import threading
from concurrent.futures import ThreadPoolExecutor, as_completed

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from edgeai_interfaces.action import ManageStage

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from edgeai_tasks.stage_runtime import OPERATIONS, StageRuntime
from edgeai_runtime.runtime_resources import bundle
from edgeai_mapping.mapping_reference import MappingReference


class StageManager(Node):
    def __init__(self, config, config_path):
        directory=Path(config['directory'])
        directory.mkdir(parents=True,exist_ok=True)
        owner_lock=(directory/'.stage-manager.lock').open('w')
        try:
            fcntl.flock(owner_lock,fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            owner_lock.close()
            raise RuntimeError('Another stage owner already manages this session')
        try:super().__init__('stage_manager')
        except BaseException:
            owner_lock.close()
            raise
        self.owner_lock=owner_lock
        self.runtime = StageRuntime(config, config_path)
        self.runtime.ros_now = lambda: self.get_clock().now().nanoseconds/1e9
        self.config = config
        from edgeai_runtime.deployment import distributed
        if not distributed(config):
            self.owner_lock.close()
            raise ValueError('All mission entries require distributed deployment with robot agents')
        self.prefix = '/mission/stages'
        self.reference = MappingReference(self, config) if config.get('fleet') else None
        self.telemetry = None
        self.shutting_down = threading.Event()
        self.reservation = threading.Lock()
        group = ReentrantCallbackGroup()
        self.robots = None
        if config.get('fleet'):
            from edgeai_runtime.robot_runtime_client import RobotRuntimeClient
            self.robots = RobotRuntimeClient(self, config, self.runtime, group)
        self.publisher = self.create_publisher(String, self.prefix+'/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.robot_state_publisher = self.create_publisher(String, '/mapping/runtime/state',
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)) if distributed(config) else None
        self.action = ActionServer(self, ManageStage, self.prefix+'/manage', self.execute,
            goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT,
            callback_group=group)
        self.query = self.create_service(Trigger, self.prefix+'/status', self.status,
                                        callback_group=group)
        self.resources = self.create_service(Trigger, '/mapping/runtime/snapshot', self.snapshot,
                                             callback_group=group)
        self.robot_resources = self.create_service(Trigger, '/mapping/runtime/robot_snapshot',
            self.robot_snapshot, callback_group=group) if distributed(config) else None
        self.timer = self.create_timer(1., self.publish, callback_group=group,
                                      clock=rclpy.clock.Clock())
        self.publish()

    def goal(self, request):
        if (self.shutting_down.is_set() or request.operation not in OPERATIONS or
                not math.isfinite(request.timeout_sec) or request.timeout_sec < 0):
            return GoalResponse.REJECT
        return GoalResponse.ACCEPT if self.reservation.acquire(False) else GoalResponse.REJECT

    def state(self):
        data = self.runtime.snapshot()
        if self.robots:
            data['robots'] = self.robots.snapshot()
        data.update(session_id=Path(self.config['directory']).name,
                    mapping_ready=(Path(self.config['directory'])/'ready').exists(),
                    reference=self.reference.reference if self.reference else None,
                    health=dict(healthy=True, reason=''))
        for name, process in (('mapping profile',self.runtime.mapping),('perception',self.runtime.perception)):
            if process is not None and process.poll() is not None:
                data['health']=dict(healthy=False,reason=name+' exited')
        records = Path(self.config['directory'])/'mission-processes.json'
        if records.exists():
            try:
                from edgeai_tasks.stage_runtime import identity
                for name, record in json.loads(records.read_text()).items():
                    if name in ('explorer', 'joint_mapping') and (
                            data['localization'].get('ready') or self.runtime.localizer is not None):
                        continue
                    if identity(record['pid']) != record['start_ticks']:
                        data['health'] = dict(healthy=False, reason=name+' exited')
                        break
            except (OSError, ValueError, KeyError, TypeError) as error:
                data['health'] = dict(healthy=False, reason=str(error))
        return data

    def publish(self):
        message=String(data=json.dumps(self.state()))
        self.publisher.publish(message)
        if self.robot_state_publisher:self.robot_state_publisher.publish(message)

    def status(self, _, response):
        response.success = True
        response.message = json.dumps(self.state())
        return response

    def snapshot(self, _, response):
        try:
            response.message = json.dumps(bundle(self.config))
            response.success = True
        except (OSError, ValueError) as error:
            response.success = False
            response.message = str(error)
        return response

    def robot_snapshot(self, _, response):
        from edgeai_runtime.deployment import robot_bundle
        try:
            response.message = json.dumps(robot_bundle(self.config))
            response.success = True
        except (OSError, ValueError) as error:
            response.message = str(error)
        return response

    def execute(self, goal):
        result = ManageStage.Result()
        def canceled():
            return goal.is_cancel_requested or self.shutting_down.is_set()
        def feedback(phase, data):
            goal.publish_feedback(ManageStage.Feedback(phase=phase, details_json=json.dumps(data)))
            self.publish()
        try:
            if goal.request.operation == 'start_localization' and self.robots and not self.runtime.localization_state().get('ready'):
                self.robots.localized = False
            if goal.request.operation == 'start_localization' and self.reference:
                self.reference.seeding = False
            if goal.request.operation in ('activate_search','activate_rescue'):
                if not self.runtime.localization_state().get('ready'):
                    raise RuntimeError('Localization must be ready before task activation')
                key='search_robots' if goal.request.operation=='activate_search' else 'rescue_robots'
                selected=set(self.config['fleet'][key])
                states=self.robots.snapshot()
                active, failures = [], {}
                available=[r for r in self.config['fleet']['localization_robots']
                           if states.get(r,{}).get('available',True)]
                for robot in selected-set(available):
                    failures[robot]='Robot runtime unavailable'
                with ThreadPoolExecutor(max_workers=max(1,len(available))) as pool:
                    jobs={pool.submit(self.robots.set_enabled,r,r in selected):r for r in available}
                    for future in as_completed(jobs):
                        if canceled():raise RuntimeError('Stage canceled')
                        robot=jobs[future]
                        try:
                            future.result()
                            if robot in selected:active.append(robot)
                        except Exception as error:
                            failures[robot]=str(error)
                if not active:
                    raise RuntimeError('No requested robot activated: '+json.dumps(failures))
                data=dict(ready=True,active_robots=sorted(active),unavailable_robots=failures)
            else:
                data = self.runtime.execute(goal.request.operation, canceled, feedback,
                                            goal.request.timeout_sec)
            result.success = True
            result.details_json = json.dumps(data)
            goal.succeed()
        except Exception as error:
            result.reason = str(error)
            result.details_json = json.dumps(self.runtime.snapshot())
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
        finally:
            self.publish()
            self.reservation.release()
        return result

    def close(self):
        self.shutting_down.set()
        if self.robots:
            self.robots.close()
        self.runtime.close()
        if self.telemetry:
            self.telemetry.close()
        self.owner_lock.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    args, ros_args = p.parse_known_args()
    config = json.loads(args.config.read_text())
    rclpy.init(args=['--ros-args','-p',ros_time_argument(config),*ros_args], signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = StageManager(config, args.config)
    stop = threading.Event()
    def shutdown(*_):
        node.shutting_down.set()
        stop.set()
    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)
    executor = MultiThreadedExecutor(num_threads=3)
    executor.add_node(node)
    try:
        while not stop.is_set():
            executor.spin_once(timeout_sec=.2)
    finally:
        node.shutting_down.set()
        executor.shutdown(wait_for_threads=True)
        node.close()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

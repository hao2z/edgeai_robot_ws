"""One host owns one robot's profiles and management; no fleet task decisions."""
import argparse
import fcntl
import json
from pathlib import Path
import signal
import threading
import time

import rclpy
from rclpy.action import ActionServer, CancelResponse, GoalResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from edgeai_interfaces.action import ManageStage
from edgeai_runtime.clock_config import ros_time_argument
from edgeai_runtime.deployment import PROFILES, install_robot_bundle, validate_robot
from edgeai_runtime.robot_runtime import RobotRuntime
from edgeai_runtime.process_owner import ProcessOwner


class RobotAgent(Node):
    def __init__(self, config, robot):
        super().__init__('robot_agent', namespace='/'+robot)
        self.robot, self.config = validate_robot(config, robot), config
        self.directory = Path(config['directory'])
        from edgeai_runtime.log_relay import RobotLogServer
        roots = dict(profiles=self.directory)
        if config.get('runtime_type') == 'physical':
            roots['services'] = Path.home()/'team_code/TeamPlaceHolder/runtime/services'
            roots['hardware'] = Path.home()/'.local/state/TeamPlaceHolder/hardware'
        self.log_server = RobotLogServer(self, robot, self.directory.name, roots)
        self.config['deployment']['owned_robots'] = [robot]
        self.group = ReentrantCallbackGroup()
        self.reservation = threading.Lock()
        self.transfer_lock = threading.Lock()
        self.profile_lock = threading.Lock()
        self.stopping = threading.Event()
        self.profiles = {}
        self.local_navigation = False
        self.central_state = {}
        self.runtime = ProcessOwner(config, self.directory/'mission-runtime.json')
        self.runtime.localization_state = lambda: self.central_state.get('localization', {})
        self.telemetry = None
        self.management = RobotRuntime(self, config, self.runtime, self.group)
        # All actual navigation starts are owned by run_profile, including standby robots.
        self.management.initial_navigation = set(config['fleet']['robots'])
        from edgeai_runtime.fleet_telemetry import LocalTelemetry
        self.telemetry = LocalTelemetry(self, config, robots=[robot], topic='/'+robot+'/telemetry')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.publisher = self.create_publisher(String, 'runtime/state', qos)
        self.create_subscription(String, '/mapping/runtime/state', self.central_received, qos,
                                 callback_group=self.group)
        self.snapshot_client = self.create_client(Trigger, '/mapping/runtime/robot_snapshot', callback_group=self.group)
        self.server = ActionServer(self, ManageStage, 'runtime/run_profile', self.execute,
            goal_callback=self.goal, cancel_callback=lambda _: CancelResponse.ACCEPT, callback_group=self.group)
        self.create_timer(1., self.publish, clock=rclpy.clock.Clock(), callback_group=self.group)

    def central_received(self, message):
        try:
            value = json.loads(message.data)
            if value.get('session_id') == self.directory.name:
                self.central_state = value
        except (ValueError, TypeError):
            pass

    def goal(self, request):
        parts = request.operation.split(':')
        if (self.stopping.is_set() or len(parts)!=2 or parts[0]!=self.directory.name or
                parts[1] not in PROFILES):
            return GoalResponse.REJECT
        with self.profile_lock:
            if parts[1] in self.profiles:
                return GoalResponse.REJECT
            self.profiles[parts[1]] = None
        return GoalResponse.ACCEPT

    def synchronize(self, canceled):
        with self.transfer_lock:
            if not self.snapshot_client.wait_for_service(timeout_sec=15.):
                raise RuntimeError('Mapping resource owner unavailable')
            future = self.snapshot_client.call_async(Trigger.Request())
            deadline = time.monotonic()+90.
            while not future.done():
                if canceled() or time.monotonic()>=deadline:
                    raise TimeoutError('Robot resource synchronization canceled or timed out')
                time.sleep(.02)
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            install_robot_bundle(json.loads(response.message), self.config)

    def publish(self):
        with self.profile_lock:
            profiles={p:dict(running=process is not None and process.poll() is None)
                      for p,process in self.profiles.items()}
        self.publisher.publish(String(data=json.dumps(dict(session_id=self.directory.name,
            robots=self.management.snapshot(), profiles=profiles))))

    def ensure_navigation(self, robot):
        if robot!=self.robot:raise ValueError('Robot agent cannot manage a peer process')
        deadline=time.monotonic()+30.
        while True:
            with self.profile_lock:
                if 'navigation' not in self.profiles:
                    self.profiles['navigation']=None
                    break
                process=self.profiles['navigation']
                if process is not None and process.poll() is None:return
                if process is not None and self.local_navigation:
                    self.profiles['navigation']=None
                    break
                if process is not None:
                    # Its action owner will report the failed profile. Wait for
                    # that owner to release it before replacing the process.
                    pass
            if time.monotonic()>=deadline:raise TimeoutError('Navigation owner did not become available')
            time.sleep(.05)
        process=None
        try:
            self.synchronize(self.stopping.is_set)
            process=self.launch_profile('navigation')
            with self.profile_lock:
                self.profiles['navigation']=process
                self.local_navigation=True
            # A new launch autostarts its managers. Observe completion before
            # set_enabled can issue RESUME/RESET against a half-started stack.
            from edgeai_nav.lifecycle_readiness import LifecycleReadiness
            deadline=time.monotonic()+float(self.config.get('stage_management',{}).get('robot_activation_timeout_s',90.))
            names=self.management.navigation_nodes(robot)+['recovery_costmap/recovery_costmap']
            interval=float(self.config.get('stage_management',{}).get('readiness_poll_interval_s',.5))
            settings=self.config.get('stage_management',{})
            # The agent executor already spins in another thread. Poll all nodes
            # independently so one lost reply does not block the whole barrier.
            probe=LifecycleReadiness(self,['/'+robot+'/'+name for name in names],
                poll_s=interval,query_timeout_s=settings.get('lifecycle_query_timeout_s',1.),
                retry_s=settings.get('lifecycle_retry_interval_s',.25))
            try:
                while True:
                    if process.poll() is not None:raise RuntimeError('Navigation exited during startup')
                    missing=probe.tick()
                    if not missing:break
                    if self.stopping.is_set():raise RuntimeError('Robot agent stopping')
                    if time.monotonic()>=deadline:
                        raise TimeoutError('Navigation autostart did not complete: '+str(missing))
                    time.sleep(min(interval,.05))
            finally:probe.close()
        except BaseException:
            self.runtime.stop_process(process)
            with self.profile_lock:self.profiles.pop('navigation',None)
            self.local_navigation=False
            raise

    def launch_profile(self, profile):
        return self.runtime.launch(['ros2','launch','edgeai_runtime','robot_profile.launch.py',
            'directory:='+str(self.directory),'robot:='+self.robot,'profile:='+profile],profile+'.log')

    def required_sensor_robots(self):
        # Localization must measure its quality before R1 can declare the stage
        # ready. Do not gate these subscriptions on that same ready signal.
        with self.profile_lock:
            initializing = bool(set(self.profiles) & {'navigation', 'mapping', 'localization'})
        return {self.robot} if initializing or self.local_navigation else set()

    def execute(self, goal):
        profile = goal.request.operation.split(':')[1]
        process = None
        result = ManageStage.Result()
        canceled = lambda: self.stopping.is_set() or goal.is_cancel_requested
        try:
            self.synchronize(canceled)
            process = self.launch_profile(profile)
            with self.profile_lock:
                self.profiles[profile] = process
            goal.publish_feedback(ManageStage.Feedback(phase='STARTING', details_json=json.dumps(dict(robot=self.robot))))
            while process.poll() is None and not canceled():
                time.sleep(.1)
            if not canceled():
                raise RuntimeError(profile+' exited with code '+str(process.returncode))
            self.runtime.stop_process(process)
            if goal.is_cancel_requested:
                goal.canceled()
            else:
                goal.abort()
            result.reason = 'Profile stopped by its owner'
        except Exception as error:
            result.reason = str(error)
            goal.abort()
        finally:
            self.runtime.stop_process(process)
            with self.profile_lock:
                self.profiles.pop(profile, None)
            self.publish()
        return result

    def close(self):
        self.stopping.set()
        for process in list(self.profiles.values()):
            self.runtime.stop_process(process)
        self.management.close()
        self.telemetry.close()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--config', type=Path, required=True)
    p.add_argument('--robot', required=True)
    args = p.parse_args()
    config = json.loads(args.config.read_text())
    directory = Path(config['directory'])
    directory.mkdir(parents=True, exist_ok=True)
    lock = (directory/('.robot-agent-'+args.robot+'.lock')).open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=['--ros-args','-p',ros_time_argument(config)],
                signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = RobotAgent(config, args.robot)
    signal.signal(signal.SIGINT, lambda *_: node.stopping.set())
    signal.signal(signal.SIGTERM, lambda *_: node.stopping.set())
    executor = MultiThreadedExecutor(num_threads=8)
    executor.add_node(node)
    try:
        while not node.stopping.is_set():
            executor.spin_once(timeout_sec=.2)
    finally:
        node.close()
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    main()

"""Session-local activation of registered robots; no task selection or motion policy."""
import json
from edgeai_runtime.clock_config import ros_time_argument
from pathlib import Path
import time

import yaml
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from std_msgs.msg import String
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.srv import ManageLifecycleNodes
from std_srvs.srv import SetBool, Trigger


class RobotRuntime:
    def __init__(self, node, config, runtime, group):
        self.node, self.config, self.runtime, self.group = node, config, runtime, group
        self.fleet = config['fleet']
        owned = config.get('deployment', {}).get('owned_robots', list(self.fleet['robots']))
        if not owned or not set(owned) <= set(self.fleet['robots']):
            raise ValueError('Runtime ownership must select registered robots')
        self.owned_robots = tuple(owned)
        self.active = set(self.fleet['mapping_robots'])
        self.initial_navigation = set(self.fleet['mapping_robots']) | set(self.fleet['search_robots']) | set(
            self.fleet.get('rescue_robots', self.fleet['localization_robots']))
        self.processes = {}
        self.localized = False
        self.errors = {}
        self.transitions = {}
        self.applied_enabled = {}
        # Serialize mutations at the service boundary. Telemetry and lifecycle
        # replies keep using the reentrant group while an operation is running.
        self.operation_group = MutuallyExclusiveCallbackGroup()
        self.authorities = {}
        self.authority_subscriptions = [node.create_subscription(String,
            '/'+r+'/navigation_authority/state',
            lambda msg, robot=r: self.receive_authority(robot, msg), 10,
            callback_group=group) for r in self.owned_robots]
        self.services = [node.create_service(SetBool, '/'+r+'/runtime/set_enabled',
            lambda request, response, robot=r: self.request(robot, request, response),
            callback_group=self.operation_group) for r in self.owned_robots]
        self.restart_services = [node.create_service(Trigger, '/'+r+'/runtime/restart_navigation',
            lambda request, response, robot=r: self.restart_request(robot, response),
            callback_group=self.operation_group) for r in self.owned_robots]

    def manager_state(self, robot, manager, nodes, deadline, *, enabled=True, restart=False):
        """Resume inactive nodes; configure cleaned nodes instead of blindly resuming."""
        def states():
            return [self.call(GetState, '/'+robot+'/'+name+'/get_state',
                              GetState.Request(), deadline).current_state.id for name in nodes]
        service = '/'+robot+'/'+manager+'/manage_nodes'
        def command(value, allow_failure=False):
            return self.call(ManageLifecycleNodes, service,
                ManageLifecycleNodes.Request(command=value), deadline, allow_failure=allow_failure)
        current = states()
        if enabled and not restart and all(s == State.PRIMARY_STATE_ACTIVE for s in current):
            return
        if not enabled and all(s in (State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_UNCONFIGURED) for s in current):
            return
        if not restart and all(s == State.PRIMARY_STATE_ACTIVE for s in current):
            command(ManageLifecycleNodes.Request.PAUSE)
        elif enabled and not restart and all(s == State.PRIMARY_STATE_INACTIVE for s in current):
            command(ManageLifecycleNodes.Request.RESUME)
        else:
            # RESET stops the manager's bond timer. Jazzy RESET can fail on mixed
            # or already inactive states; finish only the remaining transitions.
            command(ManageLifecycleNodes.Request.RESET, allow_failure=True)
            for name in reversed(nodes):
                endpoint = '/'+robot+'/'+name
                state = self.call(GetState, endpoint+'/get_state', GetState.Request(), deadline).current_state.id
                if state == State.PRIMARY_STATE_ACTIVE:
                    self.call(ChangeState, endpoint+'/change_state', ChangeState.Request(
                        transition=Transition(id=Transition.TRANSITION_DEACTIVATE)), deadline)
                    state = State.PRIMARY_STATE_INACTIVE
                if state == State.PRIMARY_STATE_INACTIVE:
                    self.call(ChangeState, endpoint+'/change_state', ChangeState.Request(
                        transition=Transition(id=Transition.TRANSITION_CLEANUP)), deadline)
                elif state != State.PRIMARY_STATE_UNCONFIGURED:
                    raise RuntimeError(endpoint+': cannot restart lifecycle state '+str(state))
            if enabled:
                command(ManageLifecycleNodes.Request.STARTUP)
        actual = states()
        expected = (State.PRIMARY_STATE_ACTIVE,) if enabled else (
            State.PRIMARY_STATE_INACTIVE, State.PRIMARY_STATE_UNCONFIGURED)
        if any(s not in expected for s in actual):
            raise RuntimeError(robot+': '+manager+' unexpected lifecycle states: '+str(actual))

    def navigation_nodes(self, robot):
        folder = Path(self.config['directory'])
        if robot != 'robot1':
            folder /= robot
        config = yaml.safe_load((folder/'nav2-runtime.yaml').read_text())
        return ['controller_server', 'planner_server', 'behavior_server', 'bt_navigator',
                'velocity_smoother', 'collision_monitor'] + config.get(
                    'navigation_launch', {}).get('ros__parameters', {}).get('optional_servers', [])

    def navigation_lifecycle(self, robot, deadline, *, enabled=True, restart=False):
        if restart:
            # Quiesce consumers before reconfiguring their recovery costmap.
            self.manager_state(robot, 'lifecycle_manager_navigation', self.navigation_nodes(robot),
                               deadline, enabled=False, restart=True)
        managers = [('lifecycle_manager_recovery', ['recovery_costmap/recovery_costmap']),
                    ('lifecycle_manager_navigation', self.navigation_nodes(robot))]
        if not enabled:
            managers.reverse()
        for manager, nodes in managers:
            self.manager_state(robot, manager, nodes, deadline, enabled=enabled, restart=restart)

    def restart_request(self, robot, response):
        if not self.node.reservation.acquire(False):
            response.message = 'Another runtime operation is running; retry after it completes'
            return response
        try:
            self.snapshot()
            if robot not in self.active:
                raise RuntimeError('Enable robot before restarting its navigation')
            deadline = time.monotonic()+float(self.config.get('stage_management', {}).get('robot_activation_timeout_s', 90.))
            self.transitions[robot] = 'RESTARTING_NAVIGATION'
            self.applied_enabled.pop(robot, None)
            self.node.publish()
            if hasattr(self.node,'ensure_navigation'):
                self.node.ensure_navigation(robot)
            self.stop_requested_at = time.monotonic()
            self.call(Trigger, '/'+robot+'/navigation_authority/stop', Trigger.Request(), deadline)
            # Reset aborts old backend actions before authority cancellation is confirmed.
            # Localization and perception stay initialized throughout this operation.
            self.navigation_lifecycle(robot, deadline, restart=True)
            self.wait_stopped(robot, deadline)
            self.errors.pop(robot, None)
            self.applied_enabled[robot] = True
            response.success = True
        except Exception as error:
            self.errors[robot] = str(error)
        finally:
            self.transitions.pop(robot, None)
            response.message = json.dumps(self.snapshot()[robot])
            self.node.publish()
            self.node.reservation.release()
        return response

    def call(self, kind, name, request, deadline, optional=False, allow_failure=False):
        client = self.node.create_client(kind, name, callback_group=self.group)
        future = None
        settings = self.config.get('stage_management', {})
        query_timeout = float(settings.get('lifecycle_query_timeout_s', 2.))
        retry_interval = float(settings.get('lifecycle_retry_interval_s', .25))
        stopping = getattr(self.node, 'stopping', None)
        def check_stopping():
            if stopping is not None and stopping.is_set():
                raise RuntimeError('Robot runtime stopping: '+name)
        try:
            while not client.service_is_ready():
                check_stopping()
                if optional:
                    return None
                if time.monotonic() >= deadline:
                    raise TimeoutError('Runtime service unavailable: '+name)
                time.sleep(.05)
            def send():
                while True:
                    check_stopping()
                    try:return client.call_async(request)
                    except Exception:
                        if kind is not GetState or time.monotonic()>=deadline:raise
                        time.sleep(min(retry_interval,max(0.,deadline-time.monotonic())))
            future = send()
            sent = time.monotonic()
            while not future.done():
                check_stopping()
                if time.monotonic() >= deadline:
                    raise TimeoutError('Runtime service timed out: '+name)
                # State reads are idempotent. A lost startup response must not
                # consume the entire activation budget. Never replay mutations.
                if kind is GetState and time.monotonic()-sent >= query_timeout:
                    client.remove_pending_request(future)
                    future.cancel()
                    future = send()
                    sent = time.monotonic()
                time.sleep(.02)
            result = future.result()
            if not allow_failure and hasattr(result, 'success') and not result.success:
                raise RuntimeError(name+': '+getattr(result, 'message', 'lifecycle command failed'))
            return result
        finally:
            if future is not None and not future.done():
                client.remove_pending_request(future)
                future.cancel()
            self.node.destroy_client(client)

    def snapshot(self):
        localization=self.runtime.localization_state()
        ready = localization.get('ready', False)
        if ready and not self.localized:
            self.localized = True
            self.active = set(self.runtime.localization_state()['active_robots'])
        if self.node.telemetry:
            sensors = self.active - self.transitions.keys() - self.errors.keys()
            if hasattr(self.node, 'required_sensor_robots'):
                sensors |= self.node.required_sensor_robots()
            self.node.telemetry.set_active(sensors)
        return {r:dict(registered=True, enabled=r in self.active and r not in self.transitions and r not in self.errors,
                       phase=self.transitions.get(r, 'ERROR' if r in self.errors else 'ACTIVE' if r in self.active else 'STANDBY'),
                       localization_initialized=ready and r in localization.get('verified_robots',self.fleet['robots']),
                       activation_confirmed=(r not in self.transitions and r not in self.errors and
                           self.applied_enabled.get(r) == (r in self.active)),
                       error=self.errors.get(r, '')) for r in self.owned_robots}

    def receive_authority(self, robot, message):
        try:
            self.authorities[robot] = (json.loads(message.data), time.monotonic())
        except (ValueError, TypeError):
            pass

    def wait_stopped(self, robot, deadline):
        # Stop acceptance is not a terminal action result. Keep Nav2 alive until
        # it confirms cancellation so the dispatcher can safely release its slot.
        while time.monotonic() < deadline:
            state, received = self.authorities.get(robot, ({}, 0.))
            if received >= self.stop_requested_at and state.get('mode') == 'STOPPED' and state.get('phase') == 'IDLE':
                return
            time.sleep(.02)
        raise TimeoutError(robot+': stop terminal state not confirmed; runtime kept alive')

    def request(self, robot, request, response):
        # Stage operations and activation must not change the same ownership concurrently.
        if not self.node.reservation.acquire(False):
            response.message = 'Another runtime operation is running; retry after it completes'
            return response
        try:
            self.snapshot()
            if not self.runtime.localization_state().get('ready', False):
                raise RuntimeError('Mapping membership is fixed for this stage; activation is available after shared localization')
            self.set_enabled(robot, request.data)
            self.errors.pop(robot, None)
            response.success = True
            response.message = json.dumps(self.snapshot()[robot])
        except Exception as error:
            self.errors[robot] = str(error)
            if request.data and robot not in self.active:
                # Failed activation must not leave an expensive half-started profile.
                for process in reversed(self.processes.pop(robot, [])):
                    self.runtime.stop_process(process)
                for kind, name, message in (
                    (SetBool, '/perception/set_enabled', SetBool.Request(data=False)),
                    (ManageLifecycleNodes, '/lifecycle_manager_navigation/manage_nodes',
                        ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE)),
                    (ManageLifecycleNodes, '/lifecycle_manager_recovery/manage_nodes',
                        ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE)),
                    (ManageLifecycleNodes, '/localization_manager/manage_nodes',
                        ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE)),
                    (SetBool, '/localization_scan_filter/set_enabled', SetBool.Request(data=False))):
                    if self.config.get('mapping',{}).get('continuous',False) and name.startswith(('/localization_manager/','/localization_scan_filter/')):
                        continue
                    try:
                        self.call(kind, '/'+robot+name, message, time.monotonic()+3., optional=True)
                    except Exception as cleanup_error:
                        self.node.get_logger().warning('ROBOT_ACTIVATION_CLEANUP: '+str(cleanup_error))
            response.message = str(error)
            self.node.get_logger().error('ROBOT_ACTIVATION_FAILED: '+robot+': '+str(error))
        finally:
            self.transitions.pop(robot, None)
            self.node.publish()
            self.node.reservation.release()
        return response

    def set_enabled(self, robot, enabled):
        if (self.applied_enabled.get(robot) == enabled and
                (robot in self.active) == enabled and robot not in self.errors):
            return
        try:
            self._set_enabled(robot, enabled)
            self.errors.pop(robot, None)
            self.applied_enabled[robot] = enabled
        except Exception as error:
            self.errors[robot] = str(error)
            raise
        finally:
            self.transitions.pop(robot, None)
            self.node.publish()

    def _set_enabled(self, robot, enabled):
        if not enabled and robot not in self.active:
            return
        deadline = time.monotonic()+float(self.config.get('stage_management', {}).get('robot_activation_timeout_s', 90.))
        prefix = '/'+robot
        manager = prefix+'/localization_manager/manage_nodes'
        self.transitions[robot] = 'ENABLING' if enabled else 'DISABLING'
        self.node.publish()
        if enabled:
            continuous=self.config.get('mapping',{}).get('continuous',False)
            if not continuous:
                self.call(SetBool, prefix+'/localization_scan_filter/set_enabled',
                          SetBool.Request(data=True), deadline, optional=True)
            # Localization is already active for a healthy enabled robot; do not reinitialize it.
            backend = self.config.get('localization', {}).get('backend', 'amcl')
            localizer = 'slam_localization' if backend == 'slam' else 'amcl'
            if not continuous:self.manager_state(robot, 'localization_manager', [localizer], deadline)
            # Nav2 activation waits for map TF. Resume its producer before
            # starting a cold navigation stack on a previously sleeping robot.
            if hasattr(self.node,'ensure_navigation'):
                self.node.ensure_navigation(robot)
            if robot not in self.processes and robot not in self.initial_navigation:
                directory = Path(self.config['directory'])
                folder = directory if robot == 'robot1' else directory/robot
                nav = yaml.safe_load((folder/'nav2-runtime.yaml').read_text())
                owned = []
                self.processes[robot] = owned
                try:
                    owned.append(self.runtime.launch(['ros2', 'launch', 'edgeai_navigation',
                        'managed_navigation.launch.py', 'namespace:='+robot,
                        'params_file:='+str(folder/'nav2-runtime.yaml'), ros_time_argument(self.config)], robot+'-activation-nav.log'))
                    authority = Path(self.config['project_root'])/'src/edgeai_navigation/scripts/navigation_authority.py'
                    owned.append(self.runtime.launch(['python3', '-u', str(authority), '--directory', str(folder),
                        '--mode', 'MANUAL', '--tree', nav['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],
                        '--ros-args', '-r', '__ns:='+prefix, '-p', ros_time_argument(self.config)], robot+'-activation-authority.log'))
                    while True:
                        if any(p.poll() is not None for p in owned):
                            raise RuntimeError('Activated navigation process exited')
                        states = [self.call(GetState, prefix+'/'+name+'/get_state', GetState.Request(), deadline)
                                  for name in ('controller_server', 'bt_navigator', 'behavior_server',
                                               'recovery_costmap/recovery_costmap')]
                        if all(result.current_state.id == 3 for result in states):
                            break
                        if time.monotonic() >= deadline:
                            raise TimeoutError('Navigation did not become active')
                        time.sleep(.1)
                except BaseException:
                    for process in reversed(owned):self.runtime.stop_process(process)
                    self.processes.pop(robot, None)
                    raise
            else:
                self.navigation_lifecycle(robot, deadline)
            self.call(SetBool, prefix+'/perception/set_enabled', SetBool.Request(data=True), deadline)
            self.active.add(robot)
        else:
            self.stop_requested_at = time.monotonic()
            self.call(Trigger, prefix+'/navigation_authority/stop', Trigger.Request(), deadline)
            self.wait_stopped(robot, deadline)
            self.call(SetBool, prefix+'/perception/set_enabled', SetBool.Request(data=False), deadline)
            if robot in self.processes:
                for process in reversed(self.processes.pop(robot)):self.runtime.stop_process(process)
            else:
                self.navigation_lifecycle(robot, deadline, enabled=False)
            if not self.config.get('mapping',{}).get('continuous',False):
                self.call(ManageLifecycleNodes, manager,
                          ManageLifecycleNodes.Request(command=ManageLifecycleNodes.Request.PAUSE), deadline)
                self.call(SetBool, prefix+'/localization_scan_filter/set_enabled',
                          SetBool.Request(data=False), deadline, optional=True)
            self.active.discard(robot)
        self.node.get_logger().info('ROBOT_RUNTIME: '+robot+(' enabled' if enabled else ' standby'))
        self.transitions.pop(robot, None)
        self.node.publish()

    def close(self):
        for owned in self.processes.values():
            for process in reversed(owned):self.runtime.stop_process(process)
        self.processes.clear()

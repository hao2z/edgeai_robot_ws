"""Keep Nav2 actions behind the cooperative navigation authority."""
from pathlib import Path
import json
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, GroupAction, OpaqueFunction, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch.conditions import IfCondition
from launch_ros.actions import ComposableNodeContainer, Node, SetParameter, SetRemap, PushRosNamespace
from launch_ros.descriptions import ComposableNode, ParameterFile
from nav2_common.launch import RewrittenYaml


def navigation_nodes(params, params_file, namespace, use_sim_time):
    # Keep upstream server parameters and velocity remaps. Load optional services
    # only when the task uses them, and derive lifecycle membership from that list.
    servers = [
        ('controller_server', 'nav2_controller', 'controller_server', True),
        ('planner_server', 'nav2_planner', 'planner_server', False),
        ('recovery_costmap', 'nav2_costmap_2d', 'nav2_costmap_2d', False),
        ('behavior_server', 'nav2_behaviors', 'behavior_server', True),
        ('bt_navigator', 'nav2_bt_navigator', 'bt_navigator', False),
        ('velocity_smoother', 'nav2_velocity_smoother', 'velocity_smoother', True),
        ('collision_monitor', 'nav2_collision_monitor', 'collision_monitor', False),
    ]
    optional = {
        'smoother_server': ('nav2_smoother', 'smoother_server'),
        'route_server': ('nav2_route', 'route_server'),
        'waypoint_follower': ('nav2_waypoint_follower', 'waypoint_follower'),
        'docking_server': ('opennav_docking', 'opennav_docking'),
    }
    enabled = params.get('navigation_launch', {}).get('ros__parameters', {}).get('optional_servers', [])
    if not isinstance(enabled, list) or any(name not in optional for name in enabled):
        raise ValueError('navigation_launch.optional_servers must list supported optional Nav2 servers')
    for name in dict.fromkeys(enabled):
        package, executable = optional[name]
        servers.append((name, package, executable, False))
    configured = ParameterFile(RewrittenYaml(
        source_file=params_file, root_key=namespace,
        param_rewrites={'autostart': 'true'}, convert_types=True), allow_substs=True)
    settings = params.get('navigation_launch', {}).get('ros__parameters', {})
    respawn = settings.get('respawn', True)
    respawn_delay = float(settings.get('respawn_delay_s', 2.0))
    managed = [s[0] for s in servers if s[0] != 'recovery_costmap']
    # Native Costmap2DROS has lifecycle transitions but does not create a bond.
    # Its own manager disables only that unsupported heartbeat; ordinary Nav2
    # servers keep their original bond-based crash detection.
    recovery_manager = {'autostart': False, 'node_names': ['recovery_costmap/recovery_costmap'],
                        'bond_timeout': 0.0}
    local=params['recovery_costmap']['recovery_costmap']['ros__parameters']
    startup_command=[
            'python3','-u',str(Path(get_package_share_directory('edgeai_navigation'))/'scripts/start_recovery_lifecycle.py'),
            '--global-frame',local['global_frame'],'--robot-frame',local['robot_base_frame'],
            '--poll',str(settings.get('lifecycle_poll_interval_s',.25)),
            '--retry',str(settings.get('lifecycle_retry_interval_s',.25)),
            '--query-timeout',str(settings.get('lifecycle_query_timeout_s',1.)),
            '--timeout',str(settings.get('lifecycle_startup_timeout_s',90.)),
            '--ros-args','-r','__ns:=/'+namespace,'-p','use_sim_time:='+use_sim_time]
    startup=ExecuteProcess(cmd=startup_command,output='screen')
    navigation_startup=ExecuteProcess(cmd=startup_command[:-5]+[
        '--manager','lifecycle_manager_navigation/manage_nodes','--nodes',*managed,
        *startup_command[-5:]],output='screen')
    if settings.get('use_composition', False):
        # Match upstream Nav2: one process per robot, an isolated executor per
        # component, and the same scoped remaps/parameters as standalone nodes.
        plugins = {
            'controller_server': 'nav2_controller::ControllerServer',
            'planner_server': 'nav2_planner::PlannerServer',
            'behavior_server': 'behavior_server::BehaviorServer',
            'bt_navigator': 'nav2_bt_navigator::BtNavigator',
            'velocity_smoother': 'nav2_velocity_smoother::VelocitySmoother',
            'collision_monitor': 'nav2_collision_monitor::CollisionMonitor',
            'smoother_server': 'nav2_smoother::SmootherServer',
            'route_server': 'nav2_route::RouteServer',
            'waypoint_follower': 'nav2_waypoint_follower::WaypointFollower',
            'docking_server': 'opennav_docking::DockingServer',
        }
        extra = [{'use_intra_process_comms': settings.get('use_intra_process_comms', True)}]
        components = [ComposableNode(package=package, plugin=plugins[name], name=name,
                        parameters=[configured], extra_arguments=extra,
                        remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]
                        + ([('cmd_vel', 'cmd_vel_nav')] if velocity else []))
                      for name, package, _, velocity in servers if name != 'recovery_costmap']
        components.append(ComposableNode(package='nav2_lifecycle_manager',
            plugin='nav2_lifecycle_manager::LifecycleManager', name='lifecycle_manager_navigation',
            parameters=[{'autostart': False, 'node_names': managed}],
            extra_arguments=extra))
        components.append(ComposableNode(package='nav2_lifecycle_manager',
            plugin='nav2_lifecycle_manager::LifecycleManager', name='lifecycle_manager_recovery',
            parameters=[recovery_manager], extra_arguments=extra))
        # Jazzy ships Costmap2DROS as an executable, not a registered component.
        # Keep its upstream implementation with a native lifecycle manager.
        recovery = Node(package='nav2_costmap_2d', executable='nav2_costmap_2d',
            name='recovery_costmap', namespace='recovery_costmap', output='screen',
            parameters=[configured], respawn=respawn, respawn_delay=respawn_delay,
            remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')])
        return [startup, navigation_startup, recovery, ComposableNodeContainer(package='rclcpp_components',
            executable='component_container_isolated', name='nav2_container', namespace='',
            parameters=[configured], composable_node_descriptions=components, output='screen',
            arguments=['--ros-args', '--log-level', 'info'])]
    nodes = [Node(package=package, executable=executable, name=name, output='screen',
                  namespace='recovery_costmap' if name == 'recovery_costmap' else '',
                  parameters=[configured], respawn=respawn, respawn_delay=respawn_delay, arguments=['--ros-args', '--log-level', 'info'],
                  remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]
                  + ([('cmd_vel', 'cmd_vel_nav')] if velocity else []))
             for name, package, executable, velocity in servers]
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_navigation', output='screen',
                      parameters=[{'autostart': False, 'node_names': managed}]))
    nodes.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                      name='lifecycle_manager_recovery', output='screen', parameters=[recovery_manager]))
    return [startup,navigation_startup,*nodes]


def setup(context):
    namespace=LaunchConfiguration("namespace").perform(context).strip("/")
    backend="/"+namespace+"/navigation_backend/" if namespace else "/navigation_backend/"
    names = ('navigate_to_pose', 'navigate_through_poses', 'follow_waypoints',
             'follow_path', 'compute_path_to_pose', 'compute_path_through_poses',
             'spin', 'backup', 'drive_on_heading', 'escape_occupied', 'escape_occupied_unchecked', 'wait', 'assisted_teleop',
             'dock_robot', 'undock_robot', 'goal_pose')
    params_file = LaunchConfiguration('params_file').perform(context)
    params = yaml.safe_load(Path(params_file).read_text())
    local = params['local_costmap']['local_costmap']['ros__parameters']
    depth_actions = []
    if 'depth_layer' in local['plugins'] and local['depth_layer'].get('enabled', True):
        script = Path(get_package_share_directory('edgeai_navigation'))/'scripts/depth_obstacle_filter.py'
        # Pass the selected section explicitly: an unqualified YAML node key
        # would not match /robot2/depth_obstacle_filter in a fleet launch.
        args = ['python3', '-u', str(script), '--ros-args', '-r', '__ns:=/'+namespace]
        for name, value in params['depth_obstacle_filter']['ros__parameters'].items():
            args.extend(['-p', name+':='+json.dumps(value)])
        depth_actions.append(ExecuteProcess(cmd=args, output='screen',
            respawn=params.get('navigation_launch', {}).get('ros__parameters', {}).get('respawn', True),
            respawn_delay=float(params.get('navigation_launch', {}).get('ros__parameters', {}).get('respawn_delay_s', 2.0))))
    yielding_actions = []
    robots = params['bt_navigator']['ros__parameters'].get('recovery_robot_names') or [namespace]
    # The first configured vehicle's session owns this shared service.
    owner=LaunchConfiguration('peer_yield_owner',default='').perform(context)
    if owner or namespace == robots[0]:
        if owner and owner!=namespace:raise ValueError('Peer-yield owner must match navigation namespace')
        script = Path(get_package_share_directory('edgeai_navigation'))/'scripts/peer_yield_server.py'
        fleet_args = ['-p', 'robots:='+json.dumps(robots)] if robots else []
        if owner:fleet_args += ['-p','owned_robots:='+json.dumps([owner])]
        yielding_actions.append(ExecuteProcess(cmd=['python3','-u',str(script),
            '--ros-args','-p','use_sim_time:='+LaunchConfiguration('use_sim_time').perform(context),*fleet_args],
            output='screen', respawn=True, respawn_delay=2.0))
    return [
        *yielding_actions,
        *depth_actions,
        GroupAction([
            PushRosNamespace(namespace),
            SetParameter('use_sim_time', LaunchConfiguration('use_sim_time')),
            SetRemap(src="/tf", dst="/tf"),
            SetRemap(src="/tf_static", dst="/tf_static"),
            SetRemap(src='controller_server:cmd_vel', dst='/'+namespace+'/cmd_vel_mppi_raw',
                     condition=IfCondition(LaunchConfiguration('mppi_invert_linear'))),
            # MPPI's predicted optimal path uses the existing local-plan display
            # and diagnostic subscribers. DWB already publishes local_plan.
            SetRemap(src='optimal_trajectory', dst='local_plan'),
            *[SetRemap(src=name, dst=backend+name) for name in names],
            *navigation_nodes(params, params_file, namespace, LaunchConfiguration('use_sim_time').perform(context)),
        ]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='robot1'),
        DeclareLaunchArgument('params_file'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mppi_invert_linear', default_value='false'),
        DeclareLaunchArgument('peer_yield_owner', default_value=''),
        OpaqueFunction(function=setup),
    ])

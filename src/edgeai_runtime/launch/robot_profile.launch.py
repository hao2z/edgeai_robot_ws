"""One robot's local executable profiles, selected by its management agent."""
import json
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgeai_runtime.clock_config import ros_time_argument, use_sim_time
from edgeai_runtime.deployment import validate_robot


def setup(context):
    directory=Path(LaunchConfiguration('directory').perform(context))
    config=json.loads((directory/'mission-runtime.json').read_text())
    robot=validate_robot(config,LaunchConfiguration('robot').perform(context))
    profile=LaunchConfiguration('profile').perform(context)
    folder=directory if robot=='robot1' else directory/robot
    nav=Path(get_package_share_directory('edgeai_navigation'))
    simulated=str(use_sim_time(config)).lower()
    if profile=='mapping':
        mapping=Path(get_package_share_directory('edgeai_mapping'))
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mapping/'launch/robot_mapping.launch.py')),
            launch_arguments={'directory':str(directory),'robot':robot}.items())]
    if profile=='navigation':
        params=yaml.safe_load((folder/'nav2-runtime.yaml').read_text())
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/managed_navigation.launch.py')),
            launch_arguments={'namespace':robot,'params_file':str(folder/'nav2-runtime.yaml'),
                              'use_sim_time':simulated,'peer_yield_owner':robot}.items()),
            ExecuteProcess(cmd=['python3','-u',str(nav/'scripts/navigation_authority.py'),
                '--directory',str(folder),'--mode','STOPPED','--tree',
                params['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],
                '--ros-args','-r','__ns:=/'+robot,'-p',ros_time_argument(config)],output='screen')]
    if profile=='localization':
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/fleet_localization.launch.py')),
            launch_arguments={'directory':str(directory),'robots':','.join(config['fleet']['localization_robots']),
                'robot_only':robot,'localization_backend':config['localization']['backend'],
                'localization_autostart':'false','delegated':'true'}.items())]
    if profile=='frontier':
        candidates=[directory/robot/'frontier-runtime.yaml',folder/'mapping-frontier-runtime.yaml']
        path=next((p for p in candidates if p.is_file()),None)
        if path is None:raise RuntimeError('Frontier configuration was not supplied')
        return [Node(package='frontier_exploration_ros2',executable='frontier_explorer',namespace=robot,
            name='frontier_explorer',parameters=[str(path)],
            remappings=[('/explore/available_frontiers','/'+robot+'/explore/available_frontiers')])]
    if profile=='perception':
        share=Path(get_package_share_directory('edgeai_perception'))
        perception=config['perception']
        targets=','.join(str(t['id'])+':'+t['type'] for t in config['required_targets'])
        geometry=folder/'nav2-runtime.yaml'
        if not geometry.is_file():geometry=directory/'nav2-runtime.yaml'
        executable=Path(get_package_share_directory('edgeai_perception')).parents[1]/'lib/edgeai_perception/aruco_targets.py'
        process=ExecuteProcess(cmd=['python3','-u',str(executable),
            '--suspect-config',str(share/'config/suspect_targets.yaml'),
            '--suspect-navigation-config',str(geometry),
            '--suspect-panel-size',str(perception['panel_size_m']),
            '--ros-args','--params-file',str(share/'config/aruco_targets.yaml'),
            '-p',ros_time_argument(config),'-p','camera_robots:='+robot,
            '-p','camera_initially_enabled:='+str(robot in config['fleet']['mapping_robots']).lower(),
            '-p','observation_role:=detector','-p','dictionary:='+perception['dictionary'],
            '-p','marker_size_m:='+str(perception['marker_size_m']),'-p','target_types:='+targets,
            '-p','output_directory:='+str(folder)], output='screen',
            additional_env={'EDGEAI_ROBOT_NAMES':robot,
                            'EDGEAI_FLEET_NAMES':','.join(config['fleet']['robots'])})
        return [process,RegisterEventHandler(OnProcessExit(target_action=process,
            on_exit=[EmitEvent(event=Shutdown(reason='Robot perception process exited'))]))]
    raise ValueError('Unknown robot profile: '+profile)


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),DeclareLaunchArgument('robot'),
        DeclareLaunchArgument('profile'),OpaqueFunction(function=setup)])

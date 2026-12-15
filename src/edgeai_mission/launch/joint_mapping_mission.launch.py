"""Compose mapping, robot navigation, passive explorers with native robot namespaces."""
from pathlib import Path
import json
from edgeai_runtime.clock_config import ros_time_argument
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from ament_index_python.packages import get_package_share_directory
from edgeai_nav.fleet_config import namespaced_config, configure_peer_costmaps
from edgeai_runtime.deployment import distributed, profile_process


def setup(context):
    directory=Path(LaunchConfiguration('directory').perform(context))
    primary=LaunchConfiguration('include_primary',default='false').perform(context).lower()=='true'
    nav=Path(get_package_share_directory('edgeai_navigation'))
    mapping=Path(get_package_share_directory('edgeai_mapping'))
    mission=Path(get_package_share_directory('edgeai_mission'))
    exploration=Path(get_package_share_directory('edgeai_exploration'))
    source=yaml.safe_load((directory/'nav2-runtime.yaml').read_text())
    runtime_file=directory/'mission-runtime.json'
    runtime=json.loads(runtime_file.read_text())
    if not distributed(runtime):
        raise ValueError('Mapping requires distributed deployment, including single-robot missions')
    fleet=runtime['fleet']
    mappers=fleet['mapping_robots']
    robots=fleet['localization_robots']
    peer=yaml.safe_load((nav/'config/peer_costmap.yaml').read_text())
    # Standby robots need navigation resources before on-demand activation;
    # continuous SLAM never enters the old localization launch that made them.
    for robot in robots:
        if robot=='robot1':continue
        folder=directory/robot;folder.mkdir(exist_ok=True)
        params=namespaced_config(source,robot,source_namespace='robot1')
        configure_peer_costmaps(params,robot,peer,robots)
        (folder/'nav2-runtime.yaml').write_text(yaml.safe_dump(params,sort_keys=False))
    actions=[IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mapping/'launch/joint_mapping.launch.py')),
        launch_arguments={'directory':str(directory)}.items()),
        ExecuteProcess(cmd=['python3','-u',str(mission/'scripts/joint_frontier_monitor.py'),
            '--ros-args','-p',ros_time_argument(runtime),'-p','robots:='+json.dumps(mappers)],output='screen')]
    frontier=yaml.safe_load((exploration/'config/frontier_exploration.yaml').read_text())
    template=frontier['frontier_explorer']['ros__parameters']
    # Geometry was derived alongside Nav2 config on the deployment preparer.
    # R1 does not install robot planner binaries or read their primitive files.
    prepared=yaml.safe_load((directory/'robot1-frontier-runtime.yaml').read_text())['/**']['ros__parameters']
    geometry={key:prepared[key] for key in ('frontier_footprint','frontier_heading_angles')}
    for robot in mappers:
        prefix='/'+robot
        folder=directory/robot;folder.mkdir(exist_ok=True)
        config=source
        if robot!='robot1' or primary:
            if robot!='robot1':
                config=namespaced_config(source,robot,source_namespace='robot1')
                configure_peer_costmaps(config,robot,peer,robots)
            nav_folder=folder if robot!='robot1' else directory
            params_file=nav_folder/'nav2-runtime.yaml'
            if robot!='robot1':params_file.write_text(yaml.safe_dump(config,sort_keys=False))
            actions.append(profile_process(runtime,directory,robot,'navigation'))
        settings=dict(template,**geometry)
        settings.update(use_sim_time=runtime.get('use_sim_time',True),autostart=False,map_topic='/map',robot_base_frame=robot+'/base_footprint',
            costmap_topic=prefix+'/global_costmap/costmap',local_costmap_topic=prefix+'/local_costmap/costmap',
            navigate_to_pose_action_name=prefix+'/navigation/assigned_frontier_to_pose',
            frontier_marker_topic=prefix+'/explore/frontiers',selected_frontier_topic=prefix+'/explore/selected_frontier',
            optimized_map_topic=prefix+'/explore/optimized_map',completion_event_topic=prefix+'/exploration_complete')
        frontier_file=folder/'frontier-runtime.yaml'
        frontier_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':settings}},sort_keys=False))
        if robot!='robot1' or primary:
            actions.append(profile_process(runtime,directory,robot,'frontier'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),DeclareLaunchArgument('include_primary',default_value='false'),OpaqueFunction(function=setup)])

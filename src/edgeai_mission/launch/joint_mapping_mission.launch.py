"""Compose mapping, robot navigation, passive explorers with native robot namespaces."""
from pathlib import Path
import json
from edgeai_nav.clock_config import use_sim_time, ros_time_argument
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, IncludeLaunchDescription, ExecuteProcess
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgeai_nav.fleet_config import namespaced_config, configure_peer_costmaps, frontier_endpoint_geometry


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
    simulated=use_sim_time(runtime)
    fleet=runtime['fleet']
    mappers=fleet['mapping_robots']
    robots=fleet['localization_robots']
    peer=yaml.safe_load((nav/'config/peer_costmap.yaml').read_text())
    footprint=json.loads(source['global_costmap']['global_costmap']['ros__parameters']['footprint'])
    xs,ys=zip(*footprint);bounds=[min(xs),max(xs),min(ys),max(ys)]
    mapping_args={'use_sim_time':str(simulated).lower(),'directory':str(directory),'body_bounds':json.dumps(bounds),'obstacle_robots':json.dumps(robots)}
    mapping_args['robots']=json.dumps(mappers)
    mapping_args['initial_priors']=json.dumps({r:fleet['robots'][r]['initial_relative_pose'] for r in mappers})
    mapper_parameter='robots:='+json.dumps(mappers)
    actions=[
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mapping/'launch/joint_mapping.launch.py')),
            launch_arguments=mapping_args.items()),
        ExecuteProcess(cmd=['python3','-u',str(nav/'scripts/joint_peer_poses.py'),
            '--ros-args','-p',ros_time_argument(runtime),'-p','robots:='+json.dumps(robots)],output='screen'),
        ExecuteProcess(cmd=['python3','-u',str(mission/'scripts/joint_frontier_monitor.py'),
            '--ros-args','-p',ros_time_argument(runtime),'-p',mapper_parameter],output='screen'),
    ]
    frontier=yaml.safe_load((exploration/'config/frontier_exploration.yaml').read_text())
    template=frontier['frontier_explorer']['ros__parameters']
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
            actions.extend([
                IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/managed_navigation.launch.py')),
                    launch_arguments={'namespace':robot,'params_file':str(params_file),'use_sim_time':str(simulated).lower()}.items()),
                ExecuteProcess(cmd=['python3','-u',str(nav/'scripts/navigation_authority.py'),'--directory',str(nav_folder),
                    '--mode','STOPPED','--tree',str(nav/'config/behavior_trees/navigate_with_recovery.xml'),
                    '--ros-args','-r','__ns:='+prefix,'-p',ros_time_argument(runtime)],output='screen'),
            ])
        settings=dict(template,**frontier_endpoint_geometry(config))
        settings.update(use_sim_time=simulated,autostart=False,map_topic='/map',robot_base_frame=robot+'/base_footprint',
            costmap_topic=prefix+'/global_costmap/costmap',local_costmap_topic=prefix+'/local_costmap/costmap',
            navigate_to_pose_action_name=prefix+'/navigation/assigned_frontier_to_pose',
            frontier_marker_topic=prefix+'/explore/frontiers',selected_frontier_topic=prefix+'/explore/selected_frontier',
            optimized_map_topic=prefix+'/explore/optimized_map',completion_event_topic=prefix+'/exploration_complete')
        frontier_file=folder/'frontier-runtime.yaml'
        frontier_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':settings}},sort_keys=False))
        if robot!='robot1' or primary:
            actions.append(Node(package='frontier_exploration_ros2',executable='frontier_explorer',namespace=robot,
                name='frontier_explorer',parameters=[str(frontier_file)],
                remappings=[('/explore/available_frontiers',prefix+'/explore/available_frontiers')],output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),DeclareLaunchArgument('include_primary',default_value='false'),OpaqueFunction(function=setup)])

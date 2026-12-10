"""Local mapping profile loaded only on a coordinator/runtime request."""
import json
from edgeai_nav.clock_config import use_sim_time, ros_time_argument
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def setup(context):
    directory=Path(LaunchConfiguration('directory').perform(context))
    config=json.loads((directory/'mission-runtime.json').read_text())
    simulated=use_sim_time(config)
    fleet=config['fleet'];mappers=fleet['mapping_robots']
    mission=Path(get_package_share_directory('edgeai_mission'))
    if len(mappers)>1:
        return [IncludeLaunchDescription(PythonLaunchDescriptionSource(str(mission/'launch/joint_mapping_mission.launch.py')),
            launch_arguments={'directory':str(directory),'include_primary':'true'}.items())]
    nav=Path(get_package_share_directory('edgeai_navigation'))
    mapping=Path(get_package_share_directory('edgeai_mapping'))
    robot=mappers[0]
    params=yaml.safe_load((mapping/'config/slam_toolbox.yaml').read_text())['slam_toolbox']['ros__parameters']
    params.update(use_sim_time=simulated,map_frame='map',odom_frame=robot+'/odom',
                  base_frame=robot+'/base_footprint',scan_topic='/'+robot+'/scan')
    from edgeai_nav.fleet_config import namespaced_config, configure_peer_costmaps, frontier_endpoint_geometry
    folder=directory if robot=='robot1' else directory/robot
    folder.mkdir(exist_ok=True)
    source=yaml.safe_load((directory/'nav2-runtime.yaml').read_text())
    if robot!='robot1':
        source=namespaced_config(source,robot,source_namespace='robot1')
        configure_peer_costmaps(source,robot,yaml.safe_load((nav/'config/peer_costmap.yaml').read_text()),fleet['localization_robots'])
        (folder/'nav2-runtime.yaml').write_text(yaml.safe_dump(source,sort_keys=False))
    exploration=Path(get_package_share_directory('edgeai_exploration'))
    frontier=yaml.safe_load((exploration/'config/frontier_exploration.yaml').read_text())['frontier_explorer']['ros__parameters']
    frontier.update(frontier_endpoint_geometry(source))
    frontier.update(use_sim_time=simulated,autostart=False,map_topic='/map',robot_base_frame=robot+'/base_footprint',
        costmap_topic='/'+robot+'/global_costmap/costmap',local_costmap_topic='/'+robot+'/local_costmap/costmap',
        navigate_to_pose_action_name='/'+robot+'/navigation/assigned_frontier_to_pose',
        frontier_marker_topic='/'+robot+'/explore/frontiers',selected_frontier_topic='/'+robot+'/explore/selected_frontier',
        optimized_map_topic='/'+robot+'/explore/optimized_map',completion_event_topic='/'+robot+'/exploration_complete')
    frontier_file=folder/'mapping-frontier-runtime.yaml'
    frontier_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':frontier}}))
    actions=[]
    peers=[r for r in fleet['robots'] if r!=robot]
    if peers:
        filtering=yaml.safe_load((nav/'config/fleet_scan_filter.yaml').read_text())
        filtering.pop('localization',None)
        filtering.update(root_odom_frame=robot+'/odom',
            relative_pose=fleet['robots'][peers[0]]['initial_relative_pose'],
            additional_priors=json.dumps({r:fleet['robots'][r]['initial_relative_pose'] for r in peers[1:]}))
        path=directory/'mapping-scan-filter.yaml';path.write_text(yaml.safe_dump({'/**':{'ros__parameters':filtering}}))
        actions.append(ExecuteProcess(cmd=['python3','-u',str(nav/'scripts/fleet_scan_filter.py'),
            '--ros-args','--params-file',str(path),'-p',ros_time_argument(config),
            '-r','odom:=/'+robot+'/odom','-r','scan:=/'+robot+'/scan',
            '-r','robot2/odom:=/'+peers[0]+'/odom','-r','scan_slam:=/'+robot+'/scan_slam'],output='screen'))
        params['scan_topic']='/'+robot+'/scan_slam'
    actions.extend([
        Node(package='edgeai_mapping',executable='anchored_slam_toolbox',name='slam_toolbox',parameters=[params],output='screen'),
        Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='slam_lifecycle_manager',
            parameters=[{'use_sim_time':simulated,'autostart':True,'node_names':['slam_toolbox'],'bond_timeout':0.}]),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(nav/'launch/managed_navigation.launch.py')),
            launch_arguments={'namespace':robot,'params_file':str(folder/'nav2-runtime.yaml'),'use_sim_time':str(simulated).lower()}.items()),
        ExecuteProcess(cmd=['python3','-u',str(nav/'scripts/navigation_authority.py'),'--directory',str(folder),
            '--mode','STOPPED','--tree',str(nav/'config/behavior_trees/navigate_with_recovery.xml'),
            '--ros-args','-r','__ns:=/'+robot,'-p',ros_time_argument(config)],output='screen'),
        Node(package='frontier_exploration_ros2',executable='frontier_explorer',namespace=robot,
            name='frontier_explorer',parameters=[str(frontier_file)],output='screen')])
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),OpaqueFunction(function=setup)])

"""One upstream-compatible SLAM instance; no DDS discovery of other robots required."""
import json
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler, EmitEvent
from launch.event_handlers import OnProcessExit
from launch.events import Shutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgeai_runtime.mission_fleet import slam_robots


def setup(context):
    directory = Path(LaunchConfiguration('directory').perform(context))
    robot = LaunchConfiguration('robot').perform(context)
    config = json.loads((directory/'mission-runtime.json').read_text())
    fleet = config['fleet']
    if robot not in slam_robots(config):
        raise ValueError('Robot is not assigned to mapping: '+robot)
    share = Path(get_package_share_directory('edgeai_mapping'))
    settings = yaml.safe_load((share/'config/slam_toolbox.yaml').read_text())['slam_toolbox']['ros__parameters']
    parameters = yaml.safe_load((share/'config/distributed_mapping.yaml').read_text())
    settings.update(parameters['slam'])
    priors = {r:fleet['robots'][r]['initial_relative_pose'] for r in fleet['robots']}
    pose = priors[robot]
    settings.update(use_sim_time=config.get('use_sim_time', True), use_lifecycle_manager=True,
                    map_frame=robot+'/map', odom_frame=robot+'/global_odom', transform_publish_period=0.,
                    base_frame=robot+'/base_footprint', scan_topic='/'+robot+'/scan',
                    map_name='/'+robot+'/slam/map', enable_interactive_mode=False,
                    scan_publish_topic='/'+robot+'/slam/outgoing_scan',
                    scan_subscribe_topic='/'+robot+'/slam/incoming_scan',
                    initial_priors_json=json.dumps(priors),
                    graph_export_path=str(directory/(robot+'-export-graph')))
    actions=[]
    filtering=parameters['peer_filter']
    if filtering['enabled'] and len(fleet['robots'])>1:
        nav=yaml.safe_load((directory/'nav2-runtime.yaml').read_text())
        points=json.loads(nav['global_costmap']['global_costmap']['ros__parameters']['footprint'])
        xs,ys=zip(*points)
        actions.append(Node(package='edgeai_mapping',executable='peer_scan_filter.py',namespace=robot,prefix='python3 -u',
            parameters=[dict(use_sim_time=config.get('use_sim_time',True),robot=robot,robots=list(fleet['robots']),
                             bounds=[min(xs),max(xs),min(ys),max(ys)],margin_m=filtering['margin_m'],max_age_s=filtering['max_age_s'],
                             tf_wait_s=filtering['tf_wait_s'],queue_size=filtering['queue_size'],
                             retry_interval_s=filtering['retry_interval_s'],
                             prior_robots=[r for r in fleet['robots'] if r not in slam_robots(config)] or [''],
                             initial_pose_margin_m=filtering['initial_pose_margin_m'],
                             bootstrap_frame=robot+'/global_odom',initial_poses_json=json.dumps(priors))],
            remappings=[('scan','/'+robot+'/scan'),('scan_slam','/'+robot+'/scan_slam')]))
        settings['scan_topic']='/'+robot+'/scan_slam'
    actions += [
        Node(package='edgeai_mapping', executable='distributed_slam_toolbox', name='slam_toolbox',
             namespace=robot, parameters=[settings], output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='mapping_lifecycle_manager',
             namespace=robot, parameters=[dict(use_sim_time=config.get('use_sim_time',True), autostart=True,
                                              node_names=['slam_toolbox'],bond_timeout=0.)])]
    # Propagate fatal child exits to the profile owner instead of hanging readiness.
    return actions+[RegisterEventHandler(OnProcessExit(target_action=action,
        on_exit=[EmitEvent(event=Shutdown(reason='Mapping child exited: '+robot))])) for action in actions]



def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),DeclareLaunchArgument('robot'),OpaqueFunction(function=setup)])

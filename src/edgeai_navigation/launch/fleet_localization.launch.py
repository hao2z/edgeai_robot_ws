"""Static-map localization and managed navigation for the configured fleet."""
import json
from edgeai_runtime.clock_config import use_sim_time, ros_time_argument
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgeai_runtime.deployment import distributed, profile_process


def setup(context):
    directory=Path(LaunchConfiguration('directory').perform(context))
    runtime_file=directory/'mission-runtime.json'
    clock_config=json.loads(runtime_file.read_text()) if runtime_file.is_file() else {}
    simulated=use_sim_time(clock_config)
    lifecycle_config=yaml.safe_load((directory/'fleet-localization-config.yaml').read_text())
    bond_timeout=float(lifecycle_config['lifecycle_bond_timeout_s'])
    if bond_timeout<=0:raise ValueError('localization lifecycle_bond_timeout_s must be positive')
    robot_only=LaunchConfiguration('robot_only',default='').perform(context)
    delegated=LaunchConfiguration('delegated',default='false').perform(context).lower()=='true'
    autostart=LaunchConfiguration('localization_autostart',default='true').perform(context).lower()=='true'
    robots=tuple(filter(None,LaunchConfiguration('robots',default='').perform(context).split(',')))
    if not robots:
        fleet=json.loads((directory/'mission-runtime.json').read_text())['fleet']
        robots=tuple(fleet['localization_robots'])
    reused=tuple(filter(None,LaunchConfiguration('reused_navigation',default='').perform(context).split(',')))
    navigation=tuple(filter(None,(LaunchConfiguration('navigation_robots',default='').perform(context) or ','.join(robots)).split(',')))
    if not set(navigation)<=set(robots):raise ValueError('Navigation robots must belong to the localized fleet')
    if not set(reused)<=set(robots):raise ValueError('Reused navigation must belong to the configured fleet')
    if robot_only and robot_only not in robots:raise ValueError('Unknown localizer owner')
    backend=LaunchConfiguration('localization_backend',default='amcl').perform(context)
    if backend not in ('slam','amcl'):
        raise ValueError(f'Unsupported localization backend {backend!r}')
    use_slam=backend=='slam'
    localizer='slam_localization' if use_slam else 'amcl'
    pose_topic='localization_pose' if use_slam else 'amcl_pose'
    seed_file=directory/'slam-localization-seeds.json'
    seeds=json.loads(seed_file.read_text()) if seed_file.is_file() else {}
    if use_slam:
        mapping_share=Path(get_package_share_directory('edgeai_mapping'))
        slam=yaml.safe_load((mapping_share/'config/slam_localization.yaml').read_text())
    share=Path(get_package_share_directory('edgeai_navigation'))
    filter_config=yaml.safe_load((share/'config/fleet_scan_filter.yaml').read_text())
    localization_filter=dict(filter_config.get('localization',{}))
    filter_enabled=localization_filter.pop('enabled',True)
    if not use_slam:
        correction_guard=yaml.safe_load((share/'config/amcl_correction_guard.yaml').read_text())
        guard_enabled=correction_guard.pop('enabled',True)
    frames=[]
    actions=[] if robot_only else [Node(package='nav2_map_server',executable='map_server',name='map_server',
                  parameters=[{'use_sim_time':simulated,'yaml_filename':str(directory/'cooperative-map.yaml')}])]
    for ns in robots:
        if robot_only and ns!=robot_only:continue
        if distributed(clock_config) and not delegated:
            actions.append(profile_process(clock_config,directory,ns,'localization'))
            continue
        folder=directory if ns=='robot1' else directory/ns
        config=yaml.safe_load((folder/'nav2-runtime.yaml').read_text())
        params=dict(config['amcl']['ros__parameters'])
        params.update(use_sim_time=simulated,map_topic='/map',set_initial_pose=False)
        if filter_enabled and len(robots)>1 and distributed(clock_config):
            # Only own TF is local; R1 redistributes source-stamped peer poses.
            if ns not in seeds:raise ValueError('Missing localization filter bootstrap pose: '+ns)
            actions.append(Node(package='edgeai_mapping',executable='peer_scan_filter.py',
                namespace=ns,name='localization_scan_filter',prefix='python3 -u',
                parameters=[dict(use_sim_time=simulated,robot=ns,robots=list(robots),
                    bounds=filter_config['bounds'],margin_m=localization_filter['margin_m'],
                    max_age_s=localization_filter['max_age_s'],
                    tf_wait_s=localization_filter['tf_wait_s'],queue_size=localization_filter['queue_size'],
                    retry_interval_s=localization_filter['retry_interval_s'],
                    # The localizer needs its first filtered scan before it can
                    # publish map->odom. Initial handover is stationary, so use
                    # the saved map->base pose only until that TF first exists.
                    bootstrap_frame=params['base_frame_id'],bootstrap_pose=seeds[ns],
                    tracking_frame=params['odom_frame_id'],
                    initial_poses_json=json.dumps(seeds))],
                remappings=[('scan_slam','scan_localization'),
                    ('set_enabled','localization_scan_filter/set_enabled')]))
            params['scan_topic']='scan_localization'
        elif filter_enabled and len(robots)>1:
            other,*additional=(f'{peer}/' for peer in robots if peer!=ns)
            filtering=dict(localization_filter,use_sim_time=simulated,bounds=filter_config['bounds'],
                own_odom_frame=params['odom_frame_id'],other_odom_frame=other+'odom',
                other_base_frame=other+'base_footprint',other_pose_topic='/'+other+pose_topic,
                own_pose_topic=pose_topic)
            if additional:
                filtering['additional_peers']=json.dumps([
                    [peer+'base_footprint',peer+'odom','/'+peer+pose_topic] for peer in additional])
            filter_file=folder/'localization-scan-filter.yaml'
            filter_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':filtering}}))
            actions.append(ExecuteProcess(cmd=['python3','-u',str(share/'scripts/fleet_scan_filter.py'),
                '--localization','--ros-args','--params-file',str(filter_file),
                '-r','__ns:=/'+ns],output='screen'))
            params['scan_topic']='scan_localization'
        if use_slam:
            from edgeai_mapping.graph_storage import stage_graph
            graph_storage,graph_file=stage_graph(directory/'localization-graph')
            settings=dict(slam,use_sim_time=simulated,map_frame='map',map_name=f'/{ns}/localization_grid',
                odom_frame=params['odom_frame_id'],base_frame=params['base_frame_id'],
                scan_topic=f'/{ns}/{params["scan_topic"].lstrip("/")}',
                map_file_name=str(graph_file),map_start_pose=seeds[ns])
            (folder/'slam-localization.yaml').write_text(
                yaml.safe_dump({'/**':{'ros__parameters':settings}}))
            localizer_node=Node(package='edgeai_mapping',executable='fleet_slam_localizer',
                namespace=ns,name=localizer,parameters=[settings])
            actions.extend([localizer_node,RegisterEventHandler(OnProcessExit(target_action=localizer_node,
                on_exit=lambda event,context,storage=graph_storage:storage.cleanup()))])
            continue
        # Persist the effective AMCL settings separately from generic Nav2/obstacle input.
        (folder/'amcl-localization.yaml').write_text(yaml.safe_dump({'/**':{'ros__parameters':params}}))
        remappings=[]
        if guard_enabled and params.get('tf_broadcast',True):
            frames.append((ns,params['odom_frame_id'],params['base_frame_id']))
            remappings=[('/tf',f'/{ns}/amcl_tf')]
        actions.append(Node(package='nav2_amcl',executable='amcl',namespace=ns,name='amcl',
                            parameters=[params],remappings=remappings))
    if frames:
        guard_robots,odom_frames,base_frames=map(list,zip(*frames))
        guard_params=dict(correction_guard,use_sim_time=simulated,robots=guard_robots,odom_frames=odom_frames,
                          base_frames=base_frames)
        guard_file=directory/'amcl-correction-guard.yaml'
        guard_file.write_text(yaml.safe_dump({'/**':{'ros__parameters':guard_params}}))
        actions.append(ExecuteProcess(cmd=['python3','-u',str(share/'scripts/amcl_correction_guard.py'),
            '--ros-args','--params-file',str(guard_file)],output='screen'))
    # Nav2 bonds use relative "bond" topics and the node's basename as ID.
    # Each namespace therefore needs its own manager; a root manager cannot
    # monitor robot2/amcl as if it published ID "robot2/amcl" on /bond.
    # The mission still owns the complete launch and starts map/root first.
    if not robot_only:
        actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',name='shared_localization_manager',
            parameters=[{'use_sim_time':simulated,'autostart':autostart,'bond_timeout':bond_timeout,'node_names':['map_server']}]))
    for ns in robots:
        if robot_only and ns!=robot_only:continue
        if distributed(clock_config) and not delegated:continue
        actions.append(Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',
            namespace=ns,name='localization_manager',
            parameters=[{'use_sim_time':simulated,'autostart':autostart,'bond_timeout':bond_timeout,'node_names':[localizer]}]))
    for ns in (robot for robot in navigation if robot not in reused):
        if robot_only:continue
        if distributed(clock_config):
            actions.append(profile_process(clock_config,directory,ns,'navigation'))
            continue
        folder=directory if ns=='robot1' else directory/ns
        config=yaml.safe_load((folder/'nav2-runtime.yaml').read_text())
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(str(share/'launch/managed_navigation.launch.py')),
            launch_arguments={'namespace':ns,'params_file':str(folder/'nav2-runtime.yaml'),'use_sim_time':str(simulated).lower()}.items()))
        # The authority inherits the same namespace; all of its ROS endpoints are relative.
        actions.append(ExecuteProcess(cmd=['python3','-u',str(share/'scripts/navigation_authority.py'),
            '--directory',str(folder),'--mode','MANUAL','--tree',
            config['bt_navigator']['ros__parameters']['default_nav_to_pose_bt_xml'],
            '--ros-args','-r','__ns:=/'+ns,'-p',ros_time_argument(clock_config)],output='screen'))
    return actions


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('directory'),
        DeclareLaunchArgument('robots',default_value=''),
        DeclareLaunchArgument('reused_navigation',default_value=''),
        DeclareLaunchArgument('navigation_robots',default_value=''),
        DeclareLaunchArgument('localization_autostart',default_value='true'),
        DeclareLaunchArgument('robot_only',default_value=''),
        DeclareLaunchArgument('delegated',default_value='false'),
        DeclareLaunchArgument('localization_backend',default_value='amcl'),OpaqueFunction(function=setup)])

"""Use the existing Nav2 controller/guard with independent per-robot TF trees."""
from pathlib import Path
import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
from edgeai_autonomy.drive_odometry import AXLE_OFFSET_X, axle_goal
from edgeai_autonomy.motion_safety import FRONT, REAR, HALF_WIDTH, SAFETY_MARGIN
from edgeai_autonomy.midterm_policy import GLOBAL_PLANNER_RADIUS
import json


def build(context):
    ns=LaunchConfiguration('robot_namespace').perform(context)
    speed=float(LaunchConfiguration('simulation_speed',default='1.0').perform(context))
    output=Path(LaunchConfiguration('output').perform(context));output.mkdir(parents=True,exist_ok=True)
    map_file=LaunchConfiguration('map').perform(context)
    index=0 if ns!='robot2' else 1
    from edgeai_autonomy.midterm_scene import SPAWNS
    x,y,heading=SPAWNS[index]
    initial_pose=LaunchConfiguration('initial_pose_map',default='').perform(context)
    if initial_pose:
        import math
        values=json.loads(initial_pose)
        if len(values)!=3 or not all(isinstance(v,(int,float)) and math.isfinite(v) for v in values):
            raise ValueError('initial_pose_map must contain finite map-frame x, y, yaw')
        x,y,heading=values
    cfg=yaml.safe_load((Path(get_package_share_directory('edgeai_autonomy'))/'config/nav2.yaml').read_text().replace('/scan','scan').replace('/odom','odom'))
    config_path=LaunchConfiguration('config',default='').perform(context)
    config_path=Path(config_path) if config_path else Path(get_package_share_directory('edgeai_autonomy'))/'config/midterm.yaml'
    midterm=yaml.safe_load(config_path.read_text())
    cfg['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']=midterm['cruise_speed_mps']
    cfg['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_angular_vel']=midterm['turn_speed_radps']
    cfg['behavior_server']['ros__parameters']['max_rotational_vel']=midterm['turn_speed_radps']
    if map_file:
        cfg['controller_server']['ros__parameters']['FollowPath']['desired_linear_vel']=midterm['part2_cruise_speed_mps']
        cfg['controller_server']['ros__parameters']['FollowPath']['rotate_to_heading_angular_vel']=midterm['part2_turn_speed_radps']
        cfg['behavior_server']['ros__parameters']['max_rotational_vel']=midterm['part2_turn_speed_radps']
        # The rescue coordinator stops early on safe region entry. If it cannot,
        # Nav2 must not finish 10 cm outside that region and hand back control.
        cfg['controller_server']['ros__parameters']['general_goal_checker']['xy_goal_tolerance']=.025
    controller=cfg['controller_server']['ros__parameters']['FollowPath']
    controller['lookahead_dist']=midterm.get('controller_lookahead_m',controller['lookahead_dist'])
    controller['approach_velocity_scaling_dist']=midterm.get('approach_velocity_scaling_dist_m', .5)
    controller['min_approach_linear_velocity']=midterm.get('min_approach_speed_mps', .03)
    # One collision envelope and one explicit margin, expressed at the axle.
    local=cfg['local_costmap']['local_costmap']['ros__parameters']
    local['footprint']=json.dumps([[x-AXLE_OFFSET_X,y] for x,y in
        [(FRONT,HALF_WIDTH),(FRONT,-HALF_WIDTH),(-REAR,-HALF_WIDTH),(-REAR,HALF_WIDTH)]])
    local['footprint_padding']=SAFETY_MARGIN
    prefix='/'+ns if ns else ''
    cfg['bt_navigator']['ros__parameters']['odom_topic']=prefix+'/odom'
    for kind in ('local_costmap','global_costmap'):
        costmap=cfg[kind][kind]['ros__parameters']
        costmap['use_sim_time']=True
        costmap['static_layer']['map_topic']=prefix+'/map'
        for layer in ('voxel_layer','obstacle_layer'):
            if layer in costmap:
                sensor_layer = costmap[layer]
                sensor_layer['scan']['topic']=prefix+'/scan'
                if midterm.get('bench_peer_starts'):
                    sensor_layer['observation_sources'] += ' peer_scan'
                    sensor_layer['peer_scan'] = dict(sensor_layer['scan'], topic='/peer_scan',
                                                     clearing=True, inf_is_valid=True,
                                                     obstacle_max_range=6., raytrace_max_range=8.)
    # NavFn plans a point path using the inscribed radius. A rectangular
    # footprint alone permits passages too narrow to turn through (O2/W1).
    # Keep the measured rectangle locally; require 0.32 m global clearance.
    global_costmap=cfg['global_costmap']['global_costmap']['ros__parameters']
    global_costmap.update(footprint='', robot_radius=midterm.get('global_planner_radius_m', GLOBAL_PLANNER_RADIUS), footprint_padding=0.)
    if ns and map_file:
        # Track the current peer scan separately from the static map. Free rays
        # clear old peer positions so a robot can route around a parked teammate.
        global_costmap['plugins']=['static_layer','inflation_layer']
        if midterm.get('stage2'):
            peer_layer = global_costmap['obstacle_layer']
            peer_layer['observation_sources'] = 'peer_scan'
            peer_topic = '/planning_peers' if midterm.get('reserve_leader_slot') else '/peer_scan'
            peer_layer['peer_scan'] = dict(peer_layer.pop('scan'), topic=prefix+peer_topic,
                                           inf_is_valid=True, obstacle_max_range=6., raytrace_max_range=8.)
            global_costmap['plugins'].insert(1, 'obstacle_layer')
        # Dynamic collision checking uses the guard's current laser + peer
        # samples, not persistent cells left behind in the rolling costmap.
        local['plugins']=['static_layer','inflation_layer']
        local['global_frame']='map'
        cfg['behavior_server']['ros__parameters']['local_frame']='map'
    cfg['map_server']={'ros__parameters':{'yaml_filename':map_file,'use_sim_time':True,'topic_name':'map','frame_id':'map'}}
    # Differential motion assumes its reference lies on the wheel axle. The
    # chassis translates sideways during a pure spin, which otherwise injects
    # spurious translational noise and makes near-goal localization oscillate.
    amcl_x,amcl_y=axle_goal(x,y,heading)
    cfg['amcl']={'ros__parameters':{'use_sim_time':True,'base_frame_id':'drive_axle','odom_frame_id':'odom','global_frame_id':'map',
        'scan_topic':'scan','robot_model_type':'nav2_amcl::DifferentialMotionModel','set_initial_pose':True,
        'initial_pose':{'x':amcl_x,'y':amcl_y,'yaw':heading,'z':0.},'tf_broadcast':True,'transform_tolerance':.5,
        # Corrected simulator odometry has low noise; retain nonzero uncertainty.
        'alpha1':.02,'alpha2':.02,'alpha3':.02,'alpha4':.02,'alpha5':.02,'max_beams':90,
        'update_min_d':.05,'update_min_a':.05,'min_particles':500,'max_particles':2000,'laser_max_range':12.,
        'laser_model_type':'likelihood_field','laser_sigma_hit':.05,'z_hit':.95,'z_rand':.05,
        'always_reset_initial_pose':True}}
    for params in cfg.values():
        if 'ros__parameters' in params:params['ros__parameters']['use_sim_time']=True
    path=output/f'{ns or "single"}_nav2.yaml';path.write_text(yaml.safe_dump({ns:cfg} if ns else cfg))
    tf=[('/tf',f'/{ns}/tf' if ns else '/tf'),('/tf_static',f'/{ns}/tf_static' if ns else '/tf_static')]
    pairs=[('nav2_controller','controller_server'),('nav2_planner','planner_server'),('nav2_behaviors','behavior_server'),('nav2_bt_navigator','bt_navigator')]
    if map_file:pairs = [('nav2_map_server','map_server'),('nav2_amcl','amcl')] + pairs
    nodes=[Node(package=p,executable=n,name=n,namespace=ns,parameters=[str(path)],remappings=tf+[('cmd_vel','cmd_vel_nav')]) for p,n in pairs]
    guard_remaps = [('stage1/'+topic, '/stage2/'+topic) for topic in ('start','end','halt')] if midterm.get('stage2') else []
    nodes += [Node(package='tf2_ros',executable='static_transform_publisher',namespace=ns,remappings=tf,
                   arguments=['--x',str(AXLE_OFFSET_X),'--frame-id','base_footprint','--child-frame-id','drive_axle']),
              Node(package='edgeai_autonomy',executable='velocity_guard',namespace=ns,remappings=guard_remaps,
                   parameters=[{'require_peer_scan':bool(ns or midterm.get('bench_peer_starts')), 'predictive_guard':True,
                                'max_linear':float(controller['desired_linear_vel']),
                                'max_angular':float(controller['rotate_to_heading_angular_vel']),
                                'stage_budget':float(midterm['mission_timeout_sim_seconds']) if midterm.get('stage1') else (float(midterm['task_timeout_sim_seconds']) if midterm.get('stage2') else 0.),
                                'use_sim_time':True, 'check_frequency':20.*speed}]),
              Node(package='nav2_lifecycle_manager',executable='lifecycle_manager',namespace=ns,
                   parameters=[{'use_sim_time':True,'autostart':True,'node_names':[n for p,n in pairs]}])]
    return nodes


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('robot_namespace',default_value=''),DeclareLaunchArgument('map',default_value=''),
                              DeclareLaunchArgument('simulation_speed',default_value='1.0'),DeclareLaunchArgument('config',default_value=''),
                              DeclareLaunchArgument('initial_pose_map',default_value=''),DeclareLaunchArgument('output'),OpaqueFunction(function=build)])

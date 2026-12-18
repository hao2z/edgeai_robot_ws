"""Bind arrival rules to each managed action, without mutable selector topics."""
from pathlib import Path
import xml.etree.ElementTree as ET
import yaml
from copy import deepcopy


POLICIES = {
    'position': ('general_goal_checker', 'GridBased'),
    'heading': ('heading_goal_checker', 'GridBasedHeading'),
    'rescue': ('rescue_goal_checker', 'GridBasedRescue'),
    # Input yaw is a tie/order preference among feasible terminal headings.
    'frontier': ('frontier_goal_checker', 'GridBasedFrontier'),
    'cooperative': ('cooperative_goal_checker', 'GridBasedCooperative'),
}
# Upstream Nav2 shim and our latest-TF fork share parameters and policy handling.
SHIM_PLUGINS = ('nav2_rotation_shim_controller::RotationShimController',
                'edgeai_navigation::LatestTfRotationShim')
CONTROLLERS = {'position':'FollowPath','heading':'FollowPathHeading','rescue':'FollowPathRescue',
               'frontier':'FollowPathFrontier','cooperative':'FollowPathCooperative'}

# Task/request adapters own policy selection; the authority only arbitrates execution.
ACTION_ROUTES = (
    ('navigation/assigned_frontier_to_pose', 'MANUAL', 'frontier'),
    ('navigate_to_pose', 'MANUAL', 'position'),
    ('navigation/heading_to_pose', 'MANUAL', 'heading'),
    ('navigation/rescue_to_pose', 'MANUAL', 'rescue'),
    ('navigation/cooperative_to_pose', 'MANUAL', 'cooperative'),
)


def configure_controllers(config, profile_dir=None):
    """Separate XY-only tracking from yaw alignment using the same base tuning."""
    control=config['controller_server']['ros__parameters']
    base=deepcopy(control['FollowPath'])
    default_align_start=base.pop('align_start_with_shim',False)
    if type(default_align_start) is not bool:
        raise ValueError('Default align_start_with_shim must be a boolean')
    profile_dir=Path(profile_dir) if profile_dir else Path(__file__).resolve().parents[1]/'config/navigation_tasks'
    from navigation_config import merge
    planners=config['planner_server']['ros__parameters']
    planner_templates=deepcopy(planners)
    checker_templates=deepcopy(control)
    configured=set()
    for policy,(checker,planner_id) in POLICIES.items():
        settings=yaml.safe_load((profile_dir/(policy+'.yaml')).read_text())
        if set(settings)-{'require_heading','align_start_with_shim','controller','planner','shim','goal_checker'}:
            raise ValueError('Unknown navigation task option: '+policy)
        heading=settings.get('require_heading')
        if type(heading) is not bool:
            raise ValueError('Navigation task flags must be booleans: '+policy)
        align_start=settings.get('align_start_with_shim',default_align_start)
        if type(align_start) is not bool:
            raise ValueError('align_start_with_shim must be a boolean: '+policy)
        for key in ('controller','planner','shim','goal_checker'):
            if not isinstance(settings.get(key,{}),dict):raise ValueError('Invalid '+policy+'.'+key)
        template='rescue_goal_checker' if policy in ('rescue','cooperative') else 'heading_goal_checker' if heading else 'general_goal_checker'
        control[checker]=merge(checker_templates.get(template,checker_templates['general_goal_checker']),settings.get('goal_checker',{}))
        if not heading:
            control[checker]['plugin']='nav2_controller::PositionGoalChecker'
            control[checker].pop('yaw_goal_tolerance',None)
        elif control[checker]['plugin']=='nav2_controller::PositionGoalChecker':
            control[checker]['plugin']='nav2_controller::SimpleGoalChecker'
            control[checker].setdefault('yaw_goal_tolerance',.25)
        planner=deepcopy(planner_templates.get('GridBasedHeading',planner_templates['GridBased']) if heading else planner_templates['GridBased'])
        planner=merge(planner,settings.get('planner',{}))
        if 'Lattice' not in planner['plugin']:planner.pop('allow_reverse_expansion',None)
        elif type(planner.get('allow_reverse_expansion',False)) is not bool:
            raise ValueError('allow_reverse_expansion must be a boolean: '+policy)
        planners[planner_id]=planner
        controller=CONTROLLERS[policy]
        if controller in configured:continue
        configured.add(controller)
        follow=merge(base,settings.get('controller',{}))
        primary=follow.get('primary_controller',follow['plugin'])
        if primary!='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController':
            # Apply the task's controller-only permission to velocity bounds on DWB/MPPI.
            reverse=follow.pop('allow_reversing',True)
            if type(reverse) is not bool:
                raise ValueError('allow_reversing must be a boolean: '+policy)
        if primary=='dwb_core::DWBLocalPlanner':
            critics=[c for c in follow['critics'] if c!='RotateToGoal']
            if heading:critics.insert(0,'RotateToGoal')
            follow['critics']=critics
            # DWB cannot lock translation outside the selected checker's XY window.
            follow['xy_goal_tolerance']=control[checker]['xy_goal_tolerance']
            if not reverse:follow['min_vel_x']=max(0.,follow.get('min_vel_x',0.))
            if not heading:
                for name in list(follow):
                    if name.startswith('RotateToGoal.'):del follow[name]
        elif primary=='nav2_mppi_controller::MPPIController':
            follow['critics']=[c for c in follow['critics'] if c!='GoalAngleCritic']
            if heading:follow['critics'].append('GoalAngleCritic')
            if not reverse:follow['vx_min']=max(0.,follow.get('vx_min',0.))
        elif primary=='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController':
            if type(follow.get('allow_reversing',False)) is not bool:
                raise ValueError('allow_reversing must be a boolean: '+policy)
        if follow['plugin'] in SHIM_PLUGINS:
            rpp_shim=primary=='nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'
            if rpp_shim and not (heading or align_start):
                follow['plugin']=primary
                for key in ('primary_controller','angular_dist_threshold','angular_disengage_threshold',
                            'forward_sampling_distance','simulate_ahead_time','rotate_to_heading_once',
                            'rotate_to_goal_heading','use_path_orientations','closed_loop'):
                    follow.pop(key,None)
            else:
                follow=merge(follow,settings.get('shim',{}))
                # Jazzy native Shim compares path yaw and robot yaw in one frame.
                if follow.get('use_path_orientations',False):
                    config['local_costmap']['local_costmap']['ros__parameters']['global_frame']=(
                        config['global_costmap']['global_costmap']['ros__parameters']['global_frame'])
        control[CONTROLLERS[policy]]=follow
    control['controller_plugins']=list(dict.fromkeys(control['controller_plugins']+list(CONTROLLERS.values())))
    control['goal_checker_plugins']=list(dict.fromkeys(control['goal_checker_plugins']+[c for c,_ in POLICIES.values()]))
    planners['planner_plugins']=list(dict.fromkeys(planners['planner_plugins']+[p for _,p in POLICIES.values()]))
    # Native behavior collision checking consumes bare Pose2D coordinates.
    # Its pose frame must match the costmap frame; it does not transform them.
    behavior=config['behavior_server']['ros__parameters']
    behavior['local_frame']=config['local_costmap']['local_costmap']['ros__parameters']['global_frame']
    behavior['global_frame']=config['global_costmap']['global_costmap']['ros__parameters']['global_frame']


def managed_trees(source, directory, namespace=""):
    """Use the ROS namespace for actions and runtime TF frames for geometry."""
    namespace = namespace.strip("/")
    if not source:
        return dict.fromkeys(POLICIES, '')  # Test backends without a behavior tree.
    import math
    actions=yaml.safe_load((Path(source).parent.parent/'recovery_actions.yaml').read_text())
    list_keys={'distances','angles','occupied_distances','occupied_angles'}
    scalar_keys={'max_distance','max_angle','unchecked_distance','unchecked_angle',
                 'ordinary_linear_speed','ordinary_translation_time_allowance',
                 'occupied_linear_speed','unchecked_linear_speed',
                 'translation_time_allowance','rotation_time_allowance',
                 'no_progress_timeout_s','no_progress_distance_m','retry_progress_m',
                 'retry_progress_rad','adaptive_progress_m','adaptive_progress_rad',
                 'adaptive_contact_tolerance_m2','adaptive_cost_tolerance','contact_weight',
                 'continuation_bonus','reverse_penalty','max_same_direction','max_total_attempts','unchecked_attempts'}
    if not isinstance(actions,dict) or set(actions) != list_keys | scalar_keys:
        raise ValueError('Recovery action settings must contain exactly the documented keys')
    for key,value in actions.items():
        if (key in list_keys) != isinstance(value,list):
            raise ValueError('Invalid recovery action setting type: '+key)
        values=value if isinstance(value,list) else [value]
        if not values or any(isinstance(v,bool) or not isinstance(v,(int,float)) or not math.isfinite(v) or v <= 0 for v in values):
            raise ValueError('Invalid recovery action setting: '+key)
    for key in ('max_same_direction','max_total_attempts','unchecked_attempts'):
        if not isinstance(actions[key],int):raise ValueError('Recovery count must be an integer: '+key)
    for key,limit in (('distances','max_distance'),('occupied_distances','max_distance'),
                      ('angles','max_angle'),('occupied_angles','max_angle'),
                      ('unchecked_distance','max_distance'),('unchecked_angle','max_angle')):
        if max(actions[key] if isinstance(actions[key],list) else [actions[key]]) > actions[limit]:
            raise ValueError('Recovery candidate exceeds '+limit+': '+key)
    runtime=Path(directory)/'nav2-runtime.yaml'
    actual='[]'
    robot_frame='base_footprint'
    odom_frame='odom'
    tf_timing = {}
    if runtime.is_file():
        config=yaml.safe_load(runtime.read_text())
        actual=config['local_costmap']['local_costmap']['ros__parameters'].get('footprint','[]')
        robot_frame=config.get('bt_navigator',{}).get('ros__parameters',{}).get('robot_base_frame',robot_frame)
        behavior=config.get('behavior_server',{}).get('ros__parameters',{})
        odom_frame=behavior.get('local_frame',odom_frame)
        for port,key in (('tf_max_age','recovery_tf_max_age_s'),
                         ('tf_future_tolerance','recovery_tf_future_tolerance_s'),
                         ('tf_wait_timeout','recovery_tf_wait_timeout_s')):
            if key in behavior:
                value=behavior[key]
                if isinstance(value,bool) or not isinstance(value,(int,float)) or not 0 <= value < float('inf'):
                    raise ValueError('Invalid recovery TF timing: '+key)
                tf_timing[port]=str(value)
    directory = Path(directory)/'goal-policy-trees'
    directory.mkdir(parents=True, exist_ok=True)
    paths = {}
    for policy, (checker, planner) in POLICIES.items():
        tree = ET.parse(source)
        for parent in tree.iter():
            for child in list(parent):
                if child.tag in ('GoalCheckerSelector', 'PlannerSelector', 'ControllerSelector'):
                    parent.remove(child)
            if parent.tag == 'ComputePathToPose':
                parent.set('planner_id', planner)
            elif parent.tag == 'FollowPath':
                parent.set('goal_checker_id', checker)
                parent.set('controller_id', CONTROLLERS[policy])
            elif parent.tag in ('NavigateToPose', 'OptionalPeerAction') and parent.get('name') in ('CheckPeerBlockage', 'YieldIdlePeer'):
                parent.set('server_name', '/'+(namespace+'/' if namespace else '')+parent.get('server_name'))
            elif parent.tag == 'SelectRecovery':
                parent.set('controller_id', CONTROLLERS[policy])
                parent.set('actual_footprint',actual)
                for key in ('distances','angles','occupied_distances','occupied_angles'):
                    parent.set(key,';'.join(map(str,actions[key])))
                for key in ('max_distance','max_angle','retry_progress_m','retry_progress_rad',
                            'adaptive_progress_m','adaptive_progress_rad','adaptive_contact_tolerance_m2',
                            'adaptive_cost_tolerance','contact_weight','continuation_bonus','reverse_penalty',
                            'max_same_direction','unchecked_distance','unchecked_angle'):
                    parent.set(key,str(actions[key]))
                for port,value in tf_timing.items():parent.set(port,value)
            if parent.tag == 'RetryRecovery':
                parent.set('max_total_attempts',str(actions['max_total_attempts']))
                if parent.get('name') == 'UncheckedRecovery':
                    parent.set('num_attempts',str(actions['unchecked_attempts']))
                    parent.set('max_total_attempts',str(actions['unchecked_attempts']))
            if parent.tag == 'Spin':
                parent.set('time_allowance',str(actions['rotation_time_allowance']))

            elif parent.tag in ('BackUp','FreshDriveOnHeading'):
                unchecked=parent.get('server_name') == 'escape_occupied_unchecked'
                occupied=parent.get('server_name') == 'escape_occupied'
                speed_key='unchecked_linear_speed' if unchecked else 'occupied_linear_speed' if occupied else 'ordinary_linear_speed'
                time_key='translation_time_allowance' if unchecked or occupied else 'ordinary_translation_time_allowance'
                parent.set('backup_speed' if parent.tag == 'BackUp' else 'speed',str(actions[speed_key]))
                parent.set('time_allowance',str(actions[time_key]))

            if parent.tag in ('SelectRecovery','PathNearRobot'):
                parent.set('robot_frame',robot_frame)
        # Occupied/unchecked servers already implement their own progress watchdog.
        for parent in list(tree.iter()):
            for index,child in enumerate(list(parent)):
                if child.tag in ('BackUp','FreshDriveOnHeading') and child.get('server_name','') not in (
                        'escape_occupied','escape_occupied_unchecked'):
                    guard=ET.Element('RecoveryMotionProgress', robot_frame=robot_frame,
                        odom_frame=odom_frame, timeout_s=str(actions['no_progress_timeout_s']),
                        distance_m=str(actions['no_progress_distance_m']))
                    parent.remove(child)
                    parent.insert(index,guard)
                    guard.append(child)
        if policy == 'frontier':
            recovery = tree.find(".//RecoveryNode[@name='NavigateRecovery']")
            if recovery is not None:
                recovery.set('number_of_retries', '1')
                planner_recovery = recovery.find(".//RecoveryNode[@name='ComputePathToPose']")
                if planner_recovery is not None:
                    clear = planner_recovery.find('./Sequence')
                    if clear is not None:
                        clear.insert(0, ET.Element('ScriptCondition',
                            code='compute_path_error_code != 207 && compute_path_error_code != 208'))
                recoverable = recovery.find(".//Fallback[@name='CheckedRecoveryEligible']")
                if recoverable is not None:
                    ET.SubElement(recoverable, 'ScriptCondition',
                                  code='compute_path_error_code == 207 || compute_path_error_code == 208')
        path = directory/f'{policy}.xml'
        tree.write(path, encoding='unicode')
        paths[policy] = str(path.resolve())
    return paths

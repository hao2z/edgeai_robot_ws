"""Prepare stage configuration only; no ROS calls or task dispatch."""
import argparse
import json
import math
import os
import shutil
from pathlib import Path
import yaml
import sys

# Preflight imports this source script before the ROS workspace is activated.
_navigation_source = Path(__file__).resolve().parents[2]/'edgeai_navigation'
if (_navigation_source/'edgeai_nav').is_dir():
    sys.path.insert(0, str(_navigation_source))
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'edgeai_runtime'))
from edgeai_runtime.clock_config import use_sim_time


def merge_rules(base, patch):
    """Arena rescue rules patch nested sections key by key, not replace them."""
    for key, value in patch.items():
        if isinstance(value, dict) and isinstance(base.get(key), dict):
            merge_rules(base[key], value)
        else:
            base[key] = value
    return base


def mission_targets(targets_file, cooperative, selection='', count=0):
    arena = yaml.safe_load(Path(targets_file).read_text())['targets']
    known = {row['id']: row['type'] for row in arena}
    if selection:
        pairs = [item.strip().split(':') for item in selection.split(',')]
        if any(len(pair) != 2 or not pair[0].isdigit() for pair in pairs):
            raise ValueError('Use comma-separated ID:type pairs (e.g. 1:single,10:cooperative)')
        targets = [dict(id=int(marker), type=kind) for marker, kind in pairs]
    else:
        targets = [dict(id=marker, type=kind) for marker, kind in known.items()
                   if kind == 'single' or cooperative]
    if len({t['id'] for t in targets}) != len(targets):
        raise ValueError('Target IDs must be unique')
    for target in targets:
        marker, kind = target['id'], target['type']
        if kind not in ('single', 'cooperative') or marker not in known:
            raise ValueError(f'Unknown target or rescue type: {marker}:{kind}')
    if count and count != len(targets):
        raise ValueError(f'Expected {count} targets, got {len(targets)}')
    cooperative_count = sum(t['type'] == 'cooperative' for t in targets)
    if cooperative and not cooperative_count:
        raise ValueError('Cooperative rescue requires at least one cooperative target')
    return targets


def load_task2b_plan(path, required_targets, robot_names=None, dependency_targets=(), existing_targets=()):
    """Validate the plan envelope and return normalized task rows."""
    plan = yaml.safe_load(Path(path).read_text(encoding='utf-8-sig'))
    plan_fields = {'tasks', 'error', 'enable_robots', 'disable_robots', 'mode', 'cancel_targets',
                   'action', 'cancel_robots'}
    if not isinstance(plan, dict) or set(plan) - plan_fields or not isinstance(plan.get('tasks'), list):
        raise ValueError('Task 2B plan must contain a tasks list')
    if plan.get('mode', 'merge') not in ('merge', 'replace'):
        raise ValueError('Task 2B mode must be merge or replace')
    cancel_targets = plan.get('cancel_targets', [])
    if not isinstance(cancel_targets, list) or any(type(target) is not int for target in cancel_targets):
        raise ValueError('cancel_targets must be a list of integer target IDs')
    registered = None if robot_names is None else set(robot_names)
    action = plan.get('action')
    if action is not None and action not in ('assign', 'append', 'cancel_robot', 'cancel_target', 'replace_all'):
        raise ValueError('Unknown instruction action')
    canceled = plan.get('cancel_robots', [])
    if (not isinstance(canceled, list) or any(not isinstance(r,str) for r in canceled)
            or len(canceled) != len(set(canceled))
            or (registered is not None and set(canceled)-registered)):
        raise ValueError('cancel_robots must contain unique registered robot names')
    if action == 'cancel_robot' and (not canceled or plan['tasks']):
        raise ValueError('cancel_robot requires cancel_robots and no new tasks')
    if action == 'cancel_target' and (not cancel_targets or plan['tasks']):
        raise ValueError('cancel_target requires cancel_targets and no new tasks')
    if action in ('assign', 'append') and not plan['tasks']:
        raise ValueError('Assignment requires at least one task')
    if action is not None and 'mode' in plan:
        raise ValueError('Use action instead of mode')
    enabled=plan.get('enable_robots', [])
    disabled=plan.get('disable_robots', [])
    if (not isinstance(disabled,list) or any(not isinstance(r,str) for r in disabled)
            or len(set(disabled))!=len(disabled) or (registered is not None and set(disabled)-registered)):
        raise ValueError('disable_robots must contain unique registered robot names')
    if (not isinstance(enabled, list) or any(not isinstance(r,str) for r in enabled)
            or len(set(enabled))!=len(enabled) or (registered is not None and set(enabled)-registered)):
        raise ValueError('enable_robots must contain unique registered robot names')
    if set(enabled)&set(disabled):raise ValueError('Cannot enable and disable the same robot')
    if plan.get('error'):
        raise ValueError('Instruction cannot be executed: '+str(plan['error']))
    manifest = {row['id']: row['type'] for row in required_targets}
    known = {**{row['id']:row['type'] for row in existing_targets}, **manifest}
    external_targets = set(dependency_targets)
    task_fields = {
        'target_id', 'requires_success', 'robots', 'operation', 'location', 'rescue_type',
        'update', 'robot_count', 'additional_robots', 'required_robots', 'radius_m', 'dwell_s',
        'repeat_of',
    }
    tasks = {}
    for row in plan['tasks']:
        if (not isinstance(row, dict) or not {'target_id', 'requires_success'} <= set(row)
                or set(row) - task_fields):
            raise ValueError(f'Invalid Task 2B task: {row!r}')
        update = row.get('update', 'assign')
        if update not in ('assign', 'reinforce'):
            raise ValueError('Task 2B update must be assign or reinforce')
        reinforce = update == 'reinforce'
        target, deps = row['target_id'], row['requires_success']
        # A repeated visit to a known target is a fresh virtual ID at that
        # target's localized pose, so each visit keeps its own task identity.
        repeat = row.get('repeat_of')
        if 'repeat_of' in row:
            if type(repeat) is not int or repeat not in known:
                raise ValueError(f'repeat_of must name a known target, got {repeat!r}')
            if reinforce or 'location' in row:
                raise ValueError('repeat_of cannot be combined with reinforce or location')
        if (type(target) is not int or not 0 <= target <= 2147483647
                or (target not in known and 'location' not in row and repeat is None)):
            raise ValueError(f'Task 2B target {target!r} not in selected arena targets')
        if repeat is not None and target in manifest:
            raise ValueError('Virtual targets must use a new target ID')
        if target in tasks:
            raise ValueError(f'Duplicate Task 2B target ID: {target}')
        if not isinstance(deps, list) or any(type(dep) is not int for dep in deps) or len(set(deps)) != len(deps):
            raise ValueError(f'Task 2B target {target}: invalid requires_success list')
        operation = row.get('operation', 'rescue')
        if operation not in ('rescue','navigate'):
            raise ValueError('Unknown Task 2B operation')
        if reinforce and (operation == 'navigate' or 'location' in row):
            raise ValueError('reinforce requires a rescue target without a location override')
        if 'additional_robots' in row and (not reinforce or 'robot_count' in row):
            raise ValueError('additional_robots requires reinforce without robot_count')
        for field in ('robot_count', 'additional_robots'):
            if field in row:
                value = row[field]
                if type(value) is not int or value <= 0:
                    raise ValueError(f'{field} must be a positive integer')
                if registered is not None and value > len(registered):
                    raise ValueError(f'{field} exceeds the registered fleet size')
        for field in ('radius_m', 'dwell_s'):
            if field in row:
                value = row[field]
                if (type(value) not in (int, float) or value <= 0
                        or value > sys.float_info.max or not math.isfinite(value)):
                    raise ValueError(f'{field} must be positive and finite')
        if 'location' in row:
            if target in manifest:
                raise ValueError('Virtual targets must use a new target ID')
            location=row['location']
            if not isinstance(location,dict):raise ValueError('Invalid target location')
            if set(location)=={'x','y'}:
                values=[location['x'],location['y']]
            elif set(location)=={'relative_to','east_m','north_m'}:
                if type(location['relative_to']) is not int or location['relative_to'] not in manifest:
                    raise ValueError('Unknown relative target reference')
                values=[location['east_m'],location['north_m']]
            else:raise ValueError('Use arena x/y or relative_to/east_m/north_m')
            if any(type(v) not in (int,float) or not math.isfinite(v) for v in values):
                raise ValueError('Location must contain finite coordinates')
        kind = row.get('rescue_type', known.get(repeat if repeat is not None else target, 'single'))
        if kind not in ('single', 'cooperative'):
            raise ValueError('Invalid rescue type')
        if operation == 'navigate':
            kind = 'single'
        count = row.get('robot_count', 2 if kind == 'cooperative' else 1)
        if not reinforce and registered is not None and count > len(registered):
            raise ValueError('robot_count exceeds the registered fleet size')
        for field in ('robots', 'required_robots'):
            names = row.get(field, [])
            if (not isinstance(names, list) or any(not isinstance(name, str) for name in names)
                    or len(set(names)) != len(names)):
                raise ValueError(f'{field} must be a list of unique configured robot names')
            if registered is not None and set(names) - registered:
                raise ValueError(f'Unknown robot assignment in {field}')
            if set(names) & set(disabled):
                raise ValueError(f'Cannot assign a disabled robot in {field}')
        robots = row.get('robots', [])
        required = row.get('required_robots', [])
        if set(robots + required) & set(canceled):
            raise ValueError('Cannot assign and cancel the same robot')
        if required and robots and not set(required).issubset(robots):
            raise ValueError('required_robots must be included in explicit robots')
        if not reinforce and len(required) > count:
            raise ValueError('required_robots exceeds robot_count')
        if robots and (not reinforce or 'robot_count' in row) and len(robots) < count:
            raise ValueError('Insufficient eligible robots')
        task = dict(id=f'target_{target}', target_id=target, update=update,
                    requires_success=[f'target_{dep}' for dep in deps])
        if not reinforce or 'rescue_type' in row or 'robot_count' in row:
            task['kind'] = 'cooperative' if count > 1 else 'single'
        if not reinforce or 'operation' in row:
            task['operation'] = operation
        if not reinforce or 'robots' in row:
            task['robots'] = robots
        for field in ('location', 'robot_count', 'additional_robots', 'required_robots', 'radius_m', 'dwell_s',
                      'repeat_of'):
            if field in row:
                task[field] = row[field]
        tasks[target] = task
    # repeat_of only disambiguates a second visit; the original visit must be in
    # this plan or the active plan. Otherwise it is a substitute target
    # (observed: "rescue target 9" became repeat_of 1).
    planned = set(tasks) | {row['id'] for row in existing_targets}
    for target, task in tasks.items():
        if 'repeat_of' in task and task['repeat_of'] not in planned:
            raise ValueError(f"Task 2B target {target}: repeat_of {task['repeat_of']} needs that target "
                             'in this plan or the active plan; use the target ID itself for a single visit')
    pending = {target: {int(dep.removeprefix('target_')) for dep in task['requires_success']} for target, task in tasks.items()}
    for name, deps in pending.items():
        unknown = deps - tasks.keys() - external_targets
        if unknown:
            raise ValueError(f'Task 2B task {name}: unknown prerequisites {sorted(unknown)}')
        deps.intersection_update(tasks)
    while pending:
        ready = {name for name, deps in pending.items() if not deps}
        if not ready:
            raise ValueError(f'Task 2B plan contains a dependency cycle: {sorted(pending)}')
        pending = {name: deps - ready for name, deps in pending.items() if name not in ready}
    return list(tasks.values())


def prepare(root, directory, rescue, map_basename, duration, cooperative, backend, rescue_enabled=True,
            *, robots_file=None, robot_count=None, targets_file, target_selection='', target_count=0, task2b_plan=None, task2b_interactive=False):
    root, directory = Path(root).resolve(), Path(directory).resolve()
    nav = yaml.safe_load((directory/'nav2-runtime.yaml').read_text())
    radii = []
    for name in ('local_costmap', 'global_costmap'):
        geometry = nav[name][name]['ros__parameters']
        pad = geometry.get('footprint_padding', 0.)
        radii.append(max(math.hypot(x+math.copysign(pad,x), y+math.copysign(pad,y))
                         for x,y in json.loads(geometry['footprint']))
                     if 'footprint' in geometry else geometry['robot_radius']+pad)
    required_targets = mission_targets(targets_file, cooperative, target_selection, target_count)
    arena = yaml.safe_load(Path(targets_file).read_text())
    camera_settings={key:arena[key] for key in ('dictionary','marker_size_m','panel_size_m')}
    rescue_rules = arena.get('rescue_rules', {})
    source = root/'src/edgeai_mission/config'
    c = yaml.safe_load(Path(rescue).read_text())
    search_profile = 'target_search_midterm.yaml' if Path(targets_file).name == 'targets_midterm.yaml' else 'target_search.yaml'
    search = yaml.safe_load(Path(os.environ.get('EDGEAI_SEARCH_CONFIG', source/search_profile)).read_text())
    if 'single' in rescue_rules:
        # The arena chooses the distance reference. A template may have a
        # marker-centred radius that does not apply to this arena.
        c.pop('target_radius_m', None)
        merge_rules(c, rescue_rules['single'])
    if c.get('goal_source') == 'detected_target':
        c.pop('target_id', None)
        c['allowed_target_ids'] = [target['id'] for target in required_targets if target['type'] == 'single']
    search['search_clearance_m'] = max(search.get('search_clearance_m', .4), max(radii)+.05)
    (directory/'rescue-config.yaml').write_text(yaml.safe_dump(c, sort_keys=False))
    (directory/'target-search-config.yaml').write_text(yaml.safe_dump(search, sort_keys=False))
    coop = yaml.safe_load((source/'cooperative_rescue.yaml').read_text())
    merge_rules(coop, rescue_rules.get('cooperative', {}))
    cooperative_targets = [t['id'] for t in required_targets if t['type'] == 'cooperative']
    if cooperative_targets:
        coop['target_id'] = cooperative_targets[0]
    if cooperative:
        for key in ('radius_m', 'dwell_s', 'yaw_tolerance_rad'):
            if not math.isfinite(coop[key]) or coop[key] <= 0:
                raise ValueError(f'Invalid cooperative rescue {key}')
        if not any(0 < r <= coop['radius_m'] - coop['position_margin_m'] + 1e-6
                   for r in coop['parking_radii_m']):
            raise ValueError('No cooperative parking radius fits the rescue radius and margin')
    (directory/'cooperative-rescue-config.yaml').write_text(yaml.safe_dump(coop, sort_keys=False))
    import sys
    sys.path[:0] = [str(root/'src/edgeai_mission'), str(root/'src/edgeai_runtime'), str(root/'src/edgeai_mapping')]
    from edgeai_runtime.mission_fleet import fleet_layout,validate_fleet,perturb_initial_priors
    localization=yaml.safe_load((root/'src/edgeai_mapping/config/fleet_localization.yaml').read_text())
    if robots_file is None:
        arena=Path(targets_file).stem.removeprefix('targets')
        filename='robots'+arena+'.yaml' if arena in ('_midterm','_obstacle_rooms','_competition','_rooms') else 'robots.yaml'
        robots_file=root/'config/arenas'/filename
    manifest=yaml.safe_load(Path(robots_file).read_text())
    entries=manifest['robots']
    count=robot_count if robot_count is not None else manifest.get('robot_count','auto')
    if count=='auto':count=len(entries)
    if count not in (1,2,3,4) or (count==1 and cooperative):
        raise ValueError('Integrated missions support 1..4 robots; cooperative rescue needs at least two')
    robots=entries[:count]
    names=[r['name'] for r in robots]
    if len(names)!=count or len(set(names))!=count or not set(names)<= {'robot1','robot2','robot3','robot4'}:
        raise ValueError(f'Expected {count} unique registered robot entries in the spawn configuration')
    poses=[r['pose'] for r in robots]
    if any(len(pose)!=6 or not all(math.isfinite(v) for v in pose) for pose in poses):
        raise ValueError('Robot spawn poses must contain six finite values')
    from edgeai_runtime.geometry import relative
    known={r['name'] for r in robots}
    for key in ('mapping_robots','search_robots','rescue_robots'):
        group=manifest.get(key)
        if (not isinstance(group,list) or not group or any(not isinstance(r,str) for r in group)
                or len(set(group))!=len(group) or not set(group)<=known):
            raise ValueError(key+' must explicitly list unique registered robot names')
    primary=next(r for r in robots if r['name']==manifest['mapping_robots'][0])['pose']
    # Arena axes (Task 2B, LLM status, physical scenes): +Y = the first mapping
    # robot's initial heading. Gazebo shares those axes only if it faces +Y.
    # arena_frame: organizer (final competition) states official arena poses instead.
    if manifest.get('arena_frame')!='organizer' and abs(math.remainder(primary[5]-math.pi/2,2*math.pi))>1e-3:
        raise ValueError(manifest['mapping_robots'][0]+' must start facing +Y (yaw 1.5707963) to define the arena frame')
    start=[*primary[:2],primary[5]]
    spawn_priors={r['name']:relative(start,[*pose[:2],pose[5]]) for r,pose in zip(robots,poses)}
    mapping=yaml.safe_load((root/'src/edgeai_mapping/config/mapping.yaml').read_text())
    # The known-area completion threshold depends on the arena, so each arena
    # file (simulation robots_*.yaml or physical scene) states it explicitly.
    if 'min_known_area_m2' in mapping:
        raise ValueError('min_known_area_m2 belongs in the arena configuration, not mapping.yaml')
    if 'min_known_area_m2' not in manifest:
        raise ValueError('Arena configuration must set min_known_area_m2: '+str(robots_file))
    mapping['min_known_area_m2']=float(manifest['min_known_area_m2'])
    noise = mapping.get('initial_pose_perturbation', {})
    # Deliberate estimation error belongs to simulation, never hardware starts.
    if not use_sim_time():
        noise = dict(noise, enabled=False)
    _, perturbation = perturb_initial_priors(
        spawn_priors, manifest['mapping_robots'][0], noise)
    perturbation['settings'] = dict(noise, seed=perturbation['seed'])
    perturbation['application'] = 'gazebo_spawn_only'
    (directory/'initial-pose-perturbation.json').write_text(json.dumps(perturbation, indent=2))
    fleet=fleet_layout(cooperative,spawn_priors,manifest['mapping_robots'],
                       manifest['rescue_robots'],manifest['search_robots'])
    joint_mapping=len(fleet['mapping_robots'])>1
    validate_fleet(fleet)
    trees=directory/'mission-trees';trees.mkdir(exist_ok=True)
    if (not isinstance(localization['startup_attempts'],int) or localization['startup_attempts']<1
            or not math.isfinite(localization['startup_timeout_s']) or localization['startup_timeout_s']<=0):
        raise ValueError('Invalid localization startup settings')
    localization['peer_costmap'] = yaml.safe_load((root/'src/edgeai_navigation/config/peer_costmap.yaml').read_text())
    (directory/'fleet-localization-config.yaml').write_text(yaml.safe_dump(localization, sort_keys=False))
    if (not math.isfinite(mapping['min_known_area_m2']) or mapping['min_known_area_m2'] <= 0
            or mapping['supplement_attempts'] < 0 or mapping['reposition_timeout_s'] <= 0):
        raise ValueError('Invalid mapping completion settings')
    for name in ('explore','find_targets','fleet_rescue'):shutil.copyfile(source/'tasks'/f'{name}.xml',trees/f'{name}.xml')
    assignment=yaml.safe_load((source/'exploration.yaml').read_text()) or {}
    shutil.copyfile(source/'integrated.xml',trees/'integrated.xml')
    stage_settings=yaml.safe_load((source/'stage_management.yaml').read_text())
    settings = dict(runtime_type='simulation' if use_sim_time() else 'physical', project_root=str(root), directory=str(directory), map_basename=str(Path(map_basename).resolve()),
                    coordinator_host=os.environ.get('EDGEAI_COORDINATOR_HOST', 'r1'),
                    joint_mapping=joint_mapping,
                    fleet=fleet,
                    post_mapping_localization=True,
                    localization_worker_script=str(root/'src/edgeai_mapping/scripts/mission_localization.py'),
                    localization=localization,
                    stage_management=stage_settings,
                    initial_pose_seed=not mapping.get('continuous',False) and bool(set(fleet['localization_robots'])-set(fleet['mapping_robots'])),
                    use_sim_time=use_sim_time(), exploration_timeout_s=float(duration), rescue_enabled=rescue_enabled and bool(c.get('enabled')),
                    cooperative=cooperative, fleet_rescue=cooperative, backend=backend,
                    mapping=mapping,
                    perception=camera_settings,
                    exploration_assignment=assignment,
                    search_assignment=yaml.safe_load((source/'search.yaml').read_text()) or {},
                    single_rescue_assignment=yaml.safe_load((source/'rescue_dispatch.yaml').read_text()) or {},
                    continue_on_task_failure=True,
                    task_retry_delay_s=float(stage_settings['task_retry_delay_s']),
                    # Individual task deadlines still apply in persistent missions.
                    execution_timeout_s=float(duration)+float(search['execution_timeout_s'])+float(c['execution_timeout_s'])+(float(coop['execution_timeout_s'])*len(cooperative_targets) if cooperative else 0.)
                        +localization['startup_attempts']*localization['startup_timeout_s'],
                    unit_response_timeout_s=float(c['unit_response_timeout_s']),
                    task_timeout_s=dict(explore=float(duration),find_targets=float(search['execution_timeout_s']),single_rescue=float(c['execution_timeout_s']),cooperative_rescue=float(coop['execution_timeout_s']),
                                             fleet_rescue=float(c['execution_timeout_s'])+float(coop['execution_timeout_s'])*len(cooperative_targets)),
                    task_attempts=dict(explore=1,single_rescue=int(c.get('rescue_max_retries',2))+1,cooperative_rescue=int(coop.get('rescue_repair_rounds',3))+1),
                    task_navigation_attempts=dict(explore=1,single_rescue=int(c.get('navigation_max_retries',2))+1,cooperative_rescue=int(coop.get('navigation_retries',2))+1),
                    worker_script=str(root/'src/edgeai_mission/scripts/mission_stage.py'),
                    unit_worker_script=str(root/'src/edgeai_mission/scripts/task_units.py'),
                    target_count=len(required_targets), required_targets=required_targets,
                    target_observation_require_confirmation=search.get('require_confirmation',False),
                    task_trees={task:str(trees/f'{name}.xml') for task,name in
                                dict(explore='explore',find_targets='find_targets',single_rescue='fleet_rescue',
                                     cooperative_rescue='fleet_rescue',
                                     fleet_rescue='fleet_rescue').items()},
                    tree=str(trees/'integrated.xml'))
    if task2b_interactive:
        settings['fleet_rescue'] = True
        if task2b_plan or not settings['rescue_enabled']:
            raise ValueError('Interactive Task 2B requires rescue and cannot use a fixed plan')
        settings['task2b_interactive'] = True
        settings['task2b_target_names'] = {str(t['id']): t.get('name', str(t['id']))
                                           for t in yaml.safe_load(Path(targets_file).read_text())['targets']}
        # Allow the first instruction; the coordinator adds a budget per submitted round.
        settings['execution_timeout_s'] += 900
    if task2b_plan:
        settings['fleet_rescue'] = True
        if not settings['rescue_enabled']:
            raise ValueError('Task 2B test requires rescue to be enabled')
        tasks = load_task2b_plan(task2b_plan, required_targets)
        if not cooperative and any(t['kind']=='cooperative' for t in tasks):
            raise ValueError('Task 2B cooperative targets require cooperative rescue to be enabled')
        settings['task2b_plan']=tasks
        settings['execution_timeout_s']+=2*sum(settings['task_timeout_s']['single_rescue' if t['kind']=='single' else 'cooperative_rescue'] for t in tasks)
        shutil.copyfile(task2b_plan, directory/'task2b-plan.yaml')
    sys.path.insert(0,str(root/'scripts/deployment'))
    from deployment_settings import load as load_deployment
    placement=load_deployment(root)  # Derives r1_endpoint; honours EDGEAI_R1_HOST/EDGEAI_R1_ENDPOINT.
    placement['mode']=os.environ.get('EDGEAI_DEPLOYMENT_MODE',placement['mode'])
    placement['bridge_mode']=os.environ.get('EDGEAI_BRIDGE_MODE',placement['bridge_mode'])
    placement['application_domain']=int(os.environ.get('ROS_DOMAIN_ID',placement['application_domain']))
    if placement['mode']!='distributed':
        raise ValueError('Integrated mapping requires EDGEAI_DEPLOYMENT_MODE=distributed, including single-robot missions')
    settings['deployment']=placement
    # Simulation-only: arena_origin_world [x,y,yaw] places the official arena
    # origin (inner lower-left corner) in Gazebo; the primary's start in that
    # frame anchors arena_in_map exactly as physical scenes do. Physical
    # sessions overwrite this from the scene in prepare_session.py.
    if manifest.get('arena_origin_world') is not None:
        origin=[float(v) for v in manifest['arena_origin_world']]
        if len(origin)!=3 or not all(math.isfinite(v) for v in origin):
            raise ValueError('arena_origin_world must be [x, y, yaw]')
        settings['arena_start_pose']=list(relative(origin,start))
    sys.path[:0] = [str(root/'src/edgeai_runtime'), str(root/'src/edgeai_mapping')]
    from edgeai_runtime.deployment import configure_robot_domains
    configure_robot_domains(settings)
    (directory/'mission-runtime.json').write_text(json.dumps(settings, indent=2))
    return settings


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','directory','rescue','map','backend'):p.add_argument('--'+name,required=True)
    p.add_argument('--duration',type=float,required=True)
    p.add_argument('--cooperative',choices=('true','false'),required=True)
    p.add_argument('--rescue-enabled',choices=('true','false'),default='true')
    p.add_argument('--robots-file', type=Path)
    p.add_argument('--robot-count', type=int)
    p.add_argument('--targets-file', type=Path, required=True)
    p.add_argument('--targets', default=os.environ.get('EDGEAI_TARGETS', ''))
    p.add_argument('--target-count', type=int, default=os.environ.get('EDGEAI_TARGET_COUNT', '0'))
    p.add_argument('--task2b-plan', type=Path, default=os.environ.get('EDGEAI_TASK2B_PLAN') or None)
    p.add_argument('--task2b-interactive', action='store_true', default=os.environ.get('EDGEAI_TASK2B_INTERACTIVE')=='true')
    a=p.parse_args()
    prepare(a.root,a.directory,a.rescue,a.map,a.duration,a.cooperative=='true',a.backend,a.rescue_enabled=='true',
            robots_file=a.robots_file,robot_count=a.robot_count,
            targets_file=a.targets_file,target_selection=a.targets,target_count=a.target_count,
            task2b_plan=a.task2b_plan,task2b_interactive=a.task2b_interactive)

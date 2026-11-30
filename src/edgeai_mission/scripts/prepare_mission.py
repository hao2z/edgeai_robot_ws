"""Prepare stage configuration only; no ROS calls or task dispatch."""
import argparse
import json
import math
import os
import shutil
from pathlib import Path
import yaml


def mission_targets(targets_file, cooperative, selection='', count=0):
    arena = yaml.safe_load(Path(targets_file).read_text())['targets']
    known = {row['id']: row['type'] for row in arena}
    if selection:
        pairs = [item.strip().split(':') for item in selection.split(',')]
        if any(len(pair) != 2 or not pair[0].isdigit() for pair in pairs):
            raise ValueError('Use comma-separated ID:type pairs (e.g. 1:normal,10:cooperative)')
        targets = [dict(id=int(marker), type=kind) for marker, kind in pairs]
    else:
        targets = [dict(id=marker, type=kind) for marker, kind in known.items()
                   if kind == 'normal' or cooperative]
    if len({t['id'] for t in targets}) != len(targets):
        raise ValueError('Target IDs must be unique')
    for target in targets:
        marker, kind = target['id'], target['type']
        if kind not in ('normal', 'cooperative') or known.get(marker) != kind:
            raise ValueError(f'Target {marker}:{kind} does not match {Path(targets_file).name}')
    if count and count != len(targets):
        raise ValueError(f'Expected {count} targets, got {len(targets)}')
    if not any(t['type'] == 'normal' for t in targets):
        raise ValueError('The integrated rescue mission requires a normal target')
    cooperative_count = sum(t['type'] == 'cooperative' for t in targets)
    if cooperative and not cooperative_count:
        raise ValueError('Cooperative rescue requires at least one cooperative target')
    return targets


def load_task2b_plan(path, required_targets):
    plan = yaml.safe_load(Path(path).read_text(encoding='utf-8-sig'))
    if not isinstance(plan, dict) or set(plan) != {'tasks'} or not isinstance(plan['tasks'], list) or not plan['tasks']:
        raise ValueError('Task 2B plan must contain a non-empty tasks list')
    manifest = {row['id']: row['type'] for row in required_targets}
    tasks = {}
    for row in plan['tasks']:
        if not isinstance(row, dict) or set(row) != {'target_id', 'requires_success'}:
            raise ValueError(f'Invalid Task 2B task: {row!r}')
        target, deps = row['target_id'], row['requires_success']
        if type(target) is not int or target not in manifest:
            raise ValueError(f'Task 2B target {target!r} not in selected arena targets')
        if target in tasks:
            raise ValueError(f'Duplicate Task 2B target ID: {target}')
        if not isinstance(deps, list) or any(type(dep) is not int for dep in deps) or len(set(deps)) != len(deps):
            raise ValueError(f'Task 2B target {target}: invalid requires_success list')
        tasks[target] = deps
    pending = {target: set(deps) for target, deps in tasks.items()}
    for name, deps in pending.items():
        if deps - tasks.keys():
            raise ValueError(f'Task 2B task {name}: unknown prerequisites {sorted(deps - tasks.keys())}')
    while pending:
        ready = {name for name, deps in pending.items() if not deps}
        if not ready:
            raise ValueError(f'Task 2B plan contains a dependency cycle: {sorted(pending)}')
        pending = {name: deps - ready for name, deps in pending.items() if name not in ready}
    return [dict(id=f'target_{target}', target_id=target, kind=manifest[target],
                 requires_success=[f'target_{dep}' for dep in deps])
            for target, deps in tasks.items()]


def prepare(root, directory, rescue, map_basename, duration, cooperative, backend, rescue_enabled=True,
            *, robots_file=None, targets_file, target_selection='', target_count=0, task2b_plan=None, task2b_interactive=False):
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
    rescue_rules = arena.get('rescue_rules', {})
    source = root/'src/edgeai_mission/config'
    c = yaml.safe_load(Path(rescue).read_text())
    search_profile = 'target_search_midterm.yaml' if Path(targets_file).name == 'targets_midterm.yaml' else 'target_search.yaml'
    search = yaml.safe_load(Path(os.environ.get('EDGEAI_SEARCH_CONFIG', source/search_profile)).read_text())
    if 'normal' in rescue_rules:
        # The arena chooses the distance reference. A template may have a
        # marker-centred radius that does not apply to this arena.
        c.pop('target_radius_m', None)
        c.update(rescue_rules['normal'])
    if c.get('goal_source') == 'detected_target':
        c.pop('target_id', None)
        c['allowed_target_ids'] = [target['id'] for target in required_targets if target['type'] == 'normal']
    search['search_clearance_m'] = max(search.get('search_clearance_m', .4), max(radii)+.05)
    (directory/'rescue-config.yaml').write_text(yaml.safe_dump(c, sort_keys=False))
    (directory/'target-search-config.yaml').write_text(yaml.safe_dump(search, sort_keys=False))
    coop = yaml.safe_load((source/'cooperative_rescue.yaml').read_text())
    coop.update(rescue_rules.get('cooperative', {}))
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
    # The adapters currently supply robot1 and robot2; membership is independent
    # of the number of mapping sources and can be consumed without mode branches.
    import sys
    sys.path.insert(0,str(root/'src/edgeai_mission'))
    from edgeai_tasks.mission_fleet import fleet_layout,validate_fleet
    joint_mapping = os.environ.get('EDGEAI_JOINT_MAPPING') == 'true'
    localization=yaml.safe_load((source/'fleet_localization.yaml').read_text())
    relative_pose = localization['initial_relative_pose']
    if (joint_mapping or cooperative) and robots_file:
        from edgeai_nav.geometry import relative
        robots = yaml.safe_load(Path(robots_file).read_text())['robots'][:2]
        if [robot['name'] for robot in robots] != ['robot1', 'robot2']:
            raise ValueError('A two-robot mission requires robot1 and robot2 in the spawn configuration')
        poses = [robot['pose'] for robot in robots]
        if any(len(pose) != 6 or not all(math.isfinite(v) for v in pose) for pose in poses):
            raise ValueError('Robot spawn poses must contain six finite values')
        relative_pose = relative([*poses[0][:2], poses[0][5]], [*poses[1][:2], poses[1][5]])
    fleet=fleet_layout(joint_mapping,cooperative,relative_pose)
    validate_fleet(fleet)
    trees=directory/'mission-trees';trees.mkdir(exist_ok=True)
    mapping=yaml.safe_load((source/'mapping.yaml').read_text())
    if (not isinstance(localization['startup_attempts'],int) or localization['startup_attempts']<1
            or not math.isfinite(localization['startup_timeout_s']) or localization['startup_timeout_s']<=0):
        raise ValueError('Invalid localization startup settings')
    localization['initial_relative_pose'] = relative_pose
    localization['peer_costmap'] = yaml.safe_load((root/'src/edgeai_navigation/config/peer_costmap.yaml').read_text())
    (directory/'fleet-localization-config.yaml').write_text(yaml.safe_dump(localization, sort_keys=False))
    if (not math.isfinite(mapping['min_known_area_m2']) or mapping['min_known_area_m2'] <= 0
            or mapping['supplement_attempts'] < 0 or mapping['reposition_timeout_s'] <= 0):
        raise ValueError('Invalid mapping completion settings')
    for name in ('explore','find_targets','fleet_rescue'):shutil.copyfile(source/'tasks'/f'{name}.xml',trees/f'{name}.xml')
    assignment=yaml.safe_load((source/'exploration.yaml').read_text()) or {}
    shutil.copyfile(source/'integrated.xml',trees/'integrated.xml')
    settings = dict(project_root=str(root), directory=str(directory), map_basename=str(Path(map_basename).resolve()),
                    joint_mapping=os.environ.get('EDGEAI_JOINT_MAPPING')=='true',
                    fleet=fleet,
                    post_mapping_localization=True,
                    localization_worker_script=str(root/'src/edgeai_mission/scripts/mission_localization.py'),
                    localization=localization,
                    initial_pose_seed=os.environ.get('EDGEAI_JOINT_MAPPING')!='true',
                    exploration_timeout_s=float(duration), rescue_enabled=rescue_enabled and bool(c.get('enabled')),
                    cooperative=cooperative, fleet_rescue=cooperative, backend=backend,
                    mapping=mapping,
                    exploration_assignment=assignment,
                    search_assignment=yaml.safe_load((source/'search.yaml').read_text()) or {},
                    single_rescue_assignment=yaml.safe_load((source/'rescue_dispatch.yaml').read_text()) or {},
                    initial_relative_pose=relative_pose,
                    continue_on_task_failure=True,
                    task_retry_delay_s=5.0,
                    # Individual task deadlines still apply in persistent missions.
                    wall_timeout_s=float(duration)+float(search['wall_timeout_s'])+float(c['wall_timeout_s'])+(float(coop['wall_timeout_s'])*len(cooperative_targets) if cooperative else 0.)
                        +localization['startup_attempts']*localization['startup_timeout_s'],
                    task_wall_timeout_s=dict(explore=float(duration),find_targets=float(search['wall_timeout_s']),single_rescue=float(c['wall_timeout_s']),cooperative_rescue=float(coop['wall_timeout_s']),
                                             fleet_rescue=float(c['wall_timeout_s'])+float(coop['wall_timeout_s'])*len(cooperative_targets)),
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
        if task2b_plan or not settings['rescue_enabled']:
            raise ValueError('Interactive Task 2B requires rescue and cannot use a fixed plan')
        settings['task2b_interactive'] = True
        settings['task2b_target_names'] = {str(t['id']): t.get('name', str(t['id']))
                                           for t in yaml.safe_load(Path(targets_file).read_text())['targets']}
        # Allow the first instruction; the coordinator adds a budget per submitted round.
        settings['wall_timeout_s'] += 900
    if task2b_plan:
        if not settings['rescue_enabled']:
            raise ValueError('Task 2B test requires rescue to be enabled')
        tasks = load_task2b_plan(task2b_plan, required_targets)
        if not cooperative and any(t['kind']=='cooperative' for t in tasks):
            raise ValueError('Task 2B cooperative targets require cooperative rescue to be enabled')
        settings['task2b_plan']=tasks
        settings['wall_timeout_s']+=2*sum(settings['task_wall_timeout_s']['single_rescue' if t['kind']=='normal' else 'cooperative_rescue'] for t in tasks)
        shutil.copyfile(task2b_plan, directory/'task2b-plan.yaml')
    (directory/'mission-runtime.json').write_text(json.dumps(settings, indent=2))
    return settings


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('root','directory','rescue','map','backend'):p.add_argument('--'+name,required=True)
    p.add_argument('--duration',type=float,required=True)
    p.add_argument('--cooperative',choices=('true','false'),required=True)
    p.add_argument('--rescue-enabled',choices=('true','false'),default='true')
    p.add_argument('--robots-file', type=Path)
    p.add_argument('--targets-file', type=Path, required=True)
    p.add_argument('--targets', default=os.environ.get('EDGEAI_TARGETS', ''))
    p.add_argument('--target-count', type=int, default=os.environ.get('EDGEAI_TARGET_COUNT', '0'))
    p.add_argument('--task2b-plan', type=Path, default=os.environ.get('EDGEAI_TASK2B_PLAN') or None)
    p.add_argument('--task2b-interactive', action='store_true', default=os.environ.get('EDGEAI_TASK2B_INTERACTIVE')=='true')
    a=p.parse_args()
    prepare(a.root,a.directory,a.rescue,a.map,a.duration,a.cooperative=='true',a.backend,a.rescue_enabled=='true',
            robots_file=a.robots_file,targets_file=a.targets_file,target_selection=a.targets,target_count=a.target_count,
            task2b_plan=a.task2b_plan,task2b_interactive=a.task2b_interactive)

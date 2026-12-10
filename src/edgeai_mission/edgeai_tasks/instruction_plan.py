"""Resolve instruction locations using the shared map and the startup compass."""
from copy import deepcopy
import json
import math
from pathlib import Path

import yaml


def prepare_instruction(config, tasks):
    result = deepcopy(config)
    tasks = deepcopy(tasks)
    directory = Path(config['directory'])
    registry = json.loads((directory/'cooperative-targets.json').read_text())
    targets = {target['id']: target for target in registry['targets']}
    robots = config['fleet']['localization_robots']
    result['cooperative'] = any(task['kind'] == 'cooperative' for task in tasks)
    # Explicit assignments may wake registered standby robots. Unspecified tasks
    # continue to use the project's default rescue membership.
    requested = {r for task in tasks for r in task.get('robots', [])}
    enabled_path=directory/'enabled-robots.json'
    if enabled_path.is_file():
        enabled=json.loads(enabled_path.read_text())
        if not isinstance(enabled,list) or any(r not in robots for r in enabled):
            raise ValueError('Invalid enabled robot registry')
        requested.update(enabled)
    requested.update(r for task in tasks for r in task.get('required_robots', []))
    active = list(dict.fromkeys(config['fleet']['task_robots']['single_rescue']+
                                 [r for r in robots if r in requested]))
    result['fleet']['task_robots']['single_rescue'] = active
    result['fleet']['task_robots']['cooperative_rescue'] = list(robots) if result['cooperative'] else []
    specs = {str(task['target_id']): task for task in tasks}
    manifest = {row['id']:row['type'] for row in config['required_targets']}
    for task in tasks:
        manifest[task['target_id']] = task['kind']
        allowed = task['robots'] or robots
        count=task.get('robot_count',2 if task['kind']=='cooperative' else 1)
        if (set(allowed)-set(robots) or len(allowed)<count
                or not set(task.get('required_robots',[]))<=set(allowed)):
            raise ValueError('Instruction has insufficient or unknown eligible robots')
        location = task.get('location')
        if location:
            reference = json.loads((directory/'mission-reference.json').read_text())
            start = reference['mapping_start_pose']
            angle = start[2]-math.pi/2
            east, north = (location['east_m'], location['north_m']) if 'relative_to' in location else (location['x'], location['y'])
            if 'relative_to' in location:
                anchor = targets.get(location['relative_to'])
                if anchor is None:raise ValueError('Relative target has not been localized')
                origin = [anchor['x'],anchor['y']]
            else:origin=start[:2]
            x = origin[0]+math.cos(angle)*east-math.sin(angle)*north
            y = origin[1]+math.sin(angle)*east+math.cos(angle)*north
            validate_virtual_location(directory, x, y)
            targets[task['target_id']] = dict(id=task['target_id'], type=task['kind'], x=x, y=y,
                yaw=angle, spread_m=0., confirmed=True, observations=1, virtual=True)
            manifest[task['target_id']] = task['kind']
        if task['target_id'] not in targets:
            raise ValueError(f"Target {task['target_id']} has not been localized")
        target = targets[task['target_id']]
        if task['operation']=='rescue':
            target = targets[task['target_id']] = dict(target,type=task['kind'])
        if task['operation']=='navigate':
            task['map_goal'] = dict(target_id=task['target_id'], x=target['x'], y=target['y'],
                                    yaw=target.get('yaw',0.), frame_id='map')
    registry['targets'] = list(targets.values())
    result.update(instruction_registry=registry, instruction_tasks=specs,
                  required_targets=[dict(id=i,type=t) for i,t in manifest.items()],
                  requested_target_ids=[task['target_id'] for task in tasks])
    return result


def validate_virtual_location(directory, x, y):
    from PIL import Image
    path = directory/'cooperative-map.yaml'
    metadata = yaml.safe_load(path.read_text())
    image = Path(metadata['image'])
    if not image.is_absolute():image=path.parent/image
    with Image.open(image) as pixels:
        origin=metadata['origin']; dx=x-origin[0];dy=y-origin[1]
        col=math.floor((math.cos(origin[2])*dx+math.sin(origin[2])*dy)/metadata['resolution'])
        row=pixels.height-1-math.floor((-math.sin(origin[2])*dx+math.cos(origin[2])*dy)/metadata['resolution'])
        if not (0<=col<pixels.width and 0<=row<pixels.height):
            raise ValueError('Virtual target lies outside the known map')
        shade=pixels.convert('L').getpixel((col,row))/255.
        occupancy=shade if metadata.get('negate',0) else 1.-shade
        if occupancy>=metadata.get('free_thresh',.25):
            raise ValueError('Virtual target lies in an occupied or unknown map cell')

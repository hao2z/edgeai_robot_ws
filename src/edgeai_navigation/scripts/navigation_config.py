"""Compose shared rectangular navigation, controller tuning and task overrides."""
from copy import deepcopy
from pathlib import Path
import yaml


def merge(base, patch):
    """Apply nested overrides; null removes a key (e.g. polygon vs radius)."""
    result = deepcopy(base)
    for key, value in patch.items():
        if value is None:
            result.pop(key, None)
        elif isinstance(value, dict):
            result[key] = merge(result.get(key, {}), value)
        else:
            result[key] = deepcopy(value)
    return result


def configure_collision_footprint(config):
    """Use the unpadded navigation body; split at the drive axle for translation."""
    local = config['local_costmap']['local_costmap']['ros__parameters']
    body = yaml.safe_load(local['footprint'])
    monitor = config['collision_monitor']['ros__parameters']['DirectionalApproach']

    def half(sign):
        result = []
        previous = body[-1]
        for point in body:
            if (sign*previous[0] >= 0) != (sign*point[0] >= 0):
                fraction = -previous[0]/(point[0]-previous[0])
                result.append([0., previous[1]+fraction*(point[1]-previous[1])])
            if sign*point[0] >= 0:
                result.append(list(point))
            previous = point
        return result

    for name, points in (('forward', half(1)), ('reverse', half(-1)), ('rotation', body)):
        monitor[name]['points'] = str(points)


def load_navigation(resource_dir, controller='dwb', profile='rectangle', depth_obstacles=None):
    resource_dir = Path(resource_dir)
    if controller not in ('dwb', 'mppi', 'rpp'):
        raise ValueError('Unknown controller: '+controller)
    if profile != 'rectangle':
        raise ValueError('Only the rectangle navigation profile is supported: '+profile)
    config = yaml.safe_load((resource_dir/'nav2_common.yaml').read_text())
    tuning = yaml.safe_load((resource_dir/f'{controller}_controller.yaml').read_text())
    follow = deepcopy(tuning['FollowPath'])
    if controller == 'rpp':
        shim = yaml.safe_load((resource_dir/'rotation_shim.yaml').read_text())
        follow = merge(follow, dict(shim, primary_controller=follow['plugin']))
    config['controller_server']['ros__parameters']['FollowPath'] = follow
    configure_collision_footprint(config)
    depth = yaml.safe_load((resource_dir/'depth_obstacles.yaml').read_text())
    enabled = depth['enabled'] if depth_obstacles is None else depth_obstacles
    if not isinstance(enabled, bool):
        raise ValueError('depth_obstacles must be a boolean')
    monitor_depth = config['collision_monitor']['ros__parameters']['depth']
    monitor_depth['enabled'] = enabled and monitor_depth.get('enabled', True)
    monitor_depth['topic'] = depth['filter']['output_topic']
    local = config['local_costmap']['local_costmap']['ros__parameters']
    # Insert before inflation so new lethal cells receive the same soft margin.
    if enabled:
        index = local['plugins'].index('inflation_layer')
        local['plugins'].insert(index, 'depth_layer')
        local['depth_layer'] = deepcopy(depth['layer'])
        config['depth_obstacle_filter'] = {'ros__parameters': dict(depth['filter'], use_sim_time=True)}
    # A native Costmap2DROS instance owns recovery sensor fusion and publication.
    # Geometry/sensor settings are inherited; the recovery plugins list selects layers.
    recovery = deepcopy(local)
    recovery.update(config['recovery_costmap']['recovery_costmap']['ros__parameters'])
    if enabled:
        recovery['plugins'].append('depth_layer')
    for plugin in local['plugins']:
        if plugin not in recovery['plugins']:
            recovery.pop(plugin, None)
    config['recovery_costmap'] = {'recovery_costmap': {'ros__parameters': recovery}}
    return config

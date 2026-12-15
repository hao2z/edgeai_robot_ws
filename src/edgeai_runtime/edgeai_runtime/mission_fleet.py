"""Explicit mapping/localization/task membership; one mapper is a fleet subset."""
import math
import random
import secrets
from edgeai_runtime.geometry import compose, relative


def perturb_initial_priors(priors, reference, settings):
    """Perturb estimated starts only; the reference fixes the coordinate gauge."""
    result = {robot: list(pose) for robot, pose in priors.items()}
    enabled = settings.get('enabled', False)
    translation = float(settings.get('translation_m', .2))
    yaw_limit = math.radians(float(settings.get('yaw_deg', 10.)))
    translation_std = float(settings.get('translation_std_m', .07))
    yaw_std = math.radians(float(settings.get('yaw_std_deg', 3.33)))
    attempts = settings.get('max_attempts', 200)
    seed = settings.get('seed')
    if (type(enabled) is not bool or reference not in priors or
            not all(math.isfinite(v) for v in (translation, yaw_limit, translation_std, yaw_std)) or
            translation < 0 or yaw_limit < 0 or translation_std <= 0 or yaw_std <= 0 or
            type(attempts) is not int or attempts < 1 or
            (seed is not None and type(seed) is not int)):
        raise ValueError('Invalid initial_pose_perturbation settings')
    if enabled and seed is None:
        seed = secrets.randbits(63)
    rng = random.Random(seed)
    records = {}
    for robot, pose in result.items():
        dx = dy = angle = 0.
        if enabled and robot != reference:
            for _ in range(attempts):
                dx = rng.gauss(0., translation_std) if translation else 0.
                dy = rng.gauss(0., translation_std) if translation else 0.
                angle = rng.gauss(0., yaw_std) if yaw_limit else 0.
                if math.hypot(dx, dy) <= translation and abs(angle) <= yaw_limit:
                    break
            else:
                raise ValueError('No Gaussian initial pose sample within configured bounds')
            pose[0] += dx
            pose[1] += dy
            pose[2] = math.atan2(math.sin(pose[2]+angle), math.cos(pose[2]+angle))
        records[robot] = dict(nominal=list(priors[robot]), estimated=list(pose),
                              error=[dx, dy, angle])
    return result, dict(enabled=enabled, seed=seed, reference=reference,
                        frame='initial_reference', robots=records)


def slam_robots(config):
    """SLAM participation is independent of the moving exploration subset."""
    fleet=config['fleet']
    return list(fleet['localization_robots'] if config.get('mapping',{}).get('continuous',False)
                else fleet['mapping_robots'])


def fleet_layout(cooperative, spawn_priors, mapping_robots, rescue_robots=None, search_robots=None):
    """Membership and rough starts come from the selected robot manifest."""
    localized=list(spawn_priors)
    if not localized or not isinstance(mapping_robots,list):
        raise ValueError('mapping_robots must explicitly list robot names')
    robots={r:dict(namespace=r,base_frame=r+'/base_footprint',odom_frame=r+'/odom',
                   initial_relative_pose=list(prior)) for r,prior in spawn_priors.items()}
    mappers=list(mapping_robots)
    searchers=list(mappers if search_robots is None else search_robots)
    rescuers=list(localized if rescue_robots is None else rescue_robots)
    if not rescuers or len(set(rescuers))!=len(rescuers) or not set(rescuers)<=set(localized):
        raise ValueError('rescue_robots must be a nonempty unique subset of the configured fleet')
    if not searchers or len(set(searchers))!=len(searchers) or not set(searchers)<=set(localized):
        raise ValueError('search_robots must be a nonempty unique subset of the configured fleet')
    result=dict(robots=robots,mapping_robots=mappers,search_robots=searchers,localization_robots=localized,
                rescue_robots=rescuers,
                running_navigation_robots=list(mappers),
                task_robots=dict(find_targets=searchers,single_rescue=list(rescuers),cooperative_rescue=list(rescuers) if cooperative else []))
    validate_fleet(result)
    return result


def configured_fleet(mission):
    fleet=mission['fleet']
    validate_fleet(fleet)
    return fleet


def validate_fleet(fleet):
    robots=fleet['robots'];mappers=fleet['mapping_robots'];localized=fleet['localization_robots']
    if (not mappers or not localized or len(set(mappers))!=len(mappers) or
            len(set(localized))!=len(localized) or not set(mappers)<=set(localized)<=set(robots)):
        raise ValueError('Invalid mapping/localization membership')
    if not set(fleet['running_navigation_robots'])<=set(localized):
        raise ValueError('Running navigation robots must participate in localization')
    if any(not set(group)<=set(localized) for group in fleet['task_robots'].values()):
        raise ValueError('Task robot is not included in localization')
    cooperative=fleet['task_robots'].get('cooperative_rescue',[])
    if cooperative and (len(set(cooperative)) != len(cooperative) or len(cooperative)<2):
        raise ValueError('Cooperative rescue requires at least two eligible localized robots')
    for robot in localized:
        pose=robots[robot]['initial_relative_pose']
        if len(pose)!=3 or not all(math.isfinite(v) for v in pose):raise ValueError('Invalid relative pose')


def localization_priors(fleet,map_poses,odom_poses,reference=None,allow_unobserved=()):
    """Mapped robots use final SLAM; others propagate the fixed startup prior."""
    validate_fleet(fleet)
    poses={}
    for robot in fleet['localization_robots']:
        if robot in fleet['mapping_robots']:
            poses[robot]=list(map_poses[robot])
        else:
            if reference is None:raise ValueError('Initial fleet reference missing for '+robot)
            initial_odom=reference.get('initial_odoms',{}).get(robot)
            if robot in allow_unobserved and (initial_odom is None or robot not in odom_poses):
                # This is a seed for an inactive robot, not a localization claim.
                poses[robot]=compose(reference['mapping_start_pose'],fleet['robots'][robot]['initial_relative_pose'])
                continue
            if initial_odom is None:raise ValueError('Initial odometry reference missing for '+robot)
            poses[robot]=compose(compose(reference['mapping_start_pose'],
                fleet['robots'][robot]['initial_relative_pose']),relative(initial_odom,odom_poses[robot]))
    return poses

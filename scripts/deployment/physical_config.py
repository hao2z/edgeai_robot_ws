"""Translate a physical arena manifest using existing fleet and deployment settings."""
import json
import math
from pathlib import Path
import sys


def load(path, root):
    import yaml
    path, root = Path(path).resolve(), Path(root).resolve()
    scene = yaml.safe_load(path.read_text(encoding='utf-8-sig'))
    source = root/'src/edgeai_mission/config'
    sys.path[:0] = [str(root/'src/edgeai_mission'), str(root/'src/edgeai_runtime'), str(root/'src/edgeai_mapping'), str(root/'src/edgeai_navigation')]
    from edgeai_runtime.mission_fleet import fleet_layout
    from edgeai_runtime.deployment import configure_robot_domains
    entries = scene['robots']
    names = [row['name'] for row in entries]
    hosts = json.loads((root/'config/robot_hosts.json').read_text())
    if not names or len(set(names)) != len(names) or not set(names) <= set(hosts):
        raise ValueError('Real-test robots must be unique deployed robot names')
    groups = {key: scene[key] for key in ('mapping_robots', 'search_robots', 'rescue_robots')}
    for key, group in groups.items():
        if not group or len(set(group)) != len(group) or not set(group) <= set(names):
            raise ValueError(key+' must name unique robots in the real-test fleet')
    poses = {}
    official = {}
    submission = root/'config/competition_submission.yaml'
    if submission.is_file():
        official = yaml.safe_load(submission.read_text(encoding='utf-8')).get('start_poses', {})
    for row in entries:
        # Omitted pose -> organizer start pose for that robot (arena frame).
        p = row.get('pose') or (official[row['name']][:2]+[0., 0., 0.]+official[row['name']][2:]
                                if row['name'] in official else None)
        if p is None:
            raise ValueError(row['name']+' needs a pose (no official start pose configured)')
        if len(p) != 6 or any(type(v) not in (int, float) or not math.isfinite(v) for v in p):
            raise ValueError('Physical robot poses require six finite numbers')
        poses[row['name']] = p
    # Poses are in the arena frame shared with Task 2B and the submission files:
    # x east, y north, yaw counter-clockwise from +X. With the organizer frame
    # (origin at the arena corner) write each robot's official start pose; the
    # legacy convention puts the first mapping robot at [0,0,0,0,0,pi/2].
    # The first mapping robot's pose anchors arena to its mapping start.
    first = poses[groups['mapping_robots'][0]]
    c, s = math.cos(first[5]), math.sin(first[5])
    priors = {}
    for name, p in poses.items():
        dx, dy = p[0]-first[0], p[1]-first[1]
        angle = p[5]-first[5]
        priors[name] = [c*dx+s*dy, -s*dx+c*dy, math.atan2(math.sin(angle), math.cos(angle))]
    catalog = yaml.safe_load((path.parent/scene['targets_file']).read_text(encoding='utf-8-sig'))
    selected = scene['target_ids']
    targets = {t['id']: t for t in catalog['targets']}
    if not selected or len(set(selected)) != len(selected) or not set(selected) <= set(targets):
        raise ValueError('target_ids must select unique known catalogue targets')
    cooperative = any(targets[i]['type'] == 'cooperative' for i in selected)
    if cooperative and len(groups['rescue_robots']) < 2:
        raise ValueError('Cooperative targets require at least two rescue robots')
    # Same layout as simulation: mapping robots' navigation is reused at localization handover.
    fleet = fleet_layout(cooperative, priors, groups['mapping_robots'], groups['rescue_robots'], groups['search_robots'])
    sys.path.insert(0, str(root/'scripts/deployment'))
    from deployment_settings import load as load_deployment
    deployment = load_deployment(root)  # Includes the derived r1_endpoint.
    hardware = yaml.safe_load((root/'src/edgeai_hardware/config/hardware_interfaces.yaml').read_text())
    profiles = {p['namespace']: p for p in hardware['robots'].values()}
    deployment['robot_domains'] = {name: profiles[name].get('application_domain', hardware['application_domain']) for name in names}
    rules = catalog.get('rescue_rules', {})
    for kind, patch in scene.get('rescue_rules', {}).items():
        if kind not in ('single', 'cooperative'):
            raise ValueError('Unknown rescue rule kind: '+kind)
        rules.setdefault(kind, {}).update(patch)
    value = dict(use_sim_time=False, project_root=str(root).replace('\\', '/'),
        directory='/edgeai/runtime/'+scene['session'], deployment=deployment, fleet=fleet,
        required_targets=[{k: v for k, v in targets[i].items() if k != 'pose'} for i in selected],
        target_count=len(selected), cooperative=cooperative,
        # arena_frame: organizer -> the primary's official pose anchors arena (final competition).
        # Otherwise legacy frame: origin at the primary start, its heading north (simulation).
        arena_start_pose=([first[0], first[1], first[5]] if scene.get('arena_frame') == 'organizer'
                          else [0., 0., math.pi/2]),
        perception={k: catalog[k] for k in ('dictionary', 'marker_size_m', 'panel_size_m')},
        rescue_rules=rules)
    for key, filename in (('mapping','mapping.yaml'), ('localization','fleet_localization.yaml'),
                          ('stage_management','stage_management.yaml')):
        folder = source if key == 'stage_management' else root/'src/edgeai_mapping/config'
        value[key] = yaml.safe_load((folder/filename).read_text())
    value['mapping']['initial_pose_perturbation'] = dict(enabled=False)
    if submission.is_file():
        settings = yaml.safe_load(submission.read_text(encoding='utf-8'))
        # Every catalogue marker keeps its official name even if not selected.
        value['submission'] = dict(team=settings['team'], root=settings['submission_root'],
            robot_ids=settings['robot_ids'],
            targets={str(t['id']): dict(target_id=t.get('name'), type=t['type'])
                     for t in catalog['targets']})
    configure_robot_domains(value)
    return value


def prepare(path, root, session=None):
    """Use the same ROS resource preparation pipeline as simulation."""
    import os
    import subprocess
    path, root = Path(path).resolve(), Path(root).resolve()
    seed = load(path, root)
    session = session or seed['directory'].rstrip('/').split('/')[-1]
    import re
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_-]{0,79}', session):
        raise ValueError('Invalid physical session name')
    output = root/'runtime/sessions/physical'/session
    arguments = ['python3', 'scripts/ros/prepare_session.py', '--type', 'physical']
    if os.name == 'nt':
        distro = os.environ.get('EDGEAI_WSL_DISTRO', 'Ubuntu-24.04')
        def linux(value):
            return subprocess.check_output(['wsl', '-d', distro, '--exec', 'wslpath', '-a', '-u', str(value)], text=True,
                                           stdin=subprocess.DEVNULL).strip()
        command = ['wsl', '-d', distro, '--cd', str(root), '--exec', 'bash', 'scripts/ros/ros-command.sh',
                   *arguments, '--scene', linux(path), '--directory', linux(output)]
    else:
        command = ['bash', str(root/'scripts/ros/ros-command.sh'), *arguments,
                   '--scene', str(path), '--directory', str(output)]
    # Never inherit stdin: callers such as robot_services.py receive credentials on it.
    subprocess.run(command, cwd=root, check=True, stdin=subprocess.DEVNULL)
    return json.loads((output/'mission-runtime.json').read_text())


if __name__ == '__main__':
    import argparse
    parser = argparse.ArgumentParser(description='Inspect a physical scene without starting nodes')
    parser.add_argument('scene', type=Path)
    args = parser.parse_args()
    config = load(args.scene, Path(__file__).resolve().parents[2])
    print(json.dumps(dict(session=config['directory'].rsplit('/', 1)[-1],
        robots=list(config['fleet']['robots']), domain=config['deployment']['coordinator_domain'])))

#!/usr/bin/env python3
"""Prepare complete mission resources; physical and simulation share prepare()."""
import argparse
import json
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT), *(str(ROOT/'src'/name) for name in
    ('edgeai_mission', 'edgeai_runtime', 'edgeai_mapping', 'edgeai_navigation')),
    str(ROOT/'src/edgeai_mission/scripts')]


def main():
    import yaml
    from scripts.deployment.physical_config import load
    from prepare_mission import prepare
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--type', choices=('physical', 'simulation'), required=True)
    p.add_argument('--scene', type=Path, required=True)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--controller', default='rpp', choices=('rpp', 'dwb', 'mppi'))
    p.add_argument('--planner', default='lattice', choices=('lattice', 'navfn'))
    p.add_argument('--duration', type=float, default=3600.)
    args = p.parse_args()
    scene = yaml.safe_load(args.scene.read_text())
    seed = load(args.scene, ROOT)
    directory = args.directory.resolve()
    directory.mkdir(parents=True, exist_ok=True)
    simulated = args.type == 'simulation'
    os.environ.update(EDGEAI_USE_SIM_TIME=str(simulated).lower(), EDGEAI_CONTROLLER=args.controller,
        EDGEAI_GLOBAL_PLANNER=args.planner, EDGEAI_MISSION_ROBOT_COUNT=str(len(scene['robots'])),
        EDGEAI_ROBOT_NAMES=','.join(robot['name'] for robot in scene['robots']),
        EDGEAI_DEPLOYMENT_MODE='distributed')
    # Both types compose exactly the same Nav2 and task templates.
    subprocess.run([sys.executable, str(ROOT/'scripts/ros/prepare_navigation_runtime.py'),
        str(ROOT/'src/edgeai_navigation/config/nav2_common.yaml'), str(directory/'nav2-runtime.yaml')], check=True)
    target_path = args.scene.parent/scene['targets_file']
    targets = yaml.safe_load(target_path.read_text())
    targets['targets'] = [row for row in targets['targets'] if row['id'] in scene['target_ids']]
    targets['rescue_rules'] = seed['rescue_rules']
    effective_targets = directory/'targets-input.yaml'
    effective_targets.write_text(yaml.safe_dump(targets, sort_keys=False))
    config = prepare(ROOT, directory, ROOT/'src/edgeai_mission/config/single_rescue.yaml',
        directory/'map', args.duration, seed['cooperative'], 'frontier', robots_file=args.scene,
        targets_file=effective_targets, task2b_interactive=True)
    config['deployment'] = seed['deployment']
    config['runtime_type'] = args.type
    config['scene_config'] = str(args.scene.resolve())
    config['fleet'] = seed['fleet']
    config['arena_start_pose'] = seed['arena_start_pose']
    if 'submission' in seed:
        config['submission'] = seed['submission']
    if not simulated:
        config['mapping']['initial_pose_perturbation'] = dict(enabled=False)
    path = directory/'mission-runtime.json'
    path.write_text(json.dumps(config, indent=2))
    sys.path.insert(0, str(ROOT/'scripts/remote'))
    from session_bootstrap import stage
    stage(config, directory)
    print('Prepared '+args.type+' session: '+str(path), flush=True)


if __name__ == '__main__':
    main()

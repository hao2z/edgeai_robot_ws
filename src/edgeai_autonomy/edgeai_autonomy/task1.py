"""Unknown-map Task 1 simulator runner. Truth is used only by the evaluator."""
import argparse
import datetime
import json
import math
from pathlib import Path
import signal
import traceback
import xml.etree.ElementTree as ET
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from .midterm import Session
from .midterm_scene import generate_world
from .stage2_benchmark import world_for_speed


def prepare_arena(args, root):
    arena = args.arena.resolve()
    targets = yaml.safe_load((arena/'targets_obstacle_rooms.yaml').read_text())['targets']
    roster = yaml.safe_load((arena/'robots_obstacle_rooms.yaml').read_text())['robots']
    reference = json.loads(args.spawn_reference.read_text())['robots'] if args.spawn_reference else {}
    nominal = [row['pose'] for row in roster]
    x, y, _, _, _, heading = nominal[0]
    c, s = math.cos(heading), math.sin(heading)
    args.peer_starts = {
        f'robot{i}': [c*(p[0]-x)+s*(p[1]-y), -s*(p[0]-x)+c*(p[1]-y), p[5]-heading]
        for i, p in enumerate(nominal[1:], 2)}
    poses = [reference[row['name']]['actual_world'] if reference else row['pose'] for row in roster]
    args.spawn_poses = [tuple(pose[i] for i in (0, 1, 5)) for pose in poses]
    args.evaluation_targets = {row['id']: row for row in targets}
    path = world_for_speed(arena/'obstacle_rooms.sdf', root/'arena.sdf', args.speed)
    tree = ET.parse(path)
    world = tree.getroot().find('world')
    for row in targets:
        asset = arena/'models'/f"aruco_{row['id']}"/'model.sdf'
        if not asset.is_file():
            raise FileNotFoundError(asset)
        include = ET.SubElement(world, 'include')
        ET.SubElement(include, 'uri').text = asset.as_uri()
        ET.SubElement(include, 'name').text = row['name']
        ET.SubElement(include, 'pose').text = ' '.join(map(str, row['pose']))
    tree.write(path, encoding='unicode', xml_declaration=True)
    return path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--speed', type=float, default=2.)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--arena', type=Path, help='Obstacle Rooms assets from the team benchmark')
    parser.add_argument('--fleet', action='store_true', help='Spawn the three standby robots in the practice arena')
    parser.add_argument('--spawn-reference', type=Path, help='Recorded Gazebo spawn perturbations from the team run')
    parser.add_argument('--budget', type=float, help='Stage 1 limit in simulation seconds (default 360)')
    args = parser.parse_args()
    if args.spawn_reference and not args.arena:
        parser.error('--spawn-reference requires --arena')
    if not math.isfinite(args.speed) or not 1 <= args.speed <= 4:
        parser.error('--speed must be between 1 and 4')
    args.part = 'part1'
    args.config = (args.config or Path(get_package_share_directory('edgeai_autonomy'))/'config/task1.yaml').resolve()
    config = yaml.safe_load(args.config.read_text())
    args.stage1 = True
    if config.get('task_mode') != 'mapping_only' or config.get('exploration_completion') != 'reachable_viewpoints_exhausted':
        parser.error('Stage 1 requires mapping_only and reachable_viewpoints_exhausted')
    if args.budget is None:
        args.budget = float(config['mission_timeout_sim_seconds'])
    if not math.isfinite(args.budget) or args.budget <= 0:
        parser.error('mission_timeout_sim_seconds must be finite and positive')
    root = (args.output or Path('artifacts')/datetime.datetime.now().strftime('task1_%Y%m%d_%H%M%S')).resolve()
    root.mkdir(parents=True, exist_ok=False)
    world = prepare_arena(args, root) if args.arena else generate_world(root/'arena.sdf', args.speed)
    if args.fleet and not args.arena:
        from .midterm_scene import SINGLE_SPAWN
        from .stage2 import to_world
        args.peer_starts = {f'robot{i}': [0., y, 0.] for i, y in enumerate((-.8, -1.55, -2.27), 2)}
        args.spawn_poses = [SINGLE_SPAWN, *map(to_world, args.peer_starts.values())]
    (root/'run.json').write_text(json.dumps({'task': 'task1', 'robots': 4 if args.arena or args.fleet else 1,
        'mapping_robots': ['robot1'], 'spawn_poses': getattr(args, 'spawn_poses', None),
        'gui': args.gui, 'stage_budget_s': args.budget, 'requested_speed': args.speed,
        'prebuilt_map': False, 'target_coordinates_supplied': False,
        'fixture': 'obstacle_rooms' if args.arena else 'midterm development arena',
        'config': str(args.config)}, indent=2))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    session = Session(root, args)
    result = {'status': 'failed'}
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: setattr(args, 'end_requested', True))
    try:
        result['evaluation'] = session.run_part('part1', world, None)
        from .task1_evaluation import evaluate_handover
        from .task2a_contract import load_handover
        d = root/'part1'
        mission = json.loads((d/'mission.json').read_text())
        result.update(end_reason=mission.get('end_reason'), stop=mission.get('stop'),
                      failures=mission.get('failures'), target_count=mission.get('target_count'))
        if mission['status'] == 'failed' or getattr(args, 'process_failed', False):
            raise RuntimeError(mission.get('error') or mission.get('export_error') or
                               str(mission.get('failures') or 'Required process exited'))
        package = load_handover(d, allow_partial=True)
        result['hashes_verified'] = True
        result['task1_evaluation'] = (evaluate_handover(d, world, args.spawn_poses[0], args.evaluation_targets)
                                      if args.arena else evaluate_handover(d, world))
        checks = result['evaluation']['checks']
        if not checks.get('stopped_at_cutoff') or not mission['stop']['confirmed']:
            raise RuntimeError('Stage 1 stop unconfirmed')
        if mission['status'] == package['manifest']['status'] == 'partial':
            if all(checks[k] for k in ('no_static_overlap','no_robot_overlap','truth_samples','saved_map','stable_slam_pose')):
                result['status'] = 'partial'
        elif all(result[k]['status'] == 'passed' for k in ('evaluation', 'task1_evaluation')):
            result['status'] = 'passed'
    except (Exception, KeyboardInterrupt) as exc:
        result['error'] = str(exc) or 'Interrupted'
        (root/'exception.log').write_text(traceback.format_exc())
    finally:
        session.stop()
        result['task_sim_seconds'] = session.sim_elapsed
        result['handover_available'] = bool(result.get('hashes_verified'))
        (root/'result.json').write_text(json.dumps(result, indent=2)+'\n')
        if rclpy.ok():
            rclpy.shutdown()
    print('Task 1 results:', root, json.dumps(result), flush=True)
    raise SystemExit(0 if result['status'] in ('passed', 'partial') else 1)

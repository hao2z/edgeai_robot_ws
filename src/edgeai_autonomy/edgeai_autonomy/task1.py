"""Unknown-map Task 1 simulator runner. Truth is used only by the evaluator."""
import argparse
import datetime
import json
import math
from pathlib import Path
import signal
import traceback
import yaml
import rclpy
from ament_index_python.packages import get_package_share_directory
from .midterm import Session
from .midterm_scene import generate_world


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--gui', action=argparse.BooleanOptionalAction, default=True)
    parser.add_argument('--speed', type=float, default=2.)
    parser.add_argument('--output', type=Path)
    parser.add_argument('--config', type=Path)
    parser.add_argument('--budget', type=float, help='Stage 1 limit in simulation seconds (default 360)')
    args = parser.parse_args()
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
    world = generate_world(root/'arena.sdf', args.speed)
    (root/'run.json').write_text(json.dumps({'task': 'task1', 'robots': 1, 'gui': args.gui, 'stage_budget_s': args.budget, 'requested_speed': args.speed,
        'prebuilt_map': False, 'target_coordinates_supplied': False,
        'fixture': 'midterm development arena; not final competition arena',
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
        result['task1_evaluation'] = evaluate_handover(d, world)
        checks = result['evaluation']['checks']
        if not checks.get('stopped_at_cutoff') or not mission['stop']['confirmed']:
            raise RuntimeError('Stage 1 stop unconfirmed')
        if mission['status'] == package['manifest']['status'] == 'partial':
            if all(checks[k] for k in ('no_static_overlap','truth_samples','saved_map','stable_slam_pose')):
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

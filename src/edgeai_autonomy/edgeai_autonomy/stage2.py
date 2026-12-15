"""Local four-robot Stage 2 simulation. Gazebo truth is confined to the evaluator."""
import argparse
import datetime
import hashlib
from itertools import combinations
import json
import math
from pathlib import Path
import signal
import time
import traceback

import numpy as np
import rclpy
import yaml
from std_srvs.srv import Empty as NoMotion

from .acceptance import collision_polygons, rectangle
from .midterm import Session, TruthMonitor
from .midterm_policy import footprint_clear
from .midterm_scene import generate_world, SINGLE_SPAWN, TARGETS
from .task2a import rviz_config
from .stage2_benchmark import arena_oracle, digest as input_digest, load_assignments, world_for_speed
from .task2a_contract import load_handover, read_robot_states
from dataclasses import asdict
import csv


def to_world(pose, world_from_map=SINGLE_SPAWN):
    sx, sy, heading = world_from_map
    x,y,a = pose
    c,s = math.cos(heading), math.sin(heading)
    return [sx+c*x-s*y, sy+s*x+c*y, heading+a]


def start_poses(bundle, fixtures, *, exact_footprints=False):
    rows = {r.robot_id:r for r in bundle['robots'] or []}
    poses, sources = {}, {}
    for i in range(1,5):
        name = f'robot_{i}'
        robot = rows.get(name)
        if robot and robot.localized:
            pose = [robot.x_m,robot.y_m,robot.yaw_rad]
            sources[name] = 'frozen_stage1'
        elif name in fixtures:
            pose = fixtures[name]
            sources[name] = 'simulation_fixture'
        else:
            raise ValueError(f'{name} needs a localized start or explicit fixture')
        if (len(pose) != 3 or not all(math.isfinite(v) for v in pose)
                or not footprint_clear(bundle['map_data'],bundle['resolution'],bundle['origin'][:2],pose)
                or any((overlap(rectangle(*pose,.44,.34,offset_x=-.005),
                                rectangle(*p,.44,.34,offset_x=-.005))
                        if exact_footprints else math.dist(pose[:2],p[:2]) < .65)
                       for p in poses.values())):
            raise ValueError('Unsafe start pose for '+name)
        poses[name] = pose
    return list(poses.values()),sources


def overlap(a,b):
    if np.any(a.max(axis=0)<b.min(axis=0)) or np.any(b.max(axis=0)<a.min(axis=0)):
        return False
    for polygon in (a,b):
        for dx,dy in np.roll(polygon,-1,axis=0)-polygon:
            x,y = a@[-dy,dx], b@[-dy,dx]
            if x.max()<y.min() or y.max()<x.min():
                return False
    return True


def stationary(samples, names, seconds, tolerances, target=None):
    if (len(samples)<2 or samples[-1]['time']-samples[0]['time'] < seconds
            or any(not 0 < b['time']-a['time'] <= tolerances['max_gap'] for a,b in zip(samples,samples[1:]))):
        return False
    for name in names:
        poses = [s['robots'].get(name) for s in samples]
        if any(p is None or not all(map(math.isfinite,p)) for p in poses):
            return False
        for i,p in enumerate(poses):
            if target and math.dist(p[:2],target['center']) > target['radius']:
                return False
            if math.dist(p[:2], poses[0][:2]) > .02 or abs(math.remainder(p[2]-poses[0][2],math.tau)) > .04:
                return False
            if i:
                dt = samples[i]['time']-samples[i-1]['time']
                if (math.dist(p[:2], poses[i-1][:2]) >= dt*tolerances['linear']
                        or abs(math.remainder(p[2]-poses[i-1][2],math.tau)) >= dt*tolerances['angular']):
                    return False
    return True


def resume_stage2(root, bundle, digest):
    run = json.loads((root/'run.json').read_text())
    d = root/'stage2'
    report = json.loads((d/'stage2_rescue.json').read_text())
    if run['stage'] != 2 or run['sha256'] != digest or not report.get('safe_mode'):
        raise ValueError('Stage 2 map mismatch or unconfirmed stop')
    robots = sorted(read_robot_states(d/'robots.csv'), key=lambda r:r.robot_id)
    poses = []
    for i,r in enumerate(robots,1):
        pose = (r.x_m, r.y_m, r.yaw_rad)
        if (r.robot_id != f'robot_{i}' or r.status != 'idle' or not r.localized
                or not footprint_clear(bundle['map_data'], bundle['resolution'], bundle['origin'][:2], pose)
                or any(overlap(rectangle(*pose,.44,.34,offset_x=-.005),
                               rectangle(*p,.44,.34,offset_x=-.005)) for p in poses)):
            raise ValueError('Invalid Stage 2 stop pose')
        poses.append(pose)
    with (d/'task_allocation.csv').open() as stream:
        allocations = list(csv.DictReader(stream))
    retained = dict(robots=list(map(asdict,robots)), assignments=allocations, rescues=report['completed'])
    return poses, {r.robot_id:'frozen_stage2' for r in robots}, retained


def expected_goals(fixture, bundle):
    # Test oracle stays in this process, never sent to the controller.
    locations = {f"marker_{t['id']}": t['position'][:2] for t in bundle['targets']}
    goals = {}
    for item in fixture['expected']:
        xy = item.get('map_xy')
        if xy is None:
            xy = [a+b for a,b in zip(locations[item['relative_to']],item['offset_m'])]
        pair = len(item['robots']) == 2
        goals[item['task']] = dict(center=to_world((*xy,0))[:2], radius=.7 if pair else .5,
            type='cooperative' if pair else 'normal', robots=item['robots'],
            assignment=f"{item['task']}-v{item['version']}")
    return goals


def confirmed_replacements(trace, start, updates, goals, tolerance):
    """Check prior owners in the independent trace just before each reassignment."""
    assigned = {u['assignment']:u for u in updates if u['status']=='assigned'}
    cancelled = {u['assignment']:u for u in updates if u['status']=='cancelled'}
    for key,goal in goals.items():
        final = assigned.get(goal['assignment'])
        if not final:
            return False
        for version in range(1,final['version']):
            old = cancelled.get(f'{key}-v{version}')
            new = assigned.get(f'{key}-v{version+1}')
            if not old or not new or not new['time_s'] <= old['ended_s'] <= new['assigned_s']:
                return False
            end = start+new['assigned_s']
            window = [s for s in trace if end-.32 <= s['time'] <= end]
            names = [name.replace('robot_', 'robot') for name in old['assigned']]
            if not stationary(window, names, .15, tolerance):
                return False
    return True


def evaluate(world, trace, bundle, config, report, goals=None, *, marker_goals=None):
    obstacles = collision_polygons(world)
    if marker_goals is None:
        marker_goals = TARGETS
    static = peers = 0
    names = {f'robot{i}' for i in range(1,5)}
    for sample in trace:
        bodies = [rectangle(*p,.44,.34,offset_x=-.005) for p in sample['robots'].values()]
        static += sum(overlap(p,o) for p in bodies for o in obstacles)
        peers += sum(overlap(a,b) for a,b in combinations(bodies,2))
    start = report.get('start_sim_s') or 0.
    end = start+report['elapsed_s']
    tolerance = config['hold_tolerances']
    rescues = []
    for event in report['completed']:
        key = event['marker_id'] if goals is None else event['target_id']
        target = (marker_goals if goals is None else goals).get(key)
        ids = [r.replace('robot_', 'robot') for r in event['robots'].split(',')]
        window = [s for s in trace if start+event['since_s']<=s['time']<=start+event['completed_s']]
        valid = (target is not None and target['type']==event['kind']
                 and (goals is None or (event['assignment_id'] == target['assignment']
                      and set(event['robots'].split(',')) == set(target['robots'])))
                 and 0 <= event['since_s'] < event['completed_s'] <= report['elapsed_s']
                 and len(set(ids)) == len(ids) == (2 if target['type']=='cooperative' else 1)
                 and set(ids) <= names and stationary(window,ids,10.,tolerance,target))
        rescues.append(dict(marker_id=event['marker_id'],target_id=event.get('target_id'),robots=ids,passed=valid,
                             observed_s=window[-1]['time']-window[0]['time'] if window else 0.))
    expected = sorted(t['id'] for t in bundle['targets']) if goals is None else sorted(goals)
    id_field = 'marker_id' if goals is None else 'target_id'
    active = [s for s in trace if start <= s['time'] <= end]
    checks = dict(controller_completed=report['status']=='completed',
                  all_robots_observed=bool(active) and all(set(s['robots'])==names for s in active)
                  and active[0]['time']-start<=.25 and end-active[-1]['time']<=.25
                  and all(b['time']-a['time']<=.25 for a,b in zip(active,active[1:])),
                  no_static_overlap=static==0, no_peer_overlap=peers==0,
                  within_budget=report['elapsed_s'] <= config['task_timeout_sim_seconds'],
                  unique_frozen_targets=bool(expected) and sorted(r[id_field] for r in rescues)==expected,
                  joint_holds=bool(rescues) and all(r['passed'] for r in rescues),
                  safe_mode=report.get('safe_mode',False) and stationary(
                      [s for s in trace if end+.25<=s['time']<=end+2.], names,1.4,tolerance))
    return dict(status='passed' if all(checks.values()) else 'failed', checks=checks,
                rescues=rescues, static_overlap_samples=static, peer_overlap_samples=peers,
                task_seconds=report['elapsed_s'], attempts=report['attempts'], error=report.get('error'))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--handover',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--speed',type=float,default=2.)
    parser.add_argument('--gui',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--stage2-run', type=Path)
    parser.add_argument('--stage3-fixture', type=Path)
    parser.add_argument('--stage3-prompts', type=Path,
                        help='Raw English Stage 3 prompt schedule evaluated live by R1 Qwen3 LLM')
    parser.add_argument('--edge-url', default=None,
                        help='R1 Edge Coordinator base URL (e.g. http://127.0.0.1:18995)')
    parser.add_argument('--arena-world', type=Path)
    parser.add_argument('--arena-rules', type=Path)
    parser.add_argument('--world-from-map', type=float, nargs=3, metavar=('X','Y','YAW'))
    parser.add_argument('--arena-spawns', type=Path, help='Recorded four-car Gazebo poses for replay placement')
    parser.add_argument('--captured-assignments', type=Path)
    parser.add_argument('--r1-assignment-topic')
    parser.add_argument('--r1-session')
    parser.add_argument('--local-dispatch', action='store_true', help='Time this controller on an external arena using local allocation')
    args = parser.parse_args()
    if args.stage3_fixture and args.stage3_prompts:
        parser.error('Use either --stage3-fixture or --stage3-prompts, not both')
    is_stage3 = bool(args.stage3_fixture or args.stage3_prompts)
    if bool(args.stage2_run) != is_stage3:
        parser.error('Stage 3 needs --stage2-run and either --stage3-fixture or --stage3-prompts')
    if args.stage3_prompts and not args.edge_url:
        parser.error('--stage3-prompts requires --edge-url pointing to the R1 Edge Coordinator')
    comparison = (args.arena_world, args.arena_rules, args.world_from_map)
    live = args.r1_assignment_topic or args.r1_session
    if live and (not args.r1_assignment_topic or not args.r1_session or args.captured_assignments):
        parser.error('Live mode needs --r1-assignment-topic and --r1-session with no captured assignments')
    if args.local_dispatch and (live or args.captured_assignments):
        parser.error('--local-dispatch is exclusive with R1 dispatch')
    plan_source = args.captured_assignments or live or args.local_dispatch
    if (any(comparison) or plan_source) and (not all(comparison) or not plan_source or is_stage3):
        parser.error('An external arena needs a world, rules, map transform and one plan source')
    if args.world_from_map and not all(map(math.isfinite,args.world_from_map)):
        parser.error('Nonfinite map transform')
    spawns = None
    if args.arena_spawns:
        if not args.arena_world:
            parser.error('--arena-spawns requires an external arena')
        spawns = json.loads(args.arena_spawns.read_text())
        if (len(spawns) != 4 or any(len(pose) != 3 or not all(map(math.isfinite, pose)) for pose in spawns)):
            parser.error('--arena-spawns needs four finite x/y/yaw poses')
    handover = args.handover.resolve()
    bundle = load_handover(handover,allow_partial=True)
    config = yaml.safe_load(args.config.read_text())
    digest = hashlib.sha256((bundle['directory']/'handover.json').read_bytes()).hexdigest()
    stage = 3 if is_stage3 else 2
    label = f'stage{stage}'
    if args.edge_url:
        config['edge_url'] = args.edge_url
        if stage == 2:
            config.update(reserve_leader_slot=True, part2_cruise_speed_mps=.19,
                          part2_turn_speed_radps=.55, approach_velocity_scaling_dist_m=.3)
    goals = marker_goals = None
    prompts_doc = None
    comparison_meta = {}
    if args.arena_world:
        marker_goals = arena_oracle(args.arena_rules, bundle)
        eligible = config.get('comparison_robots', ['robot_1','robot_2','robot_3'])
        config['comparison_robots'] = eligible
        session_id, captured = None, None
        if live:
            session_id = args.r1_session
            config.update(r1_assignment_topic=args.r1_assignment_topic, r1_session=session_id)
        elif args.captured_assignments:
            session_id, captured = load_assignments(args.captured_assignments, bundle, eligible)
            comparison_meta['captured_assignments_sha256'] = input_digest(args.captured_assignments)
        assignment_source = 'local' if args.local_dispatch else 'live_ros' if live else 'capture'
        comparison_meta.update(coordinator_session=session_id, assignment_source=assignment_source,
            arena_sha256=input_digest(args.arena_world), arena_rules_sha256=input_digest(args.arena_rules),
            world_from_map=args.world_from_map, comparison_robots=eligible)
        if spawns:
            comparison_meta['spawn_record_sha256'] = input_digest(args.arena_spawns)
    if stage == 3:
        poses,sources,retained = resume_stage2(args.stage2_run, bundle, digest)
        if args.stage3_fixture:
            fixture = json.loads(args.stage3_fixture.read_text())
            if fixture.get('test_only') is not True:
                parser.error('Only explicitly marked test fixtures are supported')
            goals = expected_goals(fixture,bundle)
            config['stage3_test'] = dict(events=fixture['events'], retained=retained)
        else:
            prompts_doc = json.loads(args.stage3_prompts.read_text())
            config['stage3_edge'] = dict(prompts=prompts_doc['prompts'], retained=retained)
    else:
        poses,sources = start_poses(bundle,config.get('fixture_poses_map',{}),
                                   exact_footprints=bool(args.arena_world))
    if not bundle['targets']:
        parser.error('No frozen markers for this simulation')
    root = (args.output or Path('artifacts')/datetime.datetime.now().strftime(label+'_%Y%m%d_%H%M%S')).resolve()
    root.mkdir(exist_ok=False,parents=True)
    d = root/label
    d.mkdir()
    if stage == 3:
        if args.stage3_fixture:
            (root/'fixture.json').write_text(json.dumps(fixture,indent=2))
        elif prompts_doc is not None:
            (root/'prompts.json').write_text(json.dumps(prompts_doc,indent=2))
    cfg = d/'stage2.yaml'
    cfg.write_text(yaml.safe_dump(config))
    if args.arena_world:
        world = world_for_speed(args.arena_world, root/'arena.sdf', args.speed)
        if args.captured_assignments:
            (root/'captured_assignments.json').write_bytes(args.captured_assignments.read_bytes())
            config['captured_assignments'] = str(root/'captured_assignments.json')
            cfg.write_text(yaml.safe_dump(config))
    else:
        world = generate_world(root/'arena.sdf',args.speed)
    world_from_map = args.world_from_map or SINGLE_SPAWN
    spawns = spawns or [to_world(p, world_from_map) for p in poses]
    (root/'run.json').write_text(json.dumps(dict(stage=stage,local_simulation=True,gui=args.gui,
        requested_speed=args.speed,initial_poses_map=poses,initial_sources=sources,handover=str(handover),
        spawn_poses_world=spawns,sha256=digest,stage2_run=str(args.stage2_run.resolve()) if stage == 3 else None,
        **comparison_meta),indent=2))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    session = Session(root,args)
    monitor = TruthMonitor(d,label,robot_count=4)
    result = {'status':'failed'}
    started = time.monotonic()
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        session.launch(d,'simulation',['ros2','launch','edgeai_autonomy','midterm_simulation.launch.py',
            f'world:={world}','robots:=4',f'spawn_poses:={json.dumps(spawns)}',
            f'gui:={str(args.gui).lower()}'])
        # Do not let four blocked lifecycle transitions mask a simulator startup error.
        while True:
            monitor.tick()
            missing = [i for i in range(1,5) if f'/robot{i}/odom' not in monitor.recorder.latest
                       or f'/robot{i}/scan' not in monitor.recorder.scans]
            if monitor.stamp > 0 and not missing:
                break
            if time.monotonic()-started>75. or session.children[0].poll() is not None:
                raise RuntimeError(f'Gazebo startup failed: clock={monitor.stamp}, missing sensors={missing}')
        print('Four odometry and lidar streams ready',flush=True)
        for i,pose in enumerate(poses,1):
            session.launch(d,f'robot{i}_navigation',['ros2','launch','edgeai_autonomy',
                'midterm_navigation.launch.py',f'robot_namespace:=robot{i}',f'map:={bundle["map_yaml"]}',
                f'initial_pose_map:={json.dumps(pose)}',f'output:={d}',f'config:={cfg}',f'simulation_speed:={args.speed}'])
            # Avoid concurrent lifecycle bringup and service discovery bursts.
            # A stationary AMCL can publish once before the diagnostics subscription
            # connects. Request a lidar update without moving or resetting its pose.
            ready_by = time.monotonic()+25.
            next_request = time.monotonic()+3.
            refresh = monitor.create_client(NoMotion, f'/robot{i}/request_nomotion_update')
            pending = None
            try:
                while f'/robot{i}/amcl_pose' not in monitor.recorder.latest:
                    monitor.tick()
                    if time.monotonic()>ready_by:
                        raise RuntimeError(f'robot{i} failed to publish initial AMCL pose')
                    if (time.monotonic() >= next_request and refresh.service_is_ready()
                            and (pending is None or pending.done())):
                        pending = refresh.call_async(NoMotion.Request())
                        next_request = time.monotonic()+1.
            finally:
                monitor.destroy_client(refresh)
        print('Four localization streams ready',flush=True)
        mission = session.launch(d,'rescue',['python','-m','edgeai_autonomy.stage2_rescue',
            '--handover',str(handover),'--config',str(cfg),'--output',str(d)])
        if args.gui:
            session.launch(d,'rviz',['rviz2','-d',str(rviz_config(d,fleet=True)),'--ros-args','-p',
                'use_sim_time:=true','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static'])
        while mission.poll() is None:
            monitor.tick()
            if time.monotonic()-started>config['task_timeout_wall_seconds']+150:
                raise RuntimeError(label+' wall watchdog')
            if monitor.stamp>config['task_timeout_sim_seconds']+150:
                raise RuntimeError(label+' sim watchdog')
            if any(c.poll() is not None for c in session.children if c is not mission):
                raise RuntimeError('Required process exited')
        report = json.loads((d/(label+'_rescue.json')).read_text())
        if prompts_doc is not None:
            # Build dynamic oracle goals from actual R1 Stage 3 task_updates + prompts_doc constraints
            updates_doc = json.loads((d/'task_updates.json').read_text())
            llm_doc = json.loads((d/'llm_outputs.json').read_text())
            updates = updates_doc['records']
            goals = {}
            for ev in report['completed']:
                tid = ev['target_id']
                assigned_rec = next(
                    (u for u in reversed(updates)
                     if u.get('status') == 'assigned' and u.get('assignment') == ev['assignment_id']),
                    None,
                )
                if assigned_rec is not None:
                    pair = assigned_rec['count'] == 2
                    marker = assigned_rec.get('marker')
                    # Check physical rescues against the independent arena center.
                    # Only virtual targets use the generated mission coordinates.
                    center = (TARGETS[marker]['center'] if marker is not None
                              else to_world((*assigned_rec['xy'], 0), world_from_map)[:2])
                    goals[tid] = dict(
                        center=center,
                        radius=.7 if pair else .5,
                        type='cooperative' if pair else 'normal',
                        robots=assigned_rec['assigned'],
                        assignment=ev['assignment_id'],
                        waypoints=[to_world((*wp, 0), world_from_map)[:2]
                                   for wp in (assigned_rec.get('waypoints') or [])],
                    )
        result = evaluate(world,monitor.trace,bundle,config,report,goals,marker_goals=marker_goals)
        if stage == 2 and not args.arena_world:
            result['arena_targets'] = len(TARGETS)
            result['arena_rescues_verified'] = len({r['marker_id'] for r in result['rescues'] if r['passed']})
            result['checks']['all_arena_targets'] = result['arena_rescues_verified'] == len(TARGETS)
            result['status'] = 'passed' if all(result['checks'].values()) else 'failed'
        if args.arena_world and not args.local_dispatch:
            if live:
                packet_path = d/'r1_assignment_packet.json'
                captured = load_assignments(packet_path, bundle, eligible)[1] if packet_path.exists() else []
            observed = [(r['assignment_id'],r['marker_id'],tuple(r['robots'].split(',')))
                        for r in report['completed']]
            result['checks']['fixed_assignments'] = bool(captured) and observed == [
                (job.assignment_id,job.marker_id,job.robots) for job in captured]
            result['status'] = 'passed' if all(result['checks'].values()) else 'failed'
        if goals is not None:
            updates = json.loads((d/'task_updates.json').read_text())['records']
            result['checks']['stopped_before_reassignment'] = confirmed_replacements(
                monitor.trace, report['start_sim_s'], updates, goals, config['hold_tolerances'])
            result['checks']['expected_tasks'] = result['checks'].pop('unique_frozen_targets')
            if prompts_doc is not None:
                llm_doc = json.loads((d/'llm_outputs.json').read_text())
                interactive = not prompts_doc['prompts']
                instructions = json.loads((d/'instructions.json').read_text())['records']
                outputs = llm_doc.get('records', [])
                result['checks']['live_llm_inference'] = (
                    llm_doc.get('llm_inference') is True and llm_doc.get('test_only') is False
                    and bool(instructions) and (interactive or len(instructions) == len(prompts_doc['prompts']))
                    and all(o.get('llm_inference') is True for o in outputs)
                    and [o['event_id'] for o in outputs] == [i['event_id'] for i in instructions]
                    and not any(u.get('status') in ('rejected', 'failed') for u in updates)
                )
                # Independent ground-truth checks against prompts_doc['verify'] if specified
                verify = prompts_doc.get('verify') or {}
                if 'expected_rescue_count' in verify:
                    result['checks']['expected_rescue_count'] = (
                        len(report['completed']) == int(verify['expected_rescue_count'])
                    )
                if 'forbidden_robots' in verify:
                    forb = set(verify['forbidden_robots'])
                    used_final = {r for ev in report['completed'] for r in ev['robots'].split(',')}
                    result['checks']['availability_constraint_respected'] = not bool(used_final & forb)
                if 'mandatory_waypoints_map' in verify:
                    wp_ok = True
                    start_t = report.get('start_sim_s') or 0.
                    for wp_map in verify['mandatory_waypoints_map']:
                        wp_world = to_world((*wp_map, 0), world_from_map)[:2]
                        min_d = min(
                            math.dist(p[:2], wp_world)
                            for s in monitor.trace if s['time'] >= start_t
                            for p in s['robots'].values()
                        )
                        if min_d > 0.35:
                            wp_ok = False
                    result['checks']['mandatory_waypoints_visited'] = wp_ok
                result.update(
                    test_only=llm_doc.get('test_only', True),
                    llm_inference=llm_doc.get('llm_inference', False),
                    edge_url=args.edge_url,
                    status='passed' if all(result['checks'].values()) else 'failed',
                )
            else:
                result.update(test_only=True, llm_inference=False,
                              status='passed' if all(result['checks'].values()) else 'failed')
    except (Exception,KeyboardInterrupt) as exc:
        result['status']='failed'
        result['error']=str(exc) or 'Interrupted'
        (root/'exception.log').write_text(traceback.format_exc())
    finally:
        result.update(sim_seconds=monitor.stamp,wall_seconds=time.monotonic()-started)
        session.stop()
        (d/'ground_truth.json').write_text(json.dumps(monitor.trace))
        monitor.recorder.snapshot('final')
        monitor.destroy_node()
        rclpy.shutdown()
        (root/'result.json').write_text(json.dumps(result,indent=2)+'\n')
    print(root,json.dumps(result),flush=True)
    raise SystemExit(0 if result['status']=='passed' else 1)


if __name__ == '__main__':
    main()

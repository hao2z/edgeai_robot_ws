"""Local development fixture for Task 2A; truth is isolated to evaluation."""
import argparse
import datetime
import hashlib
import json
import math
from pathlib import Path
import signal
import time
import traceback
import numpy as np
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from .midterm import Session, TruthMonitor, plot_trace
from .midterm_scene import generate_world, SPAWNS, SINGLE_SPAWN, TARGETS
from .acceptance import collision_polygons, rectangle, polygon_distance
from .task2a_contract import load_handover, target_zones


def to_map(pose):
    # Known fixture initial-frame alignment, not live truth feedback. Real robot
    # deployment must provide its own map-frame localization initialization.
    sx, sy, heading = SINGLE_SPAWN
    x, y, yaw = pose
    return [math.cos(heading)*(x-sx)+math.sin(heading)*(y-sy),
            -math.sin(heading)*(x-sx)+math.cos(heading)*(y-sy), yaw-heading]


def evaluate(root, world, trace, config, report):
    obstacles=collision_polygons(world)
    overlap=sum(any(polygon_distance(rectangle(*p,.44,.34,offset_x=-.005),o)==0.
                    for o in obstacles) for s in trace for p in s['robots'].values())
    peer_overlap=sum(len(s['robots'])==2 and polygon_distance(*[rectangle(*p,.44,.34,offset_x=-.005)
        for p in s['robots'].values()])==0. for s in trace)
    events=[json.loads(line) for line in (root/'part2a/rescue_events.jsonl').read_text().splitlines()]
    completions=[e for e in events if e['state']=='rescue_completed']
    checked=[]
    for event in completions:
        ident=event['target_id']; target=TARGETS.get(ident)
        if target is None:
            checked.append({'target_id':ident,'passed':False,'reason':'not_in_development_fixture'});continue
        truth_target={'id':ident,'position':target['center']+[.35], 'normal':[0.,-1. if ident==1 else 1.,0.], 'type':target['type']}
        zones=target_zones(truth_target,config['zones'][target['type']])
        samples=[s for s in trace if event['since']<=s['time']<=event['sim_time']]
        robots=event['robots']; valid=len(robots)==len(zones) and len(set(robots))==len(zones) and len(samples)>2
        for s in samples:
            for i,z in zip(robots,zones):
                pose=s['robots'].get(f'robot{i}')
                valid=valid and pose is not None and math.dist(pose[:2],z['center'])<=z['radius']
        valid=valid and bool(samples) and samples[-1]['time']-samples[0]['time']>=config['dwell_seconds'][target['type']]-.15
        valid=valid and all(b['time']-a['time']<=.5 for a,b in zip(samples,samples[1:]))
        checked.append({'target_id':ident,'passed':bool(valid),'robots':robots})
    expected={t['id'] for t in load_handover(config['handover'])['targets']}
    safe_events=[e for e in events if e['state']=='safe_mode']
    safe_samples=[s for s in trace if safe_events and safe_events[-1]['sim_time']-1.5<=s['time']<=safe_events[-1]['sim_time']]
    stopped=bool(safe_samples) and safe_samples[-1]['time']-safe_samples[0]['time']>=1.3
    for name in ('robot1','robot2'):
        poses=[s['robots'].get(name) for s in safe_samples]
        stopped=stopped and all(p is not None for p in poses)
        if poses and all(p is not None for p in poses):
            stopped=stopped and all(math.dist(p[:2],poses[0][:2])<=.03 and abs(math.atan2(math.sin(p[2]-poses[0][2]),math.cos(p[2]-poses[0][2])))<=.05 for p in poses)
    checks={'controller_completed':report.get('status')=='completed','no_static_overlap':overlap==0,
        'no_peer_overlap':peer_overlap==0,'truth_samples':len(trace)>10,
        'all_frozen_targets':{e['target_id'] for e in completions}==expected,
        'unique_rescues':len(completions)==len(expected),
        'independent_zone_dwells':all(t['passed'] for t in checked),
        'safe_mode':bool(safe_events),'safe_mode_stationary':bool(stopped)}
    return {'status':'passed' if all(checks.values()) else 'failed','checks':checks,'targets':checked,
        'overlap_samples':overlap,'peer_overlap_samples':peer_overlap,'development_parameters_only':True}


def rviz_config(directory, fleet=False):
    desc=Path(get_package_share_directory('edgeai_robot_description'))
    view=yaml.safe_load((desc/'rviz/realistic_robot.rviz').read_text());v=view['Visualization Manager']
    v['Global Options']['Fixed Frame']='map'
    for d in v['Displays']:
        if d.get('Class')=='rviz_default_plugins/Map':d['Enabled']=d['Value']=True
        if d.get('Class')=='rviz_default_plugins/RobotModel':d['Enabled']=d['Value']=False
    v['Displays'].append({'Class':'rviz_default_plugins/MarkerArray','Name':'Stage 2 fleet' if fleet else 'Both robots','Enabled':True,'Value':True,
        'Namespaces':{},'Topic':{'Value':'/midterm/robots','Depth':5,'Reliability Policy':'Reliable','Durability Policy':'Volatile','History Policy':'Keep Last'}})
    v['Views']['Current'].update({'Target Frame':'map','Distance':8.5,'Pitch':1.45,'Yaw':0.,'Focal Point':{'X':2.,'Y':-2.,'Z':0.}})
    text=yaml.safe_dump(view)
    for t in ('map','scan','odom','robot_description','camera/image','camera/depth_image'):text=text.replace('/'+t,'/robot1/'+t)
    path=directory/('stage2.rviz' if fleet else 'task2a.rviz');path.write_text(text);return path


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--handover',required=True,type=Path)
    parser.add_argument('--config',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--gui',action=argparse.BooleanOptionalAction,default=True)
    parser.add_argument('--speed',type=float,default=2.)
    args=parser.parse_args()
    bundle=load_handover(args.handover)
    config=yaml.safe_load(args.config.read_text());config['handover']=str(args.handover.resolve())
    root=(args.output or Path('artifacts')/datetime.datetime.now().strftime('task2a_%Y%m%d_%H%M%S')).resolve()
    root.mkdir(parents=True,exist_ok=False);d=root/'part2a';d.mkdir()
    cfg=d/'task2a.yaml';cfg.write_text(yaml.safe_dump(config))
    world=generate_world(root/'arena.sdf',args.speed)
    spawns=config['development_spawn_poses_world']
    (root/'run.json').write_text(json.dumps({'task':'2A','fixture':'midterm development arena; final zone parameters TBD',
        'handover':str(args.handover.resolve()),'handover_sha256':hashlib.sha256((args.handover/'handover.json').read_bytes()).hexdigest(),
        'initialization':'known fixture start poses transformed to Task1 initial map frame; no live truth feedback',
        'speed':args.speed,'gui':args.gui},indent=2))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    session=Session(root,args);monitor=TruthMonitor(d,'part2');result={'status':'failed'};started=time.monotonic()
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        session.launch(d,'simulation',['ros2','launch','edgeai_autonomy','midterm_simulation.launch.py',f'world:={world}','robots:=2',f'spawn_poses:={json.dumps(spawns)}',f'gui:={str(args.gui).lower()}'])
        for name,spawn in zip(('robot1','robot2'),spawns):
            session.launch(d,name+'_navigation',['ros2','launch','edgeai_autonomy','midterm_navigation.launch.py',f'robot_namespace:={name}',
                f'map:={bundle["map_yaml"]}',f'initial_pose_map:={json.dumps(to_map(spawn))}',f'output:={d}',f'config:={cfg}',f'simulation_speed:={args.speed}'])
        mission=session.launch(d,'rescue',['python','-m','edgeai_autonomy.task2a_rescue','--handover',str(args.handover.resolve()),'--config',str(cfg),'--output',str(d)])
        if args.gui:session.launch(d,'rviz',['rviz2','-d',str(rviz_config(d)),'--ros-args','-p','use_sim_time:=true','-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static'])
        while mission.poll() is None:
            monitor.tick()
            if time.monotonic()-started>config['task_timeout_wall_seconds']+180:raise RuntimeError('Runner wall watchdog')
            if monitor.stamp>config['task_timeout_sim_seconds']+180:raise RuntimeError('Runner simulation watchdog')
            if any(c.poll() is not None for c in session.children if c is not mission):raise RuntimeError('Required process exited')
        report=json.loads((d/'task2a_rescue.json').read_text())
        result=evaluate(root,world,monitor.trace,config,report)
    except (Exception,KeyboardInterrupt) as exc:
        result['error']=str(exc) or 'Interrupted';(root/'exception.log').write_text(traceback.format_exc())
    finally:
        result['sim_seconds']=monitor.stamp;result['wall_seconds']=time.monotonic()-started
        session.stop();(d/'ground_truth.json').write_text(json.dumps(monitor.trace));monitor.recorder.snapshot('final')
        monitor.destroy_node();rclpy.shutdown();(root/'result.json').write_text(json.dumps(result,indent=2))
    print(json.dumps(result),flush=True)
    raise SystemExit(0 if result['status']=='passed' else 1)

if __name__=='__main__':main()

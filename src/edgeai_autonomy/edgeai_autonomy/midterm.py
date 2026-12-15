"""Independent midterm demonstrations and a shared wall-clock task budget."""
import argparse
import hashlib
from itertools import combinations
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import time
import datetime
import traceback
import numpy as np
from PIL import Image
import yaml
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Empty, Float64
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy
from gz.transport13 import Node as GzNode
from gz.msgs10.pose_v_pb2 import Pose_V
from ament_index_python.packages import get_package_share_directory
from .midterm_scene import generate_world, TARGETS, SPAWNS, SINGLE_SPAWN
from .geometry import yaw
from .diagnostics import RunRecorder
from .event_log import JsonlTail
from .acceptance import collision_polygons, rectangle, polygon_distance


def prepare_map(world, output):
    """Team-prepared CAD occupancy map, explicitly allowed ONLY in Part 2."""
    polygons=collision_polygons(world);res=.025;origin=[-.2,-.2];size=216
    yy,xx=np.mgrid[:size,:size];x=origin[0]+(xx+.5)*res;y=origin[1]+(yy+.5)*res
    occupied=(x<.05)|(x>4.95)|(y<.05)|(y>4.95)
    for p in polygons:occupied|=(x>=p[:,0].min())&(x<=p[:,0].max())&(y>=p[:,1].min())&(y<=p[:,1].max())
    Image.fromarray(np.where(occupied,0,254).astype(np.uint8)[::-1]).save(output/'prepared.pgm')
    path=output/'prepared.yaml';path.write_text(yaml.safe_dump({'image':'prepared.pgm','resolution':res,'origin':origin+[0.],
        'negate':0,'occupied_thresh':.65,'free_thresh':.25,'mode':'trinary'}))
    return path


def slam_position_errors(trace, trajectory, spawn=SINGLE_SPAWN):
    errors=[];times=np.array([sample['time'] for sample in trace])
    sx,sy,heading=spawn;c,s=math.cos(heading),math.sin(heading)
    for stamp,x,y,_ in trajectory:
        if not len(times):break
        index=int(np.argmin(np.abs(times-stamp)))
        if abs(times[index]-stamp)>.15 or 'robot1' not in trace[index]['robots']:continue
        truth=trace[index]['robots']['robot1']
        errors.append(math.hypot(sx+c*x-s*y-truth[0],sy+s*x+c*y-truth[1]))
    return errors


class TruthMonitor(Node):
    def __init__(self, directory, part, robot_count=2):
        super().__init__('midterm_independent_evaluator');self.stamp=0.;self.poses={};self.trace=[];self.last=-1.
        self.create_subscription(Clock,'/clock',self.clock,qos_profile_sensor_data)
        self.mapping_started=None
        self.mapping_sim_started=None
        self.create_subscription(OccupancyGrid,'/map',self.map_received,QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.robot_names = {f'robot{i+1}' for i in range(robot_count)}
        self.gz=GzNode();self.gz.subscribe(Pose_V,'/world/empty/dynamic_pose/info',self.receive)
        self.recorder=RunRecorder(self,directory,[''] if part=='part1' else sorted(self.robot_names))

    def map_received(self,msg):
        if self.mapping_started is None:
            self.mapping_started=time.monotonic()
            self.mapping_sim_started=self.stamp

    def clock(self,msg):self.stamp=msg.clock.sec+msg.clock.nanosec*1e-9
    def receive(self,msg):
        for p in msg.pose:
            if p.name in self.robot_names:self.poses[p.name]=(p.position.x,p.position.y,yaw(p.orientation))
    def tick(self):
        rclpy.spin_once(self,timeout_sec=.02)
        self.recorder.tick(self.stamp)
        if self.stamp-self.last>=.05 and self.poses:
            self.trace.append({'time':self.stamp,'robots':dict(self.poses)});self.last=self.stamp


def evaluate(directory,world,part,trace,spawn=SINGLE_SPAWN,arena_targets=None):
    obstacles=collision_polygons(world);overlaps=0;minimum=math.inf;robot_overlap=0
    for sample in trace:
        footprints=[rectangle(*p,.44,.34,offset_x=-.005) for p in sample['robots'].values()]
        for footprint in footprints:
            distance=min(polygon_distance(footprint,o) for o in obstacles)
            minimum=min(minimum,distance);overlaps+=distance==0.
        robot_overlap+=sum(polygon_distance(a,b)==0. for a,b in combinations(footprints,2))
    checks={'no_static_overlap':overlaps==0,'no_robot_overlap':robot_overlap==0,'truth_samples':len(trace)>10}
    details={'minimum_clearance_m':minimum if math.isfinite(minimum) else None,'overlap_samples':overlaps,'robot_overlap_samples':robot_overlap}
    if part=='part1':
        mission=json.loads((directory/'mission.json').read_text()) if (directory/'mission.json').exists() else {}
        detections=JsonlTail(directory/'detections.jsonl').poll()
        checks['mapping_completed']=mission.get('status')=='completed'
        if 'cutoff_sim_s' in mission:
            from .task1_evaluation import evaluate_stop
            details['stop'] = evaluate_stop(trace, mission['cutoff_sim_s'])
            checks['stopped_at_cutoff'] = details['stop']['passed']
        # A false loop closure can yield a saved but geometrically wrong map.
        errors=slam_position_errors(trace,mission.get('trajectory_map',[]),spawn)
        details['max_slam_position_error_m']=max(errors) if errors else None
        checks['stable_slam_pose']=len(errors)>10 and max(errors,default=math.inf)<.3

        checks['saved_map']=(directory/'map.yaml').exists()
        if checks['saved_map']:
            metadata=yaml.safe_load((directory/'map.yaml').read_text())
            pixels=np.array(Image.open(directory/metadata['image']))
            details['known_free_area_m2']=float(np.count_nonzero(pixels>=250)*metadata['resolution']**2)
            plot_saved_map(directory,metadata,pixels,mission)
        checks['all_visual_targets' if arena_targets else 'both_visual_targets']=all(
            any(d['id']==marker and len(d['relative_position'])==3 and d['relative_frame']=='camera_optical_frame' for d in detections)
            and (directory/f'marker_{marker}.png').exists() for marker in (arena_targets or TARGETS))
    else:
        mission=json.loads((directory/'rescue.json').read_text()) if (directory/'rescue.json').exists() else {}
        rescue_events=JsonlTail(directory/'rescue_events.jsonl').poll()
        checks['rescue_completed']=mission.get('status')=='completed'
        for marker,indices in [(1,['robot2']),(2,['robot1','robot2'])]:
            target=TARGETS[marker];events=[e for e in rescue_events if e['state']=='rescue_completed' and e['target']==target['name']]
            valid=False;values=[]
            if events:
                e=events[-1];samples=[s for s in trace if e['since']<=s['time']<=e['sim_time']]
                values=[max(math.dist(s['robots'][name][:2],target['center']) if name in s['robots'] else math.inf for name in indices) for s in samples]
                duration=samples[-1]['time']-samples[0]['time'] if len(samples)>1 else 0.
                max_gap=max(np.diff([s['time'] for s in samples]),default=math.inf)
                valid=duration>=9.8 and max_gap<.2 and max(values,default=math.inf)<=target['radius']
                details[target['name']]={'sampled_seconds':duration,'max_distance_m':max(values,default=math.inf),'max_sample_gap_s':float(max_gap)}
            checks[target['name']+'_true_continuous_hold']=valid
    result={'status':'passed' if all(checks.values()) else 'failed','checks':checks,'details':details}
    (directory/'evaluation.json').write_text(json.dumps(result,indent=2))
    plot_trace(directory,world,trace,arena_targets)
    return result


def plot_saved_map(directory, metadata, pixels, mission):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    resolution=metadata['resolution'];x,y,_=metadata['origin']
    height,width=pixels.shape
    fig,ax=plt.subplots(figsize=(8,8))
    ax.imshow(pixels[::-1],origin='lower',cmap='gray',vmin=0,vmax=255,
              extent=[x,x+width*resolution,y,y+height*resolution])
    path=np.asarray(mission.get('trajectory_map',[]))
    if path.size:ax.plot(path[:,1],path[:,2],label='SLAM trajectory')
    targets_path=directory/'targets.json'
    if targets_path.exists():
        for target in json.loads(targets_path.read_text()).get('targets',[]):
            px,py=target['position'][:2]
            ax.plot(px,py,'rx');ax.annotate(f"ID {target['id']}",(px,py))
    ax.set(xlabel='SLAM map x (m)',ylabel='SLAM map y (m)',title='Fresh Part 1 map and camera detections',aspect='equal')
    fig.tight_layout();fig.savefig(directory/'slam_map.png',dpi=150);plt.close(fig)


def plot_trace(directory, world, trace, arena_targets=None):
    """Human-review artifact; truth is used only after navigation finishes."""
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon, Circle, Rectangle
    fig, ax = plt.subplots(figsize=(8, 8))
    polygons = collision_polygons(world)
    for polygon in polygons:
        ax.add_patch(Polygon(polygon, color='#555555'))
    if arena_targets:
        for target in arena_targets.values():
            ax.text(*target['pose'][:2], target['name'])
        low, high = np.vstack(polygons).min(axis=0)-.1, np.vstack(polygons).max(axis=0)+.1
    else:
        ax.add_patch(Rectangle((0, 0), 1.4, 1., facecolor='green', alpha=.12))
        for target in TARGETS.values():
            ax.add_patch(Circle(target['center'], target['radius'], fill=False, linestyle='--'))
            ax.text(*target['center'], target['name'])
        low, high = (-.2,-.2), (5.2,5.2)
    names=sorted({name for sample in trace for name in sample['robots']})
    for name in names:
        points=np.array([sample['robots'][name][:2] for sample in trace if name in sample['robots']])
        if not len(points):continue
        line,=ax.plot(points[:,0], points[:,1], label=name)
        ax.plot(*points[0], 'o', color=line.get_color())
        ax.plot(*points[-1], '*', color=line.get_color(), markersize=12)
    ax.set(xlim=(low[0],high[0]), ylim=(low[1],high[1]), xlabel='World x (m)', ylabel='World y (m)',
           title='Gazebo trajectory (independent evaluation)', aspect='equal')
    ax.grid(alpha=.2)
    if names:ax.legend()
    fig.tight_layout();fig.savefig(directory/'trajectory.png',dpi=150);plt.close(fig)


class Session:
    def __init__(self,root,args):
        self.root,self.args,self.children,self.logs,self.started=root,args,[],[],None
        self.finished=None
        self.sim_elapsed=0.
    def launch(self,directory,name,command):
        f=(directory/f'{name}.log').open('w');self.logs.append(f)
        child=subprocess.Popen(command,stdout=f,stderr=subprocess.STDOUT,start_new_session=True);self.children.append(child);return child
    def stop(self):
        for c in reversed(self.children):
            if c.poll() is not None:continue
            os.killpg(c.pid,signal.SIGINT)
            try:c.wait(timeout=5)
            except subprocess.TimeoutExpired:
                os.killpg(c.pid,signal.SIGTERM)
                try:c.wait(timeout=3)
                except subprocess.TimeoutExpired:os.killpg(c.pid,signal.SIGKILL);c.wait()
        self.children=[]
        for f in self.logs:f.close()
        self.logs=[]
    def run_part(self,part,world,map_file):
        poses = getattr(self.args, 'spawn_poses', None)
        arena_targets = getattr(self.args, 'evaluation_targets', None)
        count = len(poses) if poses else (1 if part=='part1' else 2)
        d=self.root/part;d.mkdir();monitor=TruthMonitor(d,part,count);package=Path(get_package_share_directory('edgeai_autonomy'))
        sim_start=0. if self.started is not None else None
        speed=self.args.speed
        budget=getattr(self.args, "budget", 780.)
        stage1 = getattr(self.args, 'stage1', False)
        if stage1:
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            start_pub = monitor.create_publisher(Float64, '/stage1/start', qos)
            end_pub = monitor.create_publisher(Empty, '/stage1/end', 10)
            # Launch a fresh simulation at t=0. Count all mapping, including startup.
            sim_start = 0.
            start_pub.publish(Float64(data=sim_start))
            (self.root/'timer_start.json').write_text(json.dumps(dict(trigger='simulation_start',
                start_sim_s=sim_start, budget_seconds=budget, part=part)))
        observed_start=None
        observed_end=None
        try:
            simulation = ['ros2','launch','edgeai_autonomy','midterm_simulation.launch.py',
                          f'world:={world}',f'robots:={count}',f'gui:={str(self.args.gui).lower()}']
            if poses:
                simulation += [f'spawn_poses:={json.dumps(poses)}', 'single_mapper:=true']
            self.launch(d,'simulation',simulation)
            if part=='part1':
                self.launch(d,'slam',['ros2','launch','slam_toolbox','online_async_launch.py',f'slam_params_file:={package}/config/midterm_slam.yaml','use_sim_time:=true'])
                cfg=d/'midterm.yaml';cfg.write_text((getattr(self.args, 'config', None) or package/'config/midterm.yaml').read_text())
                if stage1:
                    params=yaml.safe_load(cfg.read_text())
                    params.update(stage1=True, mission_timeout_sim_seconds=budget)
                    if getattr(self.args, 'fleet', False):
                        # Peer envelopes include a margin. Keep the larger spin and guard checks.
                        params.update(bench_peer_starts=self.args.peer_starts, console_telemetry=True,
                                      global_planner_radius_m=.32, exploration_clearance_m=.33)
                        if not arena_targets:
                            # The practice arena's marker catalogue is exhaustive. Do not
                            # assume that for other arenas or for the physical robots.
                            params.update(practice_catalogue=params['normal_marker_ids']+params['cooperative_marker_ids'],
                                          cruise_speed_mps=.17, turn_speed_radps=.55,
                                          nav_stall_sim_seconds=6.)
                    if arena_targets:
                        params.update(normal_marker_ids=[k for k,t in arena_targets.items() if t['type']=='single'],
                                      cooperative_marker_ids=[k for k,t in arena_targets.items() if t['type']=='cooperative'],
                                      required_marker_ids=list(arena_targets),
                                      bench_peer_starts=self.args.peer_starts)
                    cfg.write_text(yaml.safe_dump(params))
                self.launch(d,'navigation',['ros2','launch','edgeai_autonomy','midterm_navigation.launch.py',f'output:={d}',f'simulation_speed:={speed}',f'config:={cfg}'])
                common=['--ros-args','-p',f'config:={cfg}','-p',f'output:={d}']
                self.launch(d,'detector',['ros2','run','edgeai_autonomy','aruco_detector',*common])
                mission=self.launch(d,'mission',['ros2','run','edgeai_autonomy','mission',*common]);eventfile=d/'events.jsonl'
            else:
                for name in ['robot1','robot2']:
                    self.launch(d,f'{name}_navigation',['ros2','launch','edgeai_autonomy','midterm_navigation.launch.py',f'robot_namespace:={name}',f'map:={map_file}',f'output:={d}',f'simulation_speed:={speed}'])
                mission=self.launch(d,'rescue',['ros2','run','edgeai_autonomy','midterm_rescue','--ros-args','-p',f'output:={d}']);eventfile=d/'rescue_events.jsonl'
            if self.args.gui:
                description=Path(get_package_share_directory('edgeai_robot_description'))
                view=yaml.safe_load((description/'rviz/realistic_robot.rviz').read_text())
                view['Visualization Manager']['Global Options']['Fixed Frame']='map'
                for display in view['Visualization Manager']['Displays']:
                    if display.get('Class')=='rviz_default_plugins/Map':display['Enabled']=display['Value']=True
                    if display.get('Class')=='rviz_default_plugins/RobotModel':
                        display['Description Topic']['Value']='/robot_description'
                        display['Description Topic']['Durability Policy']='Transient Local'
                        if part=='part2':display['Enabled']=display['Value']=False
                if part=='part2':
                    view['Visualization Manager']['Displays'].append({
                        'Class':'rviz_default_plugins/MarkerArray','Name':'Both robots (AMCL)',
                        'Enabled':True,'Value':True,'Namespaces':{},
                        'Topic':{'Value':'/midterm/robots','Depth':5,'Reliability Policy':'Reliable',
                                 'Durability Policy':'Volatile','History Policy':'Keep Last'}})
                    current=view['Visualization Manager']['Views']['Current']
                    current.update({'Target Frame':'map','Distance':8.5,'Pitch':1.45,'Yaw':0.,
                                    'Focal Point':{'X':2.5,'Y':2.5,'Z':0.}})
                text=yaml.safe_dump(view)
                if part=='part2':
                    for topic in ('map','scan','odom','robot_description','camera/image','camera/depth_image'):text=text.replace('/'+topic,'/robot1/'+topic)
                rviz=d/'midterm.rviz';rviz.write_text(text)
                args=['rviz2','-d',str(rviz),'--ros-args','-p','use_sim_time:=true']
                if part=='part2':args+=['-r','/tf:=/robot1/tf','-r','/tf_static:=/robot1/tf_static']
                self.launch(d,'rviz',args)
            startup=time.monotonic()
            event_reader=JsonlTail(eventfile)
            last_progress, previous, closing = startup, 0., None
            while mission.poll() is None:
                monitor.tick();now=time.monotonic()
                new_events=event_reader.poll()
                observed_end=now
                if observed_start is None and monitor.stamp>0:
                    observed_start=(now,monitor.stamp)
                # Count even stationary initial mapping: no pre-timer map data.
                if stage1:
                    if monitor.stamp > previous:
                        last_progress, previous = now, monitor.stamp
                    if closing is None and (monitor.stamp >= budget or getattr(self.args, 'end_requested', False)
                                            or now-last_progress > 90.):
                        closing = now
                        if monitor.stamp < budget:
                            end_pub.publish(Empty())
                    if closing is not None and now-closing > 20.:
                        raise RuntimeError('Stage 1 stop/export watchdog expired')
                if not stage1 and self.started is None and part=='part1' and monitor.mapping_started is not None:
                    self.started=monitor.mapping_started
                    sim_start=monitor.mapping_sim_started
                    (self.root/'timer_start.json').write_text(json.dumps({'wall_monotonic':self.started,'part':part,'trigger':'first_live_map','budget_seconds':budget}))
                if self.started is None and part=='part2':
                    if any(e.get('state') in ('exploring','ready') for e in new_events):
                        self.started=now;(self.root/'timer_start.json').write_text(json.dumps({'wall_monotonic':now,'part':part,'budget_seconds':budget}))
                        sim_start=monitor.stamp
                if self.started is not None and now-self.started>budget:raise RuntimeError(f'Shared {budget:g}-second task budget exceeded')
                if not stage1 and speed>1. and sim_start is not None and self.sim_elapsed+monitor.stamp-sim_start>budget:
                    raise RuntimeError(f'Shared {budget:g}-simulation-second debug budget exceeded')
                if now-startup>150 and not eventfile.exists():raise RuntimeError('Startup failed before task timer')
                for event in new_events:
                    if stage1:
                        if event.get('state') in ('exploring','target_confirmed','partial','completed','failed'):
                            print(part,event['state'],event['sim_time'],flush=True)
                    elif event.get('state')!='hold_sample':print(part,json.dumps(event),flush=True)
                if any(c.poll() is not None for c in self.children if c is not mission):
                    if not stage1:
                        raise RuntimeError('Required process exited')
                    if closing is None:
                        closing = now
                        end_pub.publish(Empty())
                    self.args.process_failed = True
            if part=='part2' or self.args.part=='part1':
                self.finished=time.monotonic()
                if self.started is not None and self.finished-self.started>budget:
                    raise RuntimeError(f'Shared {budget:g}-second task budget exceeded')
            if not stage1 and speed>1. and sim_start is not None and self.sim_elapsed+monitor.stamp-sim_start>budget:
                raise RuntimeError(f'Shared {budget:g}-simulation-second debug budget exceeded')
            result=evaluate(d,world,part,monitor.trace,poses[0] if poses else SINGLE_SPAWN,arena_targets)
            if not stage1:
                print(json.dumps(result),flush=True)
            return result
        finally:
            if stage1 and (d/'mission.json').exists():
                self.sim_elapsed = json.loads((d/'mission.json').read_text()).get('stage_elapsed_s', 0.)
            elif sim_start is not None:
                self.sim_elapsed+=max(0.,monitor.stamp-sim_start)
            observed_wall=observed_end-observed_start[0] if observed_start and observed_end else 0.
            (d/'timing.json').write_text(json.dumps({
                'requested_speed':speed,'timing_mode':'accelerated_debug' if speed>1. else 'wall_clock',
                'observed_real_time_factor':(monitor.stamp-observed_start[1])/observed_wall if observed_wall>0 else None,
                'task_sim_seconds_this_part':self.sim_elapsed if stage1 else (
                    max(0.,monitor.stamp-sim_start) if sim_start is not None else None),
                'monitor_end_sim_s':monitor.stamp,
            },indent=2))
            self.stop();(d/'ground_truth.json').write_text(json.dumps(monitor.trace))
            monitor.recorder.snapshot('final')
            monitor.destroy_node()


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--part',choices=['part1','part2','all'],default='all');parser.add_argument('--gui',action=argparse.BooleanOptionalAction,default=True);parser.add_argument('--map',type=Path)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--speed',type=float,default=2.,help='Requested simulation multiplier, 1–4 (default: 2); >1 is debug timing only')
    args=parser.parse_args()
    if not math.isfinite(args.speed) or not 1.<=args.speed<=4.:parser.error('--speed must be between 1 and 4')
    root=(args.output or Path('artifacts')/datetime.datetime.now().strftime('midterm_%Y%m%d_%H%M%S')).resolve();root.mkdir(parents=True,exist_ok=False)
    world=generate_world(root/'midterm.sdf',args.speed)
    map_file=args.map.resolve() if args.map else prepare_map(world,root)
    if not map_file.exists():parser.error('Prepared Part 2 map does not exist')
    # All map preparation and application startup precede the initial task timer.
    (root/'run.json').write_text(json.dumps({'part':args.part,'targets':TARGETS,'spawns':SPAWNS,'part1_spawn':SINGLE_SPAWN,'map_source':'user' if args.map else 'team-authored arena geometry',
        'map_for_part2_only':True,'requested_speed':args.speed,
        'timing_mode':'accelerated_debug' if args.speed>1. else 'wall_clock',
        'git_commit':subprocess.check_output(['git','rev-parse','HEAD'],text=True).strip(),
        'source_sha256':{str(p):hashlib.sha256(p.read_bytes()).hexdigest()
                         for p in Path('src/edgeai_autonomy').rglob('*')
                         if p.is_file() and p.suffix in ('.py','.yaml','.xml')}},indent=2))
    rclpy.init(signal_handler_options=rclpy.signals.SignalHandlerOptions.NO);session=Session(root,args);result={'status':'failed','parts':{}}
    for sig in (signal.SIGINT,signal.SIGTERM):
        signal.signal(sig,lambda *_: (_ for _ in ()).throw(KeyboardInterrupt()))
    try:
        for part in (['part1','part2'] if args.part=='all' else [args.part]):
            result['parts'][part]=session.run_part(part,world,map_file)
            if result['parts'][part]['status']!='passed':raise RuntimeError(part+' failed independent acceptance')
        result['status']='passed'
    except (Exception,KeyboardInterrupt) as exc:
        result['error']=str(exc) or 'Interrupted'
        (root/'exception.log').write_text(traceback.format_exc())
    finally:
        session.stop();now=time.monotonic()
        result['task_wall_seconds']=(session.finished or now)-session.started if session.started else None
        result['verification_wall_seconds']=now-session.finished if session.finished else None
        result['task_sim_seconds']=session.sim_elapsed
        result['requested_speed']=args.speed
        result['formal_timing_eligible']=args.speed==1.
        (root/'result.json').write_text(json.dumps(result,indent=2))
        if rclpy.ok():rclpy.shutdown()
    print('Results:',root,json.dumps(result),flush=True);raise SystemExit(0 if result['status']=='passed' else 1)

"""Real coordinator/BT and ROS events; isolated domain, fake non-motion workers."""
import json
import os
import signal
from pathlib import Path
import subprocess
import tempfile
import time
import unittest
import sys
import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, OccupancyGrid
from std_msgs.msg import Empty, Int32, String
from std_srvs.srv import Trigger
from rclpy.qos import QoSProfile, DurabilityPolicy
from tf2_ros import StaticTransformBroadcaster

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_mission/scripts'))
sys.path.insert(0,str(ROOT/'src/edgeai_mission'))
from prepare_mission import load_task2b_plan
from edgeai_runtime.mission_fleet import fleet_layout

COMPETITION_TARGETS=[dict(id=i,type='single') for i in (1,2,3)] + [dict(id=10,type='cooperative')]
WORKER='''import argparse,json,time,signal,subprocess
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--step');p.add_argument('--config');a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory'])
with (d/'calls.jsonl').open('a') as f:f.write(json.dumps(a.step)+'\\n')
signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
okay=a.step!=c.get('fail_step')
try:
 if a.step=='single_rescue' and c.get('owned_navigation'):
  owned=subprocess.Popen(['python3','-c','import time;time.sleep(60)'],start_new_session=True)
  (d/'mission-owned-navigation.json').write_text(json.dumps(dict(pid=owned.pid,start_ticks=Path('/proc/'+str(owned.pid)+'/stat').read_text().split()[21])))
 if a.step==c.get('block_step'):
  while True:time.sleep(.02)
except KeyboardInterrupt:okay=False
if a.step!=c.get('omit_result'):
 (d/('stage-'+a.step+'-result.json')).write_text(json.dumps(dict(success=okay,reason='fake failure' if not okay else '')))
raise SystemExit(0 if okay or c.get('false_zero_exit') else 1)
'''

# The real C++ task Action server and XML run against these non-motion units.
UNITS='''import argparse,json,time,signal,subprocess
from pathlib import Path
import rclpy
from std_srvs.srv import Trigger
p=argparse.ArgumentParser();p.add_argument('--task');p.add_argument('--config');p.add_argument('--target-ids',type=int,nargs='+',default=[]);a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory']);okay=False;first=True;counts={}
attempt=0
if c.get('scenario') in ('task2a_dwell_timeout','task2b_dwell_timeout') and (a.task=='cooperative_rescue' or (a.task=='fleet_rescue' and 'instruction_options' in c and a.target_ids==[10])):
 attempts=d/'cooperative_rescue-attempts'
 attempt=int(attempts.read_text())+1 if attempts.exists() else 1
 attempts.write_text(str(attempt))
rclpy.init();node=rclpy.create_node(a.task+'_fake_units')
signal.signal(signal.SIGTERM,lambda *_:(_ for _ in ()).throw(KeyboardInterrupt()))
def handle(op,response):
 global first,okay
 with (d/'unit-calls.jsonl').open('a') as f:f.write(json.dumps(dict(task=a.task,unit=op))+'\\n')
 if first:
  first=False
  with (d/'calls.jsonl').open('a') as f:f.write(json.dumps(a.task)+'\\n')
  if a.task=='single_rescue' and c.get('owned_navigation'):
   owned=subprocess.Popen(['python3','-c','import time;time.sleep(60)'],start_new_session=True)
   (d/'mission-owned-navigation.json').write_text(json.dumps(dict(pid=owned.pid,start_ticks=Path('/proc/'+str(owned.pid)+'/stat').read_text().split()[21])))
  if a.task==c.get('block_step'):
   while True:time.sleep(.02)
 success=a.task!=c.get('fail_step')
 counts[op]=counts.get(op,0)+1
 data=dict(complete=True,needs_correction=False,category='failure',reason='fake failure')
 scenario=c.get('scenario')
 if scenario in ('task2b_interrupt','task2b_forget_completed') and a.task=='fleet_rescue' and 'instruction_options' in c:
  update=d/'task2b-live-update.json'
  if update.exists():
   change=json.loads(update.read_text());a.target_ids=[t['target_id'] for t in change['tasks']]
   (d/'live-worker-pid').write_text(str(__import__('os').getpid()))
 if a.task=='explore' and op=='check_complete' and scenario=='explore_incomplete':data['complete']=False
 if scenario in ('task2b_interrupt','task2b_forget_completed') and a.task=='fleet_rescue' and 'instruction_options' in c and a.target_ids==[1] and op=='check_complete':
  data['complete']=False
  if scenario=='task2b_forget_completed':
   temporary=d/'rescue-fleet-status.tmp'
   temporary.write_text(json.dumps(dict(session_id=d.name,instruction_revision=1,completed_target_ids=[1])))
   temporary.replace(d/'rescue-fleet-status.json')
 if a.task=='single_rescue' and op=='check_complete' and scenario=='localization_runtime_died':data['complete']=False
 if a.task=='find_targets' and op=='poll' and (scenario or '').startswith('search_'):
  success=False
  data.update(category='fatal' if scenario=='search_fault' else 'search_budget_exhausted',reason='missing target')
 if scenario in ('retry','exhausted','updated') and op=='poll_navigation':
  success=counts[op]>({'retry':1,'exhausted':100,'updated':2}[scenario])
  if scenario=='updated':data['category']='target_updated'
 if scenario in ('retry','exhausted','updated') and op=='inside_rescue_region':
  success=False
  if scenario=='updated':data['category']='target_updated'
 if scenario=='correction' and op=='check_rescue' and counts[op]==1:data.update(complete=False,needs_correction=True)
 if scenario in ('activation_retry','activation_exhausted') and a.task=='cooperative_rescue' and op=='wait_navigation_ready':
  success=counts[op]>({'activation_retry':1,'activation_exhausted':100}[scenario])
 if op=='advance_rescues' and ((a.task=='cooperative_rescue' and scenario=='task2a_dwell_timeout' and attempt==1) or
                              (a.task=='fleet_rescue' and scenario=='task2b_dwell_timeout' and 'instruction_options' in c and a.target_ids==[10] and attempt<=2)):
  success=False
  data.update(category='dwell_timeout',reason='robot2 outside rescue region')
 if op in ('record_success','record_search_result') and success:okay=True
 response.success=success
 if a.task==c.get('fail_step'):data['category']='fatal'
 response.message=json.dumps(dict(success=success,**data))
 return response
import xml.etree.ElementTree as ET
ops=sorted({unit.get('operation') for unit in ET.parse(c['task_trees'][a.task]).iter('TaskUnit')})
services=[node.create_service(Trigger,'/mission/tasks/'+a.task+'/units/'+op,lambda req,res,op=op:handle(op,res)) for op in ops]
def ready(_,response):
 response.success=True;return response
services.append(node.create_service(Trigger,'/mission/tasks/'+a.task+'/ready',ready))
try:
 while rclpy.ok():rclpy.spin_once(node,timeout_sec=.02)
except (KeyboardInterrupt,rclpy.executors.ExternalShutdownException):pass
finally:
 result=dict(success=okay,cleanup_ok=True)
 if a.task in ('single_rescue','cooperative_rescue','fleet_rescue') and okay:
  result['completed_target_ids']=[] if a.task=='single_rescue' and c.get('scenario')=='rescue_incomplete' else a.target_ids
  if c.get('scenario') in ('task2b_partial','task2b_recovers') and a.target_ids==[4,1,3,2]:result['completed_target_ids']=[4,1]
  if c.get('scenario')=='task2b_partial' and a.target_ids==[3,2]:result['completed_target_ids']=[]
 if a.task=='find_targets' and okay:
  missing_type={'search_normal_only':'cooperative','search_single_robot_partial':'single',
                'search_cooperative_only':'single'}.get(c.get('scenario'))
  missing=[t for t in c['required_targets']
           if c.get('scenario')=='search_no_targets' or
           (t['type']==missing_type and (c.get('scenario')!='search_single_robot_partial' or t['id']==3))]
  result['task_result']=dict(missing=missing)
 (d/('task-'+a.task+'-worker-result.json')).write_text(json.dumps(result))
 node.destroy_node()
 if rclpy.ok():rclpy.shutdown()
raise SystemExit(0 if okay or c.get('false_zero_exit') else 1)
'''


LOCALIZATION='''import argparse,json,time,signal
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--config');a=p.parse_args()
c=json.loads(Path(a.config).read_text());d=Path(c['directory'])
with (d/'calls.jsonl').open('a') as f:f.write(json.dumps('localization')+'\\n')
scenario=c.get('scenario');count=d/'localization-attempts'
n=int(count.read_text())+1 if count.exists() else 1;count.write_text(str(n))
state=d/'localization-state.json'
def publish(**data):
 tmp=state.with_suffix('.tmp');tmp.write_text(json.dumps(data));tmp.replace(state)
if scenario=='localization_start_failed' or scenario=='localization_start_retry' and n==1:
 publish(ready=False,phase='FAILED',reason='test AMCL startup failure');raise SystemExit(1)
publish(ready=False,phase='STARTING')
if scenario=='localization_state_unreadable':
 state.write_text('{')
 # Repeat distinct parse errors until observed: feedback sent before action
 # acceptance can arrive before the coordinator has registered its goal.
 deadline=time.monotonic()+4.
 events=d/'mission-events.jsonl'
 fault=0
 while time.monotonic()<deadline:
  if events.exists() and 'LOCALIZATION_STATE_RETRY' in events.read_text():break
  tmp=state.with_suffix('.tmp');tmp.write_text('{' if fault%2 else '!');tmp.replace(state)
  fault+=1;time.sleep(.1)
else:time.sleep(.4)
publish(ready=True,phase='READY')
signal.signal(signal.SIGTERM,lambda *_:exit(0))
while True:
 if scenario=='localization_runtime_died' and (d/'unit-calls.jsonl').exists() and 'single_rescue' in (d/'unit-calls.jsonl').read_text():raise SystemExit(1)
 time.sleep(.02)
'''


class MissionROS(unittest.TestCase):
    def test_manual_stage_selection_reuses_registered_tree_and_checks_prerequisites(self):
        rclpy.init()
        peer=rclpy.create_node('manual_stage_test_peer')
        process=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                directory=Path(temporary)
                # A selected stage must recreate this tree, rather than a second
                # hardcoded workflow with different readiness/recovery checks.
                tree=directory/'tree.xml'
                tree.write_text('<root BTCPP_format="4" main_tree_to_execute="Main">'
                    '<BehaviorTree ID="Main"><Sequence>'
                    '<MissionStageEnabled stage="target_search"/>'
                    '<AlwaysFailure/></Sequence></BehaviorTree></root>')
                config=directory/'config.json'
                config.write_text(json.dumps(dict(directory=str(directory),
                    use_sim_time=False,remote_execution=True,cooperative=False,rescue_enabled=False,
                    tree=str(tree),continue_on_task_failure=True,required_targets=[],
                    stage_management=dict(status_timeout_s=60.),execution_timeout_s=60.,
                    fleet=dict(localization_robots=['scout','helper','reserve']))))
                (directory/'coordinator-checkpoint.json').write_text(json.dumps(dict(
                    session=directory.name,stage='rescue',localization_ready=False,
                    missing_targets=[],rescue_results=[dict(target_id=7,success=True)])))
                executable=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/mission_coordinator'
                with (directory/'coordinator.log').open('w') as log:
                    process=subprocess.Popen([str(executable),'--ros-args','-p',
                        'config:='+str(config),'-p','operator_start:=true'],stdout=log,stderr=log)
                    def call(name):
                        client=peer.create_client(Trigger,name)
                        try:
                            self.assertTrue(client.wait_for_service(timeout_sec=8.))
                            future=client.call_async(Trigger.Request())
                            rclpy.spin_until_future_complete(peer,future,timeout_sec=8.)
                            self.assertTrue(future.done())
                            return future.result()
                        finally:
                            peer.destroy_client(client)
                    status=json.loads(call('/mission/control/status').message)
                    self.assertEqual(status['session'],directory.name)
                    self.assertEqual(status['stage'],'rescue')
                    self.assertEqual(status['phase'],'WAITING_FOR_OPERATOR_STAGE')
                    saved=json.loads((directory/'coordinator-checkpoint.json').read_text())
                    self.assertEqual(saved['missing_targets'],[])
                    self.assertEqual(saved['rescue_results'],[dict(target_id=7,success=True)])
                    denied=call('/mission/start_stage/task2b')
                    self.assertFalse(denied.success)
                    self.assertIn('map',denied.message)
                    accepted=call('/mission/start_stage/mapping')
                    self.assertTrue(accepted.success,accepted.message)
                    deadline=time.monotonic()+8.
                    while time.monotonic()<deadline:
                        status=json.loads(call('/mission/control/status').message)
                        if status['stage']=='mapping' and not status['switching']:break
                        time.sleep(.05)
                    self.assertEqual(status['stage'],'mapping')
                    self.assertEqual(status['error'],'')
                    events=[json.loads(line) for line in
                        (directory/'mission-events.jsonl').read_text().splitlines()]
                    self.assertTrue(any(e['phase']=='STAGE_STARTED' for e in events))
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=8.)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            peer.destroy_node()
            rclpy.shutdown()

    def exercise(self, *, cooperative=False, rescue=True, joint=False, localization=False, ready_delay=0., fail=None, block=None, timeout=5., complete=True, dead_process=False, omit_result=None, false_zero_exit=False, owned_navigation=False, scenario=None, kill_task_server=False, known_cells=100, grow_map=False, publish_map=True, task2b_plan=None, remote_execution=False, fleet_config=None):
        rclpy.init();peer=rclpy.create_node('mission_test_peer')
        publisher=peer.create_publisher(Empty,'/exploration_complete',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        maps=peer.create_publisher(OccupancyGrid,'/map',QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        monitor=peer.create_publisher(Int32,'/explore/available_frontiers',1)
        fleet=fleet_config or fleet_layout(cooperative,(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (cooperative) else dict(robot1=[0.,0.,0.])),(list(dict(robot1=[0.,0.,0.],robot2=[0.0, -0.6, 0.0]) if (joint) or (cooperative) else dict(robot1=[0.,0.,0.]))[:2 if joint else 1]))
        odometry={robot:peer.create_publisher(Odometry,f'/{robot}/odom',10)
                  for robot in fleet['localization_robots']}
        broadcaster=StaticTransformBroadcaster(peer)
        transforms=[]
        for robot in fleet['mapping_robots']:
            tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id=f'{robot}/odom'
            tf.transform.rotation.w=1.
            transforms.append(tf)
        broadcaster.sendTransform(transforms)
        # The stop endpoint confirms that mission cancellation reaches robot authority.
        stops=[]
        def stop(_,response):stops.append(True);response.success=True;return response
        services=[peer.create_service(Trigger,f'/{robot}/navigation_authority/stop',stop)
                  for robot in fleet['localization_robots']]
        process=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary);worker=d/'worker.py';worker.write_text(WORKER)
                units=d/'units.py';units.write_text(UNITS)
                c=dict(directory=str(d),project_root=str(ROOT),cooperative=cooperative,rescue_enabled=rescue,use_sim_time=False,
                    remote_execution=remote_execution,
                    joint_mapping=joint,initial_pose_seed=not joint,
                    backend='frontier',initial_relative_pose=[0.,-.6,0.],
                    required_targets=[dict(id=1,type='single')]+([dict(id=2,type='cooperative')] if cooperative else []),
                    worker_script=str(worker),tree=str(ROOT/'src/edgeai_mission/config/integrated.xml'),
                    unit_worker_script=str(units),task_trees={t:str(ROOT/'src/edgeai_mission/config/tasks'/('fleet_rescue.xml' if t in ('single_rescue','cooperative_rescue') else f'{t}.xml')) for t in ('explore','find_targets','single_rescue','cooperative_rescue','fleet_rescue')},
                    task_timeout_s=dict(explore=timeout),
                    exploration_timeout_s=timeout,execution_timeout_s=25.,fail_step=fail,
                    block_step=block or ('supplement_mapping' if scenario in ('frontier_during_supplement','monitor_missing') else None),
                    mapping=dict(min_known_area_m2=18.,supplement_attempts=3,reposition_timeout_s=60.),
                    omit_result=omit_result,false_zero_exit=false_zero_exit,owned_navigation=owned_navigation,scenario=scenario)
                if scenario in ('mixed_rescue','mixed_task2b'):
                    c['fleet_rescue']=True
                c['fleet']=fleet
                if scenario in ('task2b_interrupt','task2b_forget_completed'):
                    c.update(fleet_rescue=True,task2b_interactive=True,execution_timeout_s=65.,
                             required_targets=COMPETITION_TARGETS)
                    c['task_timeout_s'].update(single_rescue=30.,cooperative_rescue=30.,fleet_rescue=30.)
                    # Test only live Task 2B updates; mapping/lifecycle launch is outside this contract.
                    tree=d/'task2b.xml'
                    tree.write_text('<root BTCPP_format="4"><BehaviorTree ID="Main"><Task2BPlan>'
                        '<ExecuteTask stage="2B" task="{b_action}" target_ids="{b_targets}" '
                        'request_id="{b_request}" task_options="{b_options}" outcome="{b_outcome}"/>'
                        '</Task2BPlan></BehaviorTree></root>')
                    c['tree']=str(tree)
                if scenario=='mixed_task2b':
                    c['task2b_plan']=[
                        dict(id='single',target_id=1,kind='single',requires_success=[]),
                        dict(id='joint',target_id=2,kind='cooperative',requires_success=['single'])]
                if scenario=='two_cooperative_targets':
                    c['required_targets'].append(dict(id=11,type='cooperative'))
                if scenario=='search_single_robot_partial':
                    c['required_targets'].append(dict(id=3,type='single'))
                if scenario in ('task2b_full','task2b_partial','task2b_recovers'):
                    c['execution_timeout_s']=45.
                    c['required_targets'] += [dict(id=i,type='single') for i in (3,4)]
                    c['task2b_plan']=[dict(id=name,target_id=target,
                        kind='cooperative' if target==2 else 'single',requires_success=deps)
                        for name,target,deps in [('first',4,[]),('left',1,['first']),
                                                ('right',3,['first']),('joint',2,['left','right'])]]
                if task2b_plan is not None:
                    c['execution_timeout_s']=45.
                    c['required_targets']=COMPETITION_TARGETS
                    c['task2b_plan']=load_task2b_plan(task2b_plan,COMPETITION_TARGETS)
                if scenario in ('task2b_interactive','task2b_dwell_timeout'):
                    c.update(execution_timeout_s=45.,required_targets=COMPETITION_TARGETS,task2b_interactive=True)
                    c['task_timeout_s'].update(single_rescue=15.,cooperative_rescue=15.)
                if scenario in ('task2a_dwell_timeout','task2b_dwell_timeout'):
                    c.update(continue_on_task_failure=True,task_retry_delay_s=.1,task_attempts=dict(cooperative_rescue=1))
                    c['task_timeout_s'].update(single_rescue=30.,cooperative_rescue=30.)
                if scenario=='missing_mapping_reference':c['initial_pose_seed']=False
                if c.get('task2b_plan') or c.get('task2b_interactive'):c['fleet_rescue']=True
                config=d/'config.json';config.write_text(json.dumps(c))
                if localization:
                    localization_worker=d/'localization.py';localization_worker.write_text(LOCALIZATION)
                    c.update(post_mapping_localization=True,localization_worker_script=str(localization_worker),
                             localization=dict(startup_attempts=2,startup_timeout_s=5.))
                    config.write_text(json.dumps(c))
                if not ready_delay:(d/'ready').touch()
                identity=Path('/proc/self/stat').read_text().split()[21]
                (d/'mission-processes.json').write_text(json.dumps(dict(test_peer=dict(
                    pid=99999999 if dead_process else os.getpid(),start_ticks=identity))))
                log=(d/'coordinator.log').open('w+')
                executable=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/mission_coordinator'
                stage_manager=subprocess.Popen(['python3',str(ROOT/'src/edgeai_mission/scripts/stage_manager.py'),
                    '--config',str(config),'--ros-args','-p','use_sim_time:=false'],stdout=log,stderr=log)
                process=subprocess.Popen([str(executable),'--ros-args','-p','use_sim_time:=false','-p','config:='+str(config)],stdout=log,stderr=log)
                began=time.monotonic();deadline=began+max(35.,c['execution_timeout_s']+10.);cancel_sent=None
                while process.poll() is None and time.monotonic()<deadline:
                    rclpy.spin_once(peer,timeout_sec=.02)
                    odom=Odometry();odom.header.stamp=peer.get_clock().now().to_msg();odom.pose.pose.orientation.w=1.
                    for publisher_odom in odometry.values():publisher_odom.publish(odom)
                    events=(d/'mission-events.jsonl').read_text() if (d/'mission-events.jsonl').exists() else ''
                    called=(d/'calls.jsonl').read_text() if (d/'calls.jsonl').exists() else ''
                    if scenario in ('task2b_interrupt','task2b_forget_completed'):
                        for number,target in ((1,1),(2,3)):
                            folder=d/f'task2b-round-{number}'
                            if number==2 and '"state":"running"' not in events:continue
                            if number==2 and scenario=='task2b_forget_completed':
                                if '"state":"succeeded"' not in events:continue
                                active=json.loads((d/'task2b-active-plan.json').read_text())
                                if not folder.exists():
                                    self.assertEqual(active['tasks'],[])
                                    self.assertEqual(active['states'],{})
                            if number==2:folder.mkdir(exist_ok=True)
                            if folder.exists() and not (folder/'task2b-submitted.json').exists():
                                (folder/'task2b-update.json').write_text(json.dumps(dict(mode='replace',changed_target_ids=[target])))
                                temporary_plan=folder/'submit.tmp'
                                temporary_plan.write_text(json.dumps([dict(id=f'target_{target}',target_id=target,
                                    kind='single',operation='rescue',robots=['robot2'],requires_success=[])]))
                                temporary_plan.replace(folder/'task2b-submitted.json')
                        if (d/'task2b-round-3').exists():(d/'task2b-round-3/finish').touch()
                    if scenario in ('task2b_interactive','task2b_dwell_timeout'):
                        first_target=10 if scenario=='task2b_dwell_timeout' else 2
                        for round_number,target_id in ((1,first_target),(2,3)):
                            round_dir=d/f'task2b-round-{round_number}'
                            if round_dir.is_dir() and not (round_dir/'task2b-submitted.json').exists():
                                if round_number==1:self.assertNotIn('"stage":"2B"',events)
                                else:self.assertTrue((d/'task2b-round-1/result.json').is_file())
                                pending=round_dir/'submit.tmp'
                                pending.write_text(json.dumps([dict(id='rescue',target_id=target_id,
                                    kind='cooperative' if target_id==10 else 'single',requires_success=[])]))
                                pending.replace(round_dir/'task2b-submitted.json')
                        last=d/'task2b-round-3'
                        if last.is_dir() and not (last/'finish').exists():
                            self.assertTrue((d/'task2b-round-2/result.json').is_file())
                            (last/'finish').touch()
                    if ready_delay and not (d/'ready').exists():
                        self.assertNotIn('explore',called,'Task dispatched before startup readiness')
                        if 'WAITING_MAPPING_READY' in events and time.monotonic()-began>=ready_delay:
                            (d/'ready').touch()
                    if scenario!='monitor_missing':
                        monitor.publish(Int32(data=1 if scenario=='frontier_during_supplement' and 'supplement_mapping' in called else 0))
                    if publish_map:
                        count=100 if grow_map and 'step":"supplement_mapping"' in events else known_cells
                        grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=10
                        grid.info.resolution=.5;grid.info.origin.orientation.w=1.
                        grid.data=([0,100,50]*34)[:count]+[-1]*(100-count)
                        maps.publish(grid)
                    if complete and 'EXPLORING' in events and (not cooperative or not c.get('initial_pose_seed',True) or (d/'mission-reference.json').exists()):publisher.publish(Empty())
                    if block and (d/'calls.jsonl').exists() and block in (d/'calls.jsonl').read_text() and cancel_sent is None:
                        if kill_task_server:
                            record=json.loads((d/f'task-{block}-worker-process.json').read_text())
                            server_pid=int(Path('/proc',str(record['pid']),'stat').read_text().split()[3])
                            os.kill(server_pid,signal.SIGKILL);cancel_sent=True
                            continue
                        client=peer.create_client(Trigger,'/mission/stop')
                        if client.service_is_ready():cancel_sent=client.call_async(Trigger.Request())
                if process.poll() is None:
                    process.terminate();process.wait(timeout=20.)
                    log.seek(0);self.fail('Coordinator timeout: '+log.read())
                stage_manager.terminate();stage_manager.wait(timeout=40.)
                log.seek(0);output=log.read();log.close()
                self.assertTrue((d/'mission-result.json').exists(),output)
                result=json.loads((d/'mission-result.json').read_text())
                calls=[json.loads(line) for line in (d/'calls.jsonl').read_text().splitlines()] if (d/'calls.jsonl').exists() else []
                events=[json.loads(line) for line in (d/'mission-events.jsonl').read_text().splitlines()]
                if (d/'unit-calls.jsonl').exists():
                    events.extend(dict(phase='UNIT_CALL',**json.loads(line)) for line in (d/'unit-calls.jsonl').read_text().splitlines())
                self.assertTrue(stops,'No authority stop at mission end')
                if block:self.assertIsNotNone(cancel_sent)
                if cooperative and c.get('initial_pose_seed',True) and scenario!='task2b_interrupt':self.assertTrue((d/'mission-reference.json').exists())
                # Compass reference exists even when no synthetic robot TF is seeded.
                if not c.get('initial_pose_seed',True) and publish_map:
                    self.assertTrue((d/'mission-reference.json').exists())
                references=[e for e in events if e['phase']=='INITIAL_REFERENCE']
                if references:
                    reference=json.loads((d/'mission-reference.json').read_text())
                    self.assertEqual(len(references),1)
                    self.assertEqual(set(reference['initial_odoms']),set(fleet['localization_robots']))
                    self.assertEqual(references[0]['primary_start_map'],reference['mapping_start_pose'])
                    self.assertEqual(references[0]['arena_in_map'],reference['arena_in_map'])
                if owned_navigation:
                    pid=json.loads((d/'mission-owned-navigation.json').read_text())['pid']
                    path=Path('/proc')/str(pid)/'stat'
                    alive=path.exists() and path.read_text().split()[2]!='Z'
                    if alive:os.killpg(pid,9)  # Clean even when the assertion exposes a regression.
                    self.assertFalse(alive,'Owned navigation launch survived mission cancellation')
                return result,calls,events
        finally:
            if process and process.poll() is None:process.kill();process.wait()
            if 'stage_manager' in locals() and stage_manager.poll() is None:
                stage_manager.terminate();stage_manager.wait(timeout=40.)
            peer.destroy_node();rclpy.shutdown()


    def test_task2b_live_update_retains_round_history(self):
        result,_,events=self.exercise(cooperative=True,localization=True,scenario='task2b_interrupt')
        self.assertTrue(result['success'],result)
        outcomes=result['task2b_results']
        self.assertEqual([(r['round'],r['state']) for r in outcomes],[(1,'canceled'),(2,'succeeded')])
        self.assertTrue(any(e['phase']=='TASK2B_PLAN_UPDATED' and e['live'] for e in events))
        self.assertTrue(any(e['phase']=='TASK2B_ROUND_FINISHED' and e['round']==1 for e in events))

    def test_task2b_completed_work_leaves_active_plan_before_next_instruction(self):
        result,_,events=self.exercise(cooperative=True,localization=True,scenario='task2b_forget_completed')
        self.assertTrue(result['success'],result)
        self.assertEqual([(r['target_id'],r['state']) for r in result['task2b_results']],
                         [(1,'succeeded'),(3,'succeeded')])
        dispatched=[e['target_ids'] for e in events if e['phase']=='TASK_REQUESTED']
        self.assertEqual(dispatched,[[1]])  # Later command updates the same worker.

    def remote_state(self, fault=None):
        """Exercise the remote contract without local stage files, odometry or TF."""
        rclpy.init();peer=rclpy.create_node('remote_stage_test_peer')
        publisher=peer.create_publisher(String,'/mission/stages/state',
            QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
        def stop(_,response):response.success=True;return response
        services=[peer.create_service(Trigger,f'/{robot}/navigation_authority/stop',stop)
                  for robot in ('scout','helper','reserve')]
        process=None
        try:
            with tempfile.TemporaryDirectory() as temporary:
                d=Path(temporary)
                tree=d/'tree.xml'
                tree.write_text('<root BTCPP_format="4"><BehaviorTree ID="Main">'
                                '<AwaitMappingReady/></BehaviorTree></root>')
                config=d/'config.json'
                config.write_text(json.dumps(dict(directory=str(d),remote_execution=True,
                    cooperative=False,rescue_enabled=False,joint_mapping=False,tree=str(tree),
                    execution_timeout_s=12.,fleet=dict(localization_robots=['scout','helper','reserve']),
                    stage_management=dict(status_timeout_s=2.5))))
                # Contradictory local files must have no effect on remote readiness/health.
                (d/'ready').touch()
                (d/'mission-processes.json').write_text('{invalid local process record')
                for task in ('explore','find_targets','single_rescue','cooperative_rescue','fleet_rescue'):
                    (d/f'task-{task}-worker-process.json').write_text('{invalid local process record')
                reference=dict(mapping_start_pose=[1.,2.,.3],arena_in_map=[1.,2.,-1.2],
                    initial_odoms={r:[0.,0.,0.] for r in ('scout','helper','reserve')},
                    compass_convention='test reference preserved verbatim')
                status=dict(session_id=d.name,mapping_ready=False,reference=reference,
                    health=dict(healthy=True,reason=''),localization=dict(ready=False))
                executable=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/mission_coordinator'
                with (d/'coordinator.log').open('w+') as log:
                    process=subprocess.Popen([str(executable),'--ros-args','-p','use_sim_time:=false',
                        '-p','config:='+str(config)],stdout=log,stderr=log)
                    began=time.monotonic();seen=False;graph=None;events=[]
                    while process.poll() is None and time.monotonic()-began<15.:
                        rclpy.spin_once(peer,timeout_sec=.03)
                        events_path=d/'mission-events.jsonl'
                        events=[json.loads(line) for line in events_path.read_text().splitlines()] if events_path.exists() else []
                        seen=seen or any(e['phase']=='INITIAL_REFERENCE' for e in events)
                        if fault=='missing':continue
                        if fault=='expired' and seen:continue
                        if fault=='unhealthy':status['health']=dict(healthy=False,reason='local mapping process exited')
                        if fault=='missing_health':status.pop('health',None)
                        if fault=='foreign_session':status['session_id']='another-session'
                        if fault=='malformed_reference':status['reference']={'mapping_start_pose':[1.]}
                        if fault is None and seen and not status['mapping_ready']:
                            self.assertNotIn('MAPPING_READY',{e['phase'] for e in events})
                            graph=(peer.get_publisher_names_and_types_by_node('mission_coordinator','/'),
                                   peer.get_subscriber_names_and_types_by_node('mission_coordinator','/'))
                            status['mapping_ready']=True
                            (d/'ready').unlink(missing_ok=True)
                        publisher.publish(String(data=json.dumps(status)))
                    if process.poll() is None:
                        process.terminate();process.wait(timeout=15.)
                        log.seek(0);self.fail('Remote coordinator timeout: '+log.read())
                    log.seek(0);output=log.read()
                self.assertTrue((d/'mission-result.json').exists(),output)
                result=json.loads((d/'mission-result.json').read_text())
                events=[json.loads(line) for line in (d/'mission-events.jsonl').read_text().splitlines()]
                references=[e for e in events if e['phase']=='INITIAL_REFERENCE']
                if seen:
                    self.assertEqual(json.loads((d/'mission-reference.json').read_text()),reference)
                    self.assertEqual(len(references),1)
                else:
                    self.assertFalse((d/'mission-reference.json').exists())
                    self.assertEqual(references,[])
                if graph:
                    publishers,subscribers=graph
                    self.assertFalse({'/tf','/tf_static'} & {name for name,_ in publishers})
                    self.assertFalse(any(name.endswith('/odom') for name,_ in subscribers))
                if fault is None:self.assertIsNotNone(graph,'Coordinator graph was not observed')
                return result,events
        finally:
            if process and process.poll() is None:
                process.terminate()
                try:process.wait(timeout=15.)
                except subprocess.TimeoutExpired:process.kill();process.wait()
            peer.destroy_node();rclpy.shutdown()

    def test_remote_stage_state_owns_readiness_reference_and_health(self):
        result,events=self.remote_state()
        self.assertTrue(result['success'],result)
        self.assertIn('MAPPING_READY',{e['phase'] for e in events})

    def test_remote_stage_faults_block_mapping_without_local_pid_reads(self):
        for fault,reason in [('unhealthy','local mapping process exited'),
                             ('missing_health','health unavailable'),
                             ('missing','status unavailable'),('expired','status expired'),
                             ('foreign_session','status unavailable'),
                             ('malformed_reference','wall budget exhausted')]:
            with self.subTest(fault=fault):
                result,events=self.remote_state(fault)
                self.assertFalse(result['success'],result)
                self.assertIn(reason,result['reason'])
                self.assertNotIn('MAPPING_READY',{e['phase'] for e in events})

    def test_remote_localization_loss_blocks_rescue(self):
        result,_,_=self.exercise(localization=True,remote_execution=True,scenario='localization_runtime_died')
        self.assertFalse(result['success'],result)
        self.assertIn('localization runtime exited or lost readiness',result['reason'])

    def test_local_stage_reference_covers_configured_fleet(self):
        fleet=fleet_layout(False,dict(scout=[0.0, 0.0, 0.0], helper=[0.0, -0.6, 0.0], reserve=[0.0, 0.6, 0.0]),list(dict(scout=[0.0, 0.0, 0.0], helper=[0.0, -0.6, 0.0], reserve=[0.0, 0.6, 0.0]))[:2])
        result,_,events=self.exercise(joint=True,rescue=False,fleet_config=fleet)
        self.assertTrue(result['success'],result)
        self.assertEqual(len([e for e in events if e['phase']=='INITIAL_REFERENCE']),1)

    def test_localization_precedes_s1_and_is_reused_by_c1(self):
        result,calls,events=self.exercise(cooperative=True,localization=True)
        self.assertTrue(result['success'],result)
        self.assertEqual(calls,['explore','quiesce','find_targets','save_map','localization','single_rescue','cooperative_rescue'])
        ready=next(i for i,e in enumerate(events) if e['phase']=='LOCALIZATION_READY')
        single_rescue=next(i for i,e in enumerate(events) if e['phase']=='TASK_REQUESTED' and e['task']=='single_rescue')
        self.assertLess(ready,single_rescue)
        self.assertEqual(events[single_rescue]['target_ids'],[1])
        self.assertEqual([(r['target_ids'],r['completed_target_ids']) for r in result['rescue_results']],
                         [([1],[1]),([2],[2])])
        c1_units=[e.get('unit') for e in events if e.get('task')=='cooperative_rescue' and e['phase']=='UNIT_CALL']
        self.assertIn('dispatch_rescues',c1_units)
        self.assertNotIn('localize',c1_units)

    def test_transient_localization_state_read_failure_does_not_abort_handover(self):
        result,calls,events=self.exercise(cooperative=True,localization=True,
                                        scenario='localization_state_unreadable')
        self.assertTrue(result['success'],result)
        self.assertEqual(calls.count('localization'),1)
        self.assertIn('single_rescue',calls);self.assertIn('cooperative_rescue',calls)
        self.assertTrue(any(e['phase']=='LOCALIZATION_STATE_RETRY' for e in events))

    def test_incomplete_single_rescue_keeps_failure_and_dispatches_cooperative_target(self):
        result,calls,_=self.exercise(cooperative=True,localization=True,scenario='rescue_incomplete')
        self.assertFalse(result['success'],result)
        self.assertEqual(calls[-2:],['single_rescue','cooperative_rescue'],result)
        self.assertEqual([(r['success'],r['completed_target_ids']) for r in result['rescue_results']],
                         [(False,[]),(True,[2])])

    def test_task2b_batches_parallel_targets_and_respects_success_dependencies(self):
        for scenario,expected in (
            ('task2b_full',[[4,1,3,2]]),
            ('task2b_partial',[[4,1,3,2],[3,2]]),
            ('task2b_recovers',[[4,1,3,2],[3,2]]),
        ):
            with self.subTest(scenario=scenario):
                result,_,events=self.exercise(cooperative=True,localization=True,scenario=scenario)
                complete=scenario!='task2b_partial'
                self.assertEqual(result['success'],complete,result)
                dispatched=[e['target_ids'] for e in events if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2B']
                self.assertEqual(dispatched,expected)
                states={r['id']:r['state'] for r in result['task2b_results']}
                self.assertEqual(states['left'],'succeeded')
                self.assertEqual(states['joint'],'succeeded' if complete else 'blocked')

    def test_task2b_waits_for_interactive_submission(self):
        result,_,events=self.exercise(cooperative=True,localization=True,scenario='task2b_interactive')
        self.assertTrue(result['success'],result)
        self.assertIn('TASK2B_WAITING_FOR_INSTRUCTION',{e['phase'] for e in events})
        self.assertEqual([e['target_ids'] for e in events if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2B'],[[2],[3]])
        self.assertEqual([r['round'] for r in result['task2b_results']],[1,2])

    def test_task2a_dispatches_two_cooperative_targets_separately(self):
        result,_,events=self.exercise(cooperative=True,localization=True,scenario='two_cooperative_targets')
        self.assertTrue(result['success'],result['reason'])
        requests=[e['target_ids'] for e in events if e['phase']=='TASK_REQUESTED' and e['task']=='cooperative_rescue']
        self.assertEqual(requests,[[2],[11]])

    def test_task2a_dwell_timeout_retries_only_cooperative_stage(self):
        result,calls,events=self.exercise(cooperative=True,localization=True,scenario='task2a_dwell_timeout')
        self.assertTrue(result['success'],result['reason'])
        self.assertEqual(calls,['explore','quiesce','find_targets','save_map','localization','single_rescue','cooperative_rescue','cooperative_rescue'])
        self.assertEqual([e['step'] for e in events if e['phase']=='STAGE_RETRY'],['cooperative_rescue'])

    def test_c1_dwell_timeout_retries_then_accepts_another_instruction(self):
        result,_,events=self.exercise(cooperative=True,localization=True,scenario='task2b_dwell_timeout')
        self.assertFalse(result['success'])  # The failed round remains in the record.
        dispatched=[e['target_ids'] for e in events if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2B']
        self.assertEqual(dispatched,[[10],[10],[3]],
                         [{k:e[k] for k in ('task','success','reason')}
                          for e in events if e['phase']=='TASK_FINISHED' and e.get('stage')=='2B'])
        self.assertEqual([e['success'] for e in events if e['phase']=='TASK2B_ROUND_FINISHED'],[False,True])
        self.assertNotIn('MISSION_PAUSED',{e['phase'] for e in events})

    def test_task2b_competition_plans(self):
        plans=Path(os.environ.get('EDGEAI_TASK2B_TEST_PLANS',
                                 ROOT/'src/edgeai_mission/config/task2b'))
        for name,expected in [('competition_dependencies',[[1,2,3,10]]),
                              ('competition_parallel_then_t2',[[1,2,3]]),
                              ('competition_cooperative_first',[[2,10]])]:
            with self.subTest(plan=name):
                result,_,events=self.exercise(cooperative=True,localization=True,
                                              task2b_plan=plans/f'{name}.yaml')
                self.assertTrue(result['success'],result)
                dispatched=[sorted(e['target_ids']) for e in events
                            if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2B']
                self.assertEqual(dispatched,expected)
                self.assertEqual({t['state'] for t in result['task2b_results']},{'succeeded'})

    def test_localization_start_failure_blocks_rescue(self):
        result,calls,_=self.exercise(localization=True,scenario='localization_start_failed')
        self.assertFalse(result['success']);self.assertIn('AMCL startup failure',result['reason'])
        self.assertEqual(calls.count('localization'),2)
        self.assertNotIn('single_rescue',calls)


    def test_joint_exploration_is_task_before_search_and_rescue(self):
        result,calls,events=self.exercise(joint=True,ready_delay=.5)
        self.assertTrue(result['success'],result)
        self.assertEqual(calls,['explore','quiesce','find_targets','save_map','single_rescue'])
        self.assertTrue(any(e['phase']=='MAPPING_READY' for e in events))
        self.assertTrue(any(e['phase']=='FRONTIERS_EXHAUSTED' and e.get('source')=='exploration_task' for e in events))

    def test_target_search_budget_routes_only_to_available_rescue_tasks(self):
        for scenario, task, cooperative in [('search_normal_only','single_rescue',True),
                ('search_cooperative_only','cooperative_rescue',True),('search_single_robot_partial','single_rescue',False)]:
            with self.subTest(scenario=scenario):
                result,calls,events=self.exercise(cooperative=cooperative,scenario=scenario)
                self.assertTrue(result['success'],result)
                self.assertEqual(len(result['missing_targets']),1)
                self.assertEqual(calls,['explore','quiesce','find_targets','save_map',task])
                units=[e['unit'] for e in events if e['phase']=='UNIT_CALL' and e['task']=='find_targets']
                self.assertEqual(units,['acquire','poll','cancel_all_navigation','record_search_result'])

    def test_target_search_no_targets_or_fatal_fault_blocks_rescue(self):
        for scenario, reason in [('search_no_targets','No rescue targets localized'),('search_fault','missing target')]:
            with self.subTest(scenario=scenario):
                result,calls,_=self.exercise(scenario=scenario)
                self.assertFalse(result['success'],result)
                self.assertIn(reason,result['reason'])
                self.assertNotIn('single_rescue',calls)

    def test_joint_task_completion_cannot_be_replaced_by_aggregate_event(self):
        result,calls,_=self.exercise(joint=True,rescue=False,timeout=2.,scenario='explore_incomplete')
        self.assertFalse(result['success']);self.assertIn('budget exhausted',result['reason'])
        self.assertEqual(calls,['explore'])


    def test_joint_exploration_cancellation_reaps_worker(self):
        result,calls,_=self.exercise(joint=True,rescue=False,block='explore',timeout=15.)
        self.assertFalse(result['success']);self.assertIn('canceled',result['reason'].lower())
        self.assertEqual(calls,['explore'])

    def test_joint_exploration_server_is_supervised_without_rescue(self):
        result,calls,_=self.exercise(joint=True,rescue=False,block='explore',kill_task_server=True,timeout=15.)
        self.assertFalse(result['success']);self.assertEqual(result['reason'],'Exploration task server exited')
        self.assertEqual(calls,['explore'])


    def test_task2a_dispatches_one_mixed_action_for_both_target_types(self):
        result,_,events=self.exercise(cooperative=True,scenario='mixed_rescue')
        self.assertTrue(result['success'],result['reason'])
        requested=[e for e in events if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2A']
        self.assertEqual([(e['task'],e['target_ids']) for e in requested],[('fleet_rescue',[1,2])])

    def test_task2b_uses_shared_rescue_tree_for_both_types(self):
        result,_,events=self.exercise(cooperative=True,scenario='mixed_task2b')
        self.assertTrue(result['success'],result['reason'])
        requested=[(e['task'],e['target_ids']) for e in events
                   if e['phase']=='TASK_REQUESTED' and e.get('stage')=='2B']
        self.assertEqual(requested,[('single_rescue',[1]),('cooperative_rescue',[2])])
        for task,_ in requested:
            units=[e['unit'] for e in events if e.get('task')==task and e['phase']=='UNIT_CALL']
            self.assertIn('dispatch_rescues',units)
            self.assertNotIn('select_parking',units)

    def test_required_process_exit_does_not_dispatch_stages(self):
        result,calls,_=self.exercise(dead_process=True)
        self.assertFalse(result['success']);self.assertIn('Required process exited',result['reason'])
        self.assertEqual(calls,[])


if __name__=='__main__':
    if os.environ.get('ROS_DOMAIN_ID','0') in ('0','86'):raise SystemExit('Use an isolated test domain')
    unittest.main()

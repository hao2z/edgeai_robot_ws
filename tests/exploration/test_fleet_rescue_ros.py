"""Assigned S1 tree, real fleet coordinator and real S1 checks with fake motion."""
import copy
import json
import math
import os
from pathlib import Path
import subprocess
import tempfile
import threading
import time
import unittest

import rclpy
from rclpy.action import ActionServer, ActionClient, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from ament_index_python.packages import get_package_prefix
from edgeai_interfaces.action import ExecuteTask
from nav2_msgs.action import NavigateToPose
from rosgraph_msgs.msg import Clock
import yaml

from fake_navigation import FakeNavigation

ROOT=Path(__file__).resolve().parents[2]


class FleetRescueROS(unittest.TestCase):
    def exercise(self, fail_first=False, correction=False, fail_all=False, target_update=False, start_occupied=False,
                 multiple=False, partial=False, missing=False, update_fallback=False, selected_only=False,
                 dynamic=False, timeout_handoff=False):
        # Separate participants and action/service discovery between cases.
        domain=205+sorted(unittest.defaultTestLoader.getTestCaseNames(type(self))).index(self._testMethodName)
        rclpy.init(domain_id=domain)
        peers={r:FakeNavigation(r) for r in (('robot1','robot2','robot3') if dynamic else ('robot1','robot2'))}
        for r,n in peers.items():
            n.mode='STOPPED'
            n.follow_goal=True
            n.alignment_motion=correction
            n.transform.transform.translation.x=0. if r=='robot1' else 1.5
            n.transform.transform.translation.y=2.
            n.yield_action=ActionServer(n,NavigateToPose,
                ('/'+r)+'/navigation/assigned_frontier_to_pose',
                lambda h,n=n:n.navigate(h,'yield'),callback_group=ReentrantCallbackGroup(),
                cancel_callback=lambda _:CancelResponse.ACCEPT)
        if fail_first:
            peers['robot2'].errors=[208]*10
        if dynamic:
            peers['robot3'].transform.transform.translation.x=2.
            def wait_for_withdrawal(handle, arrival):
                node=peers['robot2'];node.calls.append((time.monotonic(),handle.request.pose))
                deadline=time.monotonic()+8.
                while not handle.is_cancel_requested and time.monotonic()<deadline:time.sleep(.02)
                if handle.is_cancel_requested:
                    node.mode='STOPPED';node.sequence+=1
                    handle.canceled()
                else:handle.abort()
                return NavigateToPose.Result()
            peers['robot2'].navigate=wait_for_withdrawal
        if timeout_handoff:
            def blocked_navigation(handle, arrival):
                node=peers['robot2'];node.calls.append((time.monotonic(),handle.request.pose))
                node.phase='ACTIVE'
                deadline=time.monotonic()+8.
                while not handle.is_cancel_requested and time.monotonic()<deadline:time.sleep(.02)
                node.phase='IDLE'
                if handle.is_cancel_requested:handle.canceled()
                else:handle.abort()
                return NavigateToPose.Result()
            peers['robot2'].navigate=blocked_navigation
        if start_occupied:peers['robot2'].errors=[205]
        if fail_all:
            for n in peers.values():n.errors=[208]*10
        if partial:
            for node in peers.values():
                original = node.navigate
                def abort_second(handle, policy, original=original, node=node):
                    if handle.request.pose.pose.position.x < 1.:
                        node.errors = [208]
                    return original(handle, policy)
                node.navigate = abort_second
        if correction:
            original=peers['robot2'].navigate
            def arrive_sideways(handle,policy):
                result=original(handle,policy)
                q=peers['robot2'].transform.transform.rotation
                q.z=math.sin(math.pi/4);q.w=math.cos(math.pi/4)
                return result
            # ActionServer captured a lambda that resolves navigate at call time.
            peers['robot2'].navigate=arrive_sideways
        first=peers['robot1']
        clock=first.create_publisher(Clock,'/clock',10)
        def publish_alias():
            clock.publish(Clock(clock=first.get_clock().now().to_msg()))
            tf=copy.deepcopy(first.transform)
            tf.child_frame_id='robot1/base_footprint'
            first.tf.sendTransform(tf)
        first.create_timer(.05,publish_alias)
        executor=MultiThreadedExecutor(num_threads=6)
        for n in peers.values():executor.add_node(n)
        thread=threading.Thread(target=executor.spin);thread.start()
        process=None
        try:
            with tempfile.TemporaryDirectory(prefix='fleet-rescue-') as temporary:
                d=Path(temporary)
                settings=yaml.safe_load((ROOT/'src/edgeai_mission/config/single_rescue.yaml').read_text())
                settings.update(target_radius_m=.5,normal_offset_m=.4,goal_source='detected_target',target_id=1,dwell_s=.2,settle_margin_s=0.,
                    # This tests assignment/recovery, not subsecond sensor deadlines.
                    # Leave scheduling headroom while Gazebo may be running elsewhere.
                    max_data_age_s=2.,retry_tf_max_age_s=.8,
                    execution_timeout_s=35.,alignment_enabled=correction,update_target_during_rescue=target_update,
                    approach_selection=dict(enabled=True,angles_deg=[0],max_candidates=4))
                (d/'rescue-config.yaml').write_text(yaml.safe_dump(settings))
                targets = [dict(id=1,type='single',x=3.,y=2.,yaw=math.pi,spread_m=.01)]
                if multiple:
                    targets.append(dict(id=3,type='single',x=.2,y=3.,yaw=-math.pi/2,spread_m=.01))
                (d/'targets.json').write_text(json.dumps(dict(frame_id='map',targets=targets[:1] if missing else targets)))
                if target_update:peers['robot2'].update_file=d/'targets.json'
                geometry=dict(footprint=json.dumps([[-.2,-.15],[.2,-.15],[.2,.15],[-.2,.15]]),footprint_padding=.01)
                (d/'nav2-runtime.yaml').write_text(yaml.safe_dump(dict(global_costmap=dict(global_costmap=dict(ros__parameters=geometry)))))
                c=dict(directory=str(d),project_root=str(ROOT),joint_mapping=True,use_sim_time=False,
                    unit_response_timeout_s=settings['unit_response_timeout_s'],execution_timeout_s=40.,
                    task_timeout_s=dict(single_rescue=38.),task_attempts=dict(single_rescue=1),task_navigation_attempts=dict(single_rescue=3),
                    unit_worker_script=str(ROOT/'src/edgeai_mission/scripts/task_units.py'),
                    task_trees=dict(single_rescue=str(ROOT/'src/edgeai_mission/config/tasks/fleet_rescue.xml')),
                    single_rescue_assignment=dict(max_navigation_attempts=1,max_retry_rounds=1,
                        reservation_radius_m=.15,failure_cooldown_s=10.))
                if timeout_handoff:
                    c['single_rescue_assignment'].update(assignment_navigation_timeout_s=1.5,timeout_robot_cooldown_s=10.)
                from edgeai_runtime.mission_fleet import fleet_layout
                c['fleet']=fleet_layout(False,{'robot1':[0.,0.,0.],'robot2':[0.,-.6,0.]},list({'robot1':[0.,0.,0.],'robot2':[0.,-.6,0.]})[:2])
                if dynamic:
                    c['fleet']=fleet_layout(False,{r:[0.,i*.6,0.] for i,r in enumerate(peers)},list({r:[0.,i*.6,0.] for i,r in enumerate(peers)})[:2],
                                           ['robot1','robot2'])
                from std_msgs.msg import String
                from rclpy.qos import QoSProfile, DurabilityPolicy
                runtime=first.create_publisher(String,'/mission/stages/state',
                    QoSProfile(depth=1,durability=DurabilityPolicy.TRANSIENT_LOCAL))
                enabled=set(peers)-({'robot3'} if dynamic else set())
                def publish_membership():
                    if dynamic and peers['robot2'].calls and 'robot2' in enabled:
                        enabled.remove('robot2');enabled.add('robot3')
                    runtime.publish(String(data=json.dumps(dict(session_id=d.name,
                        robots={r:dict(enabled=r in enabled,phase='ACTIVE' if r in enabled else 'STANDBY') for r in peers}))))
                publish_membership()
                timer=first.create_timer(.1,publish_membership)
                if multiple:
                    c['required_targets'] = [dict(id=t['id'], type=t['type']) for t in targets]
                    settings['dwell_s'] = .8
                    (d/'rescue-config.yaml').write_text(yaml.safe_dump(settings))
                if missing:
                    (d/'target-search-result.json').write_text(json.dumps(
                        dict(success=True, missing=[dict(id=3,type='single')])))
                if partial:
                    c.update(cooperative=True, post_mapping_localization=True)
                if update_fallback:
                    c['single_rescue_assignment']['assignment_timeout_s'] = .25
                config=d/'config.json';config.write_text(json.dumps(c))
                binary=Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/task_executor'
                action='/mission/tests/'+d.name.replace('-','_')+'/execute'
                with (d/'executor.log').open('w+') as log:
                    process=subprocess.Popen([str(binary),'--ros-args','-p','config:='+str(config),
                        '-p','task_name:=single_rescue','-r','/mission/tasks/single_rescue/execute:='+action],stdout=log,stderr=log,
                        env=dict(os.environ,ROS_DOMAIN_ID=str(domain)))
                    client=ActionClient(first,ExecuteTask,action)
                    self.assertTrue(client.wait_for_server(timeout_sec=8.), (d/'executor.log').read_text())
                    def wait(future):
                        end=time.monotonic()+42.
                        while not future.done() and time.monotonic()<end:time.sleep(.02)
                        evidence=(d/'rescue.log').read_text() if (d/'rescue.log').exists() else (d/'executor.log').read_text()
                        self.assertTrue(future.done(),evidence)
                        return future.result()
                    if selected_only:
                        self.assertFalse(wait(client.send_goal_async(ExecuteTask.Goal(task_id='empty'))).accepted)
                        self.assertFalse(wait(client.send_goal_async(ExecuteTask.Goal(task_id='duplicate',target_ids=[3,3]))).accepted)
                    ids=[3] if selected_only else [target['id'] for target in targets]
                    handle=wait(client.send_goal_async(ExecuteTask.Goal(task_id='assigned-single_rescue',target_ids=ids)))
                    self.assertTrue(handle.accepted)
                    terminal=wait(handle.get_result_async())
                    evidence='\n'.join(p.read_text() for p in (d/'rescue.log',d/'task-unit-events.jsonl') if p.exists())
                    self.assertEqual(terminal.status,6 if fail_all or partial or missing else 4,terminal.result.reason+'\n'+evidence)
                    self.assertEqual(terminal.result.task_id,'assigned-single_rescue')
                    self.assertEqual(list(terminal.result.target_ids),ids)
                    self.assertEqual(set(terminal.result.completed_target_ids),set() if fail_all else {1} if partial or missing else set(ids))
                    self.assertTrue(all(n.mode=='STOPPED' for n in peers.values()),evidence)
                    history=json.loads((d/'single_rescue-assignment-result.json').read_text())
                    if fail_all:
                        self.assertFalse(history['success'])
                        self.assertEqual(sum(f['kind']=='rescue' for f in history['failures']),2,evidence)
                        self.assertFalse(json.loads((d/'rescue-result.json').read_text())['success'])
                    elif multiple:
                        result = json.loads((d/'rescue-result.json').read_text())
                        self.assertEqual(result['success'], not (partial or missing))
                        self.assertEqual({t['target_id'] for t in result['target_results']}, {1} if partial or missing else set(ids))
                        if partial or missing:
                            self.assertEqual([t['target_id'] for t in result['skipped_targets']], [3])
                            if missing:
                                self.assertEqual(result['skipped_targets'][0]['category'],'not_localized')
                                self.assertEqual({a['goal']['target_id'] for a in history['assignments']}, {1})
                        elif selected_only:
                            self.assertEqual({a['goal']['target_id'] for a in history['assignments']},{3})
                        else:
                            assignments = history['assignments']
                            self.assertEqual({a['robot'] for a in assignments}, {'robot1','robot2'})
                            self.assertLess(abs(peers['robot1'].calls[0][0]-peers['robot2'].calls[0][0]), .8)
                    else:
                        result=json.loads((d/'rescue-result.json').read_text())
                        robot='robot3' if dynamic else 'robot1' if fail_first or update_fallback or timeout_handoff else 'robot2'
                        self.assertEqual(result['robot'],robot,evidence)
                        self.assertEqual(result['success_evidence']['robots'][0]['robot'],robot)
                        self.assertEqual(len(history['failures']),1 if fail_first or update_fallback or timeout_handoff else 0,evidence)
                        self.assertEqual(len(peers['robot2'].calls),2 if target_update and not update_fallback else 1)
                        self.assertEqual(len(peers['robot1'].calls),1 if fail_first or update_fallback or timeout_handoff else 0)
                        if correction:self.assertTrue(peers['robot2'].spin_calls,evidence)
                        if target_update:self.assertTrue(peers['robot2'].canceled_update,evidence)
                        if target_update and not update_fallback:
                            self.assertIn('FLEET_RESCUE_TARGET_REPLANNED',evidence)
                            old_goal, new_goal = [pose.pose.position for _, pose in peers['robot2'].calls]
                            offset = settings['normal_offset_m']
                            self.assertAlmostEqual(old_goal.x, 3.0 - offset)
                            self.assertAlmostEqual(new_goal.x, 2.7 - offset)
                            self.assertAlmostEqual(new_goal.y, 2.0)
                        if timeout_handoff:
                            self.assertIn('RESCUE_ASSIGNMENT_TIMEOUT',evidence)
                            self.assertIn('RESCUE_REASSIGNMENT_READY',evidence)
                        if start_occupied:self.assertIn('error=205',evidence)
                        if dynamic:
                            self.assertEqual({a['robot'] for a in history['assignments']},{'robot2','robot3'})
                            self.assertEqual(len(history['failures']),0)
                            self.assertIn('robot_disabled',evidence)
        finally:
            if process and process.poll() is None:process.terminate();process.wait(timeout=20.)
            executor.shutdown();thread.join(timeout=5.)
            for n in peers.values():n.destroy_node()
            rclpy.shutdown()

    def test_nearer_robot2_rescues_and_uses_its_own_pose(self):self.exercise()
    def test_withdraw_robot2_enable_robot3_during_navigation(self):self.exercise(dynamic=True)
    def test_timed_out_robot2_is_canceled_then_robot1_takes_over(self):self.exercise(timeout_handoff=True)
    def test_failed_robot2_falls_back_to_robot1(self):self.exercise(fail_first=True)
    def test_robot2_uses_existing_s1_final_heading_correction(self):self.exercise(correction=True)
    def test_both_fail_without_false_success_or_unbounded_retry(self):self.exercise(fail_all=True)
    def test_target_update_reassigns_without_charging_failure(self):self.exercise(target_update=True)
    def test_target_update_allows_fallback_when_assigned_robot_stays_busy(self):
        self.exercise(target_update=True, update_fallback=True)
    def test_start_occupied_still_dispatches_nav2_recovery(self):self.exercise(start_occupied=True)
    def test_distinct_targets_dispatched_to_both_robots(self):self.exercise(multiple=True)
    def test_only_requested_target_is_dispatched(self):self.exercise(multiple=True,selected_only=True)
    def test_unreachable_target_does_not_prevent_cooperative_handoff(self):self.exercise(multiple=True, partial=True)
    def test_unlocalized_target_does_not_block_rescue_of_localized_normal_target(self):
        self.exercise(multiple=True, missing=True)


if __name__=='__main__':
    if os.environ.get('ROS_DOMAIN_ID','0') in ('0','86','93'):raise SystemExit('Use an isolated domain')
    unittest.main()

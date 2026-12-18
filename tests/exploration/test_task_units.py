"""Unit adapter contracts: independent navigation, deadlines and terminal checks."""
from contextlib import nullcontext
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import math
import time
import unittest
from unittest.mock import Mock, patch
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_mission'))
sys.path.insert(0,str(ROOT/'src/edgeai_mission/scripts'))
sys.path.insert(0,str(ROOT/'src/edgeai_navigation/scripts'))
from task_units import Units,UnitFailure


def ready(value):
    f=Future();f.set_result(value);return f


class Handle:
    accepted=True
    def __init__(self):self.future=Future();self.cancellations=0
    def get_result_async(self):return self.future
    def cancel_goal_async(self):
        self.cancellations+=1
        if not self.future.done():self.finish(5,0)
        return ready(NS())
    def finish(self,status=4,error=0):self.future.set_result(NS(status=status,result=NS(error_code=error)))


class Client:
    def __init__(self):self.goals=[]
    def server_is_ready(self):return True
    def send_goal_async(self,goal):
        h=Handle();self.goals.append(h);return ready(h)


class TaskUnits(unittest.TestCase):
    def test_dispatch_options_ignore_current_peer_pose_but_require_map_clearance(self):
        from edgeai_tasks.fleet_rescue import FleetRescueUnits
        unit=FleetRescueUnits.__new__(FleetRescueUnits)
        goal=dict(target_id=2,x=1.,y=0.,yaw=0.)
        unit.c=dict(instruction_tasks={})
        unit.completed={};unit.skipped={}
        unit.timeout_cooling=lambda robot,marker:False
        unit.map=object();unit.footprint=[];unit.padding=0.
        unit.compatible=Mock(side_effect=AssertionError('current peer occupancy must not gate dispatch'))
        unit.children={'robot3':NS(node=NS(c={},latest_goal=lambda *args,**kwargs:goal))}
        peers={'robot1':dict(goal),'robot3':dict(goal,x=0.)}
        for operation in ('rescue','navigate'):
            with self.subTest(operation=operation):
                unit.c['instruction_tasks']={'2':dict(operation=operation)}
                with patch('edgeai_tasks.fleet_rescue.footprint_clear',return_value=True):
                    self.assertEqual(unit.rescue_options('robot3',goal,peers),[goal])
                with patch('edgeai_tasks.fleet_rescue.footprint_clear',return_value=False):
                    self.assertEqual(unit.rescue_options('robot3',goal,peers),[])

    def timed_single(self):
        from edgeai_tasks.rescue_policy import Dwell
        u=Units.__new__(Units)
        u.check_owner=lambda:None
        u.goal=dict(x=1.,y=0.,yaw=0.,target_id=1)
        u.navigation_after=0.
        clock=[1.]
        n=NS(c=dict(alignment_enabled=False,navigation_timeout_s=180.,dwell_s=1.,
                    max_data_age_s=.5,position_tolerance_m=.1,yaw_tolerance_rad=.25,
                    stopped_linear_mps=.02,stopped_angular_rps=.05),navigation_started=0.)
        n.get_clock=lambda:NS(now=lambda:NS(nanoseconds=round(clock[0]*1e9)))
        n.latest_goal=lambda goal:dict(goal,x=1.+(.11 if round(clock[0]*10)%2 else 0.))
        n.goal_changed=lambda a,b:abs(a['x']-b['x'])>=.1
        n.fresh_measurement=lambda now,g:(now,dict(rescue_distance_m=.35,
            rescue_position_limit_m=.5,yaw_error_rad=.05,linear_mps=0.,angular_rps=0.))
        u.node=n;u.dwell=Dwell(n.c)
        return u,n,clock

    def test_s1_target_jitter_within_task_limits_does_not_restart_dwell(self):
        u,n,clock=self.timed_single()
        self.assertFalse(u.check_single()['complete'])
        for i in range(1,12):
            clock[0]=1.+i*.1
            result=u.check_single()
        self.assertTrue(result['complete'])
        self.assertEqual(u.dwell.since,1.)
        # Real violation still resets the dwell, even with the same target ID.
        n.fresh_measurement=lambda now,g:(now,dict(rescue_distance_m=.55,
            rescue_position_limit_m=.5,yaw_error_rad=.05,linear_mps=0.,angular_rps=0.))
        clock[0]=2.2
        self.assertFalse(u.check_single()['complete'])
        self.assertIsNone(u.dwell.since)

    def test_s1_callback_skew_preserves_dwell_but_long_outage_resets(self):
        u,n,clock=self.timed_single()
        measure=n.fresh_measurement
        def missing(*args):raise ValueError('No fresh odometry/TF pair')
        self.assertFalse(u.check_single()['complete'])
        for i in range(1,12):
            clock[0]=1.+i*.1
            n.fresh_measurement=missing
            pending=u.check_single()
            self.assertTrue(pending['dwell_retained'])
            self.assertFalse(pending['complete'])
            self.assertFalse(u.condition_complete)
            self.assertEqual(u.dwell.since,1.)
            n.fresh_measurement=measure
            done=u.check_single()
        self.assertTrue(done['complete'])
        # Missing data cannot itself confirm success, even after a completed sample.
        clock[0]=2.2;n.fresh_measurement=missing
        self.assertFalse(u.check_single()['complete'])
        self.assertFalse(u.condition_complete)
        clock[0]=2.7
        self.assertFalse(u.check_single()['dwell_retained'])
        self.assertIsNone(u.dwell.since)
        n.fresh_measurement=measure
        self.assertFalse(u.check_single()['complete'])
        self.assertEqual(u.dwell.since,2.7)

    def test_s1_pairs_odometry_at_common_tf_time_without_extrapolation(self):
        from collections import deque
        from rclpy.time import Time
        from nav_msgs.msg import Odometry
        from geometry_msgs.msg import TransformStamped
        from edgeai_tasks.single_rescue import Rescue
        n=Rescue.__new__(Rescue)
        n.c=dict(max_data_age_s=.5,goal_source='map_pose',position_tolerance_m=.1)
        n.base_frame='robot1/base_footprint';n.odom_received=time.monotonic()
        n.odom_history=deque()
        for stamp in (1.90,1.92,1.94):
            odom=Odometry();odom.header.stamp=Time(nanoseconds=round(stamp*1e9)).to_msg()
            n.odom_history.append(odom)
        tf=TransformStamped();tf.header.stamp=Time(nanoseconds=1_920_000_000).to_msg()
        tf.transform.rotation.w=1.;tf.transform.translation.x=.03
        calls=[]
        def lookup(parent,child,stamp):
            calls.append(stamp.nanoseconds)
            if stamp.nanoseconds>1_920_000_000:raise AssertionError('Queried ahead of common TF time')
            return tf
        n.buffer=NS(lookup_transform=lookup)
        stamp,measurement=n.fresh_measurement(1.96,dict(x=0.,y=0.,yaw=0.))
        self.assertAlmostEqual(stamp,1.92)
        self.assertAlmostEqual(measurement['rescue_distance_m'],.03)
        self.assertEqual(calls,[0,1_920_000_000])
        with self.assertRaisesRegex(ValueError,'No fresh odometry/TF pair'):
            n.fresh_measurement(2.5,dict(x=0.,y=0.,yaw=0.))

    def timed_joint(self):
        from rclpy.time import Time
        from edgeai_tasks.cooperative_policy import JointDwell
        u=self.joint();n=u.node;clock=[1.]
        n.c.update(max_data_age_s=.5,yaw_tolerance_rad=.25)
        n.target=dict(x=0.,y=0.,yaw=0.);n.target_ready=True
        n.now=lambda:clock[0];n.refresh_target=lambda:False;n.localized=lambda ns,**kwargs:True
        n.tf_pose=lambda *a:[.5,0.,math.pi]
        u.dwell=JointDwell(.7,1.);u.navigation_after=0.;u.last_sample=None;u.last_event=-100.
        def sample(now,stamp=None):
            clock[0]=now
            msg=Time(nanoseconds=round((now if stamp is None else stamp)*1e9)).to_msg()
            n.odom={ns:NS(header=NS(stamp=msg),twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))) for ns in ('robot1','robot2')}
            n.buffer=NS(lookup_transform=lambda *a:NS(header=NS(stamp=msg)))
            return u.check_joint()
        return u,n,sample,clock

    def test_c1_new_target_estimates_preserve_dwell_until_conditions_fail(self):
        u,n,sample,_=self.timed_joint()
        n.c['dwell_s']=1.;n.c['settle_margin_s']=0.
        # The real refresh contract updates geometry and returns True for a
        # significant estimate shift. Reproduce repeated 2 cm visual changes.
        updates=[0]
        def refresh():
            updates[0]+=1
            n.target['x']=.021 if updates[0]%2 else 0.
            return True
        n.refresh_target=refresh
        n.tf_pose=lambda *a:[.5,0.,math.pi]
        self.assertFalse(sample(1.)['complete'])
        for i in range(1,12):result=sample(1.+i*.1)
        self.assertTrue(result['complete'])
        self.assertEqual(u.dwell.start,1.)
        # A genuinely out-of-range latest estimate must still reset the dwell.
        n.tf_pose=lambda *a:[.9,0.,math.pi]
        self.assertFalse(sample(2.2)['complete'])
        self.assertIsNone(u.dwell.start)
        n.tf_pose=lambda *a:[.5,0.,math.pi]
        self.assertFalse(sample(2.3)['complete'])
        self.assertAlmostEqual(u.dwell.start,2.3)

    def test_c1_callback_skew_does_not_restart_confirmed_dwell(self):
        u,n,sample,_=self.timed_joint()
        self.assertFalse(sample(1.)['complete'])
        for i in range(1,11):
            now=1.+i*.1
            pending=sample(now,now+.02) # Odometry callback precedes /clock.
            self.assertTrue(pending['dwell_retained'])
            self.assertEqual(u.dwell.start,1.)
            done=sample(now)
        self.assertTrue(done['complete'])

    def test_c1_localization_callback_skew_preserves_dwell_but_quality_failure_resets(self):
        u,n,sample,_=self.timed_joint()
        sample(1.)
        for i in range(1,12):
            now=1.+i*.1
            def missing(ns,**kwargs):raise ValueError(ns+' localization TF time unavailable')
            n.localized=missing
            pending=sample(now)
            self.assertTrue(pending['dwell_retained'])
            self.assertEqual(u.dwell.start,1.)
            n.localized=lambda ns,**kwargs:True
            result=sample(now)
        self.assertTrue(result['complete'])
        n.localized=lambda ns,**kwargs:False
        self.assertFalse(sample(2.2)['complete'])
        self.assertIsNone(u.dwell.start)

    def test_c1_localization_outage_is_bounded(self):
        u,n,sample,_=self.timed_joint()
        sample(1.)
        def missing(ns,**kwargs):raise ValueError(ns+' fresh scan/TF pair unavailable')
        n.localized=missing
        self.assertTrue(sample(1.2)['dwell_retained'])
        self.assertFalse(sample(1.6)['dwell_retained'])
        self.assertIsNone(u.dwell.start)

    def test_c1_bad_localization_times_out_even_if_sim_time_stops(self):
        u,n,sample,_=self.timed_joint()
        n.c['dwell_check_timeout_s']=2.
        n.localized=lambda ns,**kwargs:ns!='robot2'
        with patch('task_units.time.monotonic',side_effect=[100.,101.,102.]):
            self.assertFalse(sample(1.)['valid'])
            self.assertFalse(sample(1.)['complete'])  # repeated ROS stamp
            with self.assertRaisesRegex(UnitFailure,'robot2 localization quality invalid') as failure:
                sample(3.)
        self.assertEqual(failure.exception.category,'dwell_timeout')

    def test_c1_just_outside_circle_moves_toward_target_from_common_sample(self):
        from edgeai_tasks.rescue_alignment import adjust_joint
        u,n,sample,_=self.timed_joint()
        n.tf_pose=lambda frame,*_: [.705,0.,math.pi] if frame.startswith('robot2/') else [.5,0.,math.pi]
        u.alignment_started=None
        n.advance={'robot2':object()}
        n.wait=lambda ready,*_:self.assertTrue(ready())
        sent=[]
        n.action=lambda client,request,timeout: sent.append(request) or NS(status=4,result=NS(error_code=0))
        self.assertTrue(sample(1.)['needs_correction'])
        self.assertEqual(adjust_joint(u)['kind'],'forward')
        self.assertAlmostEqual(sent[0].target.x,.015)

    def test_c1_keeps_confirmed_target_from_finalized_map(self):
        from edgeai_tasks.cooperative_rescue import CooperativeRescue
        node=NS(c={},target=dict(x=1.,y=2.,confirmed=True),target_ready=False,
                targets=dict(map_binding=dict(finalized=True)))
        self.assertFalse(CooperativeRescue.refresh_target(node,force=True))
        self.assertTrue(node.target_ready)
        self.assertEqual((node.target['x'],node.target['y']),(1.,2.))

    def test_single_rescue_prefers_frozen_handover_over_new_live_observations(self):
        import json
        from tempfile import TemporaryDirectory
        from edgeai_tasks.single_rescue import Rescue
        with TemporaryDirectory() as directory:
            snapshot=dict(frame_id='map',map_binding=dict(finalized=True),targets=[dict(id=3,x=1.,y=2.)])
            (Path(directory)/'handover-targets.json').write_text(json.dumps(snapshot))
            newer=dict(frame_id='map',targets=[dict(id=3,x=3.,y=4.)])
            node=NS(directory=Path(directory),c=dict(goal_source='detected_target'),
                    read_live_target_registry=lambda **_:newer)
            self.assertEqual(Rescue.read_target_registry(node),snapshot)
            goal=dict(target_id=3,x=1.,y=2.)
            self.assertEqual(Rescue.latest_goal(node,goal),goal)
            node.c['update_target_during_rescue']=True
            node.read_live_target_registry=lambda *_,**__:newer
            self.assertEqual(Rescue.read_target_registry(node),newer)

    def test_c1_motion_still_resets_dwell_during_localization_wait(self):
        u,n,sample,_=self.timed_joint()
        sample(1.)
        def missing(ns,**kwargs):
            raise ValueError(ns+' fresh scan/TF pair unavailable')
        n.localized=missing
        original=n.tf_pose
        def moving(*args):
            for msg in n.odom.values():msg.twist.twist.linear.x=.1
            return original(*args)
        n.tf_pose=moving
        result=sample(1.1)
        self.assertFalse(result['valid'])
        self.assertIsNone(u.dwell.start)

    def test_c1_data_grace_retains_dwell_without_confirming_on_missing_data(self):
        from edgeai_tasks.cooperative_policy import JointDwell
        u,n,sample,_=self.timed_joint()
        u.dwell=JointDwell(.7,1.,2.)
        sample(1.)
        def missing(ns,**kwargs):raise ValueError(ns+' localization TF time unavailable')
        n.localized=missing
        pending=sample(2.5)
        self.assertTrue(pending['dwell_retained'])
        self.assertFalse(pending['complete'])
        n.localized=lambda ns,**kwargs:True
        self.assertTrue(sample(2.6)['complete'])

    def test_c1_tf_wait_retries_same_sample_and_long_outage_resets(self):
        from tf2_ros import TransformException
        u,n,sample,clock=self.timed_joint()
        sample(1.);sample(1.1)
        pose=n.tf_pose
        def missing(*a):raise TransformException('TF callback pending')
        n.tf_pose=missing
        pending=sample(1.2)
        self.assertTrue(pending['dwell_retained'])
        self.assertAlmostEqual(u.last_sample/1e9,1.1)
        n.tf_pose=pose
        self.assertFalse(sample(1.2)['complete'])
        self.assertAlmostEqual(u.last_sample/1e9,1.2)
        clock[0]=1.8
        self.assertFalse(u.wait_joint_data(1.8,'no new data')['dwell_retained'])
        self.assertIsNone(u.dwell.start)
        self.assertFalse(sample(1.8)['complete'])
        self.assertEqual(u.dwell.start,1.8)

    def test_c1_heading_failure_resets_dwell_and_keeps_healthy_robot(self):
        from rclpy.time import Time
        from edgeai_tasks.cooperative_policy import JointDwell
        u=self.joint();n=u.node
        n.c.update(max_data_age_s=.5,yaw_tolerance_rad=.25,alignment_enabled=False)
        n.target=dict(x=0.,y=0.,yaw=0.);n.target_ready=True
        n.now=lambda:2.;n.refresh_target=lambda:False;n.localized=lambda ns,**kwargs:True
        stamp=Time(nanoseconds=2_000_000_000).to_msg()
        n.odom={ns:NS(header=NS(stamp=stamp),twist=NS(twist=NS(linear=NS(x=0.,y=0.),angular=NS(z=0.)))) for ns in ('robot1','robot2')}
        n.buffer=NS(lookup_transform=lambda *a:NS(header=NS(stamp=stamp)))
        poses={'robot1/base_footprint':[.5,0.,math.pi],'robot2/base_footprint':[0.,.5,0.]}
        n.tf_pose=lambda frame,*a:poses[frame]
        u.dwell=JointDwell(.7,1.);u.dwell.start=1.
        u.navigation_after=0.;u.last_sample=None;u.last_event=-100.;u.arrived={'robot1','robot2'}
        with self.assertRaisesRegex(UnitFailure,'heading outside tolerance'):u.check_joint()
        self.assertEqual(u.arrived,{'robot1'});self.assertFalse(u.failed_parking)
        self.assertIsNone(u.dwell.start);self.assertFalse(u.condition_complete)
        self.assertAlmostEqual(abs(u.last['yaw_errors_rad'][1]),math.pi/2)
        poses['robot2/base_footprint'][2]=-math.pi/2;u.last_sample=None
        self.assertFalse(u.check_joint()['complete']);self.assertEqual(u.dwell.start,2.)

    def test_c1_heading_error_requests_local_correction(self):
        u,n,sample,_=self.timed_joint()
        n.tf_pose=lambda *a:[.5,0.,0.]
        result=sample(1.)
        self.assertTrue(result['needs_correction'])
        self.assertFalse(result['complete'])
        self.assertIsNone(u.dwell.start)

    def test_cooperative_optional_heading_keeps_distance_and_dwell_checks(self):
        u,n,sample,_=self.timed_joint()
        n.c['heading_required']=False
        n.tf_pose=lambda *a:[.5,0.,0.]
        result=sample(1.)
        self.assertFalse(result['needs_correction'])
        self.assertEqual(result['heading_ok'],[True,True])
        self.assertIsNotNone(u.dwell.start)
        n.tf_pose=lambda *a:[.75,0.,0.]
        result=sample(1.1)
        self.assertTrue(result['needs_correction'])
        self.assertIsNone(u.dwell.start)

    def test_c1_corrects_one_robot_with_shared_s1_geometry(self):
        u,n,sample,_=self.timed_joint()
        u.alignment_started=None
        n.tf_pose=lambda *a:[.5,0.,0.]
        sample(1.)
        n.states={ns:dict(phase='IDLE') for ns in ('robot1','robot2')}
        n.spin={ns:object() for ns in ('robot1','robot2')}
        n.wait=lambda predicate,*a: self.assertTrue(predicate())
        actions=[]
        n.action=lambda client,request,*a:(actions.append(request) or NS(status=4,result=NS(error_code=0)))
        result=u.correct_joint()
        self.assertEqual(result['kind'],'spin')
        self.assertEqual(len(actions),1)
        self.assertAlmostEqual(abs(actions[0].target_yaw),.6)
        self.assertIsNone(u.dwell.start)

    def test_c1_outside_circle_uses_bounded_forward_step(self):
        u,n,sample,_=self.timed_joint();u.alignment_started=None
        n.tf_pose=lambda *a:[.75,0.,math.pi]
        sample(1.)
        n.states={ns:dict(phase='IDLE') for ns in ('robot1','robot2')}
        n.advance={ns:object() for ns in ('robot1','robot2')}
        n.wait=lambda predicate,*a:self.assertTrue(predicate())
        actions=[]
        n.action=lambda client,request,*a:(actions.append(request) or NS(status=4,result=NS(error_code=0)))
        result=u.correct_joint()
        self.assertEqual(result['kind'],'forward')
        self.assertAlmostEqual(actions[0].target.x,.03)
        self.assertAlmostEqual(actions[0].speed,.03)

    def test_stop_request_is_handled_before_entering_ros_spin(self):
        import rclpy
        from edgeai_tasks.cooperative_rescue import CooperativeRescue
        from edgeai_tasks.single_rescue import Rescue
        for algorithm in (CooperativeRescue,Rescue):
            node=algorithm.__new__(algorithm)
            node.deadline=float('inf');node.now=lambda:0.;node.stop_requested=True;node.closing=False
            with patch.object(rclpy,'ok',return_value=True),patch.object(rclpy,'spin_once') as spin:
                with self.assertRaises(KeyboardInterrupt):node.wait(lambda:False)
                spin.assert_not_called()

    def joint(self):
        u=Units.__new__(Units);u.joint_robots=('robot1','robot2');u.task='cooperative_rescue';u.pending={};u.arrived=set();u.selected=[[0.,0.,0.],[1.,0.,0.]]
        u.navigation_deadlines={};u.condition_complete=False;u.failure_kind='initial';u.fatal_reason=None
        u.joint_check_started=None;u.joint_check_reason=None;u.joint_check_details={}
        u.failed_parking={}
        u.has_control=True
        u.node=NS(c=dict(navigation_timeout_s=180.,radius_m=.7,dwell_s=10.),nav={'robot1':Client(),'robot2':Client()},
            handles=[],check_owner=lambda:None,goal_pose=lambda p:PoseStamped(),event=lambda *a,**kw:None,
            states={'robot1':dict(phase='IDLE'),'robot2':dict(phase='IDLE')},
            get_clock=lambda:NS(now=lambda:NS(nanoseconds=2_000_000_000)))
        def wait(predicate,timeout):
            if not predicate():raise RuntimeError('transition not ready')
        u.node.wait=wait
        return u

    def test_first_task_checks_both_types_and_reports_missing_c1(self):
        from edgeai_tasks.rescue_policy import select_goal
        u=self.joint();u.task='find_targets';u.target_index=0
        u.required_targets=[dict(id=1,type='single'),dict(id=2,type='cooperative')]
        u.node.deadline=time.monotonic()+30
        u.node.c.update(normal_offset_m=.35,goal_source='detected_target')
        rows=[dict(id=1,type='single',x=1.,y=2.,yaw=0.,spread_m=.01)]
        u.node.select_current_goal=lambda:select_goal(u.node.c,dict(frame_id='map',targets=rows))
        u.invoke('select_target');self.assertEqual(u.goal['target_id'],1)
        self.assertFalse(u.invoke('next_target')['complete'])
        with self.assertRaisesRegex(ValueError,'cooperative'):u.invoke('select_target')
        rows.append(dict(id=2,type='cooperative',x=3.,y=2.,yaw=0.,spread_m=.01))
        u.invoke('select_target');self.assertEqual(u.goal['target_id'],2)
        self.assertTrue(u.invoke('next_target')['complete'])
        u.invoke('check_targets');self.assertTrue(u.condition_complete)

    def test_c1_missing_target_has_explicit_reason(self):
        u=self.joint();u.node.c['target_id']=2
        with self.assertRaisesRegex(UnitFailure,'Cooperative target not localized'):
            u.joint_target(dict(frame_id='map',targets=[]))

    def test_dispatches_both_without_waiting_for_first_result(self):
        u=self.joint();u.dispatch()
        self.assertEqual(set(u.pending),{'robot1','robot2'})
        self.assertTrue(all(not entry[1].done() for entry in u.pending.values()))

    def test_cooperative_dispatch_starts_with_closer_robot_and_keeps_parking_assignment(self):
        from edgeai_tasks.fleet_assignment import nearest_robots
        u=self.joint()
        poses={'robot1':dict(x=1.,y=0.),'robot2':dict(x=.2,y=0.),'robot3':dict(x=2.,y=0.)}
        u.node.rescue_dispatch_order=nearest_robots(poses,dict(x=0.,y=0.),2)
        u.dispatch()
        self.assertEqual(list(u.pending),['robot2','robot1'])
        self.assertEqual(u.pending['robot2'][2],u.selected[1])

    def test_failure_preserves_other_active_action_and_does_not_resend(self):
        u=self.joint();u.dispatch();healthy=u.pending['robot2'][0]
        u.pending['robot1'][0].finish(6,208)
        with self.assertRaises(UnitFailure):u.poll_navigation()
        u.cancel_navigation();u.dispatch()
        self.assertIs(u.pending['robot2'][0],healthy)
        self.assertEqual(healthy.cancellations,0)
        self.assertEqual(len(u.node.nav['robot2'].goals),1)
        self.assertEqual(len(u.node.nav['robot1'].goals),2)
        self.assertEqual(u.failed_parking['robot1'],[[0.,0.,0.]])

    def test_no_result_during_nav2_recovery_does_not_trigger_task_retry(self):
        u=self.joint();u.dispatch()
        for _ in range(5):self.assertFalse(u.poll_navigation()['complete'])
        self.assertEqual([h[0].cancellations for h in u.pending.values()],[0,0])

    def test_start_occupied_failure_does_not_blacklist_parking_goal(self):
        u=self.joint();u.dispatch();u.pending['robot1'][0].finish(6,ComputePathToPose.Result.START_OCCUPIED)
        with self.assertRaises(UnitFailure):u.poll_navigation()
        self.assertFalse(u.failed_parking)

    def test_arrived_robot_waits_while_other_navigates(self):
        u=self.joint();u.dispatch();u.pending['robot1'][0].finish()
        self.assertFalse(u.poll_navigation()['complete'])
        u.cancel_navigation();u.dispatch()
        self.assertEqual(len(u.node.nav['robot1'].goals),1)
        u.pending['robot2'][0].finish()
        self.assertTrue(u.poll_navigation()['complete'])
        self.assertFalse(u.condition_complete,'Navigation completion is not rescue success')

    def test_timeout_cancels_and_confirms_only_failed_robot(self):
        u=self.joint();u.dispatch();late=u.pending['robot1'][0];healthy=u.pending['robot2'][0]
        u.navigation_deadlines['robot1']=u.node.get_clock().now().nanoseconds/1e9-1
        with self.assertRaisesRegex(UnitFailure,'timeout'):u.poll_navigation()
        self.assertTrue(late.future.done());self.assertEqual(late.cancellations,1)
        self.assertEqual(healthy.cancellations,0)

    def test_external_cancellation_is_fatal_and_sticky(self):
        u=self.joint();u.node.deadline=time.monotonic()+30;u.dispatch();u.pending['robot1'][0].finish(5)
        with self.assertRaises(UnitFailure) as first:u.invoke('poll_navigation')
        self.assertEqual(first.exception.category,'fatal')
        with self.assertRaises(UnitFailure) as second:u.invoke('dispatch_navigation')
        self.assertEqual(second.exception.category,'fatal')

    def test_external_cancel_between_retry_units_cannot_be_discarded(self):
        u=self.joint();u.dispatch();u.pending['robot2'][0].finish(5)
        with self.assertRaises(UnitFailure) as error:u.cancel_navigation()
        self.assertEqual(error.exception.category,'fatal')
        u.cancel_navigation(True,shutting_down=True)
        self.assertFalse(u.pending)

    def test_ownership_loss_cannot_be_masked_by_region_fallback(self):
        u=self.joint();u.node.deadline=time.monotonic()+30
        def lost():raise RuntimeError('operator takeover')
        u.node.check_owner=lost
        with self.assertRaises(UnitFailure):u.invoke('dispatch_navigation')
        with self.assertRaises(UnitFailure) as error:u.invoke('inside_rescue_region')
        self.assertEqual(error.exception.category,'fatal')


    def test_success_requires_rescue_condition_confirmation(self):
        u=self.joint()
        with self.assertRaisesRegex(UnitFailure,'conditions'):u.record_success()

    def test_cancel_failure_still_attempts_authority_and_process_cleanup(self):
        u=self.joint();closed=[]
        def fail(*a,**kw):raise RuntimeError('cancel confirmation timeout')
        u.cancel_navigation=fail;u.node.close=lambda:closed.append('shutdown')
        u.node.destroy_node=lambda:closed.append('destroy')
        with self.assertRaisesRegex(RuntimeError,'cancel confirmation'):u.close()
        self.assertEqual(closed,['shutdown','destroy'])


    def test_c1_extra_settle_time_survives_dwell_reset(self):
        u=self.joint();u.node.c['settle_margin_s']=1.
        u.reset_dwell()
        self.assertEqual(u.dwell.duration,u.node.c['dwell_s']+1.)
        self.assertFalse(u.dwell.update(0.,[.5,.5]))
        for i in range(1,int(u.dwell.duration*10)):
            self.assertFalse(u.dwell.update(i/10,[.5,.5]))
        self.assertTrue(u.dwell.update(u.dwell.duration,[.5,.5]))













class ContinuousRescueTargets(unittest.TestCase):
    @staticmethod
    def registry(x, revision, epoch='mission'):
        return dict(frame_id='map', map_binding=dict(mode='slam_graph', finalized=False,
                    epoch=epoch, graph_revision=revision), targets=[
                    dict(id=10, x=x, y=0., yaw=0., confirmed=True, last_observed_ns=12)])

    def test_single_rescue_preserves_virtual_target_and_rejects_other_epoch(self):
        from edgeai_tasks.single_rescue import Rescue
        node = Rescue.__new__(Rescue)
        node.c = dict(continuous_mapping=True)
        virtual = dict(id=100000, virtual=True, x=4.)
        node.rescue_target_registry = self.registry(1., 1)
        node.rescue_target_registry['targets'].append(virtual)
        with patch.object(Rescue, 'read_live_target_registry',
                          side_effect=[self.registry(2., 2), self.registry(3., 3, 'other'),
                                       self.registry(1., 1)]):
            for _ in range(3):
                rows = node.read_target_registry()['targets']
                self.assertEqual(rows[0]['x'], 2.)
                self.assertEqual(rows[1], virtual)

    def test_cooperative_accepts_reprojection_without_new_observation(self):
        import json
        from tempfile import TemporaryDirectory
        from edgeai_tasks.cooperative_rescue import CooperativeRescue
        seed = self.registry(1., 1)
        with TemporaryDirectory() as directory:
            node = NS(c=dict(continuous_mapping=True, target_id=10), target=seed['targets'][0],
                      targets=seed, directory=Path(directory), event=Mock(), target_observation_floor=100)
            path = node.directory/'targets.json'
            path.write_text(json.dumps(self.registry(2., 2)))
            self.assertTrue(CooperativeRescue.refresh_target(node, force=True))
            self.assertEqual(node.target['x'], 2.)
            path.write_text(json.dumps(self.registry(3., 3, 'other')))
            self.assertFalse(CooperativeRescue.refresh_target(node, force=True))
            self.assertFalse(node.target_ready)
            self.assertEqual(node.target['x'], 2.)


class MixedRescueDispatch(unittest.TestCase):
    def test_constructor_uses_instruction_registry_for_cooperative_targets(self):
        import tempfile
        from edgeai_tasks.mixed_rescue import MixedRescueUnits
        registry = {'targets': [{'id': 10, 'x': 1., 'y': 2.}]}
        with tempfile.TemporaryDirectory() as directory:
            # MixedRescueUnits reads the cooperative goal checker from the generated Nav2 parameters.
            Path(directory, 'nav2-runtime.yaml').write_text('controller_server: {ros__parameters: {}}')
            def initialize(unit, config, factory):
                unit.directory = Path(directory)
                unit.c = config
                unit.robots = ()
                unit.children = {}
                unit.completed = {}
                unit.node = NS(executor=None)
                unit.data_nodes = []
                unit.now_ns = lambda: 1_000_000_000
            child = NS(node=NS(c={}),reset_dwell=Mock())
            with patch('edgeai_tasks.mixed_rescue.FleetRescueUnits.__init__', initialize), \
                 patch('edgeai_tasks.mixed_rescue.parking_geometry', return_value={}):
                unit = MixedRescueUnits(dict(task_timeout_s={'fleet_rescue': 30.}, fleet={'task_robots': {}},
                    required_targets=[dict(id=10, type='cooperative')],
                    requested_target_ids=[10], instruction_registry=registry),
                    lambda *args: child)
            self.assertIs(unit.cooperative_targets[10]['joint'].node.targets, registry)
            self.assertIn(child.node, unit.data_nodes)

    def test_instruction_dependencies_unlock_without_waiting_for_other_rescues(self):
        unit=self.scheduler()
        unit.c={'instruction_tasks':{'10':dict(requires_success=['target_1'])}}
        unit.completed={}
        self.assertFalse(unit.target_ready(10))
        unit.completed[1]={'success':True}
        self.assertTrue(unit.target_ready(10))
        self.assertNotIn(3,unit.completed)

    def test_instruction_scope_excludes_robot_before_generating_candidates(self):
        unit=self.scheduler()
        unit.c={'instruction_tasks':{'1':dict(robots=['robot2'])}}
        self.assertEqual(unit.rescue_options('robot1',dict(target_id=1),{}),[])

    def test_navigation_arrival_completes_without_rescue_dwell(self):
        unit=self.scheduler()
        unit.c={'instruction_tasks':{'1':dict(operation='navigate')}}
        unit.completed={}
        unit.held_assignments={'robot1':{}}
        unit.action_succeeded('robot1',{'goal':dict(target_id=1,x=2.,y=0.,yaw=0.)})
        self.assertTrue(unit.completed[1]['success'])
        self.assertNotIn(1,unit.remaining)
        self.assertNotIn('robot1',unit.held_assignments)

    def test_closer_ready_cooperative_target_competes_with_single_target(self):
        unit=self.scheduler()
        unit.c={'instruction_tasks':{'1':dict(robots=[]),'10':dict(robots=[])}}
        unit.completed={}
        unit.cooperative_id=None
        unit.cooperative_ids=[10]
        unit.joint.node.targets={'targets':[dict(id=10,x=2.,y=0.)]}
        unit.remaining[1].update(x=20.)
        self.assertTrue(unit.prefer_cooperative())
        unit.remaining[1].update(x=0.)
        self.assertFalse(unit.prefer_cooperative())

    def test_graph_correction_releases_parking_after_navigation_terminates(self):
        unit = self.scheduler()
        target = dict(x=1., y=0., yaw=0.)
        unit.joint.node.c['continuous_mapping'] = True
        unit.joint.node.target_ready = True
        unit.joint.node.target = target
        unit.joint.node.refresh_target = Mock()
        unit.joint.parking_target = dict(target, x=0.)
        unit.joint.reset_dwell = Mock()
        unit.check_joint_rescue = Mock()
        unit.cooperative_goals = {r: dict(target) for r in unit.robots}
        unit.cooperative_arrivals = {'robot1'}
        entry = {'cancel_reason': None}
        unit.pending = {'robot2': entry}
        unit._cancel = Mock()
        unit.advance_cooperative()
        unit._cancel.assert_called_once_with(entry, 'target_updated')
        self.assertFalse(unit.cooperative_arrivals)
        self.assertEqual(set(unit.cooperative_goals), {'robot2'})
        unit.pending.clear()
        unit.advance_cooperative()
        self.assertFalse(unit.cooperative_goals)

    def test_two_reserved_slots_are_not_replanned_even_before_dwell(self):
        unit=self.scheduler()
        unit.remaining.clear()
        unit.cooperative_goals={r:dict(x=i,y=0.,yaw=0.) for i,r in enumerate(unit.robots)}
        for arrivals in (set(), {'robot1'}, set(unit.robots)):
            unit.cooperative_arrivals=arrivals.copy()
            with patch('edgeai_tasks.mixed_rescue.parking_pairs') as pairs:
                unit.park_cooperative_robots(1.)
                pairs.assert_not_called()
            self.assertEqual(set(unit.cooperative_goals),set(unit.robots))
            self.assertEqual(unit.cooperative_arrivals,arrivals)

    def test_successful_arrival_resets_consecutive_navigation_failures(self):
        unit=self.scheduler()
        unit.cooperative_navigation_failures['robot1']=2
        unit.action_succeeded('robot1',{'goal':dict(cooperative=True,target_id=10)})
        self.assertEqual(unit.cooperative_navigation_failures['robot1'],0)
        self.assertTrue(unit.cooperative_available('robot1'))

    def test_unattributed_check_failure_keeps_both_parking_slots(self):
        unit=self.scheduler()
        unit.assignment_deadline=20.
        unit.cooperative_repairs=0
        unit.cooperative_goals={r:dict(x=i,y=0.,yaw=0.) for i,r in enumerate(unit.robots)}
        unit.cooperative_arrivals=set(unit.robots)
        unit.joint.failed_parking=set()
        unit.joint.invoke=Mock(side_effect=RuntimeError('Fresh pose unavailable'))
        unit.joint.reset_dwell=Mock()
        unit.check_joint_rescue(2.)
        self.assertEqual(set(unit.cooperative_goals),set(unit.robots))
        self.assertEqual(unit.cooperative_arrivals,set(unit.robots))
        self.assertEqual(unit.cooperative_repairs,1)

    def test_attributed_check_failure_releases_only_failed_robot(self):
        unit=self.scheduler()
        unit.assignment_deadline=20.
        unit.cooperative_repairs=0
        unit.cooperative_goals={r:dict(x=i,y=0.,yaw=0.) for i,r in enumerate(unit.robots)}
        unit.cooperative_arrivals=set(unit.robots)
        unit.joint.failed_parking={'robot2'}
        unit.joint.invoke=Mock(side_effect=RuntimeError('Robot2 correction failed'))
        unit.joint.reset_dwell=Mock()
        unit.check_joint_rescue(2.)
        self.assertEqual(set(unit.cooperative_goals),{'robot1'})
        self.assertEqual(unit.cooperative_arrivals,{'robot1'})

    def scheduler(self):
        from edgeai_tasks.mixed_rescue import MixedRescueUnits
        unit=MixedRescueUnits.__new__(MixedRescueUnits)
        unit.now_ns=lambda:1_000_000_000
        unit.c={}
        unit.completed={}
        unit.robots=('robot1','robot2')
        unit.map=object()
        unit.remaining={1:dict(x=2.,y=0.,target_id=1)}
        unit.held_assignments={}
        unit.pending={}
        unit.cooperative_arrivals=set()
        unit.cooperative_goals={}
        unit.cooperative_failures={}
        unit.cooperative_retry_at={}
        unit.retried_parking=set()
        unit.cooperative_navigation_failures={}
        unit.settings={'settle_s':.5}
        unit.states={r:{'phase':'IDLE'} for r in unit.robots}
        unit.enabled_robots=set(unit.robots)
        unit.member_ready=lambda r:r in unit.enabled_robots
        unit.settle_until={}
        unit.children={r:NS(node=NS(rescue_client=NS(server_is_ready=lambda:True))) for r in unit.robots}
        unit.cooperative_ids=[]
        unit.cooperative_id=10
        unit.joint_started=False
        unit.preempted_robot=None
        unit.accept_late_targets=True
        unit.joint=NS(reset_dwell=Mock(),node=NS(target={'id':10},footprint=[],c={},
                              nav={r:NS(server_is_ready=lambda:True) for r in unit.robots}))
        unit.pose=lambda r: dict(x=0. if r=='robot1' else 4.,y=0.,yaw=0.)
        # This fixture exercises one already-active target. Cross-target context
        # switching is covered by test_rescue_membership.CooperativeSlots.
        unit.context_target=10
        unit.cooperative_targets={10:{}}
        unit.target_context=lambda marker:nullcontext()
        unit.compatible=lambda *_:True
        unit.event=lambda *_a,**_kw:None
        return unit

    def test_free_robot_can_park_while_other_has_a_single_rescue(self):
        unit=self.scheduler()
        sent=[]
        unit._send=lambda robot,goal,pose,kind:sent.append((robot,goal,kind))
        pairs=[([1.5,0.,0.],[3.5,0.,0.]),([.5,0.,0.],[5.8,0.,0.]),
               ([.5,0.,0.],[7.,0.,0.])]
        poses={'robot1':dict(x=0.,y=0.,yaw=0.),'robot2':None}
        unit.pose=poses.get
        with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=pairs):
            unit.park_cooperative_robots(1.)
            self.assertFalse(sent)
            unit.held_assignments={'robot2':{'goal':unit.remaining[1]}}
            unit.park_cooperative_robots(1.)
            self.assertEqual(sent,[('robot1',unit.cooperative_goals['robot1'],'cooperative_parking')])
            self.assertEqual(sent[0][1]['x'],.5)
            self.assertNotIn('robot2',unit.cooperative_goals)
            unit.held_assignments.clear()
            unit.remaining.clear()
            poses['robot2']=dict(x=8.,y=0.,yaw=0.)
            unit.park_cooperative_robots(2.)
        self.assertEqual([r for r,_,_ in sent],['robot1','robot2'])
        self.assertEqual(sent[1][1]['x'],7.)

    def test_three_robots_share_dispatch_and_can_replace_a_failed_partner(self):
        unit=self.scheduler()
        unit.robots=('robot1','robot2','robot3')
        unit.enabled_robots.add('robot3')
        unit.states['robot3']={'phase':'IDLE'}
        unit.children['robot3']=NS(node=NS(rescue_client=NS(server_is_ready=lambda:True)))
        unit.joint.node.nav['robot3']=NS(server_is_ready=lambda:True)
        unit.remaining.clear()
        unit.cooperative_navigation_failures['robot1']=3
        # Spares start outside the slots; a robot already inside a slot is marked parked, not sent.
        poses={r:dict(x=x,y=0.,yaw=0.) for r,x in zip(unit.robots,(1.,4.,6.))}
        unit.pose=poses.get
        sent=[]
        unit._send=lambda robot,goal,pose,kind:sent.append(robot)
        with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=[([1.,0.,0.],[5.,0.,0.])]):
            unit.park_cooperative_robots(1.)
        self.assertEqual(set(sent),{'robot2','robot3'})
        unit.now_ns=lambda:1_000_000_000
        unit.joint.reset_dwell=lambda:None
        unit.joint.dwell=NS(start=None)
        for robot in sent:
            unit.action_succeeded(robot,{'goal':unit.cooperative_goals[robot]})
        self.assertEqual(unit.joint.navigation_after,1.)
        unit.assignment_deadline=20.
        unit.cooperative_repairs=0
        unit.joint.invoke=lambda action:dict(complete=False)
        unit.check_joint_rescue(2.)
        self.assertEqual(unit.joint.joint_robots,('robot2','robot3'))

    def test_start_occupied_retries_after_cooldown_without_an_available_spare(self):
        unit=self.scheduler()
        unit.remaining.clear()
        goal=dict(x=3.,y=0.,yaw=0.,target_id=10,cooperative=True)
        partner=dict(x=4.,y=0.,yaw=0.,target_id=10,cooperative=True)
        unit.cooperative_goals={'robot1':goal,'robot2':partner}
        unit.cooperative_arrivals={'robot2'}
        sent=[]
        unit._send=lambda r,g,p,k:sent.append((r,g,k))
        unit._failure('robot1',{'goal':goal,'record':{'error_code':205}},'start occupied')
        self.assertEqual(set(unit.cooperative_goals),{'robot2'})
        self.assertTrue(unit.ready_for_rescue('robot1'))
        with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=[([3.,0.,0.],[4.,0.,0.])]):
            unit.park_cooperative_robots(3.9)  # Failure at t=1 s plus start_fault_retry_s (3 s).
            self.assertFalse(sent)
            unit.park_cooperative_robots(4.)
        self.assertEqual(sent,[('robot1',goal,'cooperative_parking')])
        self.assertFalse(unit.cooperative_failures)

    def test_spare_replaces_failed_parking_robot_and_keeps_arrived_partner(self):
        unit=self.scheduler()
        unit.robots=('robot1','robot2','robot3')
        unit.enabled_robots.add('robot3')
        unit.states['robot3']={'phase':'IDLE'}
        unit.children['robot3']=NS(node=NS(rescue_client=NS(server_is_ready=lambda:True)))
        unit.joint.node.nav['robot3']=NS(server_is_ready=lambda:True)
        unit.remaining.clear()
        partner=dict(x=1.,y=0.,yaw=0.,target_id=10,cooperative=True)
        goal=dict(x=3.,y=0.,yaw=0.,target_id=10,cooperative=True)
        unit.cooperative_goals={'robot1':partner,'robot3':goal}
        unit.cooperative_arrivals={'robot1'}
        # The failed car is closer, but an available spare should take over.
        # Outside the parking tolerance: a start fault already at the slot counts as parked.
        unit.pose=lambda r:dict(x=2.5 if r=='robot3' else 0.,y=0.,yaw=0.)
        sent=[]
        unit._send=lambda r,g,p,k:sent.append(r)
        entry={'goal':goal,'record':{'error_code':205}}
        unit.pending['robot3']=entry
        with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=[([1.,0.,0.],[3.,0.,0.])]):
            unit.park_cooperative_robots(1.)
            self.assertFalse(sent)  # No replacement before navigation terminates.
            unit.pending.clear()
            unit._failure('robot3',entry,'start occupied')
            unit.park_cooperative_robots(3.)
            self.assertEqual(sent,['robot2'])
            unit.park_cooperative_robots(4.)
        self.assertEqual(sent,['robot2'])
        self.assertEqual(set(unit.cooperative_goals),{'robot1','robot2'})
        self.assertEqual(unit.cooperative_arrivals,{'robot1'})
        self.assertIs(unit.cooperative_goals['robot1'],partner)

    def test_replacement_respects_busy_disabled_and_instruction_scoped_robots(self):
        for blocked in ('busy','disabled','instruction_scope','another_target'):
            with self.subTest(blocked=blocked):
                unit=self.scheduler()
                unit.robots=('robot1','robot2','robot3')
                unit.enabled_robots.add('robot3')
                unit.states['robot3']={'phase':'IDLE'}
                unit.children['robot3']=NS(node=NS(rescue_client=NS(server_is_ready=lambda:True)))
                unit.joint.node.nav['robot3']=NS(server_is_ready=lambda:True)
                unit.remaining.clear()
                partner=dict(x=1.,y=0.,yaw=0.,target_id=10,cooperative=True)
                goal=dict(x=3.,y=0.,yaw=0.,target_id=10,cooperative=True)
                unit.cooperative_goals={'robot1':partner,'robot3':goal}
                unit.cooperative_arrivals={'robot1'}
                if blocked=='busy':unit.states['robot2']['phase']='ACTIVE'
                if blocked=='disabled':unit.enabled_robots.remove('robot2')
                if blocked=='instruction_scope':
                    unit.c={'instruction_tasks':{'10':{'robots':['robot1','robot3']}}}
                if blocked=='another_target':
                    unit.cooperative_targets[11]={'cooperative_goals':{'robot2':dict(partner,target_id=11)}}
                sent=[]
                unit._send=lambda r,g,p,k:sent.append(r)
                unit._failure('robot3',{'goal':goal,'record':{'error_code':205}},'start occupied')
                with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=[([1.,0.,0.],[3.,0.,0.])]):
                    unit.park_cooperative_robots(4.)  # After start_fault_retry_s.
                self.assertEqual(sent,['robot3'])
                self.assertEqual(unit.cooperative_arrivals,{'robot1'})

    def test_goal_occupied_is_reselected_without_waiting_for_a_peer(self):
        unit=self.scheduler()
        goal=dict(x=3.,y=0.,yaw=0.,target_id=10,cooperative=True)
        unit.cooperative_goals={'robot1':goal}
        unit._failure('robot1',{'goal':goal,'record':{'error_code':206}},'goal occupied')
        self.assertEqual(unit.cooperative_failures,{'robot1':[goal]})
        self.assertNotIn('robot1',unit.cooperative_goals)

    def test_late_target_is_added_only_from_the_finalized_mission_map(self):
        from tempfile import TemporaryDirectory
        unit=self.scheduler()
        unit.required={1:'single',2:'single'}
        unit.completed={}
        unit.skipped={}
        frozen={'frame_id':'map','map_binding':{'mode':'fixed_map','finalized':True,'epoch':7},
                'targets':[dict(id=1)]}
        observation=dict(id=2,type='single',x=2.,y=2.,yaw=0.)
        live=dict(frame_id='map',map_binding=dict(frozen['map_binding'],epoch=8),targets=[observation])
        node=NS(c={},target_registry=live,target_received=time.monotonic())
        node.read_target_registry=lambda **_:getattr(node,'rescue_target_registry',frozen)
        unit.map_binding=frozen['map_binding']
        unit.children={r:NS(node=node) for r in unit.robots}
        with TemporaryDirectory() as directory, patch(
                'edgeai_tasks.mixed_rescue.select_goal', return_value=dict(target_id=2,x=2.,y=2.)):
            unit.directory=Path(directory)
            unit.discover_single_targets()
            self.assertNotIn(2,unit.remaining)
            live['map_binding']['epoch']=7
            unit.discover_single_targets()
        self.assertIn(2,unit.remaining)
        self.assertEqual(node.rescue_target_registry['targets'],[dict(id=1),observation])

    def test_preemption_reserves_slot_until_navigation_terminates(self):
        unit=self.scheduler()
        unit.cooperative_goals={r: dict(x=p,y=0.,yaw=0.) for r,p in zip(unit.robots,(.5,3.5))}
        unit.pending={'robot1':{'cancel_reason':None},'robot2':{'cancel_reason':None}}
        unit.policy=NS(eligibility=lambda *_:'eligible')
        unit.rescue_options=lambda robot,goal,poses:[goal]
        canceled=[]
        def cancel(entry,reason):
            canceled.append(entry)
            entry['cancel_reason']=reason
        unit._cancel=cancel
        unit.joint_started=True
        unit.preempt_for_singles()
        self.assertFalse(canceled)
        unit.joint_started=False
        unit.preempt_for_singles()
        unit.preempt_for_singles()
        self.assertEqual(canceled,[unit.pending['robot1']])
        self.assertEqual(set(unit.cooperative_goals),set(unit.robots))
        unit.pending.pop('robot1')
        unit.check_joint_rescue=lambda _:None
        with patch('edgeai_tasks.fleet_rescue.FleetRescueUnits.advance_rescues'),patch.object(unit,'discover_single_targets'):
            unit.advance_rescues()
        self.assertEqual(set(unit.cooperative_goals),{'robot2'})

if __name__=='__main__':unittest.main()

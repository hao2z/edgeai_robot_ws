"""Callable peer-yield contracts, without Gazebo or live navigation servers."""
from concurrent.futures import Future
from pathlib import Path
import sys
import time
from types import SimpleNamespace as S
import unittest
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_navigation'))
from edgeai_nav.peer_yield import PeerYieldUnit


class PeerYieldTests(unittest.TestCase):
    def test_unknown_corridor_does_not_hide_peer_blockage(self):
        unit, node, _, _ = self.make_unit()
        # A frontier endpoint and the corridor are still unknown, not occupied.
        node.map.data = [-1 if 18 <= y <= 22 else value
                         for y in range(40) for value in node.map.data[y*50:(y+1)*50]]
        unit.diagnose([dict(robot='robot1', goal=[4.45, 2.05, 0.])])
        self.assertEqual(unit.context['peer'], 'robot2')
        node.c['yielding']['yield_allow_unknown'] = False
        with self.assertRaisesRegex(RuntimeError, 'No confirmed'):
            unit.diagnose([dict(robot='robot1', goal=[4.45, 2.05, 0.])])
        node.c['yielding']['yield_allow_unknown'] = True
        node.map.data[20*50+44] = 100
        with self.assertRaisesRegex(RuntimeError, 'No confirmed'):
            unit.diagnose([dict(robot='robot1', goal=[4.45, 2.05, 0.])])

    def make_unit(self):
        grid = S(info=S(resolution=.1,width=50,height=40,
            origin=S(position=S(x=0.,y=0.),orientation=S(x=0.,y=0.,z=0.,w=1.))),
            data=[0 if x<18 or x>32 or 18<=y<=22 else 100 for y in range(40) for x in range(50)])
        settings=dict(enabled=True,yield_body_radius_m=.15,yield_max_cells=20000,
            yield_max_attempts=2,yield_sample_spacing_m=.2,yield_min_distance_m=1.,
            yield_max_distance_m=3.,yield_requester_clearance_m=1.,yield_route_clearance_m=.5,
            yield_max_candidates=20,yield_navigation_timeout_s=90.)
        poses={'robot1':[.55,2.05,0.],'robot2':[2.55,2.05,0.]}
        twist=S(linear=S(x=0.,y=0.),angular=S(z=0.))
        odom=S(header=S(stamp=S(sec=1,nanosec=0)),twist=S(twist=twist))
        events=[]
        n=S(robots=tuple(poses),c=dict(yielding=settings,max_data_age_s=.5),map=grid,odom={r:odom for r in poses},
            states={r:dict(phase='IDLE') for r in poses},handles=[],footprint=[[-.1,-.1],[.1,-.1],[.1,.1],[-.1,.1]])
        n.now=lambda:1.;n.check_owner=lambda:None;n.begin_yield=lambda peer:None
        n.tf_pose=lambda frame:list(poses['robot2' if frame.startswith('robot2/') else 'robot1'])
        n.event=lambda phase,**data:events.append((phase,data))
        unit=PeerYieldUnit(n,{})
        return unit,n,poses,events

    def test_only_actual_peer_blockage_creates_yield_context(self):
        u,n,poses,_=self.make_unit()
        u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        self.assertEqual(u.context['peer'],'robot2')
        poses['robot2']=[1.,1.,0.]
        with self.assertRaisesRegex(RuntimeError,'No confirmed'):u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        self.assertIsNone(u.context)

    def test_far_peer_is_not_evaluated_for_blockage(self):
        unit, node, _, events = self.make_unit()
        node.c['yielding']['yield_nearby_radius_m'] = 1.4
        with self.assertRaisesRegex(RuntimeError, 'No confirmed'):
            unit.diagnose([dict(robot='robot1', goal=[4.45,2.05,0.])])
        self.assertEqual(len(events), 1)
        phase, details = events[0]
        self.assertEqual(phase, 'BLOCKAGE_PEERS')
        self.assertEqual(details['peers'], [])
        self.assertEqual(details['skipped']['robot2'],
                         dict(reason='outside_range', distance_m=2.0))

    def test_continue_after_actual_navigation_failure_retains_peer_without_circle_recheck(self):
        unit,node,poses,events=self.make_unit()
        unit.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        previous=unit.context
        poses['robot2']=[1.,1.,0.]
        with self.assertRaisesRegex(RuntimeError,'No confirmed'):
            unit.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        unit.continue_yield(previous)
        self.assertEqual(unit.context['candidates'],('robot2',))
        self.assertEqual(unit.context['peers']['robot2'],poses['robot2'])
        self.assertEqual(events[-1][0],'YIELD_CONTINUED')
        node.c['yielding']['yield_nearby_radius_m']=.1
        with self.assertRaisesRegex(RuntimeError,'no longer nearby'):
            unit.continue_yield(previous)

    def test_missing_peer_pose_is_reported_in_diagnosis(self):
        unit, node, _, events = self.make_unit()
        original = node.tf_pose
        def lookup(frame):
            if frame.startswith('robot2/'):
                raise RuntimeError('Yield TF stale: '+frame)
            return original(frame)
        node.tf_pose = lookup
        with self.assertRaisesRegex(RuntimeError, 'No confirmed'):
            unit.diagnose([dict(robot='robot1', goal=[4.45,2.05,0.])])
        self.assertEqual(events[0][1]['skipped']['robot2']['reason'], 'pose_unavailable')
        self.assertIn('Yield TF stale', events[0][1]['skipped']['robot2']['detail'])

    def test_active_peer_cannot_be_ordered_to_yield(self):
        u,n,_,_=self.make_unit();n.states['robot2']['phase']='NAVIGATING'
        u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        self.assertEqual(u.context['peer'],'robot2')
        with self.assertRaisesRegex(RuntimeError,'idle peer'):u.select()

    def test_stopped_active_requester_can_request_idle_peer_yield(self):
        u,n,_,_=self.make_unit();n.states['robot1']['phase']='ACTIVE'
        u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        self.assertEqual(u.context['peer'],'robot2')

    def test_native_rejection_consumes_attempt_without_dispatch(self):
        u,n,_,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        n.goal_pose=lambda p:p;n.plan={'robot2':object()}
        n.action=lambda *args:S(status=6,result=S(error_code=208,path=S(poses=[])))
        with self.assertRaisesRegex(RuntimeError,'Native planner'):u.select()
        self.assertEqual(u.attempts['robot2'],1)
        self.assertEqual(u.pending,{})
        self.assertEqual(n.handles,[])

    def test_selection_does_not_require_stopped_requester_or_peer_odometry(self):
        u,n,_,_=self.make_unit()
        n.states['robot1']['phase']='ACTIVE'
        n.odom.clear()
        u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        n.goal_pose=lambda p:p;n.plan={'robot2':object()}
        n.action=lambda *args:S(status=4,result=S(error_code=0,path=S(poses=[object()],header=S(frame_id='map'))))
        u.select()
        self.assertIn('yield_goal',u.context)

    def completed(self,u,n,poses,after,status=4):
        future=Future();future.set_result(S(status=status,result=S(error_code=0)))
        handle=object();u.pending['robot2']=(handle,future,[1.,1.,0.]);n.handles.append(handle)
        poses['robot2']=after
        return u.poll()

    def test_success_is_not_overturned_by_unchanged_tf_or_blocked_approximate_route(self):
        u,n,poses,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        result=self.completed(u,n,poses,poses['robot2'])
        self.assertTrue(result['complete'])
        self.assertFalse(result['route_released'])
        self.assertEqual(u.pending,{})

    def test_stale_tf_after_success_is_diagnostic_and_cleans_pending_action(self):
        u,n,poses,events=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        def stale(_):raise RuntimeError('Yield TF stale: robot2/base_footprint')
        n.tf_pose=stale
        result=self.completed(u,n,poses,poses['robot2'])
        self.assertTrue(result['complete']);self.assertIsNone(result['route_released'])
        self.assertTrue(events[-1][1]['success'])
        self.assertIn('Yield TF stale',events[-1][1]['diagnostic_reason'])
        self.assertFalse(u.pending);self.assertFalse(n.handles)

    def test_navigation_failure_does_not_read_tf_or_report_success(self):
        u,n,poses,events=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        n.tf_pose=lambda _:self.fail('Failed navigation should not require TF')
        with self.assertRaisesRegex(RuntimeError,'Yield navigation failed'):
            self.completed(u,n,poses,poses['robot2'],6)
        self.assertFalse(events[-1][1]['success']);self.assertFalse(u.pending)

    def test_measured_yield_releases_route_and_cleans_action(self):
        u,n,poses,events=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        self.assertTrue(self.completed(u,n,poses,[1.2,1.,0.])['complete'])
        self.assertTrue(events[-1][1]['route_released'])
        self.assertEqual(n.handles,[])

    def test_external_cancel_is_fatal(self):
        u,n,poses,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        with self.assertRaises(RuntimeError) as error:self.completed(u,n,poses,poses['robot2'],5)
        self.assertEqual(error.exception.category,'fatal')

    def test_yield_uses_position_navigation_and_registers_pending_action(self):
        u,n,poses,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        # Motion samples can change while native planning runs; they must not
        # revoke an idle peer's verified yielding request.
        n.odom['robot1'].twist.twist.angular.z=.2
        n.now=lambda:100.
        u.context['yield_goal']=[1.2,1.,0.]
        result=Future();sent=Future()
        handle=S(accepted=True,get_result_async=lambda:result)
        sent.set_result(handle)
        requests=[]
        u.navigation['robot2']=S(server_is_ready=lambda:True,
            send_goal_async=lambda goal:(requests.append(goal) or sent))
        n.goal_pose=lambda p:__import__('geometry_msgs.msg',fromlist=['PoseStamped']).PoseStamped()
        n.wait=lambda predicate,*args:self.assertTrue(predicate())
        self.assertFalse(u.dispatch()['complete'])
        self.assertEqual(u.pending['robot2'][0],handle)
        self.assertEqual(n.handles,[handle])
        self.assertEqual(len(requests),1)

    def test_paused_ros_time_keeps_yield_navigation_active(self):
        u,n,poses,_=self.make_unit()
        u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        u.context['deadline']=n.now()+90.
        handle=S(cancel_goal_async=lambda:self.fail('Premature wall-clock cancellation'))
        u.pending['robot2']=(handle,Future(),[1.,1.,0.])
        with patch('time.monotonic',return_value=100000.):
            self.assertFalse(u.poll()['complete'])

    def test_timeout_requires_confirmed_terminal_before_retry(self):
        u,n,poses,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        u.context['deadline']=n.now()-1
        result=Future();cancel=Future();cancel.set_result(S())
        def cancel_goal():
            result.set_result(S(status=5));return cancel
        handle=S(cancel_goal_async=cancel_goal)
        u.pending['robot2']=(handle,result,[1.,1.,0.]);n.handles.append(handle)
        n.wait=lambda predicate,*args:self.assertTrue(predicate())
        with self.assertRaisesRegex(RuntimeError,'timed out'):u.poll()
        self.assertEqual(u.pending,{})
        self.assertEqual(n.handles,[])

    def test_unknown_timeout_terminal_is_fatal_and_keeps_handle_for_cleanup(self):
        u,n,poses,_=self.make_unit();u.diagnose([dict(robot='robot1',goal=[4.45,2.05,0.])])
        u.context['deadline']=n.now()-1
        result=Future();handle=S(cancel_goal_async=lambda:Future())
        u.pending['robot2']=(handle,result,[1.,1.,0.]);n.handles.append(handle)
        def timeout(*args):raise RuntimeError('terminal unavailable')
        n.wait=timeout
        with self.assertRaises(RuntimeError) as error:u.poll()
        self.assertEqual(error.exception.category,'fatal')
        self.assertIn('robot2',u.pending)
        self.assertEqual(n.handles,[handle])


if __name__=='__main__':unittest.main()

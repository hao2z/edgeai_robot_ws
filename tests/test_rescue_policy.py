"""Rescue-region acceptance and cancellation ownership; no simulator required."""
import math
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import numpy as np
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from edgeai_autonomy.midterm_policy import rescue_arrival, footprint_clear, NavigationProgress, departure_plan, route_available
from edgeai_autonomy.midterm_rescue import Rescue, RobotState


def sample(x=0.,y=.35,heading=0.,sigma=.03):
    return {'x':x,'y':y,'yaw':heading,'position_sigma_m':sigma,'valid':True,'stationary':True}


NORMAL={'name':'S1','type':'normal','center':[0.,0.],'radius':.5}
COOP={'name':'C1','type':'cooperative','center':[0.,0.],'radius':.7}


class RescuePolicyTests(unittest.TestCase):
    def test_second_robot_waits_five_seconds_and_for_clear_departure_space(self):
        odom=Odometry()
        state=SimpleNamespace(clock=0.,event=Mock(),robots=[
            SimpleNamespace(sample=lambda:sample(.55,.7)),
            SimpleNamespace(sample=lambda:sample(1.1,.565) if state.clock<9. else sample(1.5,1.3),odom=odom)])
        state.now=lambda:state.clock
        def tick():
            state.clock+=1.
            if state.clock>=2.:odom.pose.pose.position.x=.04
        state.tick=tick
        def departure(index,force=False):
            self.assertEqual(index,0);self.assertGreaterEqual(state.clock,7.)
            self.assertTrue(force)
            if False:yield
            return True
        def navigation(index,*args):
            self.assertEqual(index,0)
            if False:yield
            return True
        state.departure_task=departure;state.navigate_task=navigation
        self.assertEqual(Rescue.drive(state,[Rescue.cooperative_prepare_task(state,[(0.,0.,0.),(1.,1.,0.)])]),[True])
        self.assertEqual(state.clock,9.)

    def test_departure_preflights_straight_path_and_stops_after_leaving_wall(self):
        grid=np.zeros((120,120),dtype=int);grid[:2,:]=100
        plan=departure_plan(grid,.025,(0.,0.),(1.1,.35,math.pi/2))
        self.assertTrue(plan['needed']);self.assertAlmostEqual(plan['goal'][1],.6)
        position=sample(1.1,.35,math.pi/2);command=[0.]
        robot=SimpleNamespace(sample=lambda:position,
            stop=SimpleNamespace(publish=lambda m:command.__setitem__(0,m.linear.x)))
        state=SimpleNamespace(robots=[robot],clock=0.,parked=set(),event=Mock(),map_data=grid,
                              map_origin=(0.,0.),grid=SimpleNamespace(info=SimpleNamespace(resolution=.025)))
        state.now=lambda:state.clock
        def tick():
            state.clock+=.1;position['y']+=command[0]*.1
        state.tick=tick
        self.assertEqual(Rescue.drive(state,[Rescue.departure_task(state,0)]),[True])
        self.assertGreater(position['y'],.56);self.assertEqual(command[0],0.)
        grid[24:27,:]=100
        self.assertIsNone(departure_plan(grid,.025,(0.,0.),(1.1,.35,math.pi/2))['goal'])

    def test_saved_costmap_distinguishes_blocked_route_from_free_route(self):
        root=Path(__file__).resolve().parents[1]/'artifacts/midterm_20261112_072537/part2/diagnostics'
        if not root.exists():self.skipTest('Local recorded run is not tracked')
        answers=[]
        for snapshot in sorted(root.glob('snapshot_*navigation_failed')):
            m=json.loads((snapshot/'snapshot.json').read_text())['maps']['/robot2/global_costmap/costmap']
            grid=np.load(snapshot/m['file'])['data']
            answers.append(route_available(grid,m['resolution'],m['origin_xyz'][:2],(1.11,.47),(4.4616,1.3531)))
        self.assertEqual(answers,[False,False,True])

    def test_route_wait_resumes_when_peer_corridor_opens(self):
        grid=np.zeros((60,60),dtype=int);grid[:,25]=100
        g=SimpleNamespace(data=grid.flatten(),header=SimpleNamespace(stamp=SimpleNamespace(sec=0,nanosec=0)),
            info=SimpleNamespace(height=60,width=60,resolution=.05,origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.))))
        robot=SimpleNamespace(costmap=g,sample=lambda:sample(.6,.6,0.),stop=Mock())
        state=SimpleNamespace(robots=[robot],clock=0.,event=Mock())
        state.now=lambda:state.clock
        def tick():
            state.clock+=1.;g.header.stamp.sec=int(state.clock)
            if state.clock>=3.:grid[:,25]=0;g.data=grid.flatten()
        state.tick=tick
        self.assertEqual(Rescue.drive(state,[Rescue.wait_route_task(state,0,(2.,2.,0.))]),[True])
        self.assertEqual(state.clock,3.)
        self.assertEqual(state.event.call_args.args[0],'route_available')

    def test_nav2_zero_initialization_and_recovery_feedback_are_not_progress_baselines(self):
        rule=NavigationProgress(0.)
        for stamp,distance in [(0.,0.),(1.,8.),(10.,7.),(19.,0.),(21.,6.),(31.,5.)]:
            self.assertIsNone(rule.update(stamp,distance))
        self.assertEqual(rule.update(51.,5.),'no_progress')

    def test_recorded_moving_run_is_not_cancelled_at_twenty_seconds(self):
        root=Path(__file__).resolve().parents[1]/'artifacts/midterm_20261112_071722/part2'
        if not root.exists():self.skipTest('Local recorded run is not tracked')
        events=[json.loads(l) for l in (root/'rescue_events.jsonl').read_text().splitlines()]
        feedback=[json.loads(l) for l in (root/'action_feedback.jsonl').read_text().splitlines()]
        starts=[e['sim_time'] for e in events if e['state']=='navigating']
        for start,end in zip(starts,starts[1:]+[62.]):
            rule=NavigationProgress(start)
            for row in feedback:
                if start<=row['sim_time']<end:
                    self.assertIsNone(rule.update(row['sim_time'],row['distance_remaining']))

    def test_parallel_scheduler_advances_both_and_closes_sibling_on_failure(self):
        state=SimpleNamespace(tick=Mock());state.now=lambda:float(state.tick.call_count);order=[]
        def task(name,success=True):
            try:
                order.append(name+'_start');yield
                order.append(name+'_finish');return success
            finally:order.append(name+'_closed')
        self.assertEqual(Rescue.drive(state,[task('one'),task('two')]),[True,True])
        self.assertLess(order.index('two_start'),order.index('one_finish'))
        order.clear()
        self.assertEqual(Rescue.drive(state,[task('one',False),task('two')]),[False,False])
        self.assertIn('two_closed',order)

    def test_both_robot_markers_use_map_coordinates_and_distinct_colors(self):
        from edgeai_autonomy.fleet import robot_markers
        from builtin_interfaces.msg import Time
        from visualization_msgs.msg import Marker
        markers=robot_markers([sample(1.,2.),sample(3.,4.)],Time()).markers
        bodies=[m for m in markers if m.type==Marker.CUBE and m.action==Marker.ADD]
        self.assertEqual(len(bodies),2)
        self.assertEqual([m.header.frame_id for m in bodies],['map','map'])
        self.assertEqual([m.ns for m in bodies],['robot1','robot2'])
        self.assertEqual([m.pose.position.x for m in bodies],[1.,3.])
        self.assertNotEqual(bodies[0].color,bodies[1].color)

    def test_normal_arrival_accepts_arbitrary_heading_but_requires_uncertainty_margin(self):
        self.assertTrue(rescue_arrival(sample(heading=2.1),NORMAL,(0.,.37,-math.pi/2)))
        self.assertFalse(rescue_arrival(sample(y=.45),NORMAL,(0.,.37,0.)))
        self.assertFalse(rescue_arrival(sample(sigma=.12),NORMAL,(0.,.37,0.)))
        self.assertFalse(rescue_arrival(dict(sample(),valid=False),NORMAL,(0.,.37,0.)))

    def test_cooperative_arrival_preserves_slot_orientation_and_peer_clearance(self):
        pose=(-.4,.35,-math.pi/2);other=(.4,.35,-math.pi/2)
        own=sample(*pose);peer=sample(*other)
        self.assertTrue(rescue_arrival(own,COOP,pose,peer,other))
        self.assertFalse(rescue_arrival(dict(own,yaw=0.),COOP,pose,peer,other))
        self.assertFalse(rescue_arrival(own,COOP,pose,sample(.2,.35),other))
        self.assertFalse(rescue_arrival(own,COOP,pose,peer,(.2,.35,0.)))
        self.assertFalse(rescue_arrival(own,COOP,pose,dict(peer,x=float('nan')),other))

    def test_current_orientation_footprint_rejects_obstacles_unknown_and_map_edges(self):
        grid=np.zeros((50,50),dtype=int)
        self.assertTrue(footprint_clear(grid,.05,(0.,0.),(1.,1.,0.)))
        grid[20,25]=100
        self.assertFalse(footprint_clear(grid,.05,(0.,0.),(1.,1.,0.)))
        self.assertTrue(footprint_clear(grid,.05,(0.,0.),(1.,1.,math.pi/2)))
        grid[20,25]=-1
        self.assertFalse(footprint_clear(grid,.05,(0.,0.),(1.,1.,0.)))
        self.assertFalse(footprint_clear(grid,.05,(0.,0.),(.1,.1,0.)))

    def test_oscillation_does_not_reset_progress_and_budget_uses_simulation_time(self):
        rule=NavigationProgress(10.)
        self.assertIsNone(rule.update(10.,1.))
        self.assertIsNone(rule.update(20.,1.1))
        self.assertEqual(rule.update(30.,1.),'no_progress')
        rule=NavigationProgress(0.,timeout=40.)
        for t in (0.,10.,20.,30.):self.assertIsNone(rule.update(t,2.-t*.04))
        self.assertEqual(rule.update(40.,.4),'navigation_timeout')

    def test_localization_requires_recent_amcl_even_when_robot_stops(self):
        odom=Odometry();odom.header.stamp.sec=30
        amcl=PoseWithCovarianceStamped();amcl.header.stamp.sec=29
        amcl.pose.covariance[0]=amcl.pose.covariance[7]=.0025;amcl.pose.covariance[35]=.005
        tf=TransformStamped();tf.header.stamp.sec=30;tf.transform.rotation.w=1.
        state=SimpleNamespace(odom=odom,amcl=amcl,tf=SimpleNamespace(lookup_transform=lambda *a:tf),
                              get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(nanoseconds=30_000_000_000)))
        self.assertTrue(RobotState.sample(state)['valid'])
        self.assertAlmostEqual(RobotState.sample(state)['position_sigma_m'],.05)
        amcl.pose.covariance[35]=-6.705747068735833e-14
        self.assertTrue(RobotState.sample(state)['valid'])
        amcl.pose.covariance[35]=-.001
        self.assertFalse(RobotState.sample(state)['valid'])
        amcl.pose.covariance[35]=.005
        odom.header.stamp.nanosec=20_000_000
        self.assertTrue(RobotState.sample(state)['valid'])
        odom.header.stamp.nanosec=60_000_000
        self.assertFalse(RobotState.sample(state)['valid'])
        odom.header.stamp.nanosec=0
        amcl.header.stamp.sec=27
        self.assertFalse(RobotState.sample(state)['valid'])
        amcl.header.stamp.sec=29;tf.transform.translation.x=float('nan')
        self.assertFalse(RobotState.sample(state)['valid'])

    def test_cooperative_hold_waits_until_both_stop_and_keeps_logging_bounded(self):
        state=SimpleNamespace(clock=0.,event=Mock())
        state.now=lambda:state.clock
        def tick():state.clock+=.1
        state.tick=tick
        state.robots=[SimpleNamespace(sample=lambda:sample(-.4,.35),stop=Mock()),
                      SimpleNamespace(sample=lambda:dict(sample(.4,.35),stationary=state.clock>=5.),stop=Mock())]
        self.assertTrue(Rescue.hold(state,COOP,[0,1]))
        last=state.event.call_args
        self.assertEqual(last.args[0],'rescue_completed')
        self.assertGreaterEqual(last.kwargs['since'],5.)
        self.assertGreaterEqual(state.clock-last.kwargs['since'],10.)
        samples=[c for c in state.event.call_args_list if c.args[0]=='hold_sample']
        self.assertLessEqual(len(samples),20)

    @patch('edgeai_autonomy.midterm_rescue.feedback_logger',return_value=None)
    def test_region_arrival_cancels_and_waits_before_stop(self, feedback):
        state,robot,order=self.navigation_fixture(sample(2.,2.35,2.1))
        target=dict(NORMAL,center=[2.,2.])
        self.assertTrue(Rescue.navigate(state,0,(2.,2.37,-math.pi/2),target))
        self.assertLess(order.index('cancel'),order.index('terminal_ack'))
        self.assertLess(order.index('terminal_ack'),order.index('stop'))
        self.assertEqual(state.parked,{0})
        self.assertEqual(state.handles,[])

    @patch('edgeai_autonomy.midterm_rescue.feedback_logger',return_value=None)
    def test_no_progress_returns_failure_for_next_parking_plan(self, feedback):
        state,robot,order=self.navigation_fixture(sample(1.,1.))
        self.assertFalse(Rescue.navigate(state,0,(2.,2.37,0.),dict(NORMAL,center=[2.,2.])))
        self.assertEqual(state.event.call_args.kwargs['reason'],'no_progress')
        self.assertLess(state.clock,25.)
        self.assertEqual(state.handles,[])
        self.assertFalse(state.parked)

    def navigation_fixture(self, position):
        order=[];state=SimpleNamespace(clock=0.,parked=set(),handles=[],output=None,
            now=lambda:state.clock,event=Mock(),map_data=np.zeros((100,100),dtype=int),map_origin=(0.,0.),
            grid=SimpleNamespace(info=SimpleNamespace(resolution=.05)))
        robot=SimpleNamespace(sample=lambda:position,stop=SimpleNamespace(publish=lambda msg:order.append('stop')))
        result=SimpleNamespace(done=lambda:state.cancelled,result=lambda:SimpleNamespace(status=5,result=SimpleNamespace()))
        state.cancelled=False
        def cancel():
            order.append('cancel');state.cancelled=True
            return SimpleNamespace(done=lambda:True)
        handle=SimpleNamespace(accepted=True,get_result_async=lambda:result,cancel_goal_async=cancel)
        robot.nav=SimpleNamespace(send_goal_async=lambda *a,**k:SimpleNamespace(done=lambda:True,result=lambda:handle))
        state.robots=[robot,SimpleNamespace(sample=lambda:sample(4.,4.))]
        state.get_clock=lambda:SimpleNamespace(now=lambda:SimpleNamespace(to_msg=lambda:Odometry().header.stamp))
        def wait(predicate,seconds,label):
            self.assertTrue(predicate())
            if label=='cancelled navigation result':order.append('terminal_ack')
        state.wait=wait
        def tick():state.clock+=1.
        state.tick=tick
        return state,robot,order

    @patch('edgeai_autonomy.midterm_rescue.feedback_logger',return_value=None)
    def test_cooperative_heading_cannot_convert_initial_zero_to_false_baseline(self, feedback):
        position=sample(1.,1.,0.)
        state,robot,order=self.navigation_fixture(position)
        original_send=robot.nav.send_goal_async;callbacks=[]
        def send(goal,feedback_callback):
            callbacks.append(feedback_callback)
            feedback_callback(SimpleNamespace(feedback=SimpleNamespace(distance_remaining=0.)))
            return original_send(goal)
        robot.nav.send_goal_async=send
        def tick():
            state.clock+=1.
            distance=0. if state.clock==1. else 6.-state.clock*.08
            callbacks[0](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=distance)))
            if state.clock>=35.:position.update(x=1.6,y=2.35,yaw=-math.pi/2)
        state.tick=tick
        self.assertTrue(Rescue.navigate(state,0,(1.6,2.35,-math.pi/2),dict(COOP,center=[2.,2.]),(2.4,2.35,0.)))
        self.assertEqual(state.clock,35.)

    @patch('edgeai_autonomy.midterm_rescue.feedback_logger',return_value=None)
    def test_detour_uses_path_progress_instead_of_straight_line_distance(self, feedback):
        position=sample(1.,1.)
        state,robot,order=self.navigation_fixture(position)
        original_send=robot.nav.send_goal_async
        callbacks=[]
        def send(goal,feedback_callback):
            callbacks.append(feedback_callback)
            return original_send(goal)
        robot.nav.send_goal_async=send
        def tick():
            state.clock+=1.
            # Straight-line distance grows for 35 seconds, but the route shortens.
            position['x']=1.-state.clock*.03
            callbacks[0](SimpleNamespace(feedback=SimpleNamespace(distance_remaining=6.-state.clock*.08)))
            if state.clock>=35.:position.update(x=2.,y=2.35)
        state.tick=tick
        self.assertTrue(Rescue.navigate(state,0,(2.,2.37,0.),dict(NORMAL,center=[2.,2.])))
        self.assertEqual(state.clock,35.)


if __name__=='__main__':unittest.main()

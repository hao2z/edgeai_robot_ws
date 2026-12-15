import math
from dataclasses import replace
from unittest import TestCase
from unittest.mock import patch

from builtin_interfaces.msg import Time
import numpy as np

from edgeai_autonomy.fleet import fleet_scan, robot_markers
from edgeai_autonomy.stage_contract import RobotState, Target
from edgeai_autonomy.stage2 import evaluate, start_poses, stationary
from edgeai_autonomy.stage2_policy import ParkingPlanner, Plan, SharedHold, Slot
from edgeai_autonomy.stage2_rescue import Stage2Rescue
from edgeai_autonomy.midterm_rescue import Rescue
from types import SimpleNamespace
from unittest.mock import Mock


def state(i, t, x=.3, y=0., status='holding'):
    return RobotState(f'robot_{i}', 'test', status, t, True, x, y, 0., 0., 0.)


class HoldTests(TestCase):
    def setUp(self):
        self.target = Target('marker_7',7,'cooperative',0.,0.,2)
        self.hold = SharedHold(self.target)

    def test_exact_common_circle_and_time(self):
        for i in range(101):
            t=i/10
            self.assertEqual(self.hold.update(t,'a',[state(1,t,.7),state(2,t,-.7)]),i==100)

    def test_distinct_robots_required(self):
        for i in range(110):
            t=i/10
            self.assertFalse(self.hold.update(t,'a',[state(1,t)]))
            self.assertFalse(self.hold.update(t,'a',[state(1,t),state(1,t)]))

    def test_nonoverlapping_intervals(self):
        for i in range(180):
            t=i/10
            team=[state(1,t,.4 if t<=11 else .71),state(2,t,-.5 if t>6 else -.71)]
            self.assertFalse(self.hold.update(t,'a',team))

    def test_motion_stale_fault_swap_and_reassignment_reset(self):
        for change in ('motion','turn','stale','fault','swap','reassign','missing'):
            hold=SharedHold(self.target)
            for i in range(112):
                t=i/10
                a,b=state(1,t),state(2,t,-.3)
                if i==80:
                    if change=='motion':b=replace(b,linear_mps=.1)
                    if change=='turn':b=replace(b,angular_radps=.04)
                    if change=='stale':b=replace(b,sample_s=t-1.)
                    if change=='fault':b=replace(b,status='fault')
                    if change=='swap':b=replace(b,robot_id='robot_4')
                    if change=='missing':continue
                if change=='missing' and 81<=i<=84:continue
                key='b' if change=='reassign' and i>=80 else 'a'
                self.assertFalse(hold.update(t,key,[a,b]),change)

    def test_normal_rollback_and_delayed_odom(self):
        rule=SharedHold(Target('marker_1',1,'normal',0.,0.,1))
        for i in range(100):
            rule.update(i/10,'a',[state(1,i/10,.5)])
        self.assertFalse(rule.update(10.,'a',[state(1,9.9,.5)]))
        self.assertFalse(rule.update(9.8,'a',[state(1,9.8,.5)]))
        self.assertFalse(rule.update(9.9,'a',[state(1,9.9,.501)]))
        self.assertIsNone(rule.since)


class FleetTests(TestCase):
    def setUp(self):
        self.grid = np.zeros((60,60), dtype=int)
        self.grid[[0,-1],:] = self.grid[:,[0,-1]] = 100
        self.bundle = dict(map_data=self.grid, resolution=.1, origin=[0.,0.,0.], robots=None,
                           targets=[dict(id=7,type='cooperative',frame_id='map',position=[4.,3.,.3],normal=[-1.,0.,0.])])
        self.states = [state(i+1, 0., 1., 1.+i, 'idle') for i in range(4)]

    def test_fleet_scan_and_markers(self):
        samples = [dict(x=x,y=y,yaw=0.,valid=True) for x,y in [(0.,0.),(1.,0.),(0.,2.),(-1.,0.)]]
        rays=fleet_scan(samples,0,Time()).ranges
        for i in (0,180,270):
            self.assertTrue(math.isfinite(rays[i]))
        self.assertEqual(len(robot_markers(samples,Time()).markers),13)

    def test_start_requires_explicit_fixtures_and_preserves_pose(self):
        fixtures={s.robot_id:[s.x_m,s.y_m,s.yaw_rad] for s in self.states}
        with self.assertRaises(ValueError):
            start_poses(self.bundle,{})
        self.bundle['robots']=[replace(self.states[0],x_m=2.)]
        poses,sources=start_poses(self.bundle, fixtures)
        self.assertEqual(poses[0][0],2.)
        self.assertEqual(sources['robot_1'],'frozen_stage1')

    def test_parked_peer_disconnects_narrow_path(self):
        self.grid[:,29:31]=100
        self.grid[24:36,29:31]=0
        planner=ParkingPlanner(self.bundle)
        self.assertTrue(math.isfinite(planner.route_field((1.,3.,0.),[])[30,45]))
        self.assertFalse(math.isfinite(planner.route_field((1.,3.,0.),[(3.,3.,0.)])[30,45]))

    def test_fault_reassignment_and_separate_entry(self):
        planner=ParkingPlanner(self.bundle)
        planner.slots['marker_7']=[Slot((3.55,y,0.),(3.,y,0.)) for y in (2.68,3.32)]
        plans=planner.plans(self.states,0.)
        self.assertTrue(plans)
        team = {self.states[i].robot_id for i in plans[0].robots}
        fixed = planner.plans(self.states, 0., required=tuple(sorted(team)))
        self.assertTrue(fixed)
        self.assertTrue(all({self.states[i].robot_id for i in p.robots} == team for p in fixed))
        bad=plans[0].robots[0]
        self.states[bad]=replace(self.states[bad],status='fault')
        backup=planner.plans(self.states,0.)
        self.assertTrue(backup)
        self.assertTrue(all(bad not in p.robots and len(set(p.slots))==2 for p in backup))
        self.assertFalse(planner.plans(self.states,2.))
        self.assertFalse(planner.plans(self.states,0.,completed=[7]))

    def test_sampled_truth_requires_full_ten_seconds(self):
        trace=[dict(time=i/10,robots={'robot1':[.4,0.,0.]}) for i in range(101)]
        cfg=dict(max_gap=.25,linear=.02,angular=.03)
        self.assertTrue(stationary(trace,['robot1'],10.,cfg))
        self.assertFalse(stationary(trace[:-1],['robot1'],10.,cfg))
        trace[60]['robots']['robot1'][2]=.04
        self.assertFalse(stationary(trace,['robot1'],10.,cfg))

    @patch('edgeai_autonomy.stage2.collision_polygons',return_value=[])
    def test_duplicate_credit_fails(self, _):
        event=dict(marker_id=7,robots='robot_1,robot_2',kind='cooperative',since_s=0.,completed_s=10.)
        result=evaluate(None,[],self.bundle,dict(hold_tolerances={},task_timeout_sim_seconds=360),
                        dict(status='completed',elapsed_s=10.,attempts={},completed=[event,event]))
        self.assertFalse(result['checks']['unique_frozen_targets'])


class EntryTests(TestCase):
    def test_exit_prefers_known_free_space_towards_goal(self):
        from edgeai_autonomy.stage2_policy import turn_exit
        g=np.full((60,60),100,dtype=int)
        g[22:38,10:55]=0
        g[5:55,5:25]=0
        p=(2.,1.5,0.)
        d=turn_exit(g,.05,[0.,0.],p,(.8,1.5,0.))
        self.assertTrue(-1.6<=d<0.)
        g[:,31]=-1
        self.assertEqual(turn_exit(g,.05,[0.,0.],p,(.8,1.5,0.)),0.)

    def test_dock_entry_requires_unobstructed_actual_segment(self):
        from edgeai_autonomy.stage2_policy import dock_entry_clear
        g=np.zeros((60,60),dtype=int)
        slot=Slot((2.,1.,0.),(1.45,1.,0.))
        sample=dict(x=1.45,y=1.075,yaw=-.14,valid=True)
        self.assertTrue(dock_entry_clear(g,.05,[0.,0.],sample,slot))
        self.assertFalse(dock_entry_clear(g,.05,[0.,0.],dict(sample,y=1.3),slot))
        g[20,34]=-1
        self.assertFalse(dock_entry_clear(g,.05,[0.,0.],sample,slot))

    def test_reverse_controller_sends_guarded_commands_and_stops(self):
        g=np.full((60,60),100,dtype=int)
        g[22:38,10:55]=0
        g[5:55,5:25]=0
        robot=SimpleNamespace(stop=Mock())
        node=SimpleNamespace(robots=[robot],map_data=g,bundle={'resolution':.05},
                             map_origin=[0.,0.],parked={0},event=Mock(),t=0.)
        robot.sample=lambda:dict(x=2.-.065*node.t,y=1.5,yaw=0.,valid=True)
        node.tick=lambda:setattr(node,'t',node.t+.05)
        node.now=lambda:node.t
        self.assertEqual(Rescue.drive(node,[Stage2Rescue.clear_turn_space(node,0,(.8,1.5,0.))]), [True])
        commands=robot.stop.publish.call_args_list
        self.assertLess(commands[0].args[0].linear.x,0.)
        self.assertEqual(commands[-1].args[0].linear.x,0.)


class StaggeredRescueTests(TestCase):
    def schedule(self, attempt=1, fail=False):
        target = Target('marker_7', 7, 'cooperative', 0., 0., 2)
        slot = Slot((1., 1., 0.), (.45, 1., 0.))
        plan = Plan(target, (1, 3), (slot, slot), 1.)
        n = SimpleNamespace(t=0., headway=25., attempts={7:attempt}, parked={1,3},
                            event=Mock(), robots=[Mock() for _ in range(4)],
                            map_data=None, bundle={'resolution':.05}, map_origin=None)
        events = {}
        n.now = lambda: n.t
        n.tick = lambda: setattr(n,'t',n.t+.1)
        n.drive = lambda tasks: Rescue.drive(n,tasks)
        n.reach_slot = lambda *args: Stage2Rescue.reach_slot(n,*args)
        def clear(*_):
            yield
            return True
        n.clear_turn_space = clear
        def navigate(i, *_):
            events['start',i] = n.t
            try:
                until = n.t + (40. if i == 1 else 20.)
                while n.t < until:
                    yield
            finally:
                events['stop',i] = n.t
            return True
        def dock(i, *_):
            events['dock',i] = n.t
            until = n.t+8.
            while n.t < until:
                yield
            events['park',i] = n.t
            return True
        n.navigate_task, n.dock_task = navigate, dock
        n.hold_team = Mock(return_value=True)
        with patch('edgeai_autonomy.stage2_rescue.dock_entry_clear',return_value=not fail):
            ok = Stage2Rescue.execute(n, plan, 'assignment')
        self.assertEqual(ok, not fail)
        self.assertEqual(n.hold_team.call_count, int(not fail))
        return events

    def test_overlap_only_transit_and_serialize_retry(self):
        e = self.schedule()
        self.assertAlmostEqual(e['start',3],25.,delta=.15)
        self.assertLess(e['start',3],e['stop',1])
        self.assertGreaterEqual(e['dock',3],e['park',1])
        e = self.schedule(attempt=2)
        self.assertGreaterEqual(e['start',3],e['park',1])

    def test_failed_leader_closes_active_follower(self):
        e = self.schedule(fail=True)
        self.assertEqual(e['stop',1],e['stop',3])
        self.assertNotIn(('dock',3),e)


def test_cooperative_departure_backs_away_from_parked_peer():
    from edgeai_autonomy.stage2_policy import departure_peer_clear, turn_exit

    grid = np.zeros((90, 90), dtype=int)
    start = (2., 2., 0.)
    peer = (2.54, 2., 0.)
    assert departure_peer_clear(start, [peer])
    assert not departure_peer_clear((2.1, 2., 0.), [peer])
    distance = turn_exit(grid, .05, [0., 0.], start, (3.4, 2., 0.), [peer],
                         prefer_reverse=True)
    assert -.65 <= distance < 0.
    assert departure_peer_clear((start[0]+distance, 2., 0.), [peer])


def test_reverse_arc_keeps_the_drive_axle_on_the_requested_curve():
    from edgeai_autonomy.stage2_policy import departure_pose
    from edgeai_autonomy.motion_safety import axle_goal

    pose = (1., 2., 0.)
    straight = departure_pose(pose, -.22, 0.)
    assert math.dist(straight[:2], (.78, 2.)) < 1e-8
    arc = departure_pose(pose, -.22, 4.)
    assert math.isclose(arc[2], -.88)
    x, y = axle_goal(*arc)
    assert math.isclose(math.hypot(x-1.0875, y-2.25), .25)

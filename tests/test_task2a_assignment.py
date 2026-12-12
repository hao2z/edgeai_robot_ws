"""A feasible two-zone pair must not disappear due to per-zone truncation."""
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import patch
from edgeai_autonomy.task2a_rescue import Task2ARescue

class AssignmentTests(TestCase):
    def test_only_safe_pair_beyond_first_sixteen_candidates_is_retained(self):
        samples=[SimpleNamespace(sample=lambda:{'valid':True,'x':0.,'y':0.}),
                 SimpleNamespace(sample=lambda:{'valid':True,'x':1.,'y':0.})]
        state=SimpleNamespace(zones={7:[{},{}]},map_data=None,bundle={'resolution':.05},
                              map_origin=(0.,0.),config={},robots=samples)
        near=[(0.,.01*i,0.) for i in range(16)]
        with patch('edgeai_autonomy.task2a_rescue.parking_options',side_effect=[near+[(1.,0.,0.)],[(0.,0.,0.)]]), patch('edgeai_autonomy.task2a_rescue.approach_pose',return_value=(0.,0.,0.)):
            plans=Task2ARescue.plans(state,{'id':7,'normal':[-1.,0.,0.]})
        self.assertTrue(plans)
        self.assertTrue(all(p[2][0]==(1.,0.,0.) for p in plans))
        self.assertEqual({p[1] for p in plans},{(0,1),(1,0)})

class StaticRouteTests(TestCase):
    def test_radius_disconnection_and_unknown_cells(self):
        import numpy as np
        from edgeai_autonomy.task2a_rescue import static_route_available
        grid=np.full((30,40),100,dtype=int)
        grid[11:18,1:39]=0  # 0.7m corridor; a 0.8m disk cannot traverse.
        start,goal=(.75,1.45),(3.25,1.45)
        self.assertTrue(static_route_available(grid,.1,(0.,0.),start,goal,.32))
        self.assertFalse(static_route_available(grid,.1,(0.,0.),start,goal,.45))
        grid[:,20]=-1
        self.assertFalse(static_route_available(grid,.1,(0.,0.),start,goal,.32))


class ParkingArrivalTests(TestCase):
    def test_cooperative_slot_does_not_stop_at_zone_edge_or_diagonal_heading(self):
        from edgeai_autonomy.midterm_policy import rescue_arrival
        target={'type':'normal','center':[0.,0.],'radius':.25,'precise_parking':True}
        p={'x':.12,'y':0.,'yaw':.8,'valid':True,'position_sigma_m':.02}
        self.assertFalse(rescue_arrival(p,target,(0.,0.,0.)))
        p.update(x=.01,yaw=.8)
        self.assertFalse(rescue_arrival(p,target,(0.,0.,0.)))
        p['yaw']=.05
        self.assertTrue(rescue_arrival(p,target,(0.,0.,0.)))

    def test_entry_path_rejects_unknown_cells_under_footprint(self):
        import numpy as np
        from edgeai_autonomy.task2a_rescue import approach_pose
        grid=np.zeros((80,80),dtype=int)
        self.assertIsNotNone(approach_pose(grid,.05,(0.,0.),(2.,2.,0.)))
        grid[40,30]=-1
        self.assertIsNone(approach_pose(grid,.05,(0.,0.),(2.,2.,0.)))


class DockingCommandTests(TestCase):
    def test_rotate_before_driving_and_velocity_is_bounded(self):
        import math
        from edgeai_autonomy.task2a_rescue import docking_command
        v,w=docking_command({'x':0.,'y':0.,'yaw':math.pi/2},(1.,0.,0.))
        self.assertEqual(v,0.)
        self.assertLess(w,0.)
        self.assertLessEqual(abs(w),.25)
        v,w=docking_command({'x':0.,'y':0.,'yaw':0.},(1.,0.,0.))
        self.assertGreater(v,0.)
        self.assertLessEqual(v,.07)
        self.assertEqual(w,0.)

    def test_matching_axle_goal_stops_and_does_not_drive_past_target(self):
        from edgeai_autonomy.task2a_rescue import docking_command
        self.assertEqual(docking_command({'x':1.,'y':0.,'yaw':0.},(1.,0.,0.)),(0.,0.))

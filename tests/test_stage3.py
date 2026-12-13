from dataclasses import replace
import unittest
import numpy as np

from edgeai_autonomy.stage2_policy import ParkingPlanner
from edgeai_autonomy.stage3 import Mission, FixtureInterpreter
from edgeai_autonomy.stage_contract import RobotState


class UpdateTests(unittest.TestCase):
    def setUp(self):
        grid = np.zeros((90,90), dtype=int)
        grid[70:,70:] = 100
        marker = dict(id=9,frame_id='map',position=[.1,.1],type='normal',normal=[1.,0.])
        planner = ParkingPlanner(dict(map_data=grid,resolution=.05,origin=[-2.,-2.],targets=[marker]))
        self.states = [RobotState(f'robot_{i}', 'test','idle',0.,True,x,y,0.,0.,0.)
                       for i,(x,y) in enumerate([(1.6,.6),(1.6,-.6)],1)]
        self.m = Mission(planner, {'rescues':['marker_9']})
        self.create = dict(op='create',task='s3-x',relative_to='marker_9',offset_m=[-.1,-.1],
                           robots=['robot_1'], count=1)

    def send(self, event, output):
        data = dict(english='Test '+event, test_output=output)
        return self.m.prepare(event, data['english'],FixtureInterpreter(data),self.states,0.)

    def test_change_and_late_reply(self):
        first, plan = self.send('a',self.create)
        self.assertEqual(first['xy'], [0.,0.])
        owner = self.m.activate(first,plan,self.states,0.)
        self.assertIsNone(self.send('a',self.create))
        self.assertEqual(len(self.m.outputs),1)
        self.states[0] = replace(self.states[0],status='executing')
        change, pair = self.send('b',dict(op='update', task='s3-x', count=2))
        self.assertEqual(set(pair.robots), {0,1})
        with self.assertRaises(ValueError):
            self.m.activate(change,pair,self.states,0.)
        self.m.finish(owner,'cancelled',0.)
        self.states[0] = replace(self.states[0],status='idle')
        new = self.m.activate(change,pair,self.states,0.)
        self.assertFalse(self.m.finish(owner,'completed',0.))
        self.assertEqual(self.m.active['assignment'],new)
        self.assertEqual(self.m.retained['rescues'],['marker_9'])

    def test_reject_keeps_old_plan(self):
        change, plan = self.send('a',self.create)
        owner = self.m.activate(change,plan,self.states,0.)
        self.states[1] = replace(self.states[1],status='fault')
        for i,bad in enumerate([dict(robots=['robot_2']),dict(count=3),dict(after='unknown'),
                                dict(map_xy=[1.8,1.8]),dict(map_xy=[0,0],target='marker_9'),
                                dict(target='missing'),dict(robots=['robot_1','robot_1'])]):
            self.assertIsNone(self.send(str(i),dict(op='update',task='s3-x',**bad)))
            self.assertEqual(self.m.active['assignment'],owner)
        self.assertIsNone(self.send('parse', None))
        self.assertEqual(self.m.updates[-1]['status'],'rejected')

    def test_reassign_at_existing_marker(self):
        first,plan = self.send('a',dict(op='create',task='s3-x',target='marker_9',count=1,
                                         robots=['robot_1']))
        self.m.activate(first,plan,self.states,0.)
        change,plan = self.send('b',dict(op='reassign',task='s3-x',robots=['robot_2']))
        self.assertEqual((change['marker'],plan.robots),(9,(1,)))

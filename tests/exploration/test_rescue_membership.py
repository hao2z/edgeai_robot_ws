"""Live membership and independent two-robot cooperative reservations."""
import json
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'),str(ROOT/'src/edgeai_navigation')]
from edgeai_tasks.rescue_membership import RescueMembership
from edgeai_tasks.mixed_rescue import MixedRescueUnits


class Membership(unittest.TestCase):
    def setUp(self):
        self.unit=RescueMembership()
        u=self.unit
        u.robots=('a','b','c');u.directory=Path('/session')
        u.enabled_robots={'a','b'};u.membership_received=False
        u.joining={};u.retiring=set();u.pending={};u.held_assignments={}
        u.expected={'a':4,'b':4}
        u.states={r:dict(phase='IDLE',mode='MANUAL',command_sequence=4,explorer_paused=True) for r in u.robots}
        u.event=Mock();u._cancel=Mock();u.member_removed=Mock();u._fresh_state=lambda r:True
        u.settings=dict(acceptance_timeout_s=5)
        u.children={r:SimpleNamespace(node=SimpleNamespace()) for r in u.robots}
        u.now=lambda:20.
        u.manual={r:Mock(service_is_ready=lambda:True) for r in u.robots}
        self.future=Mock(done=lambda:True,result=lambda:SimpleNamespace(success=True,
                         message=json.dumps(dict(command_sequence=4))))
        for c in u.manual.values():c.call_async.return_value=self.future

    def snapshot(self, enabled, session='session'):
        self.unit.runtime_membership(SimpleNamespace(data=json.dumps(dict(session_id=session,
            robots={r:dict(enabled=r in enabled,phase='ACTIVE' if r in enabled else 'STANDBY')
                    for r in self.unit.robots}))))

    def test_other_session_does_not_change_membership(self):
        self.snapshot(['c'],'another')
        self.assertEqual(self.unit.enabled_robots,{'a','b'})
        self.assertFalse(self.unit.membership_received)

    def test_disable_retains_pending_until_terminal_then_releases_target(self):
        u=self.unit;entry=dict(goal=dict(target_id=7),record={})
        u.pending['b']=entry;u.held_assignments['b']=entry
        self.snapshot(['a']);u.sync_membership()
        self.assertNotIn('b',u.expected)
        self.assertIn('b',u.held_assignments)
        u._cancel.assert_called_with(entry,'robot_disabled')
        del u.pending['b'];u.sync_membership()
        self.assertNotIn('b',u.held_assignments)
        self.assertEqual(entry['record']['state'],'RELEASED')

    def test_new_car_joins_existing_task_without_rebuilding_task(self):
        self.snapshot(['a','b','c']);self.unit.sync_membership()
        self.assertEqual(self.unit.expected['c'],4)
        self.assertTrue(self.unit.children['c'].has_control)
        self.assertTrue(self.unit.member_ready('c'))

    def test_disabled_car_cannot_receive_assignment(self):
        self.snapshot(['a'])
        self.assertFalse(self.unit.member_ready('b'))

    def test_join_waits_for_acknowledged_sequence_not_old_manual_state(self):
        self.future.result=lambda:SimpleNamespace(success=True,message=json.dumps(dict(command_sequence=5)))
        self.snapshot(['a','b','c']);self.unit.sync_membership()
        self.assertNotIn('c',self.unit.expected)
        self.unit.states['c']['command_sequence']=5
        self.unit.sync_membership()
        self.assertEqual(self.unit.expected['c'],5)


class CooperativeSlots(unittest.TestCase):
    def setUp(self):
        u=self.unit=object.__new__(MixedRescueUnits)
        for key in u.target_fields:setattr(u,key,None)
        def context(marker,goals):
            return dict.fromkeys(u.target_fields) | dict(cooperative_id=marker,
                cooperative_goals=goals, cooperative_arrivals=set(goals),
                joint=SimpleNamespace(node=SimpleNamespace(sequences={r:1 for r in goals}),
                    reset_dwell=Mock()),joint_started=True)
        u.cooperative_targets={10:context(10,{'a':{'target_id':10},'b':{'target_id':10}}),
                               11:context(11,{'c':{'target_id':11}})}
        u.event=Mock()

    def test_three_cars_can_reserve_two_targets_independently(self):
        u=self.unit
        with u.target_context(10):
            self.assertEqual(set(u.reserved_cooperative()),{'a','b','c'})
            self.assertEqual(len(u.cooperative_goals),2)
        with u.target_context(11):
            self.assertEqual(set(u.cooperative_goals),{'c'})
            u.joint_started=False
        self.assertTrue(u.cooperative_targets[10]['joint_started'])
        self.assertFalse(u.cooperative_targets[11]['joint_started'])

    def test_withdrawal_resets_only_affected_pair_dwell(self):
        u=self.unit;u.member_removed('b')
        self.assertEqual(set(u.cooperative_targets[10]['cooperative_goals']),{'a'})
        self.assertFalse(u.cooperative_targets[10]['joint_started'])
        self.assertTrue(u.cooperative_targets[11]['joint_started'])
        u.cooperative_targets[10]['joint'].reset_dwell.assert_called_once()
        u.cooperative_targets[11]['joint'].reset_dwell.assert_not_called()

    def test_dispatch_third_car_while_other_pair_is_travelling(self):
        u=self.unit
        u.robots=('a','b','c');u.c={};u.held_assignments={};u.pending={}
        u.map=object();u.remaining={};u.cooperative_ids=[]
        u.compatible=lambda a,b:True
        u.cooperative_available=lambda r:True
        u.pose=lambda r:dict(x=0.,y=0.)
        u._send=Mock()
        for marker, state in u.cooperative_targets.items():
            state.update(cooperative_failures={},cooperative_retry_at={},cooperative_navigation_failures={},joint_started=False)
            state['joint'].node.nav={r:Mock(server_is_ready=lambda:True) for r in u.robots}
            state['joint'].node.target=dict(id=marker)
            state['joint'].node.footprint={};state['joint'].node.c={}
        u.cooperative_targets[11]['cooperative_goals']={}
        u.cooperative_targets[11]['cooperative_arrivals']=set()
        u.ready_for_rescue=lambda r:r not in u.reserved_cooperative()
        with patch('edgeai_tasks.mixed_rescue.parking_pairs',return_value=[[(1.,1.,0.),(2.,1.,0.)]]):
            with u.target_context(11):
                u.park_cooperative_robots(20.)
        self.assertEqual(u._send.call_args.args[0],'c')
        self.assertEqual(u._send.call_args.args[1]['target_id'],11)
        self.assertEqual(set(u.cooperative_targets[10]['cooperative_goals']),{'a','b'})
        self.assertEqual(set(u.cooperative_targets[11]['cooperative_goals']),{'c'})

    def test_start_occupied_failure_reassigns_vacancy_and_keeps_arrived_partner(self):
        u=self.unit
        a=dict(x=1.,y=1.,yaw=0.,target_id=10,cooperative=True)
        b=dict(x=2.,y=1.,yaw=0.,target_id=10,cooperative=True)
        state=u.cooperative_targets[10]
        state.update(cooperative_goals={'a':a,'b':b},cooperative_arrivals={'a'},
                     cooperative_failures={},cooperative_retry_at={},
                     cooperative_navigation_failures={},retried_parking=set(),joint_started=False)
        u.cooperative_targets.pop(11)
        u.robots=('a','b','c');u.c={};u.settings=dict(settle_s=1.)
        u.now=lambda:20.;u.held_assignments={};u.pending={};u.remaining={}
        u.map=object();u.cooperative_ids=[];u._send=Mock()
        u.compatible=lambda a,b:True
        # The failed car is nearer; reliability should prefer free car c.
        u.pose=lambda r:dict(x=2. if r=='b' else 4.,y=1.)
        u.ready_for_rescue=lambda r:r not in u.reserved_cooperative()
        node=state['joint'].node
        node.nav={r:Mock(server_is_ready=lambda:True) for r in u.robots}
        node.target=dict(id=10);node.footprint=[];node.c=dict(navigation_retries=2)
        entry=dict(goal=b,record=dict(error_code=205))
        with u.target_context(10):
            u.cooperative_failure('b',entry,'Start occupied')
            self.assertEqual(set(u.reserved_cooperative()),{'a'})
            self.assertEqual(u.cooperative_arrivals,{'a'})
            self.assertEqual(u.cooperative_failures,{})
            with patch('edgeai_tasks.mixed_rescue.parking_pairs',
                       return_value=[[(1.,1.,0.),(2.,1.,0.)]]):
                u.park_cooperative_robots(22.)
            self.assertEqual(u._send.call_args.args[0],'c')
            self.assertEqual(set(u.cooperative_goals),{'a','c'})
            self.assertEqual(u.cooperative_arrivals,{'a'})
        self.assertEqual(entry['record']['state'],'FAILED')


if __name__=='__main__':unittest.main()

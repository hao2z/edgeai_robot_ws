"""Live membership and independent two-robot cooperative reservations."""
import json
from pathlib import Path
import sys
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path[:0]=[str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),str(ROOT/'src/edgeai_navigation')]
from edgeai_tasks.rescue_membership import RescueMembership
from edgeai_tasks.fleet_rescue import FleetRescueUnits
from edgeai_tasks.mixed_rescue import MixedRescueUnits


class Membership(unittest.TestCase):
    def setUp(self):
        self.unit=RescueMembership()
        u=self.unit
        u.robots=('a','b','c');u.directory=Path('/session')
        u.enabled_robots={'a','b'};u.membership_received=False
        u.joining={};u.join_waiting=set();u.retiring=set();u.pending={};u.held_assignments={}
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

    def test_unknown_correction_retains_slot_without_failing_other_robots(self):
        from concurrent.futures import Future
        u=object.__new__(FleetRescueUnits)
        entry=dict(goal=dict(target_id=4),record=dict(state='CHECKING'))
        u.held_assignments={'a':entry};u.expected={'a':4,'b':4};u.event=Mock()
        u.member_removed=Mock();u.quarantined={}
        child=Mock();child.cancel_navigation.side_effect=RuntimeError('terminal reply delayed')
        u.children={'a':child};u._failure=Mock()
        u.release('a',reason='correction failed')
        self.assertIn('a',u.quarantined)
        self.assertIs(u.held_assignments['a'],entry)
        self.assertEqual(u.expected,{'b':4})
        # Recovery is asynchronous. A missing terminal result must neither free
        # the slot nor repeatedly send cancellation on each scheduling tick.
        terminal=Future();handle=Mock(accepted=True);handle.get_result_async.return_value=terminal
        child.pending={};child.node.goal_handle=handle
        child.navigation_deadlines={};u.pending={};u.retiring=set()
        u._fresh_state=lambda robot:True;u.states={'a':dict(phase='IDLE')}
        for _ in range(3):u.recover_quarantined()
        handle.cancel_goal_async.assert_called_once()
        self.assertIn('a',u.held_assignments)
        terminal.set_result(SimpleNamespace(status=5))
        u.recover_quarantined()
        self.assertNotIn('a',u.quarantined)
        self.assertNotIn('a',u.held_assignments)
        self.assertEqual(u.expected,{'b':4})
        u._failure.assert_called_once()

    def test_one_robot_ownership_change_does_not_revoke_other_members(self):
        u=self.unit;u.fatal_reason=None;u.deadline=100.
        u.node=SimpleNamespace(stop_requested=False);u.quarantined={}
        u.states['b']['command_sequence']=9
        u.check_owner()
        self.assertEqual(u.expected,{'a':4})
        self.assertIn('b',u.quarantined)
        self.assertTrue(u.member_ready('a'))
        self.assertFalse(u.member_ready('b'))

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

    def test_missing_runtime_retains_assignment_without_new_dispatch(self):
        u=self.unit
        u.runtime_membership(SimpleNamespace(data=json.dumps(dict(session_id='session',robots={
            'a':dict(enabled=True,phase='ACTIVE'),
            'b':dict(enabled=False,available=False,phase='UNAVAILABLE'),
            'c':dict(enabled=False,phase='STANDBY')}))))
        u.sync_membership()
        self.assertIn('b',u.expected)
        self.assertIn('b',u.enabled_robots)
        u._cancel.assert_not_called()
        self.assertFalse(u.member_ready('b'))
        self.snapshot(['a','b'])
        self.assertTrue(u.member_ready('b'))

    def test_join_waits_for_acknowledged_sequence_not_old_manual_state(self):
        self.future.result=lambda:SimpleNamespace(success=True,message=json.dumps(dict(command_sequence=5)))
        self.snapshot(['a','b','c']);self.unit.sync_membership()
        self.assertNotIn('c',self.unit.expected)
        self.unit.states['c']['command_sequence']=5
        self.unit.sync_membership()
        self.assertEqual(self.unit.expected['c'],5)

    def test_slow_claim_is_not_reissued_while_reply_or_state_lags(self):
        u=self.unit
        self.future.done=lambda:False
        self.snapshot(['a','b','c'])
        with patch('edgeai_tasks.rescue_membership.time.monotonic',return_value=1.):u.sync_membership()
        with patch('edgeai_tasks.rescue_membership.time.monotonic',return_value=20.):
            u.sync_membership();u.sync_membership()
        u.manual['c'].call_async.assert_called_once()
        self.assertIn('c',u.joining)
        self.future.done=lambda:True
        self.future.result=lambda:SimpleNamespace(success=True,message=json.dumps(dict(command_sequence=6)))
        u.sync_membership()
        u.manual['c'].call_async.assert_called_once()
        self.assertNotIn('c',u.expected)
        u.states['c']['command_sequence']=6
        u.sync_membership()
        self.assertEqual(u.expected['c'],6)
        self.assertNotIn('c',u.joining)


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


    def test_cooperative_timeout_releases_only_failed_slot_and_preserves_arrived_partner(self):
        u=self.unit
        goal=dict(x=2.,y=1.,yaw=0.,target_id=10,cooperative=True)
        state=u.cooperative_targets[10]
        state.update(cooperative_goals={'a':dict(goal,x=1.),'b':goal},cooperative_arrivals={'a'},
                     cooperative_failures={},cooperative_retry_at={},cooperative_navigation_failures={},
                     retried_parking=set(),joint_started=False)
        state['joint'].node.c=dict(navigation_retries=2)
        u.settings=dict(settle_s=.5,failure_cooldown_s=5.,timeout_robot_cooldown_s=30.)
        u.now=lambda:20.;u.navigation_windows={('b',10):0.};u.timeout_cooldowns={}
        entry=dict(goal=goal,rescue_timeout=True,record=dict(error_code=0))
        u._failure('b',entry,'Rescue assignment navigation timeout')
        self.assertEqual(state['cooperative_arrivals'],{'a'})
        self.assertEqual(set(state['cooperative_goals']),{'a'})
        self.assertTrue(u.timeout_cooling('b',10))
        self.assertFalse(u.timeout_cooling('c',10))
        self.assertEqual(state['cooperative_failures'],{})


class RescueTimeouts(unittest.TestCase):
    def setUp(self):
        from concurrent.futures import Future
        from edgeai_tasks.fleet_assignment import AssignmentPolicy
        self.clock = 0.
        u = self.unit = object.__new__(FleetRescueUnits)
        u.now = lambda:self.clock
        u.now_ns = lambda:int(self.clock*1e9)
        u.settings = dict(assignment_navigation_timeout_s=10.,navigation_timeout_s=100.,
                         timeout_robot_cooldown_s=30.,failure_cooldown_s=5.,
                         cancel_timeout_s=8.,acceptance_timeout_s=5.,settle_s=.5)
        u.navigation_windows = {('a',3):0.}
        u.timeout_cooldowns = {};u.event = Mock();u.failures = [];u.settle_until = {}
        u.policy = AssignmentPolicy(robots=('a','b'));u.navigation_faults = Mock()
        self.terminal = Future()
        self.handle = Mock()
        self.entry = dict(goal=dict(target_id=3,x=1.,y=1.),sent=Future(),handle=self.handle,
            result=self.terminal,sent_at=time.monotonic(),cancel_at=None,cancel=None,cancel_reason=None,
            rescue_navigation_started=0.,record=dict(robot='a',kind='rescue',state='ACTIVE',sent_ns=0))
        u.pending = {'a':self.entry}
        u.held_assignments = {'a':self.entry}

    def test_timeout_retains_slot_until_cancel_terminal_then_cools_only_failed_pair(self):
        self.clock = 10.
        self.unit._advance()
        self.handle.cancel_goal_async.assert_called_once()
        self.assertIn('a',self.unit.pending)
        self.assertIn('a',self.unit.held_assignments)
        self.assertEqual(self.unit.timeout_cooldowns,{})
        self.unit._advance()
        self.handle.cancel_goal_async.assert_called_once()
        self.terminal.set_result(SimpleNamespace(status=5,result=SimpleNamespace(error_code=0)))
        self.unit._advance()
        self.assertNotIn('a',self.unit.pending)
        self.assertEqual(self.entry['record']['state'],'FAILED')
        self.assertTrue(self.unit.timeout_cooling('a',3))
        self.assertFalse(self.unit.timeout_cooling('b',3))
        self.assertFalse(self.unit.timeout_cooling('a',4))
        self.assertNotIn(('a',3),self.unit.navigation_windows)
        self.clock = 40.
        self.assertFalse(self.unit.timeout_cooling('a',3))

    def test_completed_navigation_is_not_canceled_or_reassigned(self):
        self.unit.action_succeeded = Mock()
        self.clock = 10.
        self.terminal.set_result(SimpleNamespace(status=4,result=SimpleNamespace(error_code=0)))
        self.unit._advance()
        self.handle.cancel_goal_async.assert_not_called()
        self.assertEqual(self.entry['record']['state'],'SUCCEEDED')
        self.assertEqual(self.unit.timeout_cooldowns,{})

    def test_target_pose_refresh_preserves_original_navigation_budget(self):
        from edgeai_tasks.exploration import ExplorationUnits
        def send(unit,robot,goal,pose,kind):
            unit.pending[robot] = dict(goal=goal,record={})
        with patch.object(ExplorationUnits,'_send',new=send):
            self.clock = 6.
            self.unit._send('a',dict(target_id=3,x=2.,y=1.),{},'rescue')
            self.assertEqual(self.unit.pending['a']['rescue_navigation_started'],0.)
            self.unit._send('a',dict(target_id=4,x=2.,y=1.),{},'rescue')
            self.assertEqual(self.unit.pending['a']['rescue_navigation_started'],6.)
            self.assertNotIn(('a',3),self.unit.navigation_windows)
            self.clock = 8.
            self.unit._send('a',dict(target_id=3,x=2.,y=1.),{},'rescue')
            self.assertEqual(self.unit.pending['a']['rescue_navigation_started'],8.)


if __name__=='__main__':unittest.main()

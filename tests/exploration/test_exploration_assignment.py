"""ROS-independent scheduling, source validity, and persistent retry budgets."""
from pathlib import Path
import sys
import unittest
import json
from unittest.mock import Mock

sys.path.insert(0, str(Path(__file__).resolve().parents[2]/'src/edgeai_mission'))
from edgeai_tasks.exploration import AssignmentPolicy, ExplorationUnits, candidate_snapshot, shared_frontiers


def point(x, y=0.):
    return dict(x=float(x), y=float(y), size=1.)


class AssignmentTests(unittest.TestCase):
    def test_cleanup_accepts_newer_confirmed_stop_but_not_manual(self):
        from types import SimpleNamespace
        for mode, lost_result in (('STOPPED',False),('MANUAL',False),('STOPPED',True),('MANUAL',True)):
            units=ExplorationUnits.__new__(ExplorationUnits)
            units.closed=False;units.expected={'robot3':7}
            units.states={'robot3':dict(command_sequence=7,mode='MANUAL',phase='IDLE',explorer_paused=True)}
            units.stops={'robot3':Mock()};units.stops['robot3'].service_is_ready.return_value=True
            future=Mock();future.done.return_value=True
            future.result.return_value=SimpleNamespace(success=True,message=json.dumps(dict(command_sequence=8)))
            units.stops['robot3'].call_async.return_value=future
            units.cancel_all_navigation=Mock();units._fresh_state=lambda _:True
            if lost_result:
                units.cancel_all_navigation.side_effect=RuntimeError('terminal result unknown')
            units.settings={'cancel_timeout_s':1};units.success=True;units.fatal_reason=None
            units.pending={'robot3':object()} if lost_result else {}
            units._save=Mock();units.event=Mock();units.node=Mock()
            def wait(predicate,*args,**kwargs):
                units.states['robot3'].update(command_sequence=10,mode=mode)
                if not predicate():raise TimeoutError('Not stopped')
            units._wait=wait
            if mode=='STOPPED':
                units.close();self.assertTrue(units.success)
                self.assertFalse(units.pending)
            else:
                with self.assertRaisesRegex(Exception,'Not stopped'):units.close()

    def test_acquire_uses_reply_epoch_instead_of_lagging_bridge_state(self):
        units = ExplorationUnits.__new__(ExplorationUnits)
        units.robots = ('robot2',)
        units.task_name = 'find_targets'
        units.expected = {}
        units.states = {'robot2':dict(command_sequence=3, mode='MANUAL', phase='IDLE', explorer_paused=True)}
        units._fresh_state = lambda _: True
        units.manual = {'robot2':Mock()}
        units.nav = {'robot2':Mock()}
        units.manual['robot2'].call_async.return_value.result.return_value = Mock(
            success=True, message=json.dumps(dict(command_sequence=6)))
        units.event = Mock()
        units.fail = Mock(side_effect=RuntimeError('ownership changed'))
        def wait(predicate, timeout):
            if not predicate():
                units.states['robot2']['command_sequence'] = 6
                self.assertTrue(predicate())
        units._wait = wait
        units.acquire()
        self.assertEqual(units.expected, {'robot2':6})
        units.fail.assert_not_called()

    def test_delayed_authority_refresh_keeps_three_robot_assignments(self):
        units = ExplorationUnits.__new__(ExplorationUnits)
        units.robots = ('robot1', 'robot2', 'robot3')
        units.fatal_reason = None
        units.deadline = float('inf')
        units.now_ns = lambda: 0
        units.node = Mock(stop_requested=False)
        units.settings = dict(authority_max_age_s=2.)
        units.expected = dict.fromkeys(units.robots, 1)
        units.states = {r: dict(command_sequence=1, mode='MANUAL', explorer_paused=True,
                               phase='ACTIVE') for r in units.robots}
        units.state_received = dict.fromkeys(units.robots, 0.)
        units.event = Mock()
        units._fresh_state = lambda robot: robot != 'robot3'
        units._wait = Mock()
        units.pending = dict(robot3=dict(record=dict(state='ACTIVE')))
        units.states['robot3']['command_sequence'] = 0  # Old cached state is inconclusive.
        units.check_owner()
        units.check_owner()
        units._wait.assert_not_called()
        self.assertIn('robot3', units.pending)
        units.event.assert_called_once_with('AUTHORITY_AVAILABILITY',
                                            unavailable=['robot3'], recovered=[])
        units._fresh_state = lambda robot: True
        units.states['robot3']['command_sequence'] = 1
        units.check_owner()
        units.event.assert_called_with('AUTHORITY_AVAILABILITY',
                                       unavailable=[], recovered=['robot3'])
        units.states['robot3']['command_sequence'] = 2
        units.fail = Mock(side_effect=RuntimeError('ownership changed'))
        with self.assertRaisesRegex(RuntimeError, 'ownership changed'):
            units.check_owner()
        units.fail.assert_called_once()

    def test_stale_idle_robot_does_not_receive_a_new_frontier(self):
        units = ExplorationUnits.__new__(ExplorationUnits)
        units.robots = ('robot1', 'robot2', 'robot3')
        units.check_owner = Mock()
        units._fresh_state = lambda robot: robot != 'robot3'
        units.snapshots = lambda: dict.fromkeys(units.robots, [point(1)])
        units.pending = {}
        units.now_ns = lambda: 10
        units.settle_until = {}
        units.states = {r: dict(phase='IDLE') for r in units.robots}
        units.nav = {r: Mock() for r in units.robots}
        units.pose = Mock(return_value=point(0))
        units.policy = Mock()
        units.policy.allocate.return_value = {}
        units._report = Mock()
        units.dispatch()
        self.assertEqual(set(units.policy.allocate.call_args.args[1]), {'robot1', 'robot2'})

    def test_third_robot_can_receive_frontier_and_track_its_own_attempts(self):
        robots = ('robot1', 'robot2', 'robot3')
        policy = AssignmentPolicy(dict(max_navigation_attempts=1), robots=robots)
        goal = point(2)
        poses = dict(robot1=point(0), robot2=point(1), robot3=point(2))
        candidates = {robot: [goal] for robot in robots}
        self.assertEqual(policy.allocate(candidates, poses, {}, 0.), {'robot3': goal})
        policy.failed('robot3', goal, 0., 'no path')
        self.assertEqual(policy.eligibility('robot3', goal, 0.), 'suppressed')
        self.assertEqual(policy.eligibility('robot2', goal, 0.), 'eligible')
        policy.reached('robot3', goal, 1.)
        self.assertEqual(len(policy.arrivals['robot3']), 1)

    def test_frontier_planning_failure_switches_approach_before_cooldown(self):
        policy = AssignmentPolicy(dict(max_navigation_attempts=1, max_retry_rounds=2), robots=('robot1','robot2'))
        goal = dict(point(1), frontier_anchor=point(1), approaches=[point(1), point(1.05), point(1.3)])
        payload = dict(frame_id='map', available=True, stamp_ns=1, candidates=[goal])
        goal, = candidate_snapshot(payload, 1, 1.)
        self.assertEqual(policy.frontier_goal('robot1', goal), goal)
        policy.failed('robot1', goal, 0., 'planner failure', planning_failed=True)
        alternative = policy.frontier_goal('robot1', goal)
        self.assertEqual(alternative['x'], 1.3)
        self.assertEqual(policy.eligibility('robot1', alternative, 0.), 'eligible')
        self.assertEqual(policy.allocate({'robot1': [alternative]}, {'robot1': point(0)},
                                         {'robot2': goal}, 0.), {})
        policy.failed('robot1', alternative, 1., 'planner failure', planning_failed=True)
        self.assertEqual(policy.eligibility('robot1', goal, 100.), 'exhausted')
        self.assertEqual(policy.frontier_goal('robot2', goal), goal)

    def test_rescue_minimizes_longest_approach_and_keeps_targets_distinct(self):
        policy = AssignmentPolicy(dict(max_navigation_attempts=1), robots=('robot1','robot2'))
        near, far = dict(point(1), target_id=1), dict(point(-2), target_id=2)
        poses = dict(robot1=point(0), robot2=point(3))
        candidates = {robot: [near, far] for robot in poses}
        compatible = lambda _a, _b: True
        self.assertEqual(policy.allocate_rescues(candidates, poses, {}, 0., compatible),
                         dict(robot1=far, robot2=near))
        policy.failed('robot1', dict(point(-2.2), target_id=2), 0., 'no path')
        self.assertEqual(policy.allocate_rescues(candidates, poses, {}, 1., compatible),
                         dict(robot1=near, robot2=far))

    def test_history_spacing_is_independent_of_concurrent_reservations(self):
        p=AssignmentPolicy(dict(history_match_radius_m=.1,max_navigation_attempts=1), robots=('robot1','robot2'))
        p.failed('robot1',point(1),0.,'blocked')
        self.assertEqual(p.eligibility('robot1',point(1.05),1.),'suppressed')
        self.assertEqual(p.eligibility('robot1',point(1.2),1.),'eligible')
        self.assertEqual(p.allocate(dict(robot1=[point(1.2)]),dict(robot1=point(0)),
                                    dict(robot2=point(1)),1.),{})
        for radius in (0.,float('nan'),-1.):
            with self.assertRaises(ValueError):AssignmentPolicy(dict(history_match_radius_m=radius), robots=('robot1','robot2'))

    def test_single_task_uses_same_nearest_rule_and_switches_robot_after_failure(self):
        from edgeai_tasks.fleet_assignment import AssignmentPolicy as SharedPolicy
        self.assertIs(SharedPolicy, AssignmentPolicy)
        policy = SharedPolicy(dict(max_navigation_attempts=1, reservation_radius_m=.15),robots=('robot1','robot2'))
        candidates = dict(robot1=[point(2)], robot2=[point(2)])
        poses = dict(robot1=point(1), robot2=point(4))
        self.assertEqual(policy.allocate(candidates, poses, {}, 0., limit=1),dict(robot1=point(2)))
        policy.failed('robot1',point(2),0.,'no_valid_path')
        self.assertEqual(policy.allocate(candidates, poses, {}, 1., limit=1),dict(robot2=point(2)))
        self.assertEqual(policy.history['robot1'][0]['attempts'],1)

    def test_two_distinct_nearest_goals_and_deterministic_ties(self):
        p = AssignmentPolicy(robots=('robot1','robot2'))
        candidates = {r: [point(1), point(4)] for r in ('robot1', 'robot2')}
        poses = dict(robot1=point(0), robot2=point(5))
        self.assertEqual(p.allocate(candidates, poses, {}, 0),
                         dict(robot1=point(1), robot2=point(4)))
        poses = dict(robot2=point(0), robot1=point(0))
        a = p.allocate(candidates, poses, {}, 0)
        self.assertEqual(a['robot1'], point(1))
        self.assertEqual(a['robot2'], point(4))
        self.assertEqual(a, p.allocate({r: list(reversed(v)) for r, v in candidates.items()}, poses, {}, 0))

    def test_active_and_sending_reservations_win_over_nearer_free_robot(self):
        p = AssignmentPolicy(robots=('robot1','robot2'))
        candidates = dict(robot1=[point(1)], robot2=[point(1.1), point(10)])
        chosen = p.allocate(candidates, dict(robot1=point(0), robot2=point(1)),
                            dict(robot1=point(1)), 0)
        self.assertEqual(chosen, dict(robot2=point(10)))

    def test_no_geographic_partition_and_configured_endpoint_separation(self):
        p = AssignmentPolicy(dict(reservation_radius_m=.2), robots=('robot1','robot2'))
        chosen = p.allocate(dict(robot1=[point(10)], robot2=[point(10.3)]),
                            dict(robot1=point(0), robot2=point(11)), {}, 0)
        self.assertEqual(len(chosen), 2)
        p = AssignmentPolicy(dict(reservation_radius_m=1.), robots=('robot1','robot2'))
        chosen = p.allocate(dict(robot2=[point(10.3), point(15)]),
                            dict(robot2=point(11)), dict(robot1=point(10)), 0)
        self.assertEqual(chosen['robot2'], point(15))

    def test_neighborhood_failures_persist_and_are_per_robot(self):
        p = AssignmentPolicy(dict(failure_cooldown_s=10.), robots=('robot1','robot2'))
        p.failed('robot1', point(1), 0, 'aborted')
        self.assertEqual(p.eligibility('robot1', point(1.2), 1), 'eligible')
        p.failed('robot1', point(1.2), 1, 'rejected')
        self.assertEqual(p.eligibility('robot1', point(1.4), 10), 'suppressed')
        self.assertEqual(p.eligibility('robot2', point(1.4), 2), 'eligible')
        self.assertEqual(p.eligibility('robot1', point(1.4), 11), 'eligible')
        p.failed('robot1', point(1.1), 11, 'aborted')
        p.failed('robot1', point(1.1), 12, 'aborted')
        self.assertEqual(p.eligibility('robot1', point(1.1), 10000), 'exhausted')
        self.assertEqual(p.history['robot1'][0]['attempts'], 4)
        self.assertEqual(p.allocate(dict(robot1=[point(1.1)]), dict(robot1=point(0)), {}, 10000), {})

    def test_suppression_does_not_block_distinct_farther_candidate(self):
        p = AssignmentPolicy(robots=('robot1','robot2'))
        for _ in range(2):
            p.failed('robot1', point(1), 0, 'failed')
        chosen = p.allocate(dict(robot1=[point(1), point(8)]), dict(robot1=point(0)), {}, 1)
        self.assertEqual(chosen, dict(robot1=point(8)))

    def test_invalid_config(self):
        for settings in (dict(reservation_radius_m=0), dict(max_retry_rounds=1.5),
                         dict(failure_cooldown_s=float('nan'))):
            with self.assertRaises(ValueError):
                AssignmentPolicy(settings, robots=('robot1','robot2'))

    def test_arrival_waits_for_map_update_and_bounds_repeated_endpoints(self):
        p = AssignmentPolicy(dict(arrival_cooldown_s=3., max_candidate_arrivals=2), robots=('robot1','robot2'))
        p.reached('robot1', point(1), 0.)
        self.assertEqual(p.eligibility('robot1', point(1.1), 1.), 'suppressed')
        self.assertEqual(p.eligibility('robot2', point(1.1), 1.), 'eligible')
        self.assertEqual(p.eligibility('robot1', point(1.1), 3.), 'eligible')
        p.reached('robot1', point(1.1), 4.)
        self.assertEqual(p.eligibility('robot1', point(1), 100.), 'exhausted')
        self.assertEqual(p.allocate(dict(robot1=[point(1), point(8)]),
                                    dict(robot1=point(0)), {}, 100.), dict(robot1=point(8)))


class SnapshotTests(unittest.TestCase):
    def test_pool_is_deterministic_and_deduplicates_shared_endpoints(self):
        self.assertEqual(shared_frontiers(dict(robot1=[point(2),point(1)],robot2=[point(1)])),
                         [point(1),point(2)])

    def test_idle_car_can_take_other_exporters_goal_with_independent_retry_history(self):
        pool=shared_frontiers(dict(robot1=[],robot2=[point(2)]))
        p=AssignmentPolicy(dict(max_navigation_attempts=1), robots=('robot1','robot2'))
        poses=dict(robot1=point(1),robot2=point(5))
        offers={r:pool for r in poses}
        self.assertEqual(p.allocate(offers,poses,{},0.),dict(robot1=point(2)))
        p.failed('robot1',point(2),0.,'unreachable')
        self.assertEqual(p.allocate(offers,poses,{},1.),dict(robot2=point(2)))

    def test_missing_source_can_supply_no_false_completion(self):
        self.assertIsNone(shared_frontiers(dict(robot1=None,robot2=[])))
        self.assertEqual(shared_frontiers(dict(robot1=None,robot2=[point(2)])),[point(2)])
        self.assertEqual(shared_frontiers(dict(robot1=[],robot2=[])),[])

    def snapshot(self, **changes):
        return dict(frame_id='map', stamp_ns=10**9, available=True, candidates=[], **changes)

    def test_empty_is_exhaustion_only_when_fresh_and_available(self):
        valid = self.snapshot()
        self.assertEqual(candidate_snapshot(valid, 2*10**9, 1.5), [])
        for update in (dict(available=False), dict(stamp_ns=0), dict(stamp_ns=3*10**9),
                       dict(frame_id='odom'), dict(stamp_ns=1.), dict(candidates=None)):
            self.assertIsNone(candidate_snapshot(dict(valid, **update), 2*10**9, 1.5))
        self.assertIsNone(candidate_snapshot(None, 2*10**9, 1.5))

    def test_invalid_geometry_never_becomes_empty(self):
        for goal in (dict(x=1), point(float('nan')), dict(x=0, y=0, size=-1)):
            payload = dict(self.snapshot(), candidates=[goal])
            self.assertIsNone(candidate_snapshot(payload, 10**9, 1.5))
        payload = dict(self.snapshot(), candidates=[point(2), point(1), point(2)])
        self.assertEqual(candidate_snapshot(payload, 10**9, 1.5), [point(1), point(2)])


if __name__ == '__main__':
    unittest.main()

"""A failed optional observation must be recorded, never reported as success."""
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
import time
from edgeai_autonomy.mission import Mission


class ObservationRecoveryTests(unittest.TestCase):
    def state(self):
        grid = SimpleNamespace(data=[0], info=SimpleNamespace(height=1, width=1, resolution=1.0,
                                origin=SimpleNamespace(position=SimpleNamespace(x=0.,y=0.))))
        return SimpleNamespace(transition=Mock(),action=Mock(return_value=False),spin_action=object(),
                               grid=grid, surveyed=[], position=lambda: (0.5,0.5,0.), config={'observation_clearance_m':0.55})

    @patch('edgeai_autonomy.mission.clearance_at', return_value=0.375)
    def test_no_full_spin_inside_narrow_door(self, clearance):
        state=self.state()
        self.assertFalse(Mission.scan(state, required=False))
        state.action.assert_not_called()
        self.assertEqual(state.transition.call_args.args[0], 'observation_deferred')

    def test_optional_spin_failure_is_recorded(self):
        state=self.state()
        self.assertFalse(Mission.scan(state,required=False))
        self.assertEqual(state.transition.call_args.args[0],'observation_incomplete')

    def test_initial_spin_failure_stops_mission(self):
        state=self.state()
        with self.assertRaises(RuntimeError):
            Mission.scan(state)

    @patch('edgeai_autonomy.mission.feedback_logger', return_value=None)
    def test_stalled_guard_cancels_action_after_six_seconds(self, feedback):
        state=SimpleNamespace(config={'guard_stall_sim_seconds':6.}, output=None,
            guard_detail={'reason':'predicted_collision','escape_v_w':[.05,0.]},
            guard_received=time.monotonic(), position=lambda:(0.,0.,0.),
            transition=Mock(),stop=Mock(),clock=0.,cancelled=False)
        state.now=lambda:state.clock
        def tick():
            state.clock+=1.
        state.tick=tick
        def wait(predicate, timeout, description):
            self.assertTrue(predicate(),description)
        state.wait=wait
        result=SimpleNamespace(done=lambda:state.cancelled, result=lambda:SimpleNamespace(status=5))
        handle=SimpleNamespace(accepted=True,get_result_async=lambda:result)
        def cancel():
            state.cancelled=True
            return SimpleNamespace(done=lambda:True)
        handle.cancel_goal_async=cancel
        client=SimpleNamespace(server_is_ready=lambda:True,
            send_goal_async=lambda *args,**kwargs:SimpleNamespace(done=lambda:True,result=lambda:handle))
        self.assertFalse(Mission.action(state,client,object(),timeout_sim=45))
        self.assertEqual(state.last_action_result['reason'],'guard_stalled')
        self.assertEqual(state.last_action_result['cancelled_status'],5)
        self.assertLessEqual(state.clock,7.)
        self.assertIsNone(state.goal_handle)

    def test_escape_is_bounded_and_stops_after_clearance_restored(self):
        state=SimpleNamespace(config={'escape_max_sim_seconds':4.},clock=0.,
            guard_detail={'reason':'predicted_collision','clearance_m':0.},
            guard_received=time.monotonic(),transition=Mock(),stop=Mock())
        state.now=lambda:state.clock
        state.position=lambda:(state.clock*.05,0.,0.)
        def tick():
            state.clock+=.25
            state.guard_detail={'reason':'ready','clearance_m':state.clock*.04}
        state.tick=tick
        self.assertTrue(Mission.escape_guard(state,[.05,0.]))
        self.assertLess(state.clock,4.)
        self.assertEqual(state.stop.publish.call_args.args[0].linear.x,0.)
        self.assertTrue(any(c.args[0].linear.x==.05 for c in state.stop.publish.call_args_list))

    def test_escape_refuses_missing_guard_data(self):
        state=SimpleNamespace(guard_detail={},guard_received=0.,position=lambda:(0.,0.,0.),
                              transition=Mock(),stop=Mock())
        self.assertFalse(Mission.escape_guard(state,[.05,0.]))
        state.stop.publish.assert_not_called()


if __name__=='__main__':unittest.main()

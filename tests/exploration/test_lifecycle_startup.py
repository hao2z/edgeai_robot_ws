"""Startup ordering and read-only retries, independent of fleet size."""
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace as NS
import sys
import unittest
from unittest.mock import Mock, patch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/edgeai_navigation'))
from lifecycle_msgs.msg import State, Transition
from lifecycle_msgs.srv import GetState, ChangeState
from nav2_msgs.srv import ManageLifecycleNodes
from edgeai_nav.lifecycle_readiness import LifecycleStartup


class Startup(unittest.TestCase):
    def setUp(self):
        self.clock=0.;self.ready=False;self.state=State.PRIMARY_STATE_UNCONFIGURED
        self.commands=[];self.pending=[]
        self.reader=Mock();self.reader.service_is_ready.return_value=True
        self.reader.call_async.side_effect=self.read
        self.manager=Mock();self.manager.service_is_ready.return_value=True
        self.manager.call_async.side_effect=self.command
        self.transitions=[]
        self.changer=Mock();self.changer.service_is_ready.return_value=True
        def change(request):
            self.transitions.append(request.transition.id)
            self.state=(State.PRIMARY_STATE_INACTIVE if request.transition.id==Transition.TRANSITION_DEACTIVATE
                        else State.PRIMARY_STATE_UNCONFIGURED)
            f=Future();f.set_result(NS(success=True));return f
        self.changer.call_async.side_effect=change
        self.node=NS(create_client=lambda kind,name:(self.reader if kind is GetState else
                     self.changer if kind is ChangeState else self.manager),
                     destroy_client=Mock())
        self.patch=patch('edgeai_nav.lifecycle_readiness.time.monotonic',side_effect=lambda:self.clock)
        self.patch.start();self.addCleanup(self.patch.stop)
        self.startup=LifecycleStartup(self.node,'/manager',['/costmap'],ready=lambda:self.ready,
                                      poll_s=.25,query_timeout_s=1.,retry_s=.25)
        self.addCleanup(self.startup.close)

    def read(self,_):
        future=Future();future.set_result(NS(current_state=NS(id=self.state,label=str(self.state))))
        return future

    def command(self,request):
        self.commands.append((self.clock,request.command));future=Future();self.pending.append(future)
        return future

    def step(self,count=1):
        result=False
        for _ in range(count):
            result=self.startup.tick();self.clock+=.05
        return result

    def test_delayed_tf_then_acknowledged_failure_retries(self):
        self.step(30);self.assertFalse(self.commands)
        self.ready=True;self.step(2);self.assertEqual(len(self.commands),1)
        self.state=State.PRIMARY_STATE_INACTIVE
        self.pending[0].set_result(NS(success=False))
        self.step(12)
        self.assertEqual([c for _,c in self.commands],
                         [ManageLifecycleNodes.Request.STARTUP,ManageLifecycleNodes.Request.RESUME])
        self.assertGreaterEqual(self.commands[1][0]-self.commands[0][0],.25)
        self.state=State.PRIMARY_STATE_ACTIVE;self.pending[1].set_result(NS(success=True))
        self.assertTrue(self.step(15))

    def test_pending_command_is_not_replayed_even_if_state_says_active(self):
        self.ready=True;self.step(4);self.state=State.PRIMARY_STATE_ACTIVE
        queries=self.reader.call_async.call_count
        self.assertFalse(self.step(80));self.assertEqual(len(self.commands),1)
        self.assertEqual(self.reader.call_async.call_count,queries)
        self.pending[0].set_result(NS(success=True));self.assertTrue(self.step(15))

    def test_failed_bond_keeps_native_manager_bond_cleanup(self):
        self.ready=True;self.step(4);self.state=State.PRIMARY_STATE_ACTIVE
        self.pending[0].set_result(NS(success=False));self.step(15)
        self.assertEqual(self.commands[-1][1],ManageLifecycleNodes.Request.RESET)
        self.assertEqual(self.transitions,[])
        self.state=State.PRIMARY_STATE_UNCONFIGURED
        self.pending[1].set_result(NS(success=True));self.step(15)
        self.assertEqual(self.commands[-1][1],ManageLifecycleNodes.Request.STARTUP)
        self.state=State.PRIMARY_STATE_ACTIVE;self.pending[2].set_result(NS(success=True))
        self.assertTrue(self.step(15))

    def test_partial_configuration_skips_unconfigured_node_during_cleanup(self):
        second=Mock();second.service_is_ready.return_value=True
        def second_read(_):
            f=Future();f.set_result(NS(current_state=NS(id=State.PRIMARY_STATE_UNCONFIGURED,label='unconfigured')));return f
        second.call_async.side_effect=second_read
        self.startup.probe.clients['/second']=second
        self.ready=True;self.step(4);self.state=State.PRIMARY_STATE_INACTIVE
        self.pending[0].set_result(NS(success=False));self.step(30)
        self.assertEqual(self.transitions,[Transition.TRANSITION_CLEANUP])
        self.assertEqual([x[1] for x in self.commands],[0,0])
        self.assertNotIn('/second',self.startup.reconcile_clients)

    def test_lost_read_reply_and_initial_send_error_recover(self):
        lost=Future()
        self.reader.call_async.side_effect=[RuntimeError('async_send_request failed'),lost]+[self.read(None) for _ in range(10)]
        self.ready=True;self.step(50)
        self.assertTrue(lost.cancelled());self.assertEqual(len(self.commands),1)
        self.reader.remove_pending_request.assert_called_once_with(lost)

    def test_failed_manager_send_can_retry_without_direct_node_transitions(self):
        self.manager.call_async.side_effect=[RuntimeError('send failed'),Future()]
        self.ready=True;self.step(15)
        self.assertEqual(self.manager.call_async.call_count,2)
        self.assertFalse(self.startup.tick())


if __name__=='__main__':unittest.main()

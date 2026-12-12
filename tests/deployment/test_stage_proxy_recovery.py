"""A delayed old stage blocks ownership only until its terminal result arrives."""
from concurrent.futures import Future
from pathlib import Path
import sys
from threading import Event, Lock
from types import SimpleNamespace
import unittest

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'scripts/remote'), str(ROOT/'src/edgeai_mission'), str(ROOT/'src/edgeai_runtime'), str(ROOT/'src/edgeai_mapping'),
               str(ROOT/'src/edgeai_navigation')]
from rclpy.action import GoalResponse
from stage_proxy import StageProxy


class StageRecovery(unittest.TestCase):
    def proxy(self, **kwargs):
        return SimpleNamespace(unconfirmed_terminal=None, unconfirmed_acceptance=None,
                               stopping=Event(), reservation=Lock(), **kwargs)

    def request(self):
        return SimpleNamespace(operation='activate_search', timeout_sec=30.)

    def test_terminal_releases_stage_gate(self):
        proxy = self.proxy()
        pending = proxy.unconfirmed_terminal = Future()
        self.assertEqual(StageProxy.accept(proxy, self.request()), GoalResponse.REJECT)
        pending.set_result(None)
        self.assertEqual(StageProxy.accept(proxy, self.request()), GoalResponse.ACCEPT)
        self.assertIsNone(proxy.unconfirmed_terminal)

    def test_late_acceptance_is_canceled_before_next_stage(self):
        proxy = self.proxy()
        accepted = proxy.unconfirmed_acceptance = Future()
        terminal = Future()
        canceled = []
        handle = SimpleNamespace(accepted=True, get_result_async=lambda: terminal,
                                 cancel_goal_async=lambda: canceled.append(True))
        self.assertEqual(StageProxy.accept(proxy, self.request()), GoalResponse.REJECT)
        accepted.set_result(handle)
        self.assertEqual(StageProxy.accept(proxy, self.request()), GoalResponse.REJECT)
        self.assertEqual(canceled, [True])
        terminal.set_result(None)
        self.assertEqual(StageProxy.accept(proxy, self.request()), GoalResponse.ACCEPT)


if __name__ == '__main__':
    unittest.main()

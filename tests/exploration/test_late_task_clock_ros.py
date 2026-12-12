"""Late-created ROS workers must receive /clock before arming task budgets."""
import tempfile
import threading
import time
import unittest

import rclpy
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from edgeai_tasks.exploration import ExplorationUnits, ExplorationFailure
from edgeai_runtime.clock_config import wait_for_clock


class LateTaskClockROS(unittest.TestCase):
    def test_late_clock_starts_fresh_budget_and_still_enforces_it(self):
        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
        source = Node('late_clock_source', use_global_arguments=False)
        publisher = source.create_publisher(Clock, '/clock', 10)
        stop = threading.Event()
        seconds = [7200]
        def publish():
            if stop.wait(.15):
                return
            while not stop.is_set():
                message = Clock()
                message.clock.sec = seconds[0]
                publisher.publish(message)
                stop.wait(.02)
        thread = threading.Thread(target=publish)
        thread.start()
        units = None
        try:
            with tempfile.TemporaryDirectory() as directory:
                units = ExplorationUnits(dict(directory=directory,
                    fleet=dict(mapping_robots=['clock_regression_robot']),
                    exploration_timeout_s=3.,
                    stage_management=dict(connection_timeout_s=2.)))
                self.assertEqual(units.now(), 7200.)
                self.assertEqual(units.deadline, 7203.)
                units._wait(lambda: True, .5)
                seconds[0] = 7204
                with self.assertRaisesRegex(ExplorationFailure, 'time budget exhausted'):
                    units._wait(lambda: False, 1.)
        finally:
            stop.set()
            thread.join(timeout=2.)
            if units:
                units.node.destroy_node()
            source.destroy_node()
            rclpy.shutdown()

    def test_missing_clock_has_bounded_startup_failure(self):
        rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=true'])
        node = Node('missing_clock_worker')
        started = time.monotonic()
        try:
            with self.assertRaisesRegex(TimeoutError, 'clock unavailable'):
                wait_for_clock(node, .15)
            self.assertLess(time.monotonic()-started, 1.)
        finally:
            node.destroy_node()
            rclpy.shutdown()

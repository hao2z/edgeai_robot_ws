"""Exercise the active fleet frontier-count monitor on an isolated ROS graph."""
import importlib.util
import time
from pathlib import Path
import unittest
import rclpy
from std_msgs.msg import Int32

ROOT=Path(__file__).resolve().parents[2]


def load(name,path):
    spec=importlib.util.spec_from_file_location(name,ROOT/path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    return module


class FrontierMonitorROS(unittest.TestCase):
    def test_frontier_monitor_starts_unavailable_and_preserves_negative(self):
        rclpy.init(args=['--ros-args','-p','robots:=[alpha,beta,gamma]'])
        module=load('frontier_adapter','src/edgeai_mission/scripts/joint_frontier_monitor.py')
        node=module.JointFrontierMonitor()
        try:
            node.update()
            count=lambda:module.aggregate(node.counts,node.received,time.monotonic(),node.max_age,node.robots)
            self.assertEqual(count(),-1)
            node.receive('alpha',Int32(data=0));node.receive('beta',Int32(data=1))
            self.assertEqual(count(),-1)
            node.receive('gamma',Int32(data=-1))
            self.assertEqual(count(),-1)
            node.receive('gamma',Int32(data=2))
            self.assertEqual(count(),3)
        finally:
            node.destroy_node();rclpy.shutdown()


if __name__=='__main__':unittest.main()

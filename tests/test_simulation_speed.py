"""Offline checks: speed changes pacing, not integration accuracy or geometry."""
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET
from edgeai_autonomy.midterm_scene import generate_world


class SimulationSpeedTests(unittest.TestCase):
    def test_clock_bridge_preserves_gazebo_time(self):
        from types import SimpleNamespace
        from unittest.mock import Mock
        from gz.msgs10.clock_pb2 import Clock
        from edgeai_autonomy.simulation_clock import SimulationClock
        node=SimpleNamespace(publisher=Mock())
        msg=Clock();msg.sim.sec=123;msg.sim.nsec=456789
        SimulationClock.receive(node,msg)
        forwarded=node.publisher.publish.call_args.args[0]
        self.assertEqual((forwarded.clock.sec,forwarded.clock.nanosec),(123,456789))

    def test_speed_preserves_physics_step_and_arena(self):
        description=Path(__file__).resolve().parents[1]/'src/edgeai_robot_description'
        with tempfile.TemporaryDirectory() as temp, patch(
                'edgeai_autonomy.midterm_scene.get_package_share_directory',return_value=str(description)):
            normal=ET.parse(generate_world(Path(temp)/'normal.sdf')).getroot()
            fast=ET.parse(generate_world(Path(temp)/'fast.sdf',2.)).getroot()
            self.assertEqual(fast.findtext('world/physics/real_time_factor'),'2.0')
            self.assertEqual(fast.findtext('world/physics/max_step_size'),'0.001')
            fast.find('world/physics/real_time_factor').text=normal.findtext('world/physics/real_time_factor')
            self.assertEqual(ET.tostring(normal),ET.tostring(fast))

    def test_invalid_speed_rejected_before_creating_world(self):
        for speed in [0.,.5,5.,float('nan'),float('inf')]:
            with self.subTest(speed=speed), self.assertRaises(ValueError):
                generate_world('unused.sdf',speed)


if __name__=='__main__':unittest.main()

import copy
import os
from pathlib import Path
import random
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace
import unittest

import yaml

from scripts.deployment import hardware_adapter as adapter


def twist(x=0.0):
    return SimpleNamespace(linear=SimpleNamespace(x=x, y=0.0, z=0.0),
                           angular=SimpleNamespace(x=0.0, y=0.0, z=0.0))


class HardwareAdapterTest(unittest.TestCase):
    def test_official_profiles(self):
        profiles = adapter.load_interfaces(adapter.DEFAULT_CONFIG)
        self.assertEqual({robot: profile["domain_id"] for robot, profile in profiles.items()},
                         {"grumpy": 5, "bashful": 0, "dopey": 3, "happy": 2})
        for profile in profiles.values():
            self.assertEqual(profile["hardware"]["scan"], "/lidar/scan")
            self.assertEqual(profile["hardware"]["cmd_vel"], "/cmd_vel")
            prefix = "/" + profile["namespace"]
            self.assertEqual(profile["adapted"]["cmd_vel"], prefix + "/cmd_vel")
            self.assertFalse(profile["relay_pointcloud"])
            self.assertEqual(profile["aliases"]["base_link"], "base_footprint")
            self.assertEqual(adapter.application_topics(profile, profile["domain_id"], 86)["tf_static"],
                             "/tf_static")
            domain = profile["domain_id"]
            self.assertEqual(adapter.application_topics(profile, domain, domain)["tf_static"],
                             prefix + "/tf_static")

    def test_distinct_hardware_namespaces_can_share_a_domain(self):
        config = yaml.safe_load(adapter.DEFAULT_CONFIG.read_text(encoding="utf-8"))
        config["robots"]["bashful"].update(domain_id=5, hardware_namespace="drivers/bashful",
                                           hardware_topics={"scan": "scan"})
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "interfaces.yaml"
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            profile = adapter.load_interfaces(path)["bashful"]
            self.assertEqual(profile["hardware"]["scan"], "/drivers/bashful/scan")
            self.assertEqual(profile["hardware"]["odom"], "/drivers/bashful/odom")
            config["robots"]["bashful"]["hardware_namespace"] = profile["namespace"]
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            profile = adapter.load_interfaces(path)["bashful"]
            with self.assertRaisesRegex(ValueError, "overlap"):
                adapter.application_topics(profile, 5, 5)
            config["robots"]["bashful"]["hardware_namespace"] = ""
            path.write_text(yaml.safe_dump(config), encoding="utf-8")
            with self.assertRaisesRegex(ValueError, "overlapping"):
                adapter.load_interfaces(path)

    def test_frames_follow_the_robot_and_never_attach_to_global_map(self):
        raw = SimpleNamespace(header=SimpleNamespace(frame_id="odom", stamp=123),
                              child_frame_id="base_link", payload=[1, 2, 3])
        for namespace in ("robot1", "robot2", "robot3", "robot4"):
            with self.subTest(namespace=namespace):
                prefix = namespace + "/"
                adapted = copy.deepcopy(raw)
                self.assertTrue(adapter.adapt_message(adapted, prefix, {}))
                self.assertEqual(adapted.header.frame_id, prefix + "odom")
                self.assertEqual(adapted.child_frame_id, prefix + "base_link")
                self.assertEqual(adapted.header.stamp, 123)
                self.assertEqual(adapted.payload, raw.payload)
                self.assertEqual(adapter.prefixed_frame(prefix + "lidar_link", prefix, {}),
                                 prefix + "lidar_link")
                for frame in ("map", "/map", "site/map", "world", "earth"):
                    global_transform = copy.deepcopy(raw)
                    global_transform.header.frame_id = frame
                    self.assertFalse(adapter.adapt_message(global_transform, prefix, {}))

    def test_stale_duplicate_future_and_nonfinite_commands_cannot_extend_motion(self):
        watchdog = adapter.CommandWatchdog(0.3)
        second = 1_000_000_000
        self.assertTrue(watchdog.accept(twist(0.2), second, second + 100_000_000, 0))
        self.assertFalse(watchdog.accept(twist(0.2), second, second + 110_000_000, 10_000_000))
        self.assertFalse(watchdog.accept(twist(0.2), second + 1, 2 * second, 100_000_000))
        self.assertFalse(watchdog.accept(twist(0.2), 2 * second + 1, 2 * second, 100_000_000))
        self.assertFalse(watchdog.accept(twist(float("nan")), 2 * second, 2 * second, 100_000_000))
        self.assertFalse(watchdog.expired(199_999_999))
        self.assertTrue(watchdog.expired(200_000_000))
        self.assertFalse(watchdog.expired(300_000_000))

    def test_zero_cancels_the_deadline_and_old_motion_cannot_resume(self):
        watchdog = adapter.CommandWatchdog(0.3)
        self.assertTrue(watchdog.accept(twist(0.2), 10, 10, 0))
        self.assertTrue(watchdog.accept(twist(), 20, 20, 10))
        self.assertFalse(watchdog.accept(twist(0.2), 10, 21, 11))
        self.assertFalse(watchdog.expired(300_000_000))

    def test_timestamp_supports_object_and_mapping(self):
        self.assertEqual(adapter.source_timestamp(SimpleNamespace(source_timestamp=123)), 123)
        self.assertEqual(adapter.source_timestamp({"source_timestamp": 456}), 456)

    @unittest.skipUnless(os.getenv("EDGEAI_TEST_ISOLATED_HARDWARE_ADAPTER") == "1",
                         "Requires explicit opt-in from a loopback-only ROS environment")
    def test_ros_tf_and_watchdog_across_two_isolated_domains(self):
        import rclpy
        from geometry_msgs.msg import TransformStamped, Twist
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from rclpy.signals import SignalHandlerOptions
        from tf2_msgs.msg import TFMessage

        self.assertEqual(os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"), "LOCALHOST")
        self.assertFalse(os.getenv("ROS_STATIC_PEERS"))
        self.assertFalse(os.getenv("ROS_DISCOVERY_SERVER"))
        hardware_domain, application_domain = random.sample(range(120, 220), 2)
        script = Path(adapter.__file__).resolve()
        child = subprocess.Popen(
            [sys.executable, "-B", str(script), "--robot", "robot1",
             "--hardware-domain", str(hardware_domain), "--application-domain",
             str(application_domain), "--enable-motion"],
            stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
        )
        contexts, nodes, executors = [], [], []

        def fixture_node(name, domain):
            context = Context()
            rclpy.init(args=[], context=context, domain_id=domain,
                       signal_handler_options=SignalHandlerOptions.NO)
            contexts.append(context)
            node = rclpy.create_node(name, context=context)
            nodes.append(node)
            executor = SingleThreadedExecutor(context=context)
            executors.append(executor)
            executor.add_node(node)
            return node

        def spin_until(predicate, timeout=8):
            deadline = time.monotonic() + timeout
            while child.poll() is None and time.monotonic() < deadline:
                for executor in executors:
                    executor.spin_once(timeout_sec=0.01)
                if predicate():
                    return
            output = child.communicate()[0] if child.poll() is not None else ""
            self.fail(f"Isolated ROS exchange timed out: {output}")

        def transform(parent, child_frame):
            value = TransformStamped()
            value.header.frame_id = parent
            value.child_frame_id = child_frame
            value.transform.rotation.w = 1.0
            return value

        try:
            hardware = fixture_node("adapter_test_driver", hardware_domain)
            application = fixture_node("adapter_test_application", application_domain)
            dynamic_out = hardware.create_publisher(TFMessage, "/tf", 10)
            static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            static_out = hardware.create_publisher(TFMessage, "/tf_static", static_qos)
            command_out = application.create_publisher(Twist, "/robot1/cmd_vel", 1)
            peer_command = application.create_publisher(Twist, "/robot2/cmd_vel", 1)
            dynamic, static, commands = [], [], []
            dynamic_in = application.create_subscription(TFMessage, "/tf", dynamic.append, 10)
            command_in = hardware.create_subscription(Twist, "/cmd_vel", commands.append, 10)
            spin_until(lambda: dynamic_out.get_subscription_count()
                       and static_out.get_subscription_count()
                       and command_out.get_subscription_count() and command_in.get_publisher_count()
                       and dynamic_in.get_publisher_count() == 1)
            dynamic_out.publish(TFMessage(transforms=[
                transform("odom", "base_link"), transform("map", "odom")]))
            static_out.publish(TFMessage(transforms=[transform("base_link", "lidar_link")]))
            spin_until(lambda: dynamic and application.count_publishers("/tf_static") == 1)
            application.create_subscription(TFMessage, "/tf_static", static.append, static_qos)
            spin_until(lambda: static)
            self.assertEqual([(tf.header.frame_id, tf.child_frame_id)
                              for tf in dynamic[0].transforms],
                             [("robot1/odom", "robot1/base_footprint")])
            self.assertEqual([(tf.header.frame_id, tf.child_frame_id)
                              for tf in static[-1].transforms],
                             [("robot1/base_footprint", "robot1/lidar_link")])
            self.assertEqual(hardware.count_subscribers("/realsense/depth/color/points"), 0)
            self.assertEqual(peer_command.get_subscription_count(), 0)
            velocity = Twist()
            velocity.linear.x = 0.125
            command_out.publish(velocity)
            spin_until(lambda: len(commands) >= 2)
            self.assertEqual([command.linear.x for command in commands], [0.125, 0.0])
            self.assertEqual(len(dynamic), 1)
        finally:
            if child.poll() is None:
                child.terminate()
            try:
                child.communicate(timeout=4)
            except subprocess.TimeoutExpired:
                child.kill()
                child.communicate()
            for executor in executors:
                executor.shutdown()
            for node in nodes:
                node.destroy_node()
            for context in contexts:
                rclpy.try_shutdown(context=context)


if __name__ == "__main__":
    unittest.main()

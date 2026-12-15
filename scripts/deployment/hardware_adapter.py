#!/usr/bin/env python3
"""Bridge one hardware graph to the application ROS domain.

The application receives prefixed frames on /tf and /tf_static. In same-domain
mode those topics are scoped under /<namespace>. Localization owns map attachment.
The optional actuator path accepts fresh Twist on /<namespace>/cmd_vel.
"""

import argparse
import math
import os
from pathlib import Path
import re
import signal
import time

import yaml


DEFAULT_CONFIG = (
    Path(__file__).resolve().parents[2] / "src/edgeai_hardware/config/hardware_interfaces.yaml"
)
TOPICS = {
    "odom": "odom",
    "scan": "scan",
    "color": "camera/image",
    "color_info": "camera/camera_info",
    "depth": "camera/depth_image",
    "depth_info": "camera/depth_camera_info",
    "points": "camera/points",
    "imu": "imu/data_raw",
    "tf": "tf",
    "tf_static": "tf_static",
    "cmd_vel": "cmd_vel",
}
NAME = re.compile(r"[a-zA-Z_][a-zA-Z_0-9]*(/[a-zA-Z_][a-zA-Z_0-9]*)*")
GLOBAL_FRAMES = {"map", "world", "earth"}


def graph_name(value):
    if not isinstance(value, str) or not NAME.fullmatch(value.strip("/")):
        raise ValueError(f"Invalid topic, namespace or frame: {value!r}")
    return value.strip("/")


def topic(namespace, name):
    return "/" + "/".join(part for part in (namespace, name) if part)


def domain_id(value):
    if type(value) is not int or not 0 <= value <= 232:
        raise ValueError(f"Invalid ROS domain {value!r}")
    return value


def application_topics(profile, hardware_domain, application_domain):
    adapted = dict(profile["adapted"])
    if hardware_domain != application_domain:
        adapted.update(tf="/tf", tf_static="/tf_static")
    elif set(profile["hardware"].values()) & set(adapted.values()):
        raise ValueError("Same-domain hardware and application topics overlap")
    return adapted


def load_interfaces(path):
    data = yaml.safe_load(Path(path).read_text(encoding="utf-8"))
    application_domain = domain_id(data.get("application_domain", 86))
    defaults = data["defaults"]
    profiles = {}
    namespaces = set()
    domains = {}
    for robot, overrides in data["robots"].items():
        profile = {**defaults, **overrides}
        namespace = graph_name(profile["namespace"])
        hardware_ns = profile["hardware_namespace"]
        hardware_ns = graph_name(hardware_ns) if hardware_ns else ""
        domain = domain_id(profile["domain_id"])
        relay_pointcloud = profile.get("relay_pointcloud", False)
        if type(relay_pointcloud) is not bool:
            raise ValueError(f"{robot}: relay_pointcloud must be a boolean")
        timeout = float(profile["command_timeout_s"])
        if not 0.0 < timeout <= 1.0:
            raise ValueError(f"{robot}: command_timeout_s must be in (0, 1]")
        aliases = {
            graph_name(raw): graph_name(alias)
            for raw, alias in {**defaults.get("frame_aliases", {}),
                               **overrides.get("frame_aliases", {})}.items()
        }
        if any(name.split("/")[-1] in GLOBAL_FRAMES
               for name in (*aliases, *aliases.values())):
            raise ValueError(f"{robot}: map/world/earth cannot be aliased")
        raw_topics = {**defaults["hardware_topics"], **overrides.get("hardware_topics", {})}
        if raw_topics.keys() != TOPICS.keys():
            raise ValueError(f"{robot}: hardware_topics must define exactly {', '.join(TOPICS)}")
        hardware = {key: topic(hardware_ns, graph_name(name)) for key, name in raw_topics.items()}
        adapted = {key: topic(namespace, name) for key, name in TOPICS.items()}
        endpoints = set(hardware.values())
        used = domains.setdefault(domain, set())
        if namespace in namespaces or len(endpoints) != len(hardware) or used & endpoints:
            raise ValueError(f"{robot}: overlapping hardware or adapted endpoints")
        used.update(endpoints)
        namespaces.add(namespace)
        profiles[robot] = dict(namespace=namespace, domain_id=domain, hardware=hardware,
                               application_domain=domain_id(profile.get('application_domain', application_domain)),
                               rmw=data.get("rmw_implementation", "rmw_cyclonedds_cpp"),
                               adapted=adapted, timeout=timeout, aliases=aliases,
                               relay_pointcloud=relay_pointcloud)
    return profiles


def prefixed_frame(frame, prefix, aliases):
    """Normalize a hardware-local frame while keeping each robot's tree distinct."""
    if not frame:
        return ""
    name = frame.strip("/")
    if name.startswith(prefix):
        name = name[len(prefix):]
    if not NAME.fullmatch(name) or name.split("/")[-1] in GLOBAL_FRAMES:
        return ""
    return prefix + aliases.get(name, name)


def adapt_message(message, prefix, aliases):
    """Rewrite frame IDs in the received copy, leaving its stamp and payload intact."""
    message.header.frame_id = prefixed_frame(message.header.frame_id, prefix, aliases)
    if not message.header.frame_id:
        return False
    if hasattr(message, "child_frame_id"):
        message.child_frame_id = prefixed_frame(message.child_frame_id, prefix, aliases)
        return bool(message.child_frame_id and message.child_frame_id != message.header.frame_id)
    return True


class CommandWatchdog:
    """Forward each fresh command once and expire it using a steady clock."""

    def __init__(self, timeout):
        self.timeout_ns = int(timeout * 1_000_000_000)
        self.deadline_ns = None
        self.latest_source_ns = 0

    def accept(self, command, source_ns, wall_ns, steady_ns):
        age = wall_ns - source_ns
        values = (command.linear.x, command.linear.y, command.linear.z,
                  command.angular.x, command.angular.y, command.angular.z)
        if (source_ns <= self.latest_source_ns or not 0 <= age < self.timeout_ns
                or not all(math.isfinite(value) for value in values)):
            return False
        self.latest_source_ns = source_ns
        self.deadline_ns = steady_ns + self.timeout_ns - age if any(values) else None
        return True

    def expired(self, steady_ns):
        if self.deadline_ns is None or steady_ns < self.deadline_ns:
            return False
        self.deadline_ns = None
        return True


def source_timestamp(info):
    timestamp = getattr(info, "source_timestamp", None)
    return info.get("source_timestamp", 0) if timestamp is None else timestamp


def run(profile, enable_motion, hardware_domain, application_domain):
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.clock import Clock, ClockType
    from rclpy.context import Context
    from rclpy.duration import Duration
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from sensor_msgs.msg import CameraInfo, Image, Imu, LaserScan, PointCloud2
    from tf2_msgs.msg import TFMessage

    namespace = profile["namespace"]
    prefix = namespace + "/"
    hardware = profile["hardware"]
    adapted = application_topics(profile, hardware_domain, application_domain)
    aliases = profile["aliases"]
    timeout = profile["timeout"]
    stopping = False

    def stop_on_signal(_signum, _frame):
        nonlocal stopping
        stopping = True

    handlers = {sig: signal.signal(sig, stop_on_signal) for sig in (signal.SIGINT, signal.SIGTERM)}
    hardware_context = Context()
    application_context = hardware_context if hardware_domain == application_domain else Context()
    contexts = [(hardware_context, hardware_domain)]
    if application_context is not hardware_context:
        contexts.append((application_context, application_domain))
    executors = {}
    nodes = []
    actuator = None
    try:
        for context, domain in contexts:
            rclpy.init(args=[], context=context, domain_id=domain,
                       signal_handler_options=SignalHandlerOptions.NO)
            executors[context] = SingleThreadedExecutor(context=context)

        def make_node(name, context):
            node = rclpy.create_node(name, namespace="/" + namespace, context=context,
                                     use_global_arguments=False, enable_rosout=False)
            nodes.append(node)
            executors[context].add_node(node)
            return node

        hardware_node = make_node("hardware_adapter_driver", hardware_context)
        application_node = make_node("hardware_adapter", application_context)

        def relay_to(publisher):
            def relay(message):
                if adapt_message(message, prefix, aliases):
                    publisher.publish(message)
            return relay

        for key, message_type in {
            "odom": Odometry, "scan": LaserScan, "color": Image, "color_info": CameraInfo,
            "depth": Image, "depth_info": CameraInfo, "points": PointCloud2, "imu": Imu,
        }.items():
            if key == "points" and not profile["relay_pointcloud"]:
                continue
            publisher = application_node.create_publisher(message_type, adapted[key], 5)
            hardware_node.create_subscription(message_type, hardware[key], relay_to(publisher),
                                              qos_profile_sensor_data)

        static_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        dynamic_tf = application_node.create_publisher(TFMessage, adapted["tf"], 100)
        static_tf = application_node.create_publisher(TFMessage, adapted["tf_static"], static_qos)
        static_by_child = {}

        def relay_dynamic(message):
            message.transforms = [transform for transform in message.transforms
                                  if adapt_message(transform, prefix, aliases)]
            if message.transforms:
                dynamic_tf.publish(message)

        def relay_static(message):
            transforms = [transform for transform in message.transforms
                          if adapt_message(transform, prefix, aliases)]
            if transforms:
                static_by_child.update((transform.child_frame_id, transform) for transform in transforms)
                static_tf.publish(TFMessage(transforms=list(static_by_child.values())))

        hardware_node.create_subscription(TFMessage, hardware["tf"], relay_dynamic,
                                          qos_profile_sensor_data)
        # Each static publisher latches its own message; a depth-1 reader joining late keeps
        # only the last one (e.g. imu) and silently loses lidar/camera.
        hardware_node.create_subscription(
            TFMessage, hardware["tf_static"], relay_static,
            QoSProfile(depth=100, durability=DurabilityPolicy.TRANSIENT_LOCAL))

        if enable_motion:
            watchdog = CommandWatchdog(timeout)
            actuator = hardware_node.create_publisher(
                Twist, hardware["cmd_vel"], QoSProfile(depth=1, lifespan=Duration(seconds=timeout)))

            def forward_command(message, info):
                if not stopping and watchdog.accept(
                        message, source_timestamp(info), time.time_ns(), time.monotonic_ns()):
                    actuator.publish(message)

            def check_timeout():
                if watchdog.expired(time.monotonic_ns()):
                    actuator.publish(Twist())

            application_node.create_subscription(Twist, adapted["cmd_vel"], forward_command, 1)
            hardware_node.create_timer(min(timeout / 4, 0.05), check_timeout,
                                       clock=Clock(clock_type=ClockType.STEADY_TIME))

        application_node.get_logger().info(
            f"Hardware domain {hardware_domain}, application domain {application_domain}, "
            f"/{namespace}, motion={enable_motion}")
        while not stopping and all(context.ok() for context, _ in contexts):
            for executor in executors.values():
                executor.spin_once(timeout_sec=0.005)
    finally:
        try:
            if actuator is not None and hardware_context.ok():
                actuator.publish(Twist())
                actuator.wait_for_all_acked(Duration(seconds=timeout))
        finally:
            for executor in executors.values():
                executor.shutdown()
            for node in reversed(nodes):
                node.destroy_node()
            for context in executors:
                rclpy.try_shutdown(context=context)
            for sig, handler in handlers.items():
                signal.signal(sig, handler)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=DEFAULT_CONFIG)
    parser.add_argument("--robot", required=True, help="Robot namespace or key in the hardware profile")
    parser.add_argument("--application-domain", type=int, help="Override the application ROS domain")
    parser.add_argument("--hardware-domain", type=int, help="Override the assigned hardware ROS domain")
    parser.add_argument("--enable-motion", action="store_true",
                        help="Enable the guarded Twist output on the hardware topic")
    args = parser.parse_args()
    try:
        profiles = load_interfaces(args.config)
        profile = profiles.get(args.robot) or next(
            (profile for profile in profiles.values() if profile["namespace"] == args.robot), None)
        if profile is None:
            raise ValueError(f"unknown robot {args.robot!r}")
        hardware_domain = domain_id(profile["domain_id"] if args.hardware_domain is None
                                    else args.hardware_domain)
        application_domain = domain_id(profile["application_domain"] if args.application_domain is None
                                       else args.application_domain)
        for other in profiles.values():
            if other is profile:
                continue
            if other["domain_id"] == hardware_domain and (
                    set(profile["hardware"].values()) & set(other["hardware"].values())):
                raise ValueError("Hardware domain override overlaps another robot's raw topics")
            if hardware_domain != application_domain and other["domain_id"] == application_domain:
                raise ValueError("Cross-domain application TF cannot use another robot's hardware domain")
        application_topics(profile, hardware_domain, application_domain)
    except (KeyError, OSError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.error(f"Invalid hardware configuration: {error}")
    os.environ.setdefault("RMW_IMPLEMENTATION", profile["rmw"])
    run(profile, args.enable_motion, hardware_domain, application_domain)


if __name__ == "__main__":
    main()

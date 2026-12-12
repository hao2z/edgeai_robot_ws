"""Compact local sensor relay. Importing the data helpers does not require ROS.

Wire v1: session_id, stamp, robots keyed by fleet ID. Each row has namespace,
base_frame, flags, stamps, messages (CDR/base64), quality and errors. No scans,
maps, images or arbitrary TF are transported. Timestamps are ROS time.
"""
import base64
from collections import deque
import json
import math
from pathlib import Path
import re


TOPIC = '/fleet/telemetry'
MESSAGE_FIELDS = ('odom', 'camera', 'localization', 'map_odom_tf', 'odom_base_tf', 'camera_tf')


def valid_frame(frame):
    return isinstance(frame, str) and bool(re.fullmatch(r'[A-Za-z0-9_]+(?:/[A-Za-z0-9_]+)*', frame))


def stamp_dict(stamp):
    return dict(sec=int(stamp.sec), nanosec=int(stamp.nanosec))


def stamp_seconds(stamp):
    if (not isinstance(stamp, dict) or type(stamp.get('sec')) is not int or
            type(stamp.get('nanosec')) is not int or not 0 <= stamp['nanosec'] < 1000000000):
        raise ValueError('Invalid ROS timestamp')
    return stamp['sec'] + stamp['nanosec'] / 1e9


def fleet_members(config):
    fleet = config['fleet']
    result = {}
    for robot in fleet['localization_robots']:
        spec = fleet['robots'][robot]
        ns = spec.get('namespace', robot)
        base = spec.get('base_frame', (ns+'/' if ns else '')+'base_footprint')
        odom = spec.get('odom_frame', (ns+'/' if ns else '')+'odom')
        if (robot in result or not valid_frame(robot) or (ns and not valid_frame(ns)) or
                not valid_frame(base) or not valid_frame(odom) or len({'map', base, odom}) != 3):
            raise ValueError('Invalid telemetry fleet member: '+str(robot))
        result[robot] = dict(namespace=ns, base_frame=base, odom_frame=odom)
    if not result or len({s['namespace'] for s in result.values()}) != len(result):
        raise ValueError('Telemetry requires distinct fleet namespaces')
    return result


def localization_settings(config):
    """Use the session's effective localization settings, then explicit overrides."""
    import yaml
    settings = dict(backend='amcl', max_data_age_s=.5, scan_match_distance_m=.18)
    paths = [Path(config['directory'])/'fleet-localization-config.yaml']
    if config.get('project_root'):
        paths.append(Path(config['project_root'])/'src/edgeai_mapping/config/fleet_localization.yaml')
    for path in paths:
        if path.is_file():
            settings.update(yaml.safe_load(path.read_text()) or {})
            break
    settings.update(config.get('localization', {}))
    if settings['backend'] not in ('amcl', 'slam'):
        raise ValueError('Unknown localization backend')
    return settings


def positive_setting(settings, name, default):
    value = float(settings.get(name, default))
    if not math.isfinite(value) or value <= 0:
        raise ValueError('Invalid telemetry '+name)
    return value


def quality_ratio(quality, now, max_age):
    """A new relay receipt never refreshes the original scan measurement."""
    if not isinstance(quality, dict) or quality.get('valid') is not True:
        reason = quality.get('reason', 'missing') if isinstance(quality, dict) else 'missing'
        raise ValueError('Localization quality unavailable: '+str(reason))
    age = now - stamp_seconds(quality['stamp'])
    ratio = quality.get('ratio')
    if not 0 <= age <= max_age:
        raise ValueError('Localization quality stale or future dated')
    if isinstance(ratio, bool) or not isinstance(ratio, (float, int)) or not math.isfinite(ratio) or not 0 <= ratio <= 1:
        raise ValueError('Invalid localization quality ratio')
    return float(ratio)


def scan_map_ratio(scan, grid, pose, distance):
    """Same endpoint match criterion as LocalizationRuntime, at most ~60 rays."""
    from edgeai_runtime.geometry import grid_cell as cell
    resolution = grid.info.resolution
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('Invalid map resolution')
    reach = math.ceil(distance/resolution)
    offsets = [(i*resolution, j*resolution) for i in range(-reach, reach+1)
               for j in range(-reach, reach+1) if math.hypot(i*resolution, j*resolution) <= distance]
    total = matched = 0
    for i in range(0, len(scan.ranges), max(1, len(scan.ranges)//60)):
        r = scan.ranges[i]
        if not math.isfinite(r) or not scan.range_min < r < scan.range_max:
            continue
        angle = pose[2]+scan.angle_min+i*scan.angle_increment
        x, y = pose[0]+r*math.cos(angle), pose[1]+r*math.sin(angle)
        total += 1
        matched += any(cell(grid, x+dx, y+dy) >= 65 for dx, dy in offsets)
    return matched/total if total >= 15 else 0.


def encode_message(message):
    from rclpy.serialization import serialize_message
    return base64.b64encode(serialize_message(message)).decode('ascii')


def decode_message(encoded, message_type):
    from rclpy.serialization import deserialize_message
    return deserialize_message(base64.b64decode(encoded, validate=True), message_type)


def validate_messages(spec, messages):
    """Check all frames before the receiver publishes anything from a row."""
    base = spec['base_frame']
    for name, message in messages.items():
        if name not in MESSAGE_FIELDS or not valid_frame(message.header.frame_id):
            raise ValueError('Invalid telemetry message/frame')
        stamp_seconds(stamp_dict(message.header.stamp))
    odom = messages.get('odom')
    if odom is not None and (odom.header.frame_id != spec['odom_frame'] or odom.child_frame_id != base):
        raise ValueError('Invalid odometry child frame')
    pose = messages.get('localization')
    if pose is not None and pose.header.frame_id != 'map':
        raise ValueError('Localization pose must use map')
    for name, parent, child in (('map_odom_tf', 'map', spec['odom_frame']),
                                ('odom_base_tf', spec['odom_frame'], base)):
        tf = messages.get(name)
        if tf is not None and (tf.header.frame_id != parent or tf.child_frame_id != child):
            raise ValueError('Invalid telemetry transform: '+name)
    tf = messages.get('camera_tf')
    camera = messages.get('camera')
    if tf is not None and (camera is None or tf.header.frame_id != base or
            tf.child_frame_id != camera.header.frame_id or tf.child_frame_id in ('map', base, spec['odom_frame']) or
            not valid_frame(tf.child_frame_id)):
        raise ValueError('Invalid base/camera transform')


def make_row(spec, messages, quality, errors=None, *, scan=None, grid=None):
    validate_messages(spec, messages)
    flags = {name: name in messages for name in MESSAGE_FIELDS}
    flags.update(scan=scan is not None, map=grid is not None,
                 quality=isinstance(quality, dict) and quality.get('valid') is True)
    stamps = {name: stamp_dict(msg.header.stamp) for name, msg in messages.items()}
    for name, msg in (('scan', scan), ('map', grid)):
        if msg is not None:
            stamps[name] = stamp_dict(msg.header.stamp)
    return dict(**spec, flags=flags, stamps=stamps,
                messages={name: encode_message(msg) for name, msg in messages.items()},
                quality=quality or dict(valid=False, reason='not sampled'), errors=errors or {})


class LocalTelemetry:
    """Attach to the local stage owner; call close() before destroying its node."""
    def __init__(self, node, config, *, robots=None, topic=TOPIC):
        from nav_msgs.msg import Odometry, OccupancyGrid
        from sensor_msgs.msg import CameraInfo, LaserScan
        from geometry_msgs.msg import PoseWithCovarianceStamped
        from std_msgs.msg import String
        from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
        from tf2_ros import Buffer, TransformListener
        self.node = node
        self.session_id = Path(config['directory']).name
        self.members = fleet_members(config)
        if robots is not None:
            if not set(robots) <= self.members.keys():
                raise ValueError('Unknown local telemetry owner')
            self.members = {r: self.members[r] for r in robots}
        self.settings = localization_settings(config)
        tuning = config.get('telemetry', {})
        self.max_age = positive_setting(self.settings, 'max_data_age_s', .5)
        self.settings['scan_match_distance_m'] = positive_setting(self.settings, 'scan_match_distance_m', .18)
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.samples = {robot: {} for robot in self.members}
        self.scans = {robot: deque(maxlen=10) for robot in self.members}
        self.quality = {}
        self.grid = None
        self.subscriptions = []
        self.sensor_subscriptions = {}
        self.publisher = node.create_publisher(String, topic, 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        pose_topic = 'localization_pose' if self.settings['backend'] == 'slam' else 'amcl_pose'
        for robot, spec in self.members.items():
            prefix = '/'+spec['namespace']+'/' if spec['namespace'] else '/'
            for name, topic, kind, qos in (
                    ('odom', 'odom', Odometry, qos_profile_sensor_data),
                    ('localization', pose_topic, PoseWithCovarianceStamped, latched)):
                self.subscriptions.append(node.create_subscription(kind, prefix+topic,
                    lambda msg, r=robot, k=name: self.samples[r].update({k: msg}), qos))
        self.set_active(config['fleet']['mapping_robots'])
        self.subscriptions.append(node.create_subscription(OccupancyGrid, '/map',
            lambda msg: setattr(self, 'grid', msg), latched))
        self.timers = [node.create_timer(1/positive_setting(tuning, 'publish_hz', 10.), self.publish),
                       node.create_timer(1/positive_setting(tuning, 'quality_hz', 1.), self.sample_quality)]

    def set_active(self, robots):
        from sensor_msgs.msg import CameraInfo, LaserScan
        from rclpy.qos import qos_profile_sensor_data
        for robot, spec in self.members.items():
            if robot in robots and robot not in self.sensor_subscriptions:
                prefix='/'+spec['namespace']+'/'
                self.sensor_subscriptions[robot]=[
                    self.node.create_subscription(CameraInfo,prefix+'camera/camera_info',
                        lambda msg,r=robot:self.samples[r].update(camera=msg),qos_profile_sensor_data),
                    self.node.create_subscription(LaserScan,prefix+'scan',
                        lambda msg,r=robot:self.scans[r].append(msg),qos_profile_sensor_data)]
            elif robot not in robots and robot in self.sensor_subscriptions:
                for sub in self.sensor_subscriptions.pop(robot):self.node.destroy_subscription(sub)
                self.scans[robot].clear();self.samples[robot].pop('camera',None)

    def sample_quality(self):
        from rclpy.time import Time
        from tf2_ros import TransformException
        now = self.node.get_clock().now().nanoseconds/1e9
        for robot in self.members:
            result = dict(valid=False, reason='map unavailable' if self.grid is None else 'fresh scan/TF pair unavailable')
            if self.grid is not None and self.grid.header.frame_id != 'map':
                result = dict(valid=False, reason='map frame unavailable')
            elif self.grid is not None:
                for scan in reversed(self.scans[robot]):
                    stamp = Time.from_msg(scan.header.stamp)
                    if not stamp.nanoseconds or not 0 <= now-stamp.nanoseconds/1e9 <= self.max_age:
                        continue
                    if not valid_frame(scan.header.frame_id):
                        continue
                    try:
                        tf = self.buffer.lookup_transform('map', scan.header.frame_id, stamp)
                        t, q = tf.transform.translation, tf.transform.rotation
                        pose = [t.x, t.y, math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))]
                        ratio = scan_map_ratio(scan, self.grid, pose, self.settings['scan_match_distance_m'])
                    except (TransformException, ValueError):
                        continue
                    result = dict(valid=True, ratio=ratio, stamp=stamp_dict(scan.header.stamp),
                                  map_stamp=stamp_dict(self.grid.header.stamp))
                    break
            self.quality[robot] = result

    def publish(self):
        from rclpy.time import Time
        from std_msgs.msg import String
        from geometry_msgs.msg import TransformStamped
        from tf2_ros import TransformException
        rows = {}
        now = self.node.get_clock().now()
        for robot, spec in self.members.items():
            messages = dict(self.samples[robot])
            errors = {}
            # Copy actual map correction time, never substitute publication time.
            try:
                messages['map_odom_tf'] = self.buffer.lookup_transform('map', spec['odom_frame'], Time())
            except TransformException:
                errors['map_odom_tf'] = 'TF unavailable'
            odom = messages.get('odom')
            if odom is not None:
                tf = TransformStamped()
                tf.header = odom.header
                tf.child_frame_id = odom.child_frame_id
                p = odom.pose.pose
                tf.transform.translation.x = p.position.x
                tf.transform.translation.y = p.position.y
                tf.transform.translation.z = p.position.z
                tf.transform.rotation = p.orientation
                messages['odom_base_tf'] = tf
            else:
                errors['odom_base_tf'] = 'odometry unavailable'
            camera = messages.get('camera')
            if camera is not None and valid_frame(camera.header.frame_id):
                try:
                    tf = self.buffer.lookup_transform(spec['base_frame'], camera.header.frame_id, Time())
                    # All-static mounting chains have zero stamps. Preserve them.
                    if Time.from_msg(tf.header.stamp).nanoseconds:
                        if not Time.from_msg(camera.header.stamp).nanoseconds:
                            raise ValueError('Camera stamp unavailable')
                        tf = self.buffer.lookup_transform(spec['base_frame'], camera.header.frame_id,
                                                          Time.from_msg(camera.header.stamp))
                    messages['camera_tf'] = tf
                except (TransformException, ValueError):
                    errors['camera_tf'] = 'exact-time TF unavailable'
            else:
                errors['camera_tf'] = 'camera frame unavailable'
            # A malformed sensor must not suppress the rest of the fleet.
            try:
                rows[robot] = make_row(spec, messages, self.quality.get(robot), errors,
                    scan=self.scans[robot][-1] if self.scans[robot] else None, grid=self.grid)
            except ValueError as error:
                rows[robot] = make_row(spec, {}, dict(valid=False, reason=str(error)), {'frame': str(error)})
        payload = dict(version=1, session_id=self.session_id, stamp=stamp_dict(now.to_msg()), robots=rows)
        self.publisher.publish(String(data=json.dumps(payload, separators=(',', ':'), allow_nan=False)))

    def close(self):
        self.set_active(())
        for timer in self.timers:
            self.node.destroy_timer(timer)
        for subscription in self.subscriptions:
            self.node.destroy_subscription(subscription)
        self.node.destroy_publisher(self.publisher)
        self.listener.unregister()

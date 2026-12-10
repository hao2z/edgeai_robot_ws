"""Record bounded, time-aligned camera views without subscribing to images."""
from collections import deque
from dataclasses import asdict
import json
import math
from types import SimpleNamespace

from edgeai_search.frustum_search import Camera
from edgeai_tasks.search_candidates import camera_model


class CameraCoverage:
    def __init__(self, owner, config):
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import CameraInfo

        self.owner, self.config = owner, config
        self.path = owner.directory/f'camera-coverage-{owner.task_name}.json'
        self.infos, self.cameras, self.last_stamp = {}, {}, {}
        self.recent = {robot: deque(maxlen=8) for robot in owner.robots}
        self.views = {robot: {} for robot in owner.robots}
        self.mapping_views = self.load(owner.directory/'camera-coverage-explore.json') if owner.task_name == 'find_targets' else []
        self.mapping_end = self.sequence = len(self.mapping_views)
        qos = QoSProfile(depth=2, reliability=ReliabilityPolicy.BEST_EFFORT)
        for robot in owner.robots:
            owner.subscriptions.append(owner.node.create_subscription(
                CameraInfo, f'/{robot}/camera/camera_info',
                lambda info, robot=robot: self.receive(robot, info), qos))
        self.timer = owner.node.create_timer(1./config['coverage_sample_hz'], self.sample)

    def receive(self, robot, info):
        self.infos[robot] = info
        self.recent[robot].append(info)

    def load(self, path):
        try:
            payload = json.loads(path.read_text(encoding='utf-8'))
            if payload['frame_id'] != 'map':
                return []
            views = []
            for record in payload['robots'].values():
                camera = Camera(**record['camera'])
                poses = record['views'][-self.config['coverage_max_views_per_robot']:]
                limit = self.config['coverage_seed_views_per_robot']
                if len(poses) > limit:
                    poses = [poses[int((i+.5)*len(poses)/limit)] for i in range(limit)]
                for pose in poses:
                    if len(pose) == 3 and all(math.isfinite(v) for v in pose):
                        views.append((len(views)+1, pose, camera))
            return views
        except FileNotFoundError:
            return []
        except (OSError, ValueError, KeyError, TypeError) as error:
            self.owner.event('CAMERA_COVERAGE_UNAVAILABLE', reason=str(error))
            return []

    def sample(self):
        from rclpy.time import Time
        from tf2_ros import TransformException

        if self.owner.map is None or self.owner.closing:
            return
        now = self.owner.now_ns()
        for robot, frames in self.recent.items():
            if robot not in self.cameras and frames:
                try:
                    self.cameras[robot] = camera_model(SimpleNamespace(
                        buffer=self.owner.buffer, search_base_frame=robot+'/base_footprint',
                        search_camera_info=frames[-1]))
                except ValueError:
                    continue
            for info in reversed(frames):
                stamp = Time.from_msg(info.header.stamp)
                if stamp.nanoseconds <= self.last_stamp.get(robot, 0) or not 0 <= now-stamp.nanoseconds <= 500_000_000:
                    continue
                try:
                    tf = self.owner.buffer.lookup_transform('map', robot+'/base_footprint', stamp).transform
                except TransformException:
                    continue
                p,q = tf.translation,tf.rotation
                yaw = math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))
                self.last_stamp[robot] = stamp.nanoseconds
                self.record(robot, (p.x,p.y,yaw))
                break

    def record(self, robot, pose):
        if not all(math.isfinite(v) for v in pose):
            return
        x,y,yaw = pose
        step,bins = self.config['sample_step_m'], self.config['coverage_yaw_bins']
        key = (math.floor(x/step), math.floor(y/step), round(yaw*bins/math.tau)%bins)
        views = self.views[robot]
        if key in views:
            return
        self.sequence += 1
        views[key] = (self.sequence, pose)
        if len(views) > self.config['coverage_max_views_per_robot']:
            del views[next(iter(views))]

    def after(self, sequence):
        views = [row for row in self.mapping_views if row[0] > sequence]
        views.extend((index, pose, self.cameras[robot])
                     for robot, entries in self.views.items() for index, pose in entries.values()
                     if index > sequence)
        return sorted(views, key=lambda row: row[0])

    def save(self):
        try:
            payload = dict(frame_id='map', robots={
                robot: dict(camera=asdict(self.cameras[robot]), views=[pose for _, pose in entries.values()])
                for robot, entries in self.views.items() if entries})
            temporary = self.path.with_suffix('.tmp')
            temporary.write_text(json.dumps(payload, separators=(',', ':')), encoding='utf-8')
            temporary.replace(self.path)
        except OSError as error:
            self.owner.event('CAMERA_COVERAGE_SAVE_FAILED', reason=str(error))

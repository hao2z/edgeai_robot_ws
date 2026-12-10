"""Repeatable four-robot sensor baseline; isolated Gazebo/ROS, no task or motion.

Run with the workspace ROS environment. Results are not autonomous-mission RTF:
this separates physics, lidar and RGB-D transport from navigation and detection.
"""
import argparse
from collections import defaultdict
import hashlib
import json
import os
from pathlib import Path
import platform
import signal
import subprocess
import sys
import time

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/ros'))
from performance_probe import snapshot, compare


def fingerprint():
    paths = [ROOT/'src/edgeai_robot_description', ROOT/'src/edgeai_simulation',
             Path(__file__), ROOT/'scripts/ros/performance_probe.py']
    entries = {}
    for base in paths:
        for path in sorted(base.rglob('*')) if base.is_dir() else [base]:
            if not path.is_file() or '__pycache__' in path.parts:
                continue
            entries[str(path.relative_to(ROOT))] = hashlib.sha256(path.read_bytes()).hexdigest()
    return hashlib.sha256(json.dumps(entries, sort_keys=True).encode()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--case', choices=('physics', 'lidar', 'rgbd', 'all'), default='all')
    parser.add_argument('--domain', type=int, default=198)
    parser.add_argument('--warmup', type=float, default=15.)
    parser.add_argument('--duration', type=float, default=30.)
    parser.add_argument('--startup-timeout', type=float, default=90.)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--headless-rendering', action='store_true')
    args = parser.parse_args()
    if args.domain in (0, 86, 93, 199) or not 1 <= args.domain <= 232:
        parser.error('Use an isolated ROS domain, excluding mission/coordinator domains')
    if not 1 <= args.duration <= 300 or not 0 <= args.warmup <= 120 or not 5 <= args.startup_timeout <= 180:
        parser.error('Invalid benchmark duration/warmup/startup timeout')
    args.output = args.output.resolve()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    env = dict(os.environ, ROS_DOMAIN_ID=str(args.domain),
        RMW_IMPLEMENTATION='rmw_cyclonedds_cpp', ROS_AUTOMATIC_DISCOVERY_RANGE='LOCALHOST',
        CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface name="lo"/></Interfaces><AllowMulticast>false</AllowMulticast></General><Discovery><Peers><Peer Address="127.0.0.1"/></Peers><ParticipantIndex>auto</ParticipantIndex><MaxAutoParticipantIndex>120</MaxAutoParticipantIndex></Discovery></Domain></CycloneDDS>',
        GZ_PARTITION='edgeai-benchmark-'+str(os.getpid()), EDGEAI_MISSION_ROBOT_COUNT='4',
        EDGEAI_CAMERA_RATE='15', EDGEAI_DISABLE_RGBD_CAMERA=str(args.case in ('physics', 'lidar')).lower(),
        EDGEAI_DISABLE_GPU_LIDAR=str(args.case in ('physics', 'rgbd')).lower(),
        EDGEAI_DISABLE_IMU=str(args.case != 'all').lower())
    for name in ('EDGEAI_EAGER_POINT_CLOUD', 'EDGEAI_JOINT_MAPPING'):
        env.pop(name, None)
    os.environ.update({k: env[k] for k in ('ROS_DOMAIN_ID', 'RMW_IMPLEMENTATION',
        'ROS_AUTOMATIC_DISCOVERY_RANGE', 'CYCLONEDDS_URI')})
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from rosgraph_msgs.msg import Clock
    from sensor_msgs.msg import Image, LaserScan, Imu
    from nav_msgs.msg import Odometry
    rclpy.init()
    node = rclpy.create_node('four_robot_benchmark')
    counts = defaultdict(int)
    clock = [None]
    subscriptions = [node.create_subscription(Clock, '/clock',
        lambda msg: clock.__setitem__(0, msg.clock.sec+msg.clock.nanosec/1e9), qos_profile_sensor_data)]
    streams = [('odom', Odometry)]
    if args.case in ('lidar', 'all'):
        streams.append(('scan', LaserScan))
    if args.case in ('rgbd', 'all'):
        streams += [('camera/image', Image), ('camera/depth_image', Image)]
    if args.case == 'all':
        streams.append(('imu/data_raw', Imu))
    for i in range(1, 5):
        for name, kind in streams:
            topic = f'/robot{i}/{name}'
            subscriptions.append(node.create_subscription(kind, topic,
                lambda msg, key=topic: counts.__setitem__(key, counts[key]+1), qos_profile_sensor_data))
    command = ['ros2', 'launch', 'edgeai_simulation', 'simulation_real.launch.py',
        'robot_count:=4', 'gui:=false', 'rviz:=false', 'slam:=false', 'truth:=false',
        'headless_rendering:='+str(args.headless_rendering).lower(),
        'robots_file:='+str(ROOT/'src/edgeai_simulation/config/robots_obstacle_rooms.yaml'),
        'targets_file:='+str(ROOT/'src/edgeai_simulation/config/targets_obstacle_rooms.yaml'),
        'world_file:='+str(ROOT/'src/edgeai_simulation/worlds/obstacle_rooms.sdf'),
        'imu_file:='+str(ROOT/'src/edgeai_simulation/config/imu.yaml')]
    result = dict(case=args.case, scope='stationary_four_robot_sensor_baseline',
        source_sha256=fingerprint(), host=platform.node(), cpu_count=os.cpu_count(),
        headless_rendering=args.headless_rendering, domain=args.domain,
        camera_hz=15, world_step_s=.01, robots=4, success=False)
    process = None
    def spin(seconds):
        end = time.monotonic()+seconds
        while time.monotonic() < end:
            if process.poll() is not None:
                raise RuntimeError('Simulation launch exited; inspect '+str(args.output.with_suffix('.log')))
            rclpy.spin_once(node, timeout_sec=.02)
    try:
        with args.output.with_suffix('.log').open('w') as log:
            process = subprocess.Popen(command, env=env, stdout=log, stderr=log, start_new_session=True)
            deadline = time.monotonic()+args.startup_timeout
            expected = [f'/robot{i}/{name}' for i in range(1, 5) for name, _ in streams]
            while clock[0] is None or any(counts[key] == 0 for key in expected):
                if time.monotonic() >= deadline:
                    raise TimeoutError('Missing clock/sensor data: '+str([k for k in expected if not counts[k]]))
                spin(.1)
            spin(args.warmup)
            before = snapshot(args.domain)
            sim_start, wall_start, first = clock[0], time.monotonic(), dict(counts)
            spin(args.duration)
            wall_s, sim_s = time.monotonic()-wall_start, clock[0]-sim_start
            if sim_s <= 0:
                raise RuntimeError('Simulation clock stopped advancing')
            result.update(success=True, sample_wall_s=wall_s, sample_sim_s=sim_s, rtf=sim_s/wall_s,
                streams={k:dict(messages=counts[k]-first.get(k, 0),
                    hz_wall=(counts[k]-first.get(k, 0))/wall_s,
                    hz_sim=(counts[k]-first.get(k, 0))/sim_s) for k in expected},
                processes=compare(before, snapshot(args.domain), wall_s))
    except Exception as error:
        result['error'] = str(error)
    finally:
        if process is not None:
            try:
                os.killpg(process.pid, signal.SIGINT)
            except ProcessLookupError:
                pass
            try:
                process.wait(timeout=15.)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait()
        node.destroy_node()
        rclpy.shutdown()
        args.output.write_text(json.dumps(result, indent=2))
    print(json.dumps({k:v for k,v in result.items() if k not in ('processes', 'streams')}, indent=2))
    return 0 if result['success'] else 1


if __name__ == '__main__':
    raise SystemExit(main())

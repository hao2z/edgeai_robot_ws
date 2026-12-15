"""One isolated robot, one SSH session. No public socket or motor publisher here."""
import argparse
import json
import os
from pathlib import Path
import queue
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from uuid import uuid4

import rclpy
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image, LaserScan

from .edge_io import pack_stage1_bundle, unpack_stage1_bundle
from .field_locate import localize
from .field_profile import CENTER_X, IDS, validate_profile
from .motion_safety import pose_from_base_center


def launch(folder, rid, msg):
    profile = validate_profile(msg['profile'])
    (folder/'profile.json').write_text(json.dumps(profile))
    stage = msg['stage']
    if stage == 1:
        args = ['bashful_mapping', '--start-slam', '--detect-markers',
                '--field-profile', str(folder/'profile.json')]
    elif stage in (2,3):
        unpack_stage1_bundle(msg['bundle'], folder/'map')
        pose = pose_from_base_center(*msg['initial'], CENTER_X)
        v, w = profile['rescue']
        args = ['bashful_stage2', '--mode','all','--budget','480',
                '--initial-pose', *map(str,pose), '--refine-initial-pose',
                '--linear-speed',str(v),'--turn-speed',str(w),
                '--handover', str(folder/'map/handover.json'), '--field-link',str(folder)]
    else:
        raise ValueError('Invalid stage/robot')
    with (folder/'worker.log').open('wb') as log:
        return subprocess.Popen([sys.executable, '-m', 'edgeai_autonomy.'+args[0], *args[1:],
                                 '--config-dir', str(folder.parent/'config'),
                                 '--output',str(folder/'output'), '--robot-id',rid],
                                stdin=subprocess.DEVNULL, stdout=log, stderr=subprocess.STDOUT,
                                start_new_session=True)


def control(folder, msg):
    tmp = folder/'control.tmp'
    tmp.write_text(json.dumps(dict(stamp=time.monotonic(), stop=bool(msg.get('stop')),
                                   command=msg.get('command', {}))))
    tmp.replace(folder/'control.json')


def preflight(node, rid):
    seen = {}
    def sample(topic, message):
        seen[topic] = (time.monotonic(),message)
    topics = {'/odom':Odometry, '/lidar/scan':LaserScan}
    camera = {'/realsense/color/camera_info': CameraInfo, '/realsense/color/image_raw': Image}
    for topic, cls in {**topics, **camera}.items():
        node.create_subscription(cls, topic, lambda m,t=topic:sample(t,m), qos_profile_sensor_data)

    def check():
        issues = [t for t in topics if t not in seen or time.monotonic()-seen[t][0] > .75]
        if '/odom' in seen:
            odom = seen['/odom'][1]
            v = odom.twist.twist
            if (odom.header.frame_id, odom.child_frame_id) != ('odom','base_link'):
                issues.append('odom frames')
            if not (abs(v.linear.x) < .02 and abs(v.angular.z) < .03):
                issues.append('not stationary')
        if node.count_publishers('/odom') != 1 or node.count_publishers('/lidar/scan') != 1:
            issues.append('odom / LiDAR source')
        if node.count_publishers('/cmd_vel') or node.count_subscribers('/cmd_vel') != 1:
            issues.append('cmd_vel ownership')
        elif [p.node_name for p in node.get_subscriptions_info_by_topic('/cmd_vel')] != ['zyq_velocity_feedback']:
            issues.append('team feedback adapter missing')
        if node.count_publishers('/map'):
            issues.append('existing map')
        return issues
    check.seen = seen
    check.camera_ready = lambda: all(t in seen and time.monotonic()-seen[t][0] <= .75 for t in camera)
    return check


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('id', choices=IDS)
    parser.add_argument('root', type=Path)
    args = parser.parse_args()
    root = args.root.resolve()
    rclpy.init(args=[])
    node = rclpy.create_node('field_link')
    check = preflight(node, args.id)
    inbound = queue.Queue()
    def reader():
        try:
            for line in sys.stdin:
                inbound.put(json.loads(line))
        finally:
            inbound.put(None)
    threading.Thread(target=reader, daemon=True).start()
    peer = dict(id=args.id, session=uuid4().hex, host=socket.gethostname(), domain=int(os.getenv('ROS_DOMAIN_ID','0')))
    worker = folder = None
    fix = dict(value=None)
    root.mkdir(parents=True, exist_ok=True)

    def scan():
        item = check.seen.get('/lidar/scan')
        return item[1] if item and time.monotonic()-item[0] < .5 else None

    def locate(request):
        try:
            fix['value'] = localize(request['bundle'], root/('locate_'+request['run']), scan, request['run'])
        except Exception as exc:
            fix['value'] = dict(run=request['run'], error=str(exc)[:200])
    last_view = stopping = 0.
    try:
        while rclpy.ok():
            now = time.monotonic()
            packet = dict(peer, issues=check() if worker is None else [], camera_ready=check.camera_ready())
            if fix['value']:
                packet['located'] = fix['value']
            if worker is not None:
                packet['run'] = folder.name
                output = folder/'output'
                rc = worker.poll()
                if rc is not None:
                    packet['done'] = True
                    if stage == 1 and (output/'handover.json').exists():
                        packet['bundle'] = pack_stage1_bundle(output)
                    elif stage != 1 and not rc and (folder/'stop.json').exists():
                        stopped = json.loads((folder/'stop.json').read_text())
                        if stopped['confirmed'] and stopped['robot']['localized']:
                            packet.update(robot=stopped['robot'],age=0.)
                        else:
                            packet['error'] = 'Stop or final localization unconfirmed'
                    else:
                        lines = (folder/'worker.log').read_text(errors='replace').strip().splitlines()
                        packet['error'] = lines[-1][:450] if lines else f'Exit {rc}, stop unconfirmed'
                elif stopping and now-stopping > 15.:
                    raise RuntimeError('Worker shutdown timeout')
                elif stage == 1:
                    if now-last_view > .5 and (output/'view.json').is_file():
                        packet['view'] = json.loads((output/'view.json').read_text())
                        last_view = now
                elif (folder/'telemetry.json').is_file():
                    sample = json.loads((folder/'telemetry.json').read_text())
                    sample['age'] += max(0., now-sample.pop('stamp'))
                    packet.update(sample)
            print('@fleet@'+json.dumps(packet, separators=(',',':'), allow_nan=False), flush=True)
            while inbound.empty() or time.monotonic()-now < .055:
                if time.monotonic()-now > (10 if worker is None or packet.get('done') else 2.5):
                    raise RuntimeError('R1 link timeout')
                rclpy.spin_once(node, timeout_sec=.01)
            msg = inbound.get()
            if msg is None:
                break
            if worker is None and msg.get('locate'):
                fix['value'] = None
                threading.Thread(target=locate, args=(msg['locate'],), daemon=True).start()
            elif worker is None:
                if (msg.get('stage') and not msg.get('stop') and not check()
                        and (msg['stage'] != 1 or check.camera_ready())):
                    if not re.fullmatch('[0-9a-f]{32}', msg['run']):
                        raise ValueError('Invalid run')
                    stage = msg['stage']
                    folder = root/msg['run']
                    folder.mkdir()
                    control(folder, msg)
                    worker = launch(folder,args.id,msg)
                    stopping = last_view = 0.
            elif packet.get('done') and (msg.get('ack') or msg.get('stop')):
                worker = None
            elif msg.get('stop') or msg.get('run') != folder.name:
                if not stopping:
                    stopping = time.monotonic()
                    control(folder, dict(stop=True))
                    worker.send_signal(signal.SIGINT)
            else:
                control(folder, msg)
    finally:
        if worker and worker.poll() is None:
            control(folder, dict(stop=True))
            worker.send_signal(signal.SIGINT)
            try:
                worker.wait(timeout=15)
            except subprocess.TimeoutExpired:
                os.killpg(worker.pid, signal.SIGTERM)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

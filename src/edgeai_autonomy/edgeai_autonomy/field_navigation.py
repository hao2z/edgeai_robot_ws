"""Robot-local Nav2 execution. Only R1 creates or retires assignments."""
import json
import math
import time

from geometry_msgs.msg import Twist
from std_msgs.msg import Float64

from .motion_safety import base_center_xy, pose_from_base_center
from .stage2_policy import RADIUS, departure_peer_clear
from .stage1 import StageEnded, stamp


def in_field_rescue_region(pose, target, peers):
    """Use chassis centre and keep at least 8 cm inside the scoring radius."""
    if not target or math.dist(pose[:2], (target['x_m'],target['y_m'])) > RADIUS[target['kind']]-.08:
        return False
    for peer in peers:
        actual = peer['pose']
        if actual is None or math.dist(pose[:2], actual[:2]) < .59:
            return False
        if not departure_peer_clear(pose, [actual]):
            return False
        if not peer['holding']:
            slot = peer['slot']
            if math.dist(pose[:2], slot['pose'][:2]) < .59:
                return False
            for i in range(9):
                f = i/8
                entry = tuple(a+(b-a)*f for a,b in zip(slot['approach'],slot['pose']))
                if not departure_peer_clear(pose, [entry]):
                    return False
    return True


def run_field(node, link):
    active = held = event = None
    command = {}
    tick = node.tick
    last = 0.

    def exchange():
        nonlocal command, last
        tick()
        now = time.monotonic()
        if now-last < .035:
            return
        last = now
        envelope = json.loads((link/'control.json').read_text())
        if now-envelope['stamp'] > 2.5 or envelope.get('stop'):
            node.stage.end('referee_stop')
            raise StageEnded('referee_stop')
        command = envelope.get('command') or {}
        node.assignment_cancelled = bool(active and active != command.get('assignment_id'))
        if node.odom is None or not -.05 <= node.now()-stamp(node.odom) <= .50:
            raise RuntimeError('Stale odometry during rescue')
        v = node.odom.twist.twist
        still = abs(v.linear.x) < .02 and abs(v.angular.z) < .03
        status = ('holding' if held and still else 'idle' if still and not active else 'executing')
        state = node._telemetry_dict(node.stage.clock.elapsed(), status, active)
        if not state['localized']:
            raise RuntimeError('Lost map localization during rescue')
        tmp = link/'telemetry.tmp'
        tmp.write_text(json.dumps(dict(robot=state, event=event, stamp=now,
                                       age=max(0., node.now()-stamp(node.odom))), allow_nan=False))
        tmp.replace(link/'telemetry.json')

    def safely_in_zone():
        pose = node.position()
        guard = node.guard_detail
        if (pose is None or time.monotonic()-node.guard_received > .5
                or not guard.get('scan_valid')
                or (guard.get('clearance_m') is not None and guard['clearance_m'] < 0.)):
            return False
        center = (*base_center_xy(*pose, node.center_offset_x), pose[2])
        return in_field_rescue_region(center, command.get('target'), command.get('peers', []))

    node.start_pub.publish(Float64(data=node.now()))
    node.wait(lambda: node.stage.clock.start is not None, 5., 'stage clock')
    node.tick = exchange
    try:
        while True:
            exchange()
            aid = command.get('assignment_id')
            if active != aid:
                active, held, event = aid, None, None
                node.assignment_cancelled = False
            if not active or event:
                node.stop.publish(Twist())
                continue
            steps = []
            waypoints = list(command.get('waypoints') or ())
            for wi, (x, y) in enumerate(waypoints):
                px, py, _ = node.position()
                steps.append(('wp', wi, (x, y, math.atan2(y-py, x-px))))
            approach = command.get('approach_pose')
            if approach and math.dist(approach[:2], command['goal_pose'][:2]) > .12:
                steps.append(('approach', None, approach))
            steps.append(('goal', None, command['goal_pose']))
            for i, (kind, wi, pose) in enumerate(steps):
                goal = pose_from_base_center(*pose, node.center_offset_x)
                if kind != 'wp' and safely_in_zone():
                    held = aid
                    break
                node.navigation_arrival = safely_in_zone if kind != 'wp' else None
                try:
                    navigated = node.navigate(*goal, f'{aid}_{i}')
                finally:
                    node.navigation_arrival = None
                if node.assignment_cancelled:
                    break
                if kind != 'wp' and safely_in_zone():
                    held = aid
                    break
                if not navigated:
                    break
                if kind == 'wp':
                    event = dict(assignment_id=aid, robot_id=node.robot_id,
                                 event='waypoint_reached', waypoint_index=wi)
                    last = 0.
                    exchange()
            else:
                if not command.get('target') or safely_in_zone():
                    held = aid
            node.stop.publish(Twist())
            if not node.assignment_cancelled:
                event = dict(assignment_id=aid, robot_id=node.robot_id,
                             event='arrived' if held else 'nav_failed')
                last = 0.
                exchange()
    except StageEnded:
        pass
    finally:
        node.stage.end('referee_stop')
        stopped = node.stage.stop_and_confirm()
        stopped['robot'] = node._telemetry_dict(node.stage.clock.elapsed(), 'idle', None)
        (link/'stop.json').write_text(json.dumps(stopped))
    return stopped['confirmed']

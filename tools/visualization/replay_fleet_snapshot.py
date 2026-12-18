"""Publish a recorded fleet snapshot for RViz, using only /recorded topics."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
from PIL import Image
import rclpy
from geometry_msgs.msg import Point, TransformStamped
from nav_msgs.msg import OccupancyGrid
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from visualization_msgs.msg import Marker, MarkerArray
from tf2_ros import StaticTransformBroadcaster
import yaml


COLORS = [(1., .55, .12), (.20, .65, 1.), (.35, .9, .45), (1., .35, .75)]


class Snapshot(Node):
    def __init__(self, args):
        super().__init__('recorded_fleet_snapshot')
        self.args = args
        self.fleet = json.loads(args.fleet.read_text())
        self.reference = json.loads(args.reference.read_text())['arena_in_map']
        with args.targets.open(newline='') as source:
            self.targets = [row for row in csv.DictReader(source) if row['target_id']]
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_publisher = self.create_publisher(OccupancyGrid, '/recorded/map', qos)
        self.target_publisher = self.create_publisher(MarkerArray, '/recorded/targets', qos)
        self.robot_publishers = {
            name: self.create_publisher(MarkerArray, '/recorded/'+name, qos)
            for name in self.fleet['robots']}
        self.map = self.load_map()
        self.broadcaster = StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.frame_id = 'arena'
        transform.child_frame_id = 'recorded_snapshot'
        transform.transform.rotation.w = 1.
        self.broadcaster.sendTransform(transform)
        self.create_timer(1., self.publish)
        self.publish()

    def load_map(self):
        config = yaml.safe_load(self.args.map.read_text())
        pixels = np.asarray(Image.open(self.args.map.parent/config['image']).convert('L'))
        probability = pixels/255. if config['negate'] else 1.-pixels/255.
        values = np.full(pixels.shape, -1, dtype=np.int8)
        values[probability < config['free_thresh']] = 0
        values[probability > config['occupied_thresh']] = 100
        message = OccupancyGrid()
        message.header.frame_id = 'arena'
        message.info.resolution = float(config['resolution'])
        message.info.height, message.info.width = pixels.shape
        x, y, yaw = config['origin']
        message.info.origin.position.x = float(x)
        message.info.origin.position.y = float(y)
        message.info.origin.orientation.z = math.sin(yaw/2)
        message.info.origin.orientation.w = math.cos(yaw/2)
        message.data = np.flipud(values).ravel().tolist()
        return message

    def arena(self, pose):
        x, y, angle = self.reference
        dx, dy = pose['x']-x, pose['y']-y
        return (math.cos(angle)*dx+math.sin(angle)*dy,
                -math.sin(angle)*dx+math.cos(angle)*dy,
                pose.get('yaw', 0.)-angle)

    def marker(self, index, kind, color, x=0., y=0., z=.05):
        marker = Marker()
        marker.header.frame_id = 'arena'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'recorded'
        marker.id, marker.type = index, kind
        marker.pose.position.x, marker.pose.position.y, marker.pose.position.z = float(x), float(y), z
        marker.pose.orientation.w = 1.
        marker.color.r, marker.color.g, marker.color.b = color
        marker.color.a = 1.
        return marker

    def text(self, index, value, x, y, color=(.95, .95, .95), size=.13):
        marker = self.marker(index, Marker.TEXT_VIEW_FACING, color, x, y, .2)
        marker.text, marker.scale.z = value, size
        return marker

    def robot(self, name, row, color):
        x, y, yaw = self.arena(row['pose'])
        body = self.marker(0, Marker.CUBE, color, x-.10*math.cos(yaw), y-.10*math.sin(yaw))
        body.pose.orientation.z, body.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        body.scale.x, body.scale.y, body.scale.z = .425, .33, .08
        arrow = self.marker(1, Marker.ARROW, color)
        arrow.points = [Point(x=x, y=y, z=.12), Point(x=x+.40*math.cos(yaw), y=y+.40*math.sin(yaw), z=.12)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .04, .10, .12
        marker_id = (row.get('goal') or {}).get('target_id')
        assignment = next((t['target_id'] for t in self.targets if int(t['marker_id']) == marker_id), 'idle')
        result = [body, arrow, self.text(2, name+' / '+assignment, x+.18, y+.32, color, .14)]
        if row.get('goal'):
            gx, gy, _ = self.arena(row['goal'])
            link = self.marker(3, Marker.LINE_STRIP, color)
            link.scale.x = .025
            link.points = [Point(x=x, y=y, z=.09), Point(x=gx, y=gy, z=.09)]
            goal = self.marker(4, Marker.SPHERE, color, gx, gy)
            goal.scale.x = goal.scale.y = goal.scale.z = .11
            result.extend([link, goal])
        return MarkerArray(markers=result)

    def publish(self):
        self.map.header.stamp = self.get_clock().now().to_msg()
        self.map_publisher.publish(self.map)
        markers = []
        for i, row in enumerate(self.targets):
            x, y = float(row['x']), float(row['y'])
            cooperative = row['target_type'] == 'cooperative'
            color = (.95, .8, .25) if cooperative else (.75, .9, 1.)
            target = self.marker(i*3, Marker.CYLINDER, color, x, y)
            target.scale.x = target.scale.y = .13
            target.scale.z = .08
            markers.extend([target, self.text(i*3+1, row['target_id'], x, y+.18, color)])
            if row['marker_id'] == '5':
                ring = self.marker(i*3+2, Marker.LINE_STRIP, color)
                ring.scale.x = .02
                ring.points = [Point(x=x+.7*math.cos(a*math.pi/32), y=y+.7*math.sin(a*math.pi/32), z=.03) for a in range(65)]
                markers.append(ring)
        markers.extend([
            self.text(100, 'RECORDED COMPETITION SNAPSHOT', 2.5, 6.05, size=.17),
            self.text(102, 'Goal links / C2 region: 0.7 m', 2.5, -.43, size=.13)])
        self.target_publisher.publish(MarkerArray(markers=markers))
        for i, (name, row) in enumerate(sorted(self.fleet['robots'].items())):
            self.robot_publishers[name].publish(self.robot(name, row, COLORS[i % len(COLORS)]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for option in ('map', 'fleet', 'reference', 'targets'):
        parser.add_argument('--'+option, required=True, type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Snapshot(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

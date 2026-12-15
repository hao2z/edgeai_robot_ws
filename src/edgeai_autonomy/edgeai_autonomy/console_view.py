"""Laptop-only, read-only RViz bridge. No robot DDS connection or command topics."""
import gzip
import json
import urllib.request
from urllib.error import URLError

import rclpy
from geometry_msgs.msg import Point
from nav_msgs.msg import GridCells, OccupancyGrid
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from visualization_msgs.msg import MarkerArray

from .fleet import robot_markers


def to_samples(data):
    samples = [None]*4
    for robot in data.get('robots', []):
        if robot['localized']:
            idx = int(robot['robot_id'].split('_')[1])-1
            samples[idx] = dict(x=robot['x_m'], y=robot['y_m'], yaw=robot['yaw_rad'],
                                valid=data['fresh'])
    return samples


def occupancy(m, stamp):
    msg = OccupancyGrid()
    msg.header.frame_id, msg.header.stamp = 'map', stamp
    msg.info.width, msg.info.height = m['width'], m['height']
    msg.info.resolution = float(m['resolution'])
    msg.info.origin.position.x, msg.info.origin.position.y = map(float, m['origin'][:2])
    msg.info.origin.orientation.w = 1.
    msg.data = m['data']
    return msg


def layers(m, stamp):
    # GridCells avoids RViz's indexed texture shader on hybrid laptop drivers.
    free, walls = GridCells(), GridCells()
    for msg in (free, walls):
        msg.header.frame_id, msg.header.stamp = 'map', stamp
        msg.cell_width = msg.cell_height = float(m['resolution'])
    ox, oy = m['origin'][:2]
    for i, value in enumerate(m['data']):
        if value < 0:
            continue
        y, x = divmod(i, m['width'])
        msg = free if value <= 25 else walls
        msg.cells.append(Point(x=ox+(x+.5)*msg.cell_width, y=oy+(y+.5)*msg.cell_height))
    return free, walls


class Viewer(Node):
    def __init__(self):
        super().__init__('console_monitor')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.grid = self.create_publisher(OccupancyGrid, '/console/map', qos)
        self.layers = [self.create_publisher(GridCells, '/console/'+name, qos)
                       for name in ('free','walls')]
        self.fleet = self.create_publisher(MarkerArray, '/console/robots', 1)
        self.request = urllib.request.Request('http://127.0.0.1:19096/api/view',
                                              headers={'Accept-Encoding': 'gzip'})
        self.last = None
        self.create_timer(.25, self.refresh)

    def refresh(self):
        try:
            with urllib.request.urlopen(self.request, timeout=1.) as response:
                raw = response.read()
                if response.headers.get('Content-Encoding') == 'gzip':
                    raw = gzip.decompress(raw)
                data = json.loads(raw)
        except (URLError, OSError, ValueError) as err:
            self.get_logger().warning(str(err), throttle_duration_sec=10.)
            return  # Markers expire within 2 seconds, even if the SSH tunnel goes down.
        stamp = self.get_clock().now().to_msg()
        m = data.get('map')
        if m != self.last:
            if not m:
                m = dict(width=1, height=1, resolution=1., origin=[0, 0], data=[-1])
            self.grid.publish(occupancy(m, stamp))
            for pub, msg in zip(self.layers, layers(m, stamp)):
                pub.publish(msg)
            self.last = data.get('map')
        self.fleet.publish(robot_markers(to_samples(data), stamp))


def main():
    rclpy.init()
    node = Viewer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()

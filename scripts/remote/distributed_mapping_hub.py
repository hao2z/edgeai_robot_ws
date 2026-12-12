"""R1-owned public map and graph interface for upstream per-robot SLAM."""
from functools import partial
import json
import math

from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger
from nav_msgs.msg import OccupancyGrid
from geometry_msgs.msg import TransformStamped
from edgeai_mapping.distributed_graph import align_graph
from edgeai_runtime.mission_fleet import slam_robots


class DistributedMappingHub(Node):
    def __init__(self, config):
        super().__init__('distributed_mapping_hub')
        self.config = config
        self.robots = tuple(slam_robots(config))
        self.reference = self.robots[0]
        self.graphs = {}
        self.maps = {}
        self.alignments = {}
        self.group = ReentrantCallbackGroup()
        self.finalized = False
        self.qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', self.qos)
        self.graph_pub = self.create_publisher(String, '/slam_toolbox/anchor_graph', self.qos)
        self.status_pub = self.create_publisher(String, '/joint_mapping/status', self.qos)
        self.alignment_pubs = {}
        self.finalizers = {}
        self.exporters = {}
        self.subscriptions_owned = []
        for robot in self.robots:
            self.alignment_pubs[robot] = self.create_publisher(TransformStamped, '/'+robot+'/slam/map_alignment', self.qos)
            self.finalizers[robot] = self.create_client(Trigger, '/'+robot+'/slam_toolbox/finalize_anchors', callback_group=self.group)
            self.exporters[robot] = self.create_client(Trigger, '/'+robot+'/slam_toolbox/export_graph', callback_group=self.group)
            self.subscriptions_owned += [
                self.create_subscription(String, '/'+robot+'/slam_toolbox/anchor_graph', partial(self.receive_graph, robot), self.qos),
                self.create_subscription(OccupancyGrid, '/'+robot+'/slam/map', partial(self.receive_map, robot), self.qos)]
        self.create_service(Trigger, '/slam_toolbox/finalize_anchors', self.finalize, callback_group=self.group)
        self.create_service(Trigger, '/slam_toolbox/export_graph', self.export, callback_group=self.group)
        self.create_timer(.5, self.publish_status)

    def receive_graph(self, robot, message):
        try:
            graph = json.loads(message.data)
            if graph['frame_id'] != robot+'/map':
                raise ValueError('Unexpected map frame')
            previous=self.graphs.get(robot)
            if robot==self.reference and previous and previous.get('epoch')!=graph.get('epoch'):
                self.finalized=False;self.alignments.clear();self.graphs.clear();self.maps.clear()
            self.graphs[robot] = graph
            self.publish_graph()
        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().error('SLAM graph rejected for '+robot+': '+str(error))

    def receive_map(self, robot, message):
        self.maps[robot] = message
        if robot == self.reference:
            # Reference graph and raster always share the same rigid coordinates.
            message.header.frame_id = 'map'
            self.map_pub.publish(message)

    def publish_graph(self):
        reference = self.graphs.get(self.reference)
        if not reference or not reference.get('nodes'):
            return
        public = dict(reference, frame_id='map', finalized=self.finalized)
        self.graph_pub.publish(String(data=json.dumps(public)))
        for robot, graph in self.graphs.items():
            transform = [0., 0., 0.] if robot == self.reference else align_graph(reference, graph)
            if transform is None:
                continue
            self.alignments[robot] = transform
            message = TransformStamped()
            message.header.stamp = self.get_clock().now().to_msg()
            message.header.frame_id = 'map'
            message.child_frame_id = robot+'/map'
            message.transform.translation.x, message.transform.translation.y = transform[:2]
            message.transform.rotation.z = math.sin(transform[2]/2)
            message.transform.rotation.w = math.cos(transform[2]/2)
            self.alignment_pubs[robot].publish(message)

    def publish_status(self):
        sources = {r: dict(accepted=sum(n.get('robot_id') == r for n in self.graphs.get(self.reference, {}).get('nodes', [])),
                           graph_received=r in self.graphs, aligned=r in self.alignments) for r in self.robots}
        ready = all(s['accepted'] and s['aligned'] for s in sources.values())
        self.status_pub.publish(String(data=json.dumps(dict(
            active=bool(self.graphs), alignment_accepted=ready, finalized=self.finalized,
            frozen=self.finalized, frame_id='map', stamp_ns=self.get_clock().now().nanoseconds,
            failure_reason='', sources=sources, backend='upstream_decentralized'))))

    async def finalize(self, request, response):
        # Freeze every graph, including external scan callbacks, before selecting the final reference.
        for robot, client in self.finalizers.items():
            if not client.service_is_ready():
                response.message = 'SLAM finalizer unavailable: '+robot
                return response
            result = await client.call_async(request)
            if not result.success:
                response.message = robot+': '+result.message
                return response
            self.graphs[robot] = json.loads(result.message)
        reference = self.graphs.get(self.reference, {})
        present = {n.get('robot_id') for n in reference.get('nodes', [])}
        if not set(self.robots) <= present:
            response.message = 'Reference graph lacks fleet sources: '+str(set(self.robots)-present)
            return response
        self.finalized = True
        self.publish_graph()
        self.publish_status()
        response.success = True
        response.message = json.dumps(dict(reference, frame_id='map', finalized=True))
        return response

    async def export(self, request, response):
        if not self.finalized:
            response.message = 'Finalize all mappers before exporting'
            return response
        client = self.exporters[self.reference]
        if not client.service_is_ready():
            response.message = 'Reference graph exporter unavailable'
            return response
        result = await client.call_async(request)
        response.success, response.message = result.success, result.message
        return response

"""Directional scan routes and fan-out without requiring a ROS installation."""
from pathlib import Path
import re
import sys
from types import ModuleType
import unittest
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'scripts/remote'))
from mission_routes import routes
from simulation_routes import routes as monitor_routes
from slam_scan_router import wire_scan_router


ROBOTS = ('alpha', 'robot4', 'scout_7')


def matches(patterns, topic):
    # Zenoh 1.10.2 anchors each allow-list entry and joins them with '|'.
    return any(re.search(f'^{pattern}$', topic) for pattern in patterns)


class SlamScanRoutes(unittest.TestCase):
    def test_distributed_links_have_disjoint_ownership_and_direction(self):
        config = dict(fleet=dict(localization_robots=list(ROBOTS)),
                      deployment=dict(mode='distributed'))
        r1 = routes(config, 'remote')
        locals_by_robot = {
            robot: routes(config, 'local', robot, shared=robot == 'alpha')
            for robot in ROBOTS
        }
        for robot in ROBOTS:
            outgoing = f'/{robot}/slam/outgoing_scan'
            incoming = f'/{robot}/slam/incoming_scan'
            self.assertTrue(matches(r1['subscribers'], outgoing))
            self.assertTrue(matches(r1['publishers'], incoming))
            self.assertFalse(matches(r1['publishers'], outgoing))
            self.assertFalse(matches(r1['subscribers'], incoming))
            for owner, bridge in locals_by_robot.items():
                self.assertEqual(matches(bridge['publishers'], outgoing), owner == robot)
                self.assertEqual(matches(bridge['subscribers'], incoming), owner == robot)
                self.assertFalse(matches(bridge['publishers'], incoming))
                self.assertFalse(matches(bridge['subscribers'], outgoing))
        for topic in ('/map', '/slam_toolbox/anchor_graph', '/joint_mapping/status'):
            self.assertTrue(matches(r1['publishers'], topic))
            self.assertFalse(matches(r1['subscribers'], topic))
            for bridge in locals_by_robot.values():
                self.assertFalse(matches(bridge['publishers'], topic))
                self.assertTrue(matches(bridge['subscribers'], topic))

    def test_mapping_routes_follow_endpoint_owners(self):
        config = dict(fleet=dict(localization_robots=list(ROBOTS)),
                      deployment=dict(mode='distributed'))
        r1 = routes(config, 'remote')
        for owner in ROBOTS:
            shared = owner == ROBOTS[0]
            local = routes(config, 'local', owner, shared)
            snapshot = '/mapping/runtime/robot_snapshot'
            self.assertEqual(matches(local['service_servers'], snapshot), shared)
            self.assertEqual(matches(local['service_clients'], snapshot), not shared)
            self.assertFalse(matches(r1['service_servers'] + r1['service_clients'], snapshot))
            for name in ('finalize_anchors', 'export_graph'):
                topic = f'/slam_toolbox/{name}'
                self.assertEqual(matches(local['service_clients'], topic), shared)
                self.assertTrue(matches(r1['service_servers'], topic))
            for robot in ROBOTS:
                peer_pose = f'/cooperative_rescue/peer_pose/{robot}'
                self.assertTrue(matches(local['subscribers'], peer_pose))
                self.assertTrue(matches(r1['publishers'], peer_pose))
                for name in ('get_state', 'change_state'):
                    lifecycle = f'/{robot}/slam_toolbox/{name}'
                    self.assertEqual(matches(local['service_servers'], lifecycle), robot == owner)
                    self.assertEqual(matches(local['service_clients'], lifecycle), shared and robot != owner)
                    self.assertFalse(matches(r1['service_clients'] + r1['service_servers'], lifecycle))
                for suffix, local_key, remote_key in (
                    ('slam_toolbox/anchor_graph', 'publishers', 'subscribers'),
                    ('slam/map', 'publishers', 'subscribers'),
                    ('slam/pose', 'publishers', 'subscribers'),
                    ('slam/map_alignment', 'subscribers', 'publishers'),
                    ('slam_toolbox/finalize_anchors', 'service_servers', 'service_clients'),
                    ('slam_toolbox/export_graph', 'service_servers', 'service_clients'),
                    ('runtime/run_profile', 'action_servers', 'action_clients'),
                ):
                    topic = f'/{robot}/{suffix}'
                    self.assertEqual(matches(local[local_key], topic), robot == owner, topic)
                    self.assertTrue(matches(r1[remote_key], topic), topic)
            self.assertFalse(matches(local['publishers'], '/targets/observations'))

    def test_registry_routes_stay_on_the_shared_host(self):
        config = dict(fleet=dict(localization_robots=list(ROBOTS)),
                      deployment=dict(mode='distributed'))
        r1 = routes(config, 'remote')
        self.assertTrue(matches(r1['subscribers'], '/targets/estimates'))
        self.assertFalse(matches(r1['publishers'], '/targets/estimates'))
        for owner in ROBOTS:
            shared = owner == ROBOTS[0]
            local = routes(config, 'local', owner, shared)
            self.assertEqual(matches(local['publishers'], '/targets/estimates'), shared)
            self.assertEqual(matches(local['subscribers'], '/targets/estimates'), not shared)
            for robot in ROBOTS:
                observation = f'/{robot}/targets/observations'
                self.assertEqual(matches(local['publishers'], observation), robot == owner)
                self.assertEqual(matches(local['subscribers'], observation), shared and robot != owner)
                self.assertFalse(matches(r1['publishers'] + r1['subscribers'], observation))
            self.assertEqual(local['action_servers'].count(f'/{owner}/runtime/run_profile'), 1)
            self.assertFalse(matches(local['service_servers'], f'/{owner}/slam/export_graph'))

    def test_monitor_omits_only_the_internal_scan_topics(self):
        remote = monitor_routes(ROBOTS, 'remote')
        local = monitor_routes(ROBOTS, 'local')
        for robot in (*ROBOTS, 'unlisted'):
            for name in ('incoming_scan', 'outgoing_scan'):
                topic = f'/{robot}/slam/{name}'
                for bridge in (remote, local):
                    for direction in ('publishers', 'subscribers'):
                        self.assertFalse(matches(bridge[direction], topic))
        for topic in ('/map', '/tf', '/alpha/slam', '/alpha/slam/incoming',
                      '/alpha/slam/incoming_scan_debug', '/alpha/slam/outgoing_scan/extra',
                      '/alpha/slam/pose', '/alpha/truth/markers'):
            self.assertTrue(matches(remote['publishers'], topic), topic)
            self.assertTrue(matches(local['subscribers'], topic), topic)

    def test_router_forwards_the_same_message_to_each_peer_once(self):
        msg = ModuleType('edgeai_mapping_msgs.msg')
        msg.LocalizedLaserScan = type('LocalizedLaserScan', (), {})
        package = ModuleType('edgeai_mapping_msgs')
        package.msg = msg
        node = Mock()
        publishers = {f'/{robot}/slam/incoming_scan': Mock() for robot in ROBOTS}
        node.create_publisher.side_effect = lambda _, topic, depth: publishers[topic]
        with patch.dict(sys.modules, {'edgeai_mapping_msgs': package, 'edgeai_mapping_msgs.msg': msg}):
            wire_scan_router(node, ROBOTS)

        subscriptions = node.create_subscription.call_args_list
        self.assertEqual(len(subscriptions), len(ROBOTS))
        for robot, call in zip(ROBOTS, subscriptions):
            kind, topic, callback, depth = call.args
            self.assertIs(kind, msg.LocalizedLaserScan)
            self.assertEqual(topic, f'/{robot}/slam/outgoing_scan')
            self.assertEqual(depth, 50)
            message = kind()
            callback(message)
            for destination, publisher in publishers.items():
                if destination == f'/{robot}/slam/incoming_scan':
                    publisher.publish.assert_not_called()
                else:
                    publisher.publish.assert_called_once_with(message)
                    self.assertIs(publisher.publish.call_args.args[0], message)
                publisher.reset_mock()


if __name__ == '__main__':
    unittest.main()

"""Native composed navigation lifecycle, sensor recovery costmap and Spin action."""
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import time
import unittest

import rclpy
import yaml
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import TransformStamped, Twist
from lifecycle_msgs.srv import GetState
from nav_msgs.msg import OccupancyGrid, Odometry
from nav2_msgs.action import Spin
from nav2_msgs.msg import Costmap
from nav2_msgs.srv import ManageLifecycleNodes
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy
from sensor_msgs.msg import LaserScan
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Header
from tf2_ros import TransformBroadcaster

ROOT = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(ROOT/'src/edgeai_navigation/scripts'), str(ROOT/'src/edgeai_navigation')]
from navigation_config import load_navigation
from fleet_config import configure_peer_costmaps, namespaced_config


class NativeRecoveryCostmap(unittest.TestCase):
    def test_composed_lifecycle_sensors_and_native_spin(self):
        self.assertNotIn(os.environ.get('ROS_DOMAIN_ID', '0'), ('0', '86'))
        rclpy.init()
        node = rclpy.create_node('native_recovery_probe')
        process = None
        with tempfile.TemporaryDirectory() as tmp:
            log_path = Path(tmp)/'navigation.log'
            try:
                config = load_navigation(ROOT/'src/edgeai_navigation/config', 'rpp', depth_obstacles=True)
                config['navigation_launch']['ros__parameters']['use_composition'] = (
                    os.environ.get('EDGEAI_TEST_COMPOSITION','true') == 'true')
                configure_peer_costmaps(config, 'robot1', {'enabled': True}, ['robot1', 'robot2'])
                config = namespaced_config(config, 'robot1')
                def wall_clock(value):
                    if isinstance(value, dict):
                        if 'use_sim_time' in value:value['use_sim_time'] = False
                        for child in value.values():wall_clock(child)
                wall_clock(config)
                params = Path(tmp)/'nav.yaml'
                params.write_text(yaml.safe_dump(config))
                launch = Path(tmp)/'probe.launch.py'
                launch.write_text('''import importlib.util, yaml
from launch import LaunchDescription
from launch.actions import GroupAction
from launch_ros.actions import PushRosNamespace, SetParameter, SetRemap
def generate_launch_description():
    spec=importlib.util.spec_from_file_location('managed', %r)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    params=yaml.safe_load(open(%r))
    return LaunchDescription([GroupAction([PushRosNamespace('robot1'),
        SetParameter('use_sim_time',False), SetRemap(src='/tf',dst='/tf'),
        SetRemap(src='/tf_static',dst='/tf_static'),
        *module.navigation_nodes(params,%r,'robot1')])])
''' % (str(ROOT/'src/edgeai_navigation/launch/managed_navigation.launch.py'), str(params), str(params)))
                map_pub = node.create_publisher(OccupancyGrid, '/map',
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
                laser = node.create_publisher(LaserScan, '/robot1/scan', 1)
                depth = node.create_publisher(PointCloud2, '/robot1/camera/obstacle_points', 1)
                odometry = node.create_publisher(Odometry, '/robot1/odom', 1)
                tf = TransformBroadcaster(node)
                state = {'yaw': 0., 'angular': 0., 'grid': None}
                cmd = node.create_subscription(Twist, '/robot1/cmd_vel_nav',
                    lambda msg:state.update(angular=msg.angular.z), 1)
                grid_sub = node.create_subscription(Costmap, '/robot1/recovery_costmap/costmap_raw',
                    lambda msg:state.update(grid=msg), 1)
                last = time.monotonic()
                def tick():
                    nonlocal last
                    now = time.monotonic();state['yaw'] += state['angular']*(now-last);last = now
                    stamp = node.get_clock().now().to_msg()
                    transforms = []
                    for parent, child, x, y, yaw in [('map','robot1/odom',0.,0.,0.),
                        ('robot1/odom','robot1/base_footprint',.5,.5,state['yaw'])]:
                        t = TransformStamped();t.header = Header(stamp=stamp, frame_id=parent)
                        t.child_frame_id=child;t.transform.translation.x=x;t.transform.translation.y=y
                        t.transform.rotation.z=math.sin(yaw/2);t.transform.rotation.w=math.cos(yaw/2)
                        transforms.append(t)
                    tf.sendTransform(transforms)
                    world = OccupancyGrid();world.header=Header(stamp=stamp,frame_id='map')
                    world.info.resolution=.05;world.info.width=100;world.info.height=100
                    world.info.origin.position.x=-2.;world.info.origin.position.y=-2.
                    world.info.origin.orientation.w=1.;world.data=[0]*10000;map_pub.publish(world)
                    scan=LaserScan();scan.header=Header(stamp=stamp,frame_id='robot1/base_footprint')
                    scan.angle_min=-.01;scan.angle_max=.01;scan.angle_increment=.01
                    scan.range_min=.05;scan.range_max=3.;scan.ranges=[1.,1.,1.];laser.publish(scan)
                    depth.publish(create_cloud_xyz32(Header(stamp=stamp,frame_id='robot1/odom'),[(.5,1.1,.2)]))
                    odom=Odometry();odom.header=Header(stamp=stamp,frame_id='robot1/odom')
                    odom.child_frame_id='robot1/base_footprint';odom.pose.pose.position.x=.5
                    odom.pose.pose.position.y=.5;odom.pose.pose.orientation=transforms[-1].transform.rotation
                    odom.twist.twist.angular.z=state['angular'];odometry.publish(odom)
                timer=node.create_timer(.03,tick)
                with log_path.open('w') as log:
                    process=subprocess.Popen(['ros2','launch',str(launch)],stdout=log,stderr=log,start_new_session=True)
                def wait(predicate, timeout=35.):
                    end=time.monotonic()+timeout
                    while time.monotonic()<end:
                        rclpy.spin_once(node,timeout_sec=.02)
                        if predicate():return
                        if process.poll() is not None:break
                    saved=ROOT/'tests/results'/('recovery-costmap-'+str(process.pid)+'.log')
                    saved.parent.mkdir(parents=True,exist_ok=True)
                    saved.write_text(log_path.read_text())
                    self.fail('Native recovery timeout/exit; log: '+str(saved)+'\n'+log_path.read_text()[-8000:])
                for name in ('recovery_costmap/recovery_costmap','behavior_server','bt_navigator'):
                    client=node.create_client(GetState,'/robot1/'+name+'/get_state')
                    wait(client.service_is_ready)
                    def active():
                        future=client.call_async(GetState.Request())
                        wait(future.done,5.)
                        return future.result().current_state.id == 3
                    wait(active)
                def marked(x,y):
                    grid=state['grid']
                    if grid is None:return False
                    meta=grid.metadata
                    u=int((x-meta.origin.position.x)/meta.resolution)
                    v=int((y-meta.origin.position.y)/meta.resolution)
                    return any(grid.data[j*meta.size_x+i] == 254
                        for j in range(max(0,v-1),min(meta.size_y,v+2))
                        for i in range(max(0,u-1),min(meta.size_x,u+2)))
                wait(lambda:marked(1.5,.5) and marked(.5,1.1))
                spin=ActionClient(node,Spin,'/robot1/spin');wait(spin.server_is_ready)
                goal=Spin.Goal();goal.target_yaw=.15;goal.time_allowance.sec=10
                future=spin.send_goal_async(goal);wait(future.done)
                self.assertTrue(future.result().accepted)
                result=future.result().get_result_async();wait(result.done,15.)
                self.assertEqual(result.result().status,GoalStatus.STATUS_SUCCEEDED,
                                 log_path.read_text()[-5000:])
                self.assertNotIn('Costmap is not available',log_path.read_text())
                manager=node.create_client(ManageLifecycleNodes,
                    '/robot1/lifecycle_manager_recovery/manage_nodes')
                wait(manager.service_is_ready)
                for command, expected in ((ManageLifecycleNodes.Request.PAUSE,2),
                                          (ManageLifecycleNodes.Request.RESUME,3)):
                    transition=manager.call_async(ManageLifecycleNodes.Request(command=command))
                    wait(transition.done);self.assertTrue(transition.result().success)
                    check=node.create_client(GetState,'/robot1/recovery_costmap/recovery_costmap/get_state')
                    status=check.call_async(GetState.Request());wait(status.done)
                    self.assertEqual(status.result().current_state.id,expected)
            finally:
                if process and process.poll() is None:
                    os.killpg(process.pid,signal.SIGINT)
                    try:process.wait(timeout=8.)
                    except subprocess.TimeoutExpired:
                        os.killpg(process.pid,signal.SIGKILL);process.wait()
                node.destroy_node();rclpy.shutdown()


if __name__ == '__main__':
    unittest.main()

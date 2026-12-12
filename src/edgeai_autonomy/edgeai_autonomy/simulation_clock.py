"""Bridge true Gazebo time at 100 Hz, without flooding every ROS node at 1 kHz."""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from gz.transport13 import Node as GzNode, SubscribeOptions
from gz.msgs10.clock_pb2 import Clock as GzClock


class SimulationClock(Node):
    def __init__(self):
        super().__init__('simulation_clock')
        self.publisher=self.create_publisher(Clock,'/clock',QoSProfile(depth=1,reliability=ReliabilityPolicy.BEST_EFFORT))
        self.transport=GzNode()
        options=SubscribeOptions();options.msgs_per_sec=100
        self.transport.subscribe(GzClock,'/clock',self.receive,options)

    def receive(self,message):
        clock=Clock();clock.clock.sec=message.sim.sec;clock.clock.nanosec=message.sim.nsec
        self.publisher.publish(clock)


def main():
    rclpy.init();node=SimulationClock()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:
        node.transport.unsubscribe('/clock')
        node.destroy_node()
        if rclpy.ok():rclpy.shutdown()

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry

def main():
    rclpy.init()
    node = rclpy.create_node('student_odom_test')
    def receive(msg):
        print(f'Odometry received: x={msg.pose.pose.position.x}, y={msg.pose.pose.position.y}', flush=True)
    node.create_subscription(Odometry, '/odom', receive, 10)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()

if __name__ == '__main__':
    main()

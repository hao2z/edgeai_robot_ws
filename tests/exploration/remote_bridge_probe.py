"""Isolated two-host ROS probe: no robot interfaces and no actuation."""
import argparse
import json
import time
import rclpy
from rclpy.action import ActionClient, ActionServer, CancelResponse
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from example_interfaces.action import Fibonacci
from example_interfaces.srv import AddTwoInts
from std_msgs.msg import String


def wait(node, future, seconds=25):
    rclpy.spin_until_future_complete(node, future, timeout_sec=seconds)
    if not future.done():
        raise TimeoutError('ROS probe timed out')
    return future.result()


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('role', choices=('server', 'client'))
    a = p.parse_args()
    rclpy.init()
    node = Node('bridge_probe_'+a.role)
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    resources = []
    try:
        if a.role == 'server':
            pub = node.create_publisher(String, '/edgeai_probe/latched', qos)
            pub.publish(String(data='R1_LATCHED_OK'))
            echo = node.create_publisher(String, '/edgeai_probe/echo', 10)
            resources.append(node.create_subscription(String, '/edgeai_probe/input', echo.publish, 10))
            def add(request, response):
                response.sum = request.a + request.b
                return response
            resources.append(node.create_service(AddTwoInts, '/edgeai_probe/add', add))
            def execute(goal):
                sequence = [0, 1]
                for _ in range(goal.request.order):
                    if goal.is_cancel_requested:
                        goal.canceled()
                        return Fibonacci.Result(sequence=sequence)
                    sequence.append(sum(sequence[-2:]))
                    goal.publish_feedback(Fibonacci.Feedback(sequence=sequence))
                    time.sleep(.1)
                goal.succeed()
                return Fibonacci.Result(sequence=sequence)
            resources.append(ActionServer(node, Fibonacci, '/edgeai_probe/action', execute,
                callback_group=ReentrantCallbackGroup(),
                cancel_callback=lambda _: CancelResponse.ACCEPT))
            executor = MultiThreadedExecutor(num_threads=2)
            executor.add_node(node)
            executor.spin()
        else:
            seen = {}
            resources.append(node.create_subscription(String, '/edgeai_probe/latched',
                             lambda m: seen.update(latched=m.data), qos))
            resources.append(node.create_subscription(String, '/edgeai_probe/echo',
                             lambda m: seen.update(echo=m.data), 10))
            pub = node.create_publisher(String, '/edgeai_probe/input', 10)
            deadline = time.monotonic()+30
            while time.monotonic() < deadline and len(seen) < 2:
                pub.publish(String(data='WSL_TO_R1_OK'))
                rclpy.spin_once(node, timeout_sec=.2)
            assert seen == {'latched': 'R1_LATCHED_OK', 'echo': 'WSL_TO_R1_OK'}, seen
            service = node.create_client(AddTwoInts, '/edgeai_probe/add')
            assert service.wait_for_service(timeout_sec=20)
            assert wait(node, service.call_async(AddTwoInts.Request(a=19, b=23))).sum == 42
            action = ActionClient(node, Fibonacci, '/edgeai_probe/action')
            assert action.wait_for_server(timeout_sec=20)
            feedback = []
            goal = wait(node, action.send_goal_async(Fibonacci.Goal(order=5),
                        feedback_callback=lambda m: feedback.append(m.feedback.sequence)))
            assert goal.accepted
            assert wait(node, goal.get_result_async()).status == 4  # SUCCEEDED
            assert feedback
            goal = wait(node, action.send_goal_async(Fibonacci.Goal(order=100)))
            assert goal.accepted
            result = goal.get_result_async()
            assert wait(node, goal.cancel_goal_async()).goals_canceling
            assert wait(node, result).status == 5  # CANCELED
            print(json.dumps(dict(topic_bidirectional=True, transient_local=True,
                                  service=True, action_result=True, feedback=True, cancel=True)))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

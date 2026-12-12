"""Keep one launch-owned robot profile alive through a cancellable ROS action."""
import argparse
import signal
import time

import rclpy
from rclpy.action import ActionClient
from edgeai_interfaces.action import ManageStage


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--robot', required=True)
    p.add_argument('--profile', required=True)
    p.add_argument('--session', required=True)
    p.add_argument('--use-sim-time', choices=('true','false'), required=True)
    a = p.parse_args()
    rclpy.init(args=['--ros-args','-p','use_sim_time:='+a.use_sim_time],
                signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node('profile_owner_'+a.robot+'_'+a.profile)
    stopped = False
    def stop(*_):
        nonlocal stopped
        stopped = True
    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    client = ActionClient(node, ManageStage, '/'+a.robot+'/runtime/run_profile')
    handle = None
    def wait(future, seconds):
        deadline = time.monotonic()+seconds
        while not future.done() and time.monotonic()<deadline:
            rclpy.spin_once(node, timeout_sec=.05)
        if not future.done():
            raise TimeoutError('Robot profile response timed out: '+a.robot+'/'+a.profile)
        return future.result()
    try:
        if not client.wait_for_server(timeout_sec=20.):
            raise RuntimeError('Robot agent unavailable: '+a.robot)
        handle = wait(client.send_goal_async(ManageStage.Goal(operation=a.session+':'+a.profile)), 30.)
        if not handle.accepted:
            raise RuntimeError('Robot profile rejected: '+a.robot+'/'+a.profile)
        result = handle.get_result_async()
        while not stopped and not result.done():
            rclpy.spin_once(node, timeout_sec=.1)
        if not stopped:
            response = result.result().result
            if not response.success:
                raise RuntimeError(response.reason)
    finally:
        if handle is not None and handle.accepted:
            terminal = handle.get_result_async()
            if not terminal.done():
                wait(handle.cancel_goal_async(), 15.)
                wait(terminal, 30.)
        client.destroy()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()

"""Manual client for the same stage management API used by the mission tree."""
import argparse
import json
import signal
import time

import rclpy
from rclpy.action import ActionClient
from edgeai_interfaces.action import ManageStage
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('operation', choices=('status', 'quiesce', 'save_map',
        'supplement_mapping', 'resume_exploration', 'start_mapping', 'stop_mapping', 'start_localization', 'stop_localization',
        'activate_search', 'activate_rescue', 'export_targets'))
    parser.add_argument('--timeout', type=float, default=0., help='Operation wall timeout; 0 uses runtime config')
    parser.add_argument('--server-timeout', type=float, default=15.)
    parser.add_argument('--result-timeout', type=float, default=600., help='Maximum wall wait including server cleanup')
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    node = rclpy.create_node('manual_stage_client')
    interrupted = False
    def interrupt(*_):
        nonlocal interrupted
        interrupted = True
    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    def wait(future, timeout):
        end = time.monotonic()+timeout
        while not future.done() and time.monotonic()<end:
            rclpy.spin_once(node, timeout_sec=.1)
        if not future.done():
            raise TimeoutError('Stage interface response timed out')
        return future.result()
    try:
        if args.operation == 'status':
            client = node.create_client(Trigger, '/mission/stages/status')
            if not client.wait_for_service(timeout_sec=args.server_timeout):
                raise RuntimeError('Stage manager is unavailable')
            response = wait(client.call_async(Trigger.Request()), args.server_timeout)
            print(json.dumps(json.loads(response.message), indent=2, ensure_ascii=False))
            return 0 if response.success else 1
        client = ActionClient(node, ManageStage, '/mission/stages/manage')
        if not client.wait_for_server(timeout_sec=args.server_timeout):
            raise RuntimeError('Stage manager is unavailable')
        goal = wait(client.send_goal_async(ManageStage.Goal(operation=args.operation,
            timeout_sec=args.timeout), feedback_callback=lambda msg:
                print(msg.feedback.phase, msg.feedback.details_json, flush=True)), args.server_timeout)
        if not goal.accepted:
            raise RuntimeError('Stage rejected (invalid request or another operation is running)')
        result = goal.get_result_async()
        cancel_sent = False
        result_deadline = time.monotonic()+args.result_timeout
        while not result.done():
            rclpy.spin_once(node, timeout_sec=.1)
            if time.monotonic()>result_deadline:
                interrupted = True
            if interrupted and not cancel_sent:
                wait(goal.cancel_goal_async(), args.server_timeout)
                cancel_sent = True
                deadline = time.monotonic()+40.
            if cancel_sent and time.monotonic()>deadline:
                raise TimeoutError('Cancellation not confirmed; query stage status')
        response = result.result().result
        print(json.dumps(dict(success=response.success, reason=response.reason,
                        details=json.loads(response.details_json or '{}')), indent=2, ensure_ascii=False))
        return 0 if response.success else 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

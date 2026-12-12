"""Call the coordinator's fixed ROS stage-control services."""
import argparse
import json
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('stage', choices=('status', 'restart', 'mapping', 'target_search', 'rescue', 'task2b'))
    parser.add_argument('--session', required=True)
    args = parser.parse_args()
    import rclpy
    from std_srvs.srv import Trigger
    rclpy.init()
    node = rclpy.create_node('manual_mission_control')
    deadline = time.monotonic()+10.

    def call(name):
        client = node.create_client(Trigger, name)
        try:
            if not client.wait_for_service(timeout_sec=max(0., deadline-time.monotonic())):
                raise RuntimeError('Coordinator control service unavailable')
            future = client.call_async(Trigger.Request())
            while not future.done() and time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=.05)
            if not future.done():
                raise RuntimeError('Coordinator control response timed out; query status before retry')
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            return response.message
        finally:
            node.destroy_client(client)
    try:
        if args.stage == 'restart':
            status=json.loads(call('/mission/control/runtime_status'))
            if status['session']!=args.session:
                raise RuntimeError('Active supervisor belongs to another session')
            print(json.dumps(dict(accepted=True,message=call('/mission/control/restart'))))
            return 0
        status = json.loads(call('/mission/control/status'))
        if status['session'] != args.session:
            raise RuntimeError('Active coordinator belongs to another session')
        if args.stage == 'status':
            print(json.dumps(status))
        else:
            message = call('/mission/start_stage/'+args.stage)
            print(json.dumps(dict(accepted=True, stage=args.stage, message=message)))
        return 0
    except Exception as error:
        print(json.dumps(dict(error=str(error))))
        return 1
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    raise SystemExit(main())

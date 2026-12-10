"""Activate registered robots through the same local runtime interface as dispatch."""
import argparse
import json
import time


def activate(robots, session, timeout=100., enabled=True, restart_navigation=False):
    import rclpy
    from std_srvs.srv import Trigger, SetBool
    rclpy.init()
    node=rclpy.create_node('coordinator_robot_activation')
    def call(kind, name, request):
        deadline=time.monotonic()+timeout
        client=node.create_client(kind,name)
        try:
            if not client.wait_for_service(timeout_sec=min(timeout,15.)):
                raise RuntimeError('Runtime interface unavailable: '+name)
            future=client.call_async(request)
            while not future.done() and time.monotonic()<deadline:rclpy.spin_once(node,timeout_sec=.05)
            if not future.done():raise TimeoutError('Activation response timed out: '+name)
            result=future.result()
            if not result.success:raise RuntimeError(result.message)
            return result.message
        finally:node.destroy_client(client)
    try:
        status=json.loads(call(Trigger,'/mission/control/status',Trigger.Request()))
        if status['session']!=session:raise RuntimeError('Active coordinator belongs to another session')
        registered = status.get('robots')
        # Registration is also validated by the HTTP boundary; ROS rejects unknown services.
        if registered and any(r not in registered for r in robots):
            raise ValueError('Unknown robot')
        if restart_navigation:
            return {r:json.loads(call(Trigger,'/'+r+'/runtime/restart_navigation',Trigger.Request())) for r in robots}
        return {r:json.loads(call(SetBool,'/'+r+'/runtime/set_enabled',SetBool.Request(data=enabled))) for r in robots}
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--session',required=True)
    parser.add_argument('--robots',nargs='+',required=True)
    operation = parser.add_mutually_exclusive_group()
    operation.add_argument('--disable', action='store_true')
    operation.add_argument('--restart-navigation', action='store_true')
    args=parser.parse_args()
    try:
        print(json.dumps(activate(args.robots,args.session,enabled=not args.disable,
                                  restart_navigation=args.restart_navigation)))
    except Exception as error:
        print(json.dumps(dict(error=str(error))))
        raise SystemExit(1)

#!/usr/bin/env python3
"""Run all mission decisions in the edge DDS domain; bootstrap through ROS."""
import argparse
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import threading
import time


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--root', type=Path, required=True)
    p.add_argument('--operator-start', action='store_true', help='Preserve robot runtime and wait for an explicit stage')
    args = p.parse_args()
    source_paths = [str(args.root/path) for path in ('src/edgeai_mission', 'src/edgeai_runtime', 'src/edgeai_mapping',
        'src/edgeai_navigation', 'src/edgeai_navigation/scripts', 'src/edgeai_exploration')]
    sys.path[:0] = source_paths
    os.environ['PYTHONPATH'] = os.pathsep.join(source_paths+[os.environ.get('PYTHONPATH', '')])
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import Trigger
    from ament_index_python.packages import get_package_prefix
    from edgeai_runtime.runtime_resources import install
    from stage_proxy import StageProxy
    from telemetry_receiver import create_receiver

    args.directory.mkdir(parents=True, exist_ok=True)
    import fcntl
    lock = (args.directory/'.coordinator.lock').open('w')
    fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    rclpy.init(args=['--ros-args', '-p', 'use_sim_time:=false'],
                signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
    stopping = threading.Event()
    signal.signal(signal.SIGTERM, lambda *_: stopping.set())
    signal.signal(signal.SIGINT, lambda *_: stopping.set())
    node = rclpy.create_node('edge_coordinator_bootstrap')
    client = node.create_client(Trigger, '/mapping/runtime/snapshot')
    deadline = time.monotonic()+120.
    child = proxy = receiver = executor = hub = scan_router = None
    try:
        print('[INFO] R1 waiting for robot runtime snapshot over ROS bridge', flush=True)
        while not client.service_is_ready():
            if stopping.is_set():
                return 130
            if time.monotonic() >= deadline:
                raise TimeoutError('Robot runtime snapshot unavailable')
            rclpy.spin_once(node, timeout_sec=.1)
        future = client.call_async(Trigger.Request())
        while not future.done():
            if stopping.is_set():
                return 130
            if time.monotonic() >= deadline:
                raise TimeoutError('Robot runtime snapshot timed out')
            rclpy.spin_once(node, timeout_sec=.1)
        response = future.result()
        if not response.success:
            raise RuntimeError(response.message)
        config_path = install(json.loads(response.message), args.directory, args.root)
        config = json.loads(config_path.read_text())
        from edgeai_runtime.clock_config import ros_time_argument
        print('[INFO] R1 runtime synchronized; starting stage proxy, telemetry receiver and mission coordinator', flush=True)
        node.destroy_node()
        node = None
        rclpy.shutdown()
        rclpy.init(args=['--ros-args','-p',ros_time_argument(config)],
            signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)
        proxy = StageProxy(config, config_path)
        receiver = create_receiver(config)
        executor = MultiThreadedExecutor(num_threads=4)
        executor.add_node(proxy)
        executor.add_node(receiver)
        from distributed_mapping_hub import DistributedMappingHub
        from slam_scan_router import wire_scan_router
        hub = DistributedMappingHub(config)
        hub.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=config.get('use_sim_time',True))])
        scan_router = rclpy.create_node('slam_scan_router')
        from edgeai_runtime.mission_fleet import slam_robots
        wire_scan_router(scan_router, tuple(slam_robots(config)))
        executor.add_node(hub)
        executor.add_node(scan_router)
        executable = Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/mission_coordinator'
        def launch(operator_start=False):
            with (args.directory/'mission.log').open('ab') as output:
                return subprocess.Popen([str(executable), '--ros-args', '-p', ros_time_argument(config),
                    '-p', 'config:='+str(config_path), '-p', 'operator_start:='+str(operator_start).lower()],
                    stdin=subprocess.DEVNULL, stdout=output,stderr=subprocess.STDOUT,start_new_session=True)
        restart_requested=threading.Event()
        supervisor=rclpy.create_node('mission_process_supervisor')
        def runtime_status(_,response):
            response.success=True
            response.message=json.dumps(dict(session=args.directory.name,
                running=child is not None and child.poll() is None,
                restarting=restart_requested.is_set()))
            return response
        supervisor.create_service(Trigger,'/mission/control/runtime_status',runtime_status)
        def restart(_,response):
            if stopping.is_set() or restart_requested.is_set():
                response.message='Coordinator restart already pending or supervisor stopping'
                return response
            restart_requested.set()
            response.success=True
            response.message='Restart accepted; wait for WAITING_FOR_OPERATOR_STAGE, then select a stage'
            return response
        supervisor.create_service(Trigger,'/mission/control/restart',restart)
        executor.add_node(supervisor)
        from edgeai_runtime.log_relay import FleetLogCollector
        log_collector = FleetLogCollector(supervisor, config, args.directory)
        child=launch(operator_start=args.operator_start)
        print(f'[INFO] R1 mission coordinator running (pid={child.pid})', flush=True)
        reported_exit=False
        while not stopping.is_set():
            executor.spin_once(timeout_sec=.1)
            if restart_requested.is_set():
                if child.poll() is None:
                    child.send_signal(signal.SIGTERM)
                    end=time.monotonic()+60.
                    while child.poll() is None and time.monotonic()<end:
                        executor.spin_once(timeout_sec=.1)
                if child.poll() is None:
                    print('[ERROR] Coordinator stop unconfirmed; restart refused, infrastructure retained',flush=True)
                else:
                    # Keep telemetry, SLAM routing and stage services alive throughout.
                    (args.directory/'mission-result.json').unlink(missing_ok=True)
                    (args.directory/'task2b-ready').unlink(missing_ok=True)
                    child=launch(operator_start=True)
                    reported_exit=False
                restart_requested.clear()
            if child.poll() is not None and not reported_exit:
                print(f'[WARN] Coordinator exited ({child.returncode}); infrastructure retained; '
                      'use /mission/control/restart to restart in operator mode',flush=True)
                reported_exit=True
        if child.poll() is None:
            child.send_signal(signal.SIGTERM)
            # Keep ROS spinning while cancellation reaches robot-side actions.
            end = time.monotonic()+60.
            while child.poll() is None and time.monotonic() < end:
                executor.spin_once(timeout_sec=.1)
        if child.poll() is None:
            os.killpg(child.pid, signal.SIGKILL)
        return child.wait()
    finally:
        if child is not None and child.poll() is None:
            os.killpg(child.pid, signal.SIGTERM)
        if proxy:
            proxy.stopping.set()
        if executor:
            executor.shutdown(wait_for_threads=True)
        if 'supervisor' in locals():
            supervisor.destroy_node()
        if proxy:
            proxy.close()
            proxy.destroy_node()
        if receiver:
            receiver.destroy_node()
        if hub:
            hub.destroy_node()
        if scan_router:
            scan_router.destroy_node()
        if node:
            node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())

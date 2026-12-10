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
    args = p.parse_args()
    source_paths = [str(args.root/path) for path in ('src/edgeai_mission',
        'src/edgeai_navigation', 'src/edgeai_navigation/scripts', 'src/edgeai_exploration')]
    sys.path[:0] = source_paths
    os.environ['PYTHONPATH'] = os.pathsep.join(source_paths+[os.environ.get('PYTHONPATH', '')])
    import rclpy
    from rclpy.executors import MultiThreadedExecutor
    from std_srvs.srv import Trigger
    from ament_index_python.packages import get_package_prefix
    from edgeai_tasks.runtime_resources import install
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
    child = proxy = receiver = executor = None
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
        from edgeai_nav.clock_config import ros_time_argument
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
        executable = Path(get_package_prefix('edgeai_mission'))/'lib/edgeai_mission/mission_coordinator'
        with (args.directory/'mission.log').open('ab') as output:
            child = subprocess.Popen([str(executable), '--ros-args', '-p', ros_time_argument(config),
                '-p', 'config:='+str(config_path)], stdin=subprocess.DEVNULL, stdout=output,
                stderr=subprocess.STDOUT, start_new_session=True)
        print(f'[INFO] R1 mission coordinator running (pid={child.pid})', flush=True)
        while not stopping.is_set() and child.poll() is None:
            executor.spin_once(timeout_sec=.1)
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
        if proxy:
            proxy.close()
            proxy.destroy_node()
        if receiver:
            receiver.destroy_node()
        if node:
            node.destroy_node()
        rclpy.shutdown()
        lock.close()


if __name__ == '__main__':
    raise SystemExit(main())

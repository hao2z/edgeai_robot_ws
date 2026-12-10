"""Bounded readiness barrier for the runtime-owned mapping profile."""
import json
from pathlib import Path
import subprocess
import sys
import time

import rclpy
from lifecycle_msgs.srv import GetState


def main(directory):
    config=json.loads((directory/'mission-runtime.json').read_text())
    robots=config['fleet']['mapping_robots']
    if len(robots)>1:
        subprocess.run([sys.executable,str(Path(__file__).with_name('wait_joint_mapping.py')),
                        str(directory)],check=True,timeout=75.)
    rclpy.init()
    node=rclpy.create_node('mapping_runtime_readiness')
    clients={r+'/'+name:node.create_client(GetState,'/'+r+'/'+name+'/get_state')
             for r in robots for name in ('bt_navigator','recovery_costmap/recovery_costmap')}
    deadline=time.monotonic()+35.
    try:
        active=set();pending={}
        while time.monotonic()<deadline:
            rclpy.spin_once(node,timeout_sec=.05)
            for robot,client in clients.items():
                if robot in active:continue
                if robot not in pending and client.service_is_ready():pending[robot]=client.call_async(GetState.Request())
                if robot in pending and pending[robot].done():
                    if pending.pop(robot).result().current_state.id==3:active.add(robot)
            if active==set(clients):
                (directory/'ready').touch()
                return
        raise TimeoutError('Mapping navigation not active: '+','.join(set(clients)-active))
    finally:
        node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main(Path(sys.argv[1]))

"""Fleet management through per-robot ROS services, never remote process handles."""
import json
import time

from std_msgs.msg import String
from std_srvs.srv import SetBool


class RobotRuntimeClient:
    def __init__(self, node, config, runtime, group):
        self.node, self.config, self.group = node, config, group
        self.localized = False
        self.rows = {}
        self.subscriptions = [node.create_subscription(String, '/'+r+'/runtime/state',
            lambda message, robot=r: self.receive(robot, message), 1, callback_group=group)
            for r in config['fleet']['robots']]

    def receive(self, robot, message):
        try:
            value = json.loads(message.data)
            if value.get('session_id') != self.config['directory'].rstrip('/').split('/')[-1]:
                return
            self.rows[robot] = (time.monotonic(), value['robots'][robot])
        except (ValueError, KeyError, TypeError):
            return

    def snapshot(self):
        age = float(self.config.get('deployment', {}).get('status_timeout_s', 5.))
        now = time.monotonic()
        result={}
        for robot in self.config['fleet']['robots']:
            if robot in self.rows:
                received,row=self.rows[robot]
                result[robot]=dict(row,available=now-received<=age)
                if now-received>age:
                    result[robot].update(phase='UNAVAILABLE',error='Robot runtime status stale')
            else:
                result[robot]=dict(registered=True,enabled=False,available=False,phase='UNAVAILABLE',
                    localization_initialized=False,error='Robot runtime status missing')
        return result

    def set_enabled(self, robot, enabled):
        state = self.snapshot().get(robot, {})
        if (state.get('available') and state.get('activation_confirmed') and
                state.get('enabled') == enabled and not state.get('error')):
            return
        client = self.node.create_client(SetBool, '/'+robot+'/runtime/set_enabled', callback_group=self.group)
        deadline = time.monotonic()+float(self.config.get('stage_management', {}).get('robot_activation_timeout_s', 90.))
        future = None
        try:
            if not client.wait_for_service(timeout_sec=min(15., deadline-time.monotonic())):
                raise RuntimeError('Robot runtime unavailable: '+robot)
            sent = time.monotonic()
            future = client.call_async(SetBool.Request(data=enabled))
            while not future.done() and time.monotonic()<deadline:
                # An acknowledged state published after this request also
                # completes it if its service reply was lost. Do not resend
                # lifecycle commands while the robot is still applying them.
                received, row = self.rows.get(robot, (0., {}))
                if (received >= sent and row.get('activation_confirmed') and
                        row.get('enabled') == enabled and not row.get('error')):
                    return
                time.sleep(.02)
            if not future.done():
                raise TimeoutError('Robot activation response timed out: '+robot)
            response = future.result()
            if not response.success:
                raise RuntimeError(response.message)
            row = json.loads(response.message)
            if row.get('enabled') != enabled or not row.get('activation_confirmed'):
                raise RuntimeError('Robot activation not confirmed: '+robot)
            self.rows[robot] = (time.monotonic(), row)
        finally:
            if future is not None and not future.done():
                client.remove_pending_request(future)
                future.cancel()
            self.node.destroy_client(client)

    def close(self):
        # Stopping a client must not terminate robot-owned navigation.
        for sub in self.subscriptions:
            self.node.destroy_subscription(sub)

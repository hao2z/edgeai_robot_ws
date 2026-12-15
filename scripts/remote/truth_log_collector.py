"""Passive simulation evidence from ROS summaries; never used for control."""
import json
from pathlib import Path


class TruthLogCollector:
    def __init__(self,node,config,directory):
        from std_msgs.msg import String
        directory=Path(directory)
        self.subscriptions=[]
        for robot in config['fleet']['robots']:
            path=directory/('truth.jsonl' if robot=='robot1' else robot+'-truth.jsonl')
            def receive(message,path=path):
                try:
                    row=json.loads(message.data)
                    if not isinstance(row,dict) or 'sim_time' not in row:
                        raise ValueError('Invalid simulation truth summary')
                    with path.open('a',encoding='utf-8') as stream:
                        stream.write(json.dumps(row,separators=(',',':'),allow_nan=False)+'\n')
                except (ValueError,OSError) as error:
                    node.get_logger().warning('Simulation evidence unavailable: '+str(error),throttle_duration_sec=10.)
            self.subscriptions.append(node.create_subscription(String,'/'+robot+'/truth/summary',receive,10))

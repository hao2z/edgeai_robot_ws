"""Bounded, cursor-based robot log collection over the existing ROS bridge."""
import base64
import json
from pathlib import Path
import time
from datetime import datetime, timezone

CHUNK = 16384
LIMIT = 131072


def read_logs(roots, cursors):
    result, remaining = {}, LIMIT
    for prefix, root in roots.items():
        root = Path(root).resolve()
        for path in sorted(root.rglob('*')):
            if not path.is_file() or path.suffix not in ('.log', '.jsonl') or not path.resolve().is_relative_to(root):
                continue
            name = prefix+'/'+path.relative_to(root).as_posix()
            previous = cursors.get(name, {})
            with path.open('rb') as stream:
                stat = path.stat()
                identity = str(stat.st_dev)+':'+str(stat.st_ino)
                offset = previous.get('offset', 0)
                reset = previous.get('identity') != identity or offset > stat.st_size
                if reset:
                    offset = 0
                stream.seek(offset)
                data = stream.read(min(CHUNK, remaining))
            if data or reset:
                result[name] = dict(identity=identity, offset=offset+len(data), start=offset,
                                    reset=reset, data=base64.b64encode(data).decode())
                remaining -= len(data)
            if remaining <= 0:
                return result
    return result


def apply_logs(directory, chunks):
    directory = Path(directory).resolve()
    cursors = {}
    for name, item in chunks.items():
        path = (directory/name).resolve()
        if not path.is_relative_to(directory) or path.suffix not in ('.log', '.jsonl'):
            raise ValueError('Invalid robot log path')
        data = base64.b64decode(item['data'], validate=True)
        if len(data) > CHUNK:
            raise ValueError('Oversized robot log chunk')
        path.parent.mkdir(parents=True, exist_ok=True)
        if item['reset']:
            path.write_bytes(b'')
        if not path.exists() or path.stat().st_size != item['start']:
            continue  # Retain cursor; retry missing bytes on the next request.
        with path.open('ab') as stream:
            stream.write(data)
        cursors[name] = dict(identity=item['identity'], offset=item['offset'])
    return cursors


class RobotLogServer:
    def __init__(self, node, robot, session, roots):
        from std_msgs.msg import String
        self.last = float('-inf')
        self.publisher = node.create_publisher(String, '/'+robot+'/runtime/log_chunks', 2)
        def receive(message):
            try:
                request = json.loads(message.data)
                if request['session'] != session or time.monotonic()-self.last < .5:
                    return
                self.last = time.monotonic()
                chunks = read_logs(roots, request.get('cursors', {}))
                self.publisher.publish(String(data=json.dumps(dict(session=session, chunks=chunks))))
            except (OSError, ValueError, KeyError, TypeError) as error:
                node.get_logger().warning('Log relay deferred: '+str(error), throttle_duration_sec=10.)
        self.subscription = node.create_subscription(String, '/'+robot+'/runtime/log_request', receive, 2)


class FleetLogCollector:
    def __init__(self, node, config, directory):
        from std_msgs.msg import String
        self.directory = Path(directory)
        self.session = self.directory.name
        self.cursors = {}
        self.received = {}
        self.started = time.monotonic()
        self.missing = set()
        self.fragments = {}
        self.last_event = {}
        def event(level, message):
            with (self.directory/'robot-runtime.log').open('a', encoding='utf-8') as stream:
                stream.write(datetime.now(timezone.utc).isoformat()+' ['+level+'] '+message+'\n')
        self.subscriptions, self.publishers = [], {}
        for robot in config['fleet']['robots']:
            target = self.directory/'robots'/robot
            target.mkdir(parents=True, exist_ok=True)
            checkpoint = target/'.log-cursors.json'
            try:
                self.cursors[robot] = json.loads(checkpoint.read_text())
            except (OSError, ValueError):
                self.cursors[robot] = {}
            def receive(message, robot=robot, target=target, checkpoint=checkpoint):
                try:
                    packet = json.loads(message.data)
                    if packet['session'] != self.session:
                        return
                    accepted = apply_logs(target, packet['chunks'])
                    for name in accepted:
                        item = packet['chunks'][name]
                        key = (robot, name)
                        text = ('' if item['reset'] else self.fragments.get(key, '')) + base64.b64decode(item['data']).decode('utf-8', errors='replace')
                        lines = text.split('\n')
                        self.fragments[key] = lines.pop()[-4096:]
                        for line in lines:
                            level = 'ERROR' if any(s in line for s in ('[ERROR]', '[FATAL]', 'process has died', 'Traceback')) else 'WARN' if '[WARN]' in line else None
                            if level and time.monotonic()-self.last_event.get((key, level), float('-inf')) >= 5:
                                event(level, '['+robot+'] ['+name+'] '+line[:1000])
                                self.last_event[(key, level)] = time.monotonic()
                    self.cursors[robot].update(accepted)
                    self.received[robot] = time.monotonic()
                    checkpoint.write_text(json.dumps(self.cursors[robot]))
                except (OSError, ValueError, KeyError, TypeError) as error:
                    node.get_logger().warning('Robot log collection deferred: '+str(error), throttle_duration_sec=10.)
            self.subscriptions.append(node.create_subscription(String, '/'+robot+'/runtime/log_chunks', receive, 2))
            self.publishers[robot] = node.create_publisher(String, '/'+robot+'/runtime/log_request', 2)
        def tick():
            status = {}
            for robot, publisher in self.publishers.items():
                publisher.publish(String(data=json.dumps(dict(session=self.session, cursors=self.cursors[robot]))))
                age = time.monotonic()-self.received[robot] if robot in self.received else None
                status[robot] = dict(available=age is not None and age < 10, age_s=age)
                missing = not status[robot]['available'] and time.monotonic()-self.started > 10
                if missing and robot not in self.missing:
                    event('WARN', '['+robot+'] Robot log data missing/stale; last files retained')
                    self.missing.add(robot)
                elif not missing and robot in self.missing:
                    event('INFO', '['+robot+'] Robot log relay reconnected')
                    self.missing.remove(robot)
            (self.directory/'robot-log-status.json').write_text(json.dumps(status))
        self.timer = node.create_timer(2., tick)

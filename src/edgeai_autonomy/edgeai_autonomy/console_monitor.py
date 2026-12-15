"""Small, read-only snapshots for the R1 console."""
import json
import os
from pathlib import Path
import subprocess
import threading
import time
from urllib.request import urlopen


def cpu_sample():
    with open('/proc/stat') as stream:
        values = list(map(int, stream.readline().split()[1:9]))
    return sum(values), values[3] + values[4]


class Resources:
    def __init__(self):
        self.lock = threading.Lock()
        self.previous = cpu_sample()
        self.next_sample = 0
        self.values = {}

    def sample(self):
        with self.lock:
            if time.monotonic() < self.next_sample:
                return self.values
            total, idle = cpu_sample()
            prev, old_idle = self.previous
            self.previous = total, idle
            values = {}
            if total > prev:
                values['cpu'] = round(100*(1-(idle-old_idle)/(total-prev)), 1)
            mem = {line.split(':')[0]: int(line.split()[1]) for line in Path('/proc/meminfo').read_text().splitlines()}
            values['ram'] = [(mem['MemTotal']-mem['MemAvailable'])/1048576, mem['MemTotal']/1048576]
            try:
                output = subprocess.check_output(
                    ['nvidia-smi', '--query-gpu=utilization.gpu,memory.used,memory.total',
                     '--format=csv,noheader,nounits'], timeout=1, stderr=subprocess.DEVNULL)
                gpu, used, size = map(int, output.splitlines()[0].split(b','))
                values.update(gpu=gpu, vram=[used/1024, size/1024])
            except (OSError, subprocess.SubprocessError, ValueError, IndexError):
                pass
            self.values = values
            self.next_sample = time.monotonic()+2
            return values


def tail(path):
    try:
        with path.open('rb') as stream:
            stream.seek(max(0, os.fstat(stream.fileno()).st_size-16384))
            lines = stream.read().decode(errors='replace').splitlines()[-60:]
    except OSError:
        return []
    result = []
    for line in lines:
        try:
            event = json.loads(line)
            if isinstance(event, dict) and 'state' in event:
                line = '  '.join(str(event[k]) for k in ('sim_time','state','robot_id','target_id','reason','purpose','succeeded') if k in event)
        except ValueError:
            pass
        result.append(line[:240])
    return result


def hardware_status():
    port = os.getenv('R1_HARDWARE_PORT', '')
    if port.isdecimal():
        try:
            with urlopen(f'http://127.0.0.1:{port}/status', timeout=.6) as response:
                status = json.load(response)
            return dict(connected=True, robots=status['robots'], stage=status['stage'])
        except (OSError, ValueError, KeyError, TypeError):
            pass
    return dict(connected=False, robots=[], stage='offline')

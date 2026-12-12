"""Identity-checked process records shared by remote simulation workers."""
import json
from pathlib import Path
import signal
import os


def alive(record):
    try:
        fields = Path(f"/proc/{int(record['pid'])}/stat").read_text().split()
        return fields[2] != 'Z' and fields[21] == record['start_ticks']
    except (OSError, KeyError, ValueError):
        return False


def signal_record(path):
    record = json.loads(Path(path).read_text())
    if alive(record):
        os.kill(record['pid'], signal.SIGTERM)

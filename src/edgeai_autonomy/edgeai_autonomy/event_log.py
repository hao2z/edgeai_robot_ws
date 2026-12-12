"""Incremental JSONL reader for a file another process is still appending to."""
import json
from pathlib import Path
import warnings


class JsonlTail:
    def __init__(self, path):
        self.path = Path(path)
        self.offset = 0

    def poll(self):
        if not self.path.exists():
            return []
        with self.path.open('rb') as stream:
            if self.path.stat().st_size < self.offset:
                self.offset = 0
            stream.seek(self.offset)
            data = stream.read()
        end = data.rfind(b'\n')+1
        rows = []
        # A newline commits a record. Keep incomplete bytes for the next poll,
        # including a UTF-8 character split across two writes.
        for line in data[:end].splitlines(keepends=True):
            start = self.offset
            self.offset += len(line)
            if not line.strip():
                continue
            try:
                row = json.loads(line)
                if not isinstance(row, dict):
                    raise ValueError('Expected a JSON object')
                rows.append(row)
            except (ValueError, UnicodeError) as exc:
                message = f'{self.path}: invalid complete record at byte {start}: {exc}'
                warnings.warn(message)
                with self.path.with_suffix('.read_errors.log').open('a') as out:
                    out.write(message+'\n')
        return rows

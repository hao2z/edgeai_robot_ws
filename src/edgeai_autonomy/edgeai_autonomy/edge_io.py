"""Zero-ROS portable bundle I/O and HTTP client for Edge Node (R1) integration.

Works natively on R1 with only Python stdlib + numpy (PyYAML/Pillow optional).
"""
import base64
import csv
from dataclasses import asdict, fields
import hashlib
import http.client
import json
import math
from pathlib import Path
import threading
import urllib.error
import urllib.parse
import urllib.request

import numpy as np

from .stage_contract import RobotState, Target


STAGE1_BUNDLE_FILES = (
    'handover.json',
    'map.yaml',
    'map.pgm',
    'targets.json',
    'targets.csv',
    'robots.csv',
)


def parse_map_yaml(text: str, *, allow_pyyaml: bool = True) -> dict:
    """Parse map.yaml using PyYAML if installed, or a fallback YAML subset parser."""
    if allow_pyyaml:
        try:
            import yaml  # type: ignore
            data = yaml.safe_load(text)
            if isinstance(data, dict):
                return data
        except ImportError:
            pass

    def _scalar(token: str):
        token = token.strip()
        if token in ('true', 'True'):
            return True
        if token in ('false', 'False'):
            return False
        unquoted = token.strip('\'"')
        try:
            return int(unquoted)
        except ValueError:
            try:
                return float(unquoted)
            except ValueError:
                return unquoted

    out: dict = {}
    current_list_key: str | None = None
    for raw_line in text.splitlines():
        line = raw_line.split('#', 1)[0].strip()
        if not line:
            continue
        if line.startswith('- ') and current_list_key is not None:
            out[current_list_key].append(_scalar(line[2:]))
            continue
        if ':' not in line:
            continue
        current_list_key = None
        key, val = line.split(':', 1)
        key, val = key.strip(), val.strip()
        if not val:
            out[key] = []
            current_list_key = key
        elif val.startswith('[') and val.endswith(']'):
            items = [x.strip() for x in val[1:-1].split(',') if x.strip()]
            out[key] = [_scalar(x) for x in items]
        else:
            out[key] = _scalar(val)
    return out


def read_pgm(path: Path) -> np.ndarray:
    """Read binary P5 (or ASCII P2) PGM occupancy image into a 2D uint8 array."""
    try:
        from PIL import Image  # type: ignore
        with Image.open(path) as img:
            return np.asarray(img.convert('L'), dtype=np.uint8)
    except ImportError:
        pass
    data = path.read_bytes()
    idx = 0
    n = len(data)
    tokens = []
    while len(tokens) < 4 and idx < n:
        while idx < n and chr(data[idx]).isspace():
            idx += 1
        if idx < n and data[idx] == ord('#'):
            while idx < n and data[idx] != ord('\n'):
                idx += 1
            continue
        start = idx
        while idx < n and not chr(data[idx]).isspace() and data[idx] != ord('#'):
            idx += 1
        if idx > start:
            tokens.append(data[start:idx].decode('ascii'))
    if len(tokens) < 4 or tokens[0] not in ('P5', 'P2'):
        raise ValueError(f'Unsupported PGM header in {path}')
    magic, width, height, maxval = tokens[0], int(tokens[1]), int(tokens[2]), int(tokens[3])
    if width <= 0 or height <= 0 or not 0 < maxval <= 255:
        raise ValueError(f'Invalid PGM dimensions in {path}')
    if magic == 'P5':
        if idx < n and chr(data[idx]).isspace():
            idx += 1
        expected = width * height
        raw = data[idx:idx + expected]
        if len(raw) != expected:
            raise ValueError(f'Truncated P5 PGM payload in {path}')
        return np.frombuffer(raw, dtype=np.uint8).reshape((height, width)).copy()
    rest = []
    for line in data[idx:].decode('ascii').splitlines():
        clean = line.split('#', 1)[0].strip()
        if clean:
            rest.extend(int(x) for x in clean.split())
    return np.asarray(rest[:width * height], dtype=np.uint8).reshape((height, width))


def read_robots_csv(path: Path, cutoff: float = math.inf) -> list[RobotState]:
    robots = []
    with path.open(newline='', encoding='utf-8') as stream:
        for row in csv.DictReader(stream):
            if row.get('localized') not in ('True', 'False'):
                raise ValueError('Invalid localization flag')
            row['localized'] = row['localized'] == 'True'
            row['task_id'] = row['task_id'] or None
            for key in ('sample_s', 'x_m', 'y_m', 'yaw_rad', 'linear_mps', 'angular_radps'):
                row[key] = float(row[key]) if row[key] else None
            robot = RobotState(**row)
            if robot.sample_s is not None and robot.sample_s > cutoff + 1e-6:
                raise ValueError('Post-cutoff robot sample')
            robots.append(robot)
    if len(robots) != 4 or len({r.robot_id for r in robots}) != 4:
        raise ValueError('Expected four distinct robots')
    return robots


def write_csv_atomic(path: Path, columns: list[str], rows: list[dict]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + '.tmp')
    with tmp.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.DictWriter(stream, fieldnames=columns)
        writer.writeheader()
        writer.writerows(rows)
    tmp.replace(path)


def write_robots_csv(path: Path, states: list[RobotState]) -> None:
    cols = [f.name for f in fields(RobotState)]
    write_csv_atomic(path, cols, [asdict(s) for s in states])


def load_handover_portable(path: Path, *, allow_partial: bool = True) -> dict:
    """Load and SHA256-verify a Stage 1 handover without PyYAML/Pillow/ROS."""
    path = Path(path).resolve()
    manifest_path = path / 'handover.json' if path.is_dir() else path
    directory = manifest_path.parent
    manifest = json.loads(manifest_path.read_text(encoding='utf-8'))
    partial = (
        allow_partial
        and manifest.get('status') == 'partial'
        and manifest.get('completion_basis') in ('time_limit', 'referee_stop')
        and manifest.get('stop_confirmed') is True
    )
    if (
        manifest.get('schema_version') != 1
        or manifest.get('task') != 'task1'
        or (not partial and manifest.get('status') != 'completed')
        or manifest.get('frame_id') != 'map'
    ):
        raise ValueError('Unsupported or incomplete Stage 1 handover')
    hashes = manifest.get('sha256')
    if not isinstance(hashes, dict) or not hashes:
        raise ValueError('Missing handover hashes')
    verified = {}
    for name, digest_hex in hashes.items():
        if Path(name).is_absolute() or '..' in Path(name).parts:
            raise ValueError(f'Unsafe relative path in handover: {name}')
        fpath = (directory / name).resolve()
        if not fpath.is_file():
            raise ValueError(f'Missing handover file: {name}')
        actual = hashlib.sha256(fpath.read_bytes()).hexdigest()
        if actual != digest_hex:
            raise ValueError(f'Handover hash mismatch: {name}')
        verified[name] = fpath
    map_yaml_path = verified[manifest['map']]
    meta = parse_map_yaml(map_yaml_path.read_text(encoding='utf-8'))
    image_path = (map_yaml_path.parent / str(meta['image'])).resolve()
    image_rel = image_path.relative_to(directory).as_posix()
    if image_rel not in verified:
        raise ValueError('Map image must be hashed in handover.json')
    resolution = float(meta['resolution'])
    origin = [float(x) for x in meta['origin']]
    free_thresh = float(meta.get('free_thresh', 0.196))
    occ_thresh = float(meta.get('occupied_thresh', 0.65))
    negate = int(meta.get('negate', 0))
    pixels = read_pgm(image_path).astype(float)[::-1]
    prob = pixels / 255.0 if negate else (255.0 - pixels) / 255.0
    grid = np.full(prob.shape, -1, dtype=np.int8)
    grid[prob < free_thresh] = 0
    grid[prob > occ_thresh] = 100

    targets_doc = json.loads(verified[manifest['targets']].read_text(encoding='utf-8'))
    targets = targets_doc['targets']
    for t in targets:
        Target.from_marker(t)

    robots = None
    if 'robots.csv' in verified:
        cutoff = float(manifest.get('stage_elapsed_s', math.inf))
        robots = read_robots_csv(verified['robots.csv'], cutoff)
    return dict(
        directory=directory,
        robots=robots,
        map_yaml=map_yaml_path,
        map_data=grid,
        resolution=resolution,
        origin=origin,
        targets=targets,
        manifest=manifest,
    )


def pack_stage1_bundle(directory: Path, *, standby_poses: dict | None = None) -> dict:
    """Serialize a frozen Stage 1 directory for HTTP upload to the R1 Edge Node."""
    directory = Path(directory).resolve()
    if directory.is_file():
        directory = directory.parent
    bundle = load_handover_portable(directory, allow_partial=True)
    manifest = bundle['manifest']
    file_names = set(manifest['sha256'].keys()) | {'handover.json'}
    for extra in ('targets.csv', 'robots.csv'):
        if (directory / extra).is_file():
            file_names.add(extra)
    encoded = {
        name: base64.b64encode((directory / name).read_bytes()).decode('ascii')
        for name in sorted(file_names)
    }
    return dict(
        schema_version=1,
        handover_sha256=hashlib.sha256((directory / 'handover.json').read_bytes()).hexdigest(),
        files=encoded,
        standby_poses=standby_poses or {},
    )


def unpack_stage1_bundle(payload: dict, destination: Path) -> dict:
    """Unpack and verify an uploaded Stage 1 snapshot on the R1 Edge Node."""
    if not isinstance(payload, dict) or payload.get('schema_version') != 1:
        raise ValueError('Invalid Stage 1 upload payload')
    files = payload.get('files')
    if not isinstance(files, dict) or 'handover.json' not in files:
        raise ValueError('Stage 1 payload missing handover.json')
    destination = Path(destination).resolve()
    destination.mkdir(parents=True, exist_ok=True)
    # Remove any old read-only files in destination before writing the new snapshot
    for existing in destination.iterdir():
        if existing.is_file():
            existing.chmod(0o644)
            existing.unlink()
    for name, b64 in files.items():
        if Path(name).is_absolute() or '..' in Path(name).parts:
            raise ValueError(f'Unsafe filename in upload: {name}')
        (destination / name).write_bytes(base64.b64decode(b64))
    bundle = load_handover_portable(destination, allow_partial=True)
    # Ensure Stage 1 Rulebook export files (targets.csv & 4-robot robots.csv) exist
    if not (destination / 'targets.csv').is_file():
        t_cols = [f.name for f in fields(Target)]
        t_rows = [asdict(Target.from_marker(t)) for t in sorted(bundle['targets'], key=lambda x: x['id'])]
        write_csv_atomic(destination / 'targets.csv', t_cols, t_rows)
    standby = payload.get('standby_poses') or {}
    robots = list(bundle['robots'] or [])
    by_id = {r.robot_id: r for r in robots}
    elapsed = float(bundle['manifest'].get('stage_elapsed_s') or bundle['manifest'].get('completed_sim_time') or 0.0)
    final_robots = []
    for i in range(1, 5):
        rid = f'robot_{i}'
        r = by_id.get(rid)
        if r is not None and r.localized:
            final_robots.append(r)
        elif rid in standby and len(standby[rid]) == 3:
            sx, sy, syaw = map(float, standby[rid])
            final_robots.append(
                RobotState(rid, 'standby_pose', 'idle', max(0.0, elapsed), True,
                           sx, sy, syaw, 0.0, 0.0, None, 'map')
            )
        elif r is not None:
            final_robots.append(r)
        else:
            final_robots.append(RobotState(rid, 'no_telemetry'))
    if not (destination / 'robots.csv').is_file() or standby:
        # Keep frozen handover.json-hashed robots.csv untouched if hashed, and also write
        # stage1_robots_all4.csv if standby overrides were provided post-freeze.
        if 'robots.csv' in bundle['manifest'].get('sha256', {}) and standby:
            write_robots_csv(destination / 'robots_stage2_ready.csv', final_robots)
        elif 'robots.csv' not in bundle['manifest'].get('sha256', {}):
            write_robots_csv(destination / 'robots.csv', final_robots)
    bundle['effective_robots'] = final_robots
    return bundle


def robot_state_from_dict(data: dict) -> RobotState:
    clean = dict(data)
    if isinstance(clean.get('localized'), str):
        clean['localized'] = clean['localized'] == 'True'
    for k in ('sample_s', 'x_m', 'y_m', 'yaw_rad', 'linear_mps', 'angular_radps'):
        if clean.get(k) == '':
            clean[k] = None
        elif clean.get(k) is not None:
            clean[k] = float(clean[k])
    if clean.get('task_id') == '':
        clean['task_id'] = None
    return RobotState(**clean)


def http_json(url: str, payload: dict | None = None, *, timeout: float = 20.0) -> dict:
    """Send GET (when payload is None) or POST JSON request and parse JSON response."""
    if payload is None:
        req = urllib.request.Request(url, method='GET')
    else:
        body = json.dumps(payload, allow_nan=False).encode('utf-8')
        req = urllib.request.Request(
            url, data=body, method='POST',
            headers={'Content-Type': 'application/json'},
        )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            return json.loads(resp.read().decode('utf-8'))
    except urllib.error.HTTPError as err:
        detail = err.read().decode('utf-8', errors='replace')
        raise RuntimeError(f'Edge HTTP {err.code} on {url}: {detail}') from err


class PersistentEdgeClient:
    """HTTP/1.1 Keep-Alive JSON client to avoid opening a new SSH tunnel channel per tick."""
    def __init__(self, base_url: str, *, timeout: float = 30.0):
        parsed = urllib.parse.urlparse(base_url.rstrip('/'))
        if parsed.scheme != 'http' or not parsed.hostname:
            raise ValueError(f'Expected http://host:port URL, got {base_url}')
        self.host = parsed.hostname
        self.port = parsed.port or 80
        self.base_path = parsed.path.rstrip('/')
        self.timeout = float(timeout)
        self._conn: http.client.HTTPConnection | None = None
        self._lock = threading.Lock()

    def _connect(self) -> http.client.HTTPConnection:
        if self._conn is None:
            self._conn = http.client.HTTPConnection(self.host, self.port, timeout=self.timeout)
        return self._conn

    def close(self) -> None:
        with self._lock:
            if self._conn is not None:
                try:
                    self._conn.close()
                except Exception:
                    pass
                self._conn = None

    def request(self, path: str, payload: dict | None = None) -> dict:
        full_path = self.base_path + ('/' + path.lstrip('/'))
        method = 'GET' if payload is None else 'POST'
        body = None if payload is None else json.dumps(payload, allow_nan=False).encode('utf-8')
        headers = {'Connection': 'keep-alive'}
        if body is not None:
            headers['Content-Type'] = 'application/json'
            headers['Content-Length'] = str(len(body))
        with self._lock:
            for attempt in range(2):
                conn = self._connect()
                try:
                    conn.request(method, full_path, body=body, headers=headers)
                    resp = conn.getresponse()
                    raw = resp.read().decode('utf-8', errors='replace')
                    if resp.status >= 400:
                        raise RuntimeError(f'Edge HTTP {resp.status} on {full_path}: {raw}')
                    return json.loads(raw)
                except (http.client.HTTPException, OSError):
                    try:
                        conn.close()
                    except Exception:
                        pass
                    self._conn = None
                    if attempt == 1:
                        raise
        raise RuntimeError(f'Edge request failed on {full_path}')

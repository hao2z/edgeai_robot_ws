"""Authenticated logs, Task 2B commands and fixed coordinator stage controls."""
import argparse
import base64
import hmac
from http.client import HTTPException
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import json
import os
from pathlib import Path
import subprocess
import time
from urllib.parse import parse_qs, urlencode, urlparse
from urllib.error import HTTPError
from urllib.request import Request, urlopen

CHUNK = 256 * 1024
SUFFIXES = {'.log', '.jsonl', '.json', '.txt'}
# A truncated or malformed HTTP reply (e.g. IncompleteRead) is a transport
# interruption like a refused connection: retry on the next poll.
TRANSIENT_SYNC_ERRORS = (OSError, ValueError, HTTPException)


# Re-export the established Python API for existing operator clients.
from mission_commands import Commands, Conflict


def log_path(root, relative):
    root = Path(root).resolve()
    path = (root / relative).resolve()
    if path == root or not path.is_relative_to(root) or (path.suffix not in SUFFIXES and path.name not in ('task2b-ready','ready')):
        raise ValueError('Invalid log path')
    return path


def read_chunk(root, relative, offset=0, identity=''):
    path = log_path(root, relative)
    with path.open('rb') as stream:
        stat = os.fstat(stream.fileno())
        current = f'{stat.st_dev}:{stat.st_ino}'
        # JSON status/result files are snapshots, not append-only logs.
        if path.suffix == '.json':
            current += f':{stat.st_mtime_ns}:{stat.st_size}'
        reset = bool(identity and identity != current) or offset > stat.st_size
        start = 0 if reset else max(0, offset)
        stream.seek(start)
        data = stream.read(CHUNK)
    return dict(identity=current, reset=reset, offset=start + len(data), size=stat.st_size,
                data=base64.b64encode(data).decode('ascii'))


def server(root, token, host, port, *, inference_url='http://127.0.0.1:18080', commands=None):
    root = Path(root).resolve()
    commands = commands or Commands(root, inference_url)

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass  # Polls must not generate another stream of logs.

        def reply(self, result, status=200):
            body = json.dumps(result).encode()
            self.send_response(status)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self):
            if not hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer ' + token):
                self.send_error(401)
                return
            if self.path != '/commands':
                self.send_error(404)
                return
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 < size <= 128 * 1024:
                    raise ValueError('Invalid request length')
                self.reply(commands.dispatch(json.loads(self.rfile.read(size))))
            except Conflict as error:
                self.reply({'error': str(error)}, 409)
            except subprocess.TimeoutExpired:
                self.reply({'error': 'Stage response timed out; query stage_status before retry'}, 409)
            except (ValueError, KeyError, TypeError, OSError) as error:
                self.reply({'error': str(error)}, 400)

        def do_GET(self):
            if not hmac.compare_digest(self.headers.get('Authorization', ''), 'Bearer ' + token):
                self.send_error(401)
                return
            url = urlparse(self.path)
            try:
                if url.path == '/health':
                    result = {'ok': True}
                elif url.path == '/submission':
                    from submission_records import download_stage
                    query = parse_qs(url.query)
                    if set(query) != {'session', 'stage'} or any(len(v) != 1 for v in query.values()):
                        raise ValueError('Expected session and stage')
                    run = commands.session(query['session'][0])
                    stage = int(query['stage'][0])
                    data = download_stage(run, stage)
                    self.send_response(200)
                    self.send_header('Content-Type', 'application/zip')
                    self.send_header('Content-Length', str(len(data)))
                    self.send_header('Content-Disposition', f'attachment; filename="stage{stage}.zip"')
                    self.end_headers()
                    self.wfile.write(data)
                    return
                elif url.path == '/files':
                    result = {'files': sorted(p.relative_to(root).as_posix() for p in root.rglob('*')
                        if p.is_file() and (p.suffix in SUFFIXES or p.name in ('task2b-ready','ready')) and p.resolve().is_relative_to(root)
                        and not p.name.startswith('task2b-request-'))}
                elif url.path == '/commands':
                    q = parse_qs(url.query)
                    result = commands.poll(q['session'][0], q.get('request_id', [None])[0],
                                           int(q.get('offset', ['0'])[0]))
                elif url.path == '/read':
                    q = parse_qs(url.query)
                    result = read_chunk(root, q['path'][0], int(q.get('offset', ['0'])[0]),
                                        q.get('identity', [''])[0])
                else:
                    self.send_error(404)
                    return
                self.reply(result)
            except (ValueError, KeyError):
                self.send_error(400)
            except FileNotFoundError:
                self.send_error(404)

    return ThreadingHTTPServer((host, port), Handler)


def sync_once(url, token, destination, *, session=None, strip_session=False):
    destination = Path(destination)
    destination.mkdir(parents=True, exist_ok=True)
    checkpoint = destination / '.log-cursors.json'
    state = json.loads(checkpoint.read_text()) if checkpoint.exists() else {}

    def get(endpoint):
        request = Request(url.rstrip('/') + endpoint, headers={'Authorization': 'Bearer ' + token})
        with urlopen(request, timeout=10) as response:
            return json.load(response)

    for name in get('/files')['files']:
        if session is not None and not name.startswith(session+'/'):
            continue
        target = log_path(destination, name[len(session)+1:] if session and strip_session else name)
        previous = state.get(name, {}) if target.exists() else {}
        if previous and target.stat().st_size < previous.get('offset', 0):
            previous = {}
        try:
            item = get('/read?' + urlencode({'path': name, **previous}))
        except HTTPError as error:
            if error.code != 404:
                raise
            # A transient status file can disappear between listing and reading.
            # Keep other logs flowing; a reappearing file is checked next poll.
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        offset = previous.get('offset', 0)
        if not item['reset'] and not item['data'] and target.exists() and target.stat().st_size == offset:
            state[name] = {'offset': item['offset'], 'identity': item['identity']}
            continue
        if target.suffix == '.json':
            # Publish only a complete version. A changing snapshot is retried
            # on the next poll while readers keep the last complete version.
            temporary = target.with_suffix('.json.mirror')
            try:
                if offset and not item['reset']:
                    item = get('/read?' + urlencode({'path': name}))
                identity = item['identity']
                with temporary.open('wb') as stream:
                    while True:
                        chunk = base64.b64decode(item['data'])
                        stream.write(chunk)
                        if item['offset'] == item.get('size') or len(chunk) < CHUNK:
                            break
                        item = get('/read?' + urlencode({'path': name, 'offset': item['offset'],
                                                        'identity': identity}))
                        if item['identity'] != identity:
                            break
                    if item['identity'] != identity or stream.tell() != item.get('size', item['offset']):
                        continue
                    stream.flush()
                    os.fsync(stream.fileno())
                temporary.replace(target)
            except HTTPError as error:
                if error.code != 404:
                    raise
                continue
            finally:
                temporary.unlink(missing_ok=True)
            state[name] = {'offset': item['offset'], 'identity': identity}
            continue
        # Repair a local partial write using the last durable checkpoint.
        with target.open('r+b' if target.exists() else 'w+b') as stream:
            if item['reset']:
                offset = 0
            stream.truncate(offset)
            stream.seek(offset)
            stream.write(base64.b64decode(item['data']))
            stream.flush()
            os.fsync(stream.fileno())
        state[name] = {'offset': item['offset'], 'identity': item['identity']}
    temporary = checkpoint.with_suffix('.tmp')
    temporary.write_text(json.dumps(state))
    temporary.replace(checkpoint)


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('mode', choices=('serve', 'sync'))
    p.add_argument('--token-file', type=Path, required=True)
    p.add_argument('--directory', type=Path, required=True)
    p.add_argument('--host', default='127.0.0.1')
    p.add_argument('--port', type=int, default=18989)
    p.add_argument('--url')
    p.add_argument('--inference-url', default='http://127.0.0.1:18080',
                   help='Server-side LLM endpoint; never accepted from command clients')
    p.add_argument('--session-root',type=Path,help='Command session parent when only one run is exported as logs')
    p.add_argument('--interval', type=float, default=1.0)
    p.add_argument('--once', action='store_true')
    p.add_argument('--session', help='Only mirror this session, without its parent directory')
    a = p.parse_args()
    token = a.token_file.read_text().strip()
    if not token:
        p.error('Empty log credential')
    if a.mode == 'serve':
        a.directory.mkdir(parents=True, exist_ok=True)
        commands=Commands(a.session_root or a.directory,a.inference_url)
        server(a.directory, token, a.host, a.port, inference_url=a.inference_url,commands=commands).serve_forever()
    else:
        if not a.url or a.interval <= 0:
            p.error('sync requires --url and positive --interval')
        disconnected = False
        while True:
            try:
                sync_once(a.url, token, a.directory, session=a.session, strip_session=bool(a.session))
                if disconnected:
                    print('Log service reconnected', flush=True)
                disconnected = False
            except TRANSIENT_SYNC_ERRORS as error:
                if a.once:
                    raise
                if not disconnected:
                    print(f'Log sync disconnected; will retry: {error}', flush=True)
                disconnected = True
            if a.once:
                return
            time.sleep(a.interval)


if __name__ == '__main__':
    main()

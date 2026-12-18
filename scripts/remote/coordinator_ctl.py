"""Unprivileged SSH-side client. Never accepts shell commands or arbitrary URLs."""
import argparse
import base64
import json
import io
import tarfile
import sys
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from coordinator_service import extract_snapshot, validate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=['status', 'start', 'stop', 'build', 'stage', 'logs', 'sync', 'hot_sync'])
    parser.add_argument('--session', default='default')
    parser.add_argument('--domain', type=int, default=199)
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--bootstrap-file', type=Path)
    parser.add_argument('--bootstrap-stdin', action='store_true')
    parser.add_argument('--output', type=Path)
    parser.add_argument('--resume-from', help='stage only: seed map/targets from this earlier session')
    args = parser.parse_args()
    request = dict(operation=args.operation, session=args.session, domain=args.domain)
    if args.resume_from:
        request['resume_from'] = args.resume_from
    validate(request)
    if args.operation in ('sync', 'hot_sync'):
        if not args.snapshot:
            parser.error('sync requires --snapshot with the changed files')
        request['archive'] = base64.b64encode(args.snapshot.read_bytes()).decode('ascii')
    if args.operation == 'stage':
        if args.bootstrap_file or args.bootstrap_stdin:
            data = sys.stdin.buffer.read() if args.bootstrap_stdin else args.bootstrap_file.read_bytes()
            output = io.BytesIO()
            with tarfile.open(fileobj=output, mode='w:gz') as archive:
                info = tarfile.TarInfo('session-bootstrap.json')
                info.size = len(data)
                archive.addfile(info, io.BytesIO(data))
            request['archive'] = base64.b64encode(output.getvalue()).decode('ascii')
        elif args.snapshot:
            request['archive'] = base64.b64encode(args.snapshot.read_bytes()).decode('ascii')
        else:
            parser.error('stage requires --snapshot or --bootstrap-file')
    # Installed as <home>/edgeai-coordinator/scripts/coordinator_ctl.py by R1-Coordinator.ps1.
    token = (Path(__file__).resolve().parents[1]/'run/coordinator.key').read_text().strip()
    call = Request('http://127.0.0.1:18990/control', json.dumps(request).encode(),
                   headers={'Authorization': 'Bearer '+token, 'Content-Type': 'application/json'})
    try:
        with urlopen(call, timeout=100) as response:
            result = json.load(response)
            if args.operation == 'logs' and args.output:
                args.output.mkdir(parents=True, exist_ok=True)
                extract_snapshot(base64.b64decode(result['archive']), args.output)
                print(json.dumps({'directory': str(args.output)}))
            else:
                print(json.dumps(result))
    except HTTPError as error:
        parser.exit(1, error.read().decode()+'\n')


if __name__ == '__main__':
    main()

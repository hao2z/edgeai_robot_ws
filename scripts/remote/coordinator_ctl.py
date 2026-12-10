"""Unprivileged SSH-side client. Never accepts shell commands or arbitrary URLs."""
import argparse
import base64
import json
from pathlib import Path
from urllib.error import HTTPError
from urllib.request import Request, urlopen

from coordinator_service import extract_snapshot, validate


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('operation', choices=['status', 'start', 'stop', 'build', 'stage', 'logs'])
    parser.add_argument('--session', default='default')
    parser.add_argument('--domain', type=int, default=199)
    parser.add_argument('--snapshot', type=Path)
    parser.add_argument('--output', type=Path)
    args = parser.parse_args()
    request = dict(operation=args.operation, session=args.session, domain=args.domain)
    validate(request)
    if args.operation == 'stage':
        if not args.snapshot:
            parser.error('stage requires --snapshot archive.tar.gz')
        request['archive'] = base64.b64encode(args.snapshot.read_bytes()).decode('ascii')
    token = Path('/home/ypfree/edgeai-coordinator/run/coordinator.key').read_text().strip()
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

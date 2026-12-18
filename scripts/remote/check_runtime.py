#!/usr/bin/env python3
"""Read-only preflight for the remote coordinator; never starts an experiment."""
import argparse
import json
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import ProxyHandler, Request, build_opener

from ssh_client import resolve_ssh


def coordinator_status(ssh, ssh_host, timeout):
    command = [ssh, '-o', 'BatchMode=yes', '-o', 'StrictHostKeyChecking=yes',
               '-o', f'ConnectTimeout={max(1, math.ceil(timeout))}', ssh_host,
               'python3 ~/edgeai-coordinator/scripts/coordinator_ctl.py status']
    result = subprocess.run(command, text=True, capture_output=True, timeout=timeout)
    if result.returncode:
        raise ValueError(f'SSH status failed (exit {result.returncode}): '
                         + (result.stderr.strip() or 'no diagnostic from SSH'))
    try:
        status = json.loads(result.stdout)
    except ValueError as error:
        raise ValueError('SSH status did not return valid JSON') from error
    if not isinstance(status, dict):
        raise ValueError('SSH status must return a JSON object')
    failures = []
    if status.get('built') is not True:
        failures.append('coordinator is not built (built must be true)')
    if status.get('running') is not False:
        failures.append('coordinator is busy or its running state is missing/invalid'
                        + (f" (session={status['session']})" if status.get('session') else ''))
    if status.get('logs_running') is not True:
        failures.append('container HTTP service is not running (logs_running must be true)')
    if failures:
        raise ValueError('; '.join(failures))
    return 'built=true, running=false, logs_running=true'


def http_health(host, port, token, timeout):
    request = Request(f'http://{host}:{port}/health',
                      headers={'Authorization': 'Bearer '+token})
    # R1 is contacted directly, including when WSL inherits desktop proxy settings.
    with build_opener(ProxyHandler({})).open(request, timeout=timeout) as response:
        if response.status != 200:
            raise ValueError(f'HTTP health returned status {response.status}')
        try:
            result = json.loads(response.read(64 * 1024 + 1))
        except (ValueError, UnicodeError) as error:
            raise ValueError('HTTP health did not return valid JSON') from error
    if not isinstance(result, dict) or result.get('ok') is not True:
        raise ValueError('HTTP health response must contain ok=true')
    return f'authenticated health OK at {host}:{port}'


def wait_http_health(host, port, token, timeout):
    # status may have just spawned HTTP. Allow a short startup race, bounded
    # across both connection timeouts and retries, without retrying bad tokens.
    deadline = time.monotonic() + min(timeout, 5.)
    while True:
        remaining = max(.001, deadline - time.monotonic())
        try:
            return http_health(host, port, token, remaining)
        except HTTPError:
            raise
        except (URLError, OSError):
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise
            time.sleep(min(.25, remaining))


def check_runtime(root, host=None, port=None, ssh_host='r1', timeout=15., bridge_cache=None):
    """Return all independent failures, without installing/downloading anything."""
    root = Path(root)
    if host is None or port is None:
        sys.path.insert(0, str(root/'scripts/deployment'))
        from deployment_settings import r1
        settings = r1(root)
        host = settings['host'] if host is None else host
        port = settings['service_port'] if port is None else port
    cache = Path(bridge_cache) if bridge_cache is not None else Path(
        os.environ.get('EDGEAI_BRIDGE_CACHE') or Path.home()/'.cache/edgeai-bridge/1.10.2')
    binary = cache/'zenoh-bridge-ros2dds'
    token_file = root/'runtime/r1-bridge.key'
    checks = []
    token = ''

    def record(name, ok, detail):
        # Credentials must never appear even if a transport error echoes a header.
        if token:
            detail = str(detail).replace(token, '[redacted]')
        checks.append(dict(name=name, ok=ok, detail=str(detail)))

    record('bridge_binary', binary.is_file() and os.access(binary, os.X_OK),
           str(binary) if binary.is_file() and os.access(binary, os.X_OK)
           else f'local bridge binary missing or not executable: {binary}')
    try:
        token = token_file.read_text(encoding='utf-8').strip()
        if not token or not token.isascii() or any(c.isspace() or ord(c) < 33 or ord(c) == 127 for c in token):
            token = ''
            raise ValueError('bridge token is empty or contains invalid header characters')
        record('bridge_token', True, str(token_file))
    except (OSError, UnicodeError, ValueError) as error:
        record('bridge_token', False, f'cannot read a valid local token at {token_file}: {error}')

    try:
        ssh = resolve_ssh()
        if ssh:
            record('coordinator', True, coordinator_status(ssh, ssh_host, timeout))
        else:
            record('coordinator', False, 'SSH client unavailable: neither ssh.exe nor ssh is on PATH')
    except subprocess.TimeoutExpired:
        record('coordinator', False, f'SSH coordinator status timed out after {timeout:g}s')
    except (OSError, ValueError) as error:
        record('coordinator', False, str(error))

    if not token:
        record('http_health', False, 'authenticated HTTP health skipped: valid local bridge token required')
    else:
        try:
            record('http_health', True, wait_http_health(host, port, token, timeout))
        except HTTPError as error:
            record('http_health', False,
                   f'HTTP health returned {error.code}'
                   + (': bridge token rejected' if error.code in (401, 403) else ''))
            error.close()
        except (URLError, OSError, ValueError) as error:
            record('http_health', False, f'HTTP health failed: {error}')
    return dict(ok=all(item['ok'] for item in checks), checks=checks)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, default=Path(__file__).resolve().parents[2])
    parser.add_argument('--host', help='R1 HTTP host/IP (default: config/deployment.yaml r1.host)')
    parser.add_argument('--log-port', type=int, help='default: config/deployment.yaml r1.service_port')
    parser.add_argument('--ssh-host', default='r1', help='SSH config alias (Windows ssh.exe preferred)')
    parser.add_argument('--timeout', type=float, default=15., help='timeout per network check in seconds')
    parser.add_argument('--bridge-cache', type=Path, help='defaults to EDGEAI_BRIDGE_CACHE or ~/.cache/edgeai-bridge/1.10.2')
    parser.add_argument('--json', action='store_true', help='emit structured results for --check callers')
    args = parser.parse_args(argv)
    if args.host is None or args.log_port is None:
        sys.path.insert(0, str(args.root/'scripts/deployment'))
        from deployment_settings import r1
        settings = r1(args.root)
        args.host = args.host or settings['host']
        args.log_port = args.log_port or settings['service_port']
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9.-]*', args.host):
        parser.error('--host must be a hostname or IPv4 address')
    if not re.fullmatch(r'[A-Za-z0-9][A-Za-z0-9_.-]*', args.ssh_host):
        parser.error('--ssh-host must be an SSH alias')
    if not math.isfinite(args.timeout) or not 0 < args.timeout <= 60:
        parser.error('--timeout must be in (0, 60] seconds')
    if not 1 <= args.log_port <= 65535:
        parser.error('--log-port must be in [1, 65535]')
    result = check_runtime(args.root, args.host, args.log_port, args.ssh_host,
                           args.timeout, args.bridge_cache)
    if args.json:
        print(json.dumps(result))
    else:
        for item in result['checks']:
            print(f"{'OK' if item['ok'] else 'FAIL'} {item['name']}: {item['detail']}")
    return 0 if result['ok'] else 1


if __name__ == '__main__':
    sys.exit(main())

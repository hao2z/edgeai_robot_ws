#!/usr/bin/env python3
"""Loopback-only bridge from the R1 browser UI to the laptop's robot SSH links."""

import json
import os
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import signal
import subprocess
import sys
import threading
import urllib.request

from connect_fleet import API, CONFIG, ROOT, hosts

ORIGIN = 'http://127.0.0.1:19096'
PORT = 19097


def console_state():
    with urllib.request.urlopen(API + 'view', timeout=2) as reply:
        return json.load(reply)


class Fleet:
    def __init__(self):
        self.lock = threading.Lock()
        self.processes = {}
        self.logs = deque(maxlen=12)
        self.addresses = json.loads(CONFIG.read_text()) if CONFIG.exists() else []

    def view(self):
        return dict(addresses=self.addresses, connecting=[
            i+1 for i,p in self.processes.items() if p.poll() is None], logs=list(self.logs))

    def connect(self, data):
        view = console_state()
        if not view.get('hardware') or view.get('running'):
            raise ValueError('Select Real robots and stop the stage before connecting.')
        values = data['addresses']
        hosts(values)
        existing = [i for i,p in self.processes.items() if p.poll() is None]
        if any(self.addresses[i] != values[i] for i in existing):
            raise ValueError('Disconnect an active robot before editing its address.')
        self.addresses = values.copy()
        CONFIG.parent.mkdir(parents=True, exist_ok=True)
        CONFIG.write_text(json.dumps(self.addresses, indent=2)+'\n')
        domains = hosts(values)
        for i, entry in enumerate(domains):
            if not entry or i in existing:
                continue
            host, domain = entry
            args = [sys.executable, '-u', str(ROOT/'scripts/connect_fleet.py')]
            if data.get('drivers') is True:
                args.append('--drivers')
            args.extend(['']*i + [f'{host}:{domain}'])
            askpass = ROOT/'scripts/fleet_askpass.sh'
            env = dict(os.environ, SSH_ASKPASS=str(askpass), SSH_ASKPASS_REQUIRE='force')
            p = subprocess.Popen(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                 stderr=subprocess.STDOUT, text=True, start_new_session=True, env=env)
            self.processes[i] = p

            def read_log(process=p):
                for line in process.stdout:
                    self.logs.append(line.strip()[-360:])
            threading.Thread(target=read_log, daemon=True).start()

    def disconnect(self):
        if console_state().get('running'):
            raise ValueError('Stop and freeze the running stage before disconnecting.')
        for p in self.processes.values():
            if p.poll() is None:
                p.terminate()


def main():
    fleet = Fleet()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def respond(self, status, data):
            body = json.dumps(data).encode()
            self.send_response(status)
            self.send_header('Access-Control-Allow-Origin', ORIGIN)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def allowed(self):
            return (self.headers.get('Origin') == ORIGIN and
                    self.headers.get('Host') == f'127.0.0.1:{PORT}')

        def do_OPTIONS(self):
            if not self.allowed():
                return self.respond(403, {})
            self.send_response(204)
            self.send_header('Access-Control-Allow-Origin', ORIGIN)
            self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
            self.send_header('Access-Control-Allow-Headers', 'Content-Type, X-Fleet')
            self.send_header('Access-Control-Allow-Private-Network', 'true')
            self.end_headers()

        def do_GET(self):
            if not self.allowed() or self.path != '/status':
                return self.respond(403, {})
            with fleet.lock:
                self.respond(200, fleet.view())

        def do_POST(self):
            if not self.allowed() or self.headers.get('X-Fleet') != '1':
                return self.respond(403, {})
            try:
                length = int(self.headers.get('Content-Length', 0))
                if not 0 < length < 2048:
                    raise ValueError('Invalid request length.')
                data = json.loads(self.rfile.read(length))
                with fleet.lock:
                    if self.path == '/connect':
                        fleet.connect(data)
                    elif self.path == '/disconnect':
                        fleet.disconnect()
                    else:
                        raise ValueError('Unknown action.')
                    self.respond(200, fleet.view())
            except (ValueError, KeyError, TypeError, OSError) as exc:
                self.respond(400, dict(error=str(exc)))

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        with ThreadingHTTPServer(('127.0.0.1', PORT), Handler) as http:
            http.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        for process in fleet.processes.values():
            if process.poll() is None:
                process.terminate()


if __name__ == '__main__':
    main()

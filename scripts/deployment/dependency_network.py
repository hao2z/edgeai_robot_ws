#!/usr/bin/env python3
"""Run an installer through a temporary loopback CONNECT proxy.

Uses Python's system resolver when the installer's DNS resolver fails. TLS stays
end-to-end. No OS resolver settings or persistent proxy configuration change.
"""
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import os
import select
import socket
import subprocess
import sys
import threading


class ConnectProxy(BaseHTTPRequestHandler):
    def do_CONNECT(self):
        host, port = self.path.rsplit(':', 1)
        if port != '443':
            self.send_error(403, 'Only HTTPS dependency downloads are supported')
            return
        try:
            upstream = socket.create_connection((host.strip('[]'), 443), timeout=30)
        except OSError:
            self.send_error(502, 'Dependency host resolution/connection failed')
            return
        with upstream:
            self.send_response(200, 'Connection established')
            self.end_headers()
            peers = {self.connection: upstream, upstream: self.connection}
            try:
                while True:
                    ready, _, _ = select.select(list(peers), [], [], 120)
                    if not ready:
                        break
                    for incoming in ready:
                        data = incoming.recv(65536)
                        if not data:
                            return
                        peers[incoming].sendall(data)
            except OSError:
                pass

    def log_message(self, *_):
        pass


def main():
    server = ThreadingHTTPServer(('127.0.0.1', 0), ConnectProxy)
    server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    environment = dict(os.environ)
    proxy = f'http://127.0.0.1:{server.server_port}'
    for key in ('HTTPS_PROXY', 'HTTP_PROXY', 'https_proxy', 'http_proxy'):
        environment[key] = proxy
    try:
        return subprocess.call(sys.argv[1:], env=environment)
    finally:
        server.shutdown()
        server.server_close()


if __name__ == '__main__':
    raise SystemExit(main())

"""Servidor web local (solo biblioteca estandar).

GET  /           -> la pagina del simulador (web/)
GET  /events     -> Server-Sent Events con el estado a 30 Hz
POST /cmd        -> JSON con un comando para el Runner
Solo escucha en 127.0.0.1: la pagina puede mandar comandos al dron.
"""
from __future__ import annotations

import json
import mimetypes
import os
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

WEB_DIR = os.path.normpath(os.path.join(os.path.dirname(__file__), '..', 'web'))
EVENT_PERIOD_S = 1 / 30
MAX_BODY = 4096


def make_server(runner, host: str = '127.0.0.1', port: int = 8765) -> ThreadingHTTPServer:
    class Handler(BaseHTTPRequestHandler):
        protocol_version = 'HTTP/1.1'

        def log_message(self, fmt: str, *args) -> None:  # silencio en la terminal
            pass

        def do_GET(self) -> None:
            url = urlparse(self.path)
            if url.path == '/events':
                self._events(parse_qs(url.query))
                return
            name = 'index.html' if url.path in ('/', '') else url.path.lstrip('/')
            path = os.path.normpath(os.path.join(WEB_DIR, name))
            if not path.startswith(WEB_DIR + os.sep) or not os.path.isfile(path):
                self.send_error(404)
                return
            with open(path, 'rb') as f:
                body = f.read()
            ctype = mimetypes.guess_type(path)[0] or 'application/octet-stream'
            if path.endswith('.js'):
                ctype = 'text/javascript'
            self.send_response(200)
            self.send_header('Content-Type', ctype + '; charset=utf-8')
            self.send_header('Content-Length', str(len(body)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(body)

        def do_POST(self) -> None:
            if self.path != '/cmd':
                self.send_error(404)
                return
            length = int(self.headers.get('Content-Length', 0))
            if length <= 0 or length > MAX_BODY:
                self.send_error(400)
                return
            try:
                cmd = json.loads(self.rfile.read(length))
                if not isinstance(cmd, dict) or 'cmd' not in cmd:
                    raise ValueError
            except ValueError:
                self.send_error(400)
                return
            runner.command(cmd)
            body = b'{"ok":true}'
            self.send_response(200)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _events(self, query: dict) -> None:
            self.send_response(200)
            self.send_header('Content-Type', 'text/event-stream')
            self.send_header('Cache-Control', 'no-store')
            self.send_header('Connection', 'keep-alive')
            self.end_headers()
            # Al reconectar, solo lo nuevo (no toda la historia).
            series_from = int(query.get('s', ['-1'])[0])
            log_from = int(query.get('l', ['0'])[0])
            if series_from < 0:
                series_from = runner.series_index
            try:
                while True:
                    snap = runner.get_snapshot(series_from, log_from)
                    series_from = snap['series_next']
                    log_from = snap['log_next']
                    data = json.dumps(snap, separators=(',', ':'))
                    self.wfile.write(('data: ' + data + '\n\n').encode())
                    self.wfile.flush()
                    time.sleep(EVENT_PERIOD_S)
            except (ConnectionError, OSError):
                return

    server = ThreadingHTTPServer((host, port), Handler)
    server.daemon_threads = True
    return server

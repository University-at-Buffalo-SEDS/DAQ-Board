"""Browser UI (`daq_bench.py ui --web`): stdlib HTTP server on 127.0.0.1 only,
one page with canvas plots, JSON endpoints, optional CSV recording. The
desktop UI (bench_qt.py) is the default; this one needs no extra packages."""
from __future__ import annotations

import json
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

from bench_app import (BenchApp, Recorder, clean, flatten, series_keys,  # noqa: F401  (re-exported)
                       GATE_HELP, MCP_LABELS)


def make_server(app: BenchApp, port: int = 0) -> ThreadingHTTPServer:
    page = (Path(__file__).with_name("bench_page.html")).read_text(encoding="utf-8")

    class Handler(BaseHTTPRequestHandler):
        def _send(self, status: int, data: bytes, kind: str = "application/json") -> None:
            self.send_response(status)
            self.send_header("Content-Type", kind)
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def _json(self, status: int, obj) -> None:
            self._send(status, json.dumps(clean(obj), allow_nan=False).encode())

        def _host_ok(self) -> bool:
            port = self.server.server_port
            return self.headers.get("Host") in (f"127.0.0.1:{port}", f"localhost:{port}")

        def do_GET(self):  # noqa: N802
            if not self._host_ok():
                self.send_error(403)
                return
            url = urlsplit(self.path)
            if url.path == "/":
                initial = json.dumps({"state": app.state(), "history": app.history_after(0)},
                                     allow_nan=False).replace("</", "<\\/")
                data = page.replace("/*INITIAL*/null", initial).encode()
                self._send(200, data, "text/html; charset=utf-8")
            elif url.path == "/api/state":
                self._json(200, app.state())
            elif url.path == "/api/history":
                try:
                    after = int(parse_qs(url.query).get("after", ["0"])[0])
                except ValueError:
                    self._json(400, {"error": "after must be an integer"})
                    return
                self._json(200, app.history_after(after))
            else:
                self.send_error(404)

        def do_POST(self):  # noqa: N802
            port = self.server.server_port
            if not self._host_ok() or self.headers.get("Origin") not in (
                    None, f"http://127.0.0.1:{port}", f"http://localhost:{port}"):
                self.send_error(403)
                return
            try:
                length = int(self.headers.get("Content-Length", "0"))
                if not 0 < length <= 1024:
                    raise ValueError("bad request size")
                req = json.loads(self.rfile.read(length))
                if not isinstance(req, dict):
                    raise ValueError("expected a JSON object")
            except (ValueError, json.JSONDecodeError) as e:
                self._json(400, {"error": str(e)})
                return
            if self.path == "/api/dac":
                status, body = app.set_dac(req.get("channel"), req.get("volts"), req.get("lease_ms"))
            elif self.path == "/api/dac_off":
                status, body = app.dac_off(req.get("channel"))
            elif self.path == "/api/record":
                status, body = app.record(req.get("action"))
            elif self.path == "/api/sim":
                status, body = app.sim_network(req.get("network_up"))
            else:
                self.send_error(404)
                return
            self._json(status, body)

        def log_message(self, *_):
            pass

    return ThreadingHTTPServer(("127.0.0.1", port), Handler)

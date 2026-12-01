"""Local web UI for the bench link: stdlib HTTP server on 127.0.0.1 only, one
page with canvas plots, JSON endpoints, optional CSV recording."""
from __future__ import annotations

import csv
import json
import math
import threading
import time
from collections import deque
from datetime import datetime
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

import protocol as P
from bench_client import BenchClient, BenchError

MCP_LABELS = {
    0: "P7 load cell (KG1000)",
    1: "AMP2/P8 (KG50 when selected)",
    2: "P6/P5 input",
    3: "P6/P5 input",
    4: "P6/P5 input",
    5: "P6/P5 input",
    6: "HVAIN1 (x11)",
    7: "HVAIN2 (x11)",
    9: "P6 differential KG50 (PGA x16)",
}
GATE_HELP = {
    0: "Bench DAC allowed: no CAN traffic for 3 s and no cached flight state outside Startup/Idle.",
    1: "Bench DAC locked: the cached flight state is not Startup or Idle.",
    2: "Bench DAC locked: the flight state is unknown.",
    8: "Bench DAC locked: the network is up (CAN traffic within 3 s). The station always has "
       "priority; unplug CAN (or power the bus down) to use the bench DAC.",
    0xF0: "This firmware build cannot drive the DAC from the bench (reading still works).",
}
STATUS_PERIOD_S = 0.5


def series_keys() -> list[dict]:
    out = []
    for ch, label in MCP_LABELS.items():
        out.append({"key": f"mcp{ch}_cal", "label": f"CH{ch} calibrated", "group": "MCP3564R"})
        out.append({"key": f"mcp{ch}_pin", "label": f"CH{ch} pin V", "group": "MCP3564R"})
    for name, unit in zip(P.ANALOG_NAMES, P.ANALOG_UNITS):
        out.append({"key": name, "label": f"{name} ({unit})", "group": "STM32 analog"})
    out += [{"key": "vdda", "label": "VDDA (V)", "group": "Board"},
            {"key": "mcp_temp", "label": "MCP temp (C)", "group": "Board"}]
    for c in range(P.DAC_CHANNELS):
        out.append({"key": f"dac{c}_out", "label": f"OUT{c + 1} data reg (pin V)", "group": "DAC"})
        out.append({"key": f"dac{c}_rb", "label": f"OUT{c + 1} readback (pin V)", "group": "DAC"})
    return out


def flatten(s: P.Sample) -> dict:
    row = {"uptime_ms": s.uptime_ms, "counter": s.counter, "vdda": s.vdda_v, "mcp_temp": s.mcp_temp_c}
    for m in s.mcp:
        row[f"mcp{m.channel}_cal"] = m.calibrated if m.valid else None
        row[f"mcp{m.channel}_pin"] = m.pin_v if m.valid else None
    for name, v in zip(P.ANALOG_NAMES, s.analog):
        row[name] = v
    for c in range(P.DAC_CHANNELS):
        row[f"dac{c}_out"] = s.dac_output_v[c]
        row[f"dac{c}_rb"] = s.dac_readback_v[c]
    return row


def clean(obj):
    """JSON-safe copy: non-finite floats become null."""
    if isinstance(obj, float):
        return obj if math.isfinite(obj) else None
    if isinstance(obj, dict):
        return {k: clean(v) for k, v in obj.items()}
    if isinstance(obj, (list, tuple)):
        return [clean(v) for v in obj]
    return obj


class Recorder:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.file = self.path.open("x", newline="", buffering=1)  # Never overwrite.
        self.columns = ["host_time", "uptime_ms", "counter"] + [k["key"] for k in series_keys()]
        self.writer = csv.DictWriter(self.file, fieldnames=self.columns, extrasaction="ignore")
        self.writer.writeheader()
        self.rows = 0

    def write(self, row: dict) -> None:
        self.writer.writerow({"host_time": f"{time.time():.3f}", **{
            k: ("" if v is None else v) for k, v in row.items()}})
        self.rows += 1

    def close(self) -> None:
        self.file.close()


class BenchApp:
    def __init__(self, client: BenchClient, rate_hz: int = 10, history_s: float = 600.0,
                 record_dir: Path | None = None, port_name: str = "", sim_board=None) -> None:
        self.client = client
        self.rate_hz = rate_hz
        self.port_name = port_name
        self.sim_board = sim_board
        self.record_dir = Path(record_dir or Path.cwd())
        self.history: deque[dict] = deque(maxlen=max(10, int(history_s * rate_hz)))
        self.n = 0
        self.latest: P.Sample | None = None
        self.status: P.Status | None = None
        self.messages: dict[int, dict] = {}
        self.recorder: Recorder | None = None
        self.error: str | None = None
        self.lock = threading.Lock()
        self.stop = threading.Event()
        self.thread: threading.Thread | None = None
        self._last_status = -1e9
        client.on_event = self._on_event

    def _on_event(self, e: dict) -> None:
        # A hold the keepalive lost (refused, network up) replaces the
        # channel's last message so the page never shows a stale "holding".
        ch = e.get("channel")
        if ch in (0, 1) and e["kind"] in ("refused", "error"):
            self._message(ch, False, e["message"])

    # ---- lifecycle -----------------------------------------------------------------
    def start(self, poll_thread: bool = True) -> None:
        self.client.hello()
        self.refresh_status()
        self.client.stream_start(min(self.rate_hz, self.client.info.stream_max_hz))
        if poll_thread:
            self.thread = threading.Thread(target=self.run, name="bench-poller", daemon=True)
            self.thread.start()

    def run(self) -> None:
        while not self.stop.is_set():
            try:
                self.step(0.1)
            except P.VersionMismatch as e:
                self.error = str(e)
                return
            except (BenchError, OSError, P.ProtocolError) as e:
                self.error = str(e)
                self.client.event("error", str(e))
                self.stop.wait(0.5)

    def step(self, timeout: float = 0.1) -> None:
        for s in self.client.poll_samples(timeout):
            self.add_sample(s)
        if self.client.clock() - self._last_status >= STATUS_PERIOD_S:
            self.refresh_status()

    def refresh_status(self) -> None:
        st = self.client.status()
        with self.lock:
            self.status = st
            self._last_status = self.client.clock()
            self.error = None

    def add_sample(self, s: P.Sample) -> None:
        row = flatten(s)
        with self.lock:
            self.n += 1
            row["n"] = self.n
            self.latest = s
            self.history.append(row)
            if self.recorder:
                self.recorder.write(row)

    def close(self) -> None:
        self.stop.set()
        if self.thread:
            self.thread.join(timeout=3)
        self.client.close()
        with self.lock:
            if self.recorder:
                self.recorder.close()
                self.recorder = None

    # ---- views -------------------------------------------------------------------------
    def state(self) -> dict:
        info = self.client.info
        with self.lock:
            st = self.status.to_dict() if self.status else None
            if st:
                st["bench_gate_help"] = GATE_HELP.get(
                    self.status.bench_gate, f"Bench DAC locked: {P.result_name(self.status.bench_gate)}")
            sample = self.latest.to_dict() if self.latest else None
            if sample:
                for m in sample["mcp"]:
                    m["label"] = MCP_LABELS.get(m["channel"], "")
            holds = {str(c): {"volts": h.volts, "lease_ms": h.lease_ms, "sent": h.sent}
                     for c, h in self.client.holds.items()}
            return clean({
                "port": self.port_name, "simulated": self.sim_board is not None,
                "sim_network_up": bool(self.sim_board and self.sim_board.network_up),
                "error": self.error, "info": info.to_dict() if info else None,
                "status": st, "sample": sample, "holds": holds,
                "messages": {str(k): v for k, v in self.messages.items()},
                "events": list(self.client.events)[-40:],
                "recording": ({"path": str(self.recorder.path), "rows": self.recorder.rows}
                              if self.recorder else None),
                "series": series_keys(), "n": self.n,
                "result_names": {str(k): v for k, v in P.RESULT_NAMES.items()},
            })

    def history_after(self, after: int) -> dict:
        with self.lock:
            rows = [r for r in self.history if r["n"] > after]
        return clean({"rows": rows, "n": self.n})

    # ---- actions -----------------------------------------------------------------------
    def _message(self, channel: int, ok: bool, text: str) -> dict:
        m = {"ok": ok, "message": text, "time": time.time()}
        self.messages[channel] = m
        return m

    def set_dac(self, channel, volts, lease_ms=None) -> tuple[int, dict]:
        info = self.client.info
        if channel not in (0, 1) or isinstance(channel, bool):
            return 400, {"error": "channel must be 0 or 1"}
        if info is None:
            return 503, {"error": "no INFO from the board yet"}
        try:
            if isinstance(volts, bool) or not isinstance(volts, (int, float)):
                raise P.LimitError(f"DAC level {volts!r} is not a number")
            P.check_dac_level(volts, info)  # Re-validated here whatever the page did.
        except P.LimitError as e:
            text = f"Rejected by the host, not sent: {e}"
            self.client.event("refused", f"OUT{channel + 1}: {text}", channel=channel)
            return 400, {"error": text, **self._message(channel, False, text)}
        if lease_ms is not None and (isinstance(lease_ms, bool) or not isinstance(lease_ms, int)):
            return 400, {"error": "lease_ms must be an integer"}
        try:
            r = self.client.hold(channel, float(volts), lease_ms)
        except (BenchError, OSError) as e:
            return 502, {"error": str(e), **self._message(channel, False, str(e))}
        applied = "n/a" if r.applied_v is None else f"{r.applied_v:.4f} V"
        text = (f"Board accepted {float(volts):.4f} V at the connector (code {r.code}, applied {applied}); "
                "holding with lease keepalive" if r.ok else f"Board answered: {r.result_name}")
        return 200, {"result": r.to_dict(), **self._message(channel, r.ok, text)}

    def dac_off(self, channel) -> tuple[int, dict]:
        if channel not in (0, 1) or isinstance(channel, bool):
            return 400, {"error": "channel must be 0 or 1"}
        try:
            r = self.client.release(channel)
        except (BenchError, OSError) as e:
            return 502, {"error": str(e)}
        return 200, {"result": r.to_dict(), **self._message(channel, r.ok, f"Off: {r.result_name}")}

    def record(self, action: str) -> tuple[int, dict]:
        with self.lock:
            if action == "start":
                if self.recorder:
                    return 409, {"error": "already recording"}
                name = datetime.now().strftime("daq_bench_%Y%m%d_%H%M%S.csv")
                try:
                    self.recorder = Recorder(self.record_dir / name)
                except FileExistsError:
                    return 409, {"error": f"{name} exists; not overwritten"}
                except OSError as e:
                    return 500, {"error": str(e)}
                return 200, {"path": str(self.recorder.path)}
            if action == "stop":
                if not self.recorder:
                    return 409, {"error": "not recording"}
                path, rows = str(self.recorder.path), self.recorder.rows
                self.recorder.close()
                self.recorder = None
                return 200, {"path": path, "rows": rows}
        return 400, {"error": "action must be start or stop"}

    def sim_network(self, up) -> tuple[int, dict]:
        if self.sim_board is None:
            return 404, {"error": "only in --simulate"}
        if not isinstance(up, bool):
            return 400, {"error": "network_up must be true or false"}
        self.sim_board.set_network_up(up)
        self.client.event("sim", f"simulated CAN traffic {'on' if up else 'off'}")
        return 200, {"network_up": up}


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

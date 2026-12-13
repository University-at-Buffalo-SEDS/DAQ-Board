"""The bench session behind both UIs (stdlib only): polls the stream and
status, keeps the sample history, records CSV, and applies DAC requests with
the host-side limit check. bench_qt.py (desktop) and bench_web.py (browser)
are views of it."""
from __future__ import annotations

import csv
import io
import itertools
import json
import math
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import protocol as P
from bench_client import BenchClient, BenchError

MCP_LABELS = {
    0: "P7 load cell (KG1000)",
    1: "AMP2/P8 (KG50 when selected)",
    2: "P6/3 input",
    3: "P6/4 input",
    4: "P5/3 input",
    5: "P5/4 input",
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
MCP_UNIT_DEFAULT = {0: "kg", 1: "kg", 6: "psi", 9: "kg"}
# kg/psi channels also chart the raw volts behind the calibrated value
# (McpEntry.value): load cells at the ADC pin, the chamber PT at its connector.
MCP_VOLTS_WHERE = {0: "ADC pin", 1: "ADC pin", 6: "connector", 9: "ADC pin"}
ROW_HEAD = ["n", "host_time", "uptime_ms", "counter"]


def series_keys(mcp_units: dict[int, str] | None = None) -> list[dict]:
    """Every plotted value, in default display order. `unit` is the engineering
    unit where the tool knows it; `show` is the page's default visibility;
    Every chart draws its own series only (no overlays). A DAC readback has
    `pair`: the commanded series, charted right before it so the two compare
    side by side (linked time axis; its Y axis can match the commanded one)."""
    units = {**MCP_UNIT_DEFAULT, **(mcp_units or {})}
    out = []
    for ch, label in MCP_LABELS.items():
        cal = {"key": f"mcp{ch}_cal", "label": f"CH{ch} {label}", "group": "MCP3564R",
               "unit": units.get(ch, "V"), "show": True}
        out.append(cal)
        if ch in MCP_VOLTS_WHERE:
            cal["volts"] = f"mcp{ch}_v"
            out.append({"key": f"mcp{ch}_v", "label": f"CH{ch} raw volts ({MCP_VOLTS_WHERE[ch]})",
                        "group": "MCP3564R", "unit": "V", "show": True, "of": f"mcp{ch}_cal"})
    for ch, label in MCP_LABELS.items():
        out.append({"key": f"mcp{ch}_pin", "label": f"CH{ch} pin", "group": "MCP3564R pin",
                    "unit": "V", "show": False})
    for name, unit in zip(P.ANALOG_NAMES, P.ANALOG_UNITS):
        out.append({"key": name, "label": name, "group": "STM32 analog", "unit": unit, "show": True})
    out += [{"key": "vdda", "label": "VDDA", "group": "Board", "unit": "V", "show": True},
            {"key": "mcp_temp", "label": "MCP3564R die temp", "group": "Board", "unit": "°C",
             "show": True}]
    # Board outputs (P.DAC_OUTPUTS): key dac0_* is OUT1 = P10 pin 5.
    for c in range(P.DAC_CHANNELS):
        name, pin = P.dac_name(c), f"P10 pin {P.DAC_OUTPUTS[c].p10_pin}"
        mcu = P.DAC_OUTPUTS[c].mcu_pin
        out.append({"key": f"dac{c}_cmd_v", "label": f"{name} commanded ({pin})", "group": "DAC",
                    "unit": "V", "show": True, "dac": c})
        out.append({"key": f"dac{c}_rb_v", "label": f"{name} readback ({pin})", "group": "DAC",
                    "unit": "V", "show": True, "pair": f"dac{c}_cmd_v"})
        out.append({"key": f"dac{c}_set_v", "label": f"{name} set point ({pin})", "group": "DAC",
                    "unit": "V", "show": False})
        out.append({"key": f"dac{c}_out", "label": f"{name} data reg ({mcu} pin)", "group": "DAC pin",
                    "unit": "V", "show": False})
        out.append({"key": f"dac{c}_rb", "label": f"{name} readback ({mcu} pin)", "group": "DAC pin",
                    "unit": "V", "show": False})
    return out


SERIES_KEYS = [k["key"] for k in series_keys()]
COLUMNS = ROW_HEAD + SERIES_KEYS


def flatten(s: P.Sample, gain: float | None = None, setpoints: list | None = None) -> dict:
    """One sample as a flat row. `gain` (INFO dac_gain, connector volts per
    pin volt) gives the connector-volt DAC series; `setpoints` are the latest
    STATUS set points of active channels (connector volts, None when off)."""
    row = {"uptime_ms": s.uptime_ms, "counter": s.counter, "vdda": s.vdda_v,
           "mcp_temp": s.mcp_temp_c, "kg50_input": s.kg50_input}
    for m in s.mcp:
        if m.channel not in MCP_LABELS:
            # An older recorder can preserve a new channel's wire identity without
            # assigning it a connector, physical unit or calibration profile.
            row.setdefault("unmapped_mcp", []).append({
                "channel": m.channel, "unit": m.unit, "flags": m.flags, "reason": m.reason,
                "age_ms": m.age_ms, "code": m.code if m.valid else None,
                "pin_v": m.pin_v if m.valid else None, "value": m.value if m.valid else None,
                "calibrated": m.calibrated if m.valid else None,
            })
        row[f"mcp{m.channel}_cal"] = m.calibrated if m.valid else None
        row[f"mcp{m.channel}_pin"] = m.pin_v if m.valid else None
        row[f"mcp{m.channel}_v"] = m.value if m.valid else None
        row[f"mcp{m.channel}_code"] = m.code if m.valid else None
    for name, v in zip(P.ANALOG_NAMES, s.analog):
        row[name] = v
    for c in range(P.DAC_CHANNELS):
        out, rb = s.dac_output_v[c], s.dac_readback_v[c]
        row[f"dac{c}_out"] = out
        row[f"dac{c}_rb"] = rb
        row[f"dac{c}_cmd_v"] = None if gain is None or out is None else out * gain
        row[f"dac{c}_rb_v"] = None if gain is None or rb is None else rb * gain
        row[f"dac{c}_set_v"] = setpoints[c] if setpoints else None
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


# ADC codes go to the CSV only (not charted).
CSV_COLUMNS = ["host_time", "uptime_ms", "counter"] + SERIES_KEYS + [f"mcp{ch}_code" for ch in MCP_LABELS]
CSV_COLUMNS += ["kg50_input", "unmapped_mcp"]


def csv_row(row: dict) -> dict:
    host = row.get("host_time")
    out = {k: ("" if v is None else v) for k, v in row.items()}
    if row.get("unmapped_mcp"):
        out["unmapped_mcp"] = json.dumps(row["unmapped_mcp"], allow_nan=False, separators=(",", ":"))
    out["host_time"] = f"{time.time() if host is None else host:.3f}"
    return out


def csv_text(rows) -> str:
    buf = io.StringIO()
    w = csv.DictWriter(buf, fieldnames=CSV_COLUMNS, extrasaction="ignore", lineterminator="\n")
    w.writeheader()
    for r in rows:
        w.writerow(csv_row(r))
    return buf.getvalue()


class Recorder:
    def __init__(self, path: Path) -> None:
        self.path = Path(path)
        self.file = self.path.open("x", newline="", buffering=1)  # Never overwrite.
        self.columns = CSV_COLUMNS
        self.writer = csv.DictWriter(self.file, fieldnames=self.columns, extrasaction="ignore")
        self.writer.writeheader()
        self.rows = 0

    def write(self, row: dict) -> None:
        self.writer.writerow(csv_row(row))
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
        self.history_s = history_s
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
        info = self.client.info
        with self.lock:
            st = self.status
            setpoints = [d.setpoint_v if d.active else None for d in st.dac] if st else None
            row = flatten(s, info.dac_gain if info else None, setpoints)
            self.n += 1
            row["n"] = self.n
            row["host_time"] = time.time()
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
                "series": series_keys(self._mcp_units()), "n": self.n,
                "history_s": self.history_s, "rate_hz": self.client.stream_hz or self.rate_hz,
                "columns": COLUMNS,
                "result_names": {str(k): v for k, v in P.RESULT_NAMES.items()},
                "dac_outputs": [{"name": o.name, "p10_pin": o.p10_pin, "mcu_pin": o.mcu_pin}
                                for o in P.DAC_OUTPUTS],
            })

    def _mcp_units(self) -> dict[int, str]:
        s = self.latest
        return {m.channel: m.unit_name for m in s.mcp if m.valid} if s else {}

    def _rows_after(self, after: int) -> list[dict]:
        # Rows are numbered consecutively, so the new ones are the newest
        # n - after entries: no scan of the whole (up to 10 min) history.
        k = min(len(self.history), max(0, self.n - after))
        return list(itertools.islice(reversed(self.history), k))[::-1]

    def history_after(self, after: int) -> dict:
        with self.lock:
            rows = self._rows_after(after)
            n = self.n
        return clean({"rows": rows, "n": n})

    def export_rows(self, seconds: float | None = None, end_ms: int | None = None,
                    after: int = 0) -> list[dict]:
        """The buffered window as the page shows it: rows numbered above
        `after` (the page's Clear) with uptime in (end - seconds, end], end
        defaulting to the newest sample (a paused page passes its own)."""
        with self.lock:
            rows = self._rows_after(after)
        for i in range(len(rows) - 1, 0, -1):
            if rows[i]["uptime_ms"] < rows[i - 1]["uptime_ms"]:  # Board restarted.
                rows = rows[i:]
                break
        if not rows:
            return []
        end = rows[-1]["uptime_ms"] if end_ms is None else end_ms
        lo = -math.inf if seconds is None else end - seconds * 1000.0
        return [r for r in rows if lo < r["uptime_ms"] <= end]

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
            self.client.event("refused", f"{P.dac_name(channel)}: {text}", channel=channel)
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

    def set_wave(self, channel, shape: str, values: dict, lease_ms=None) -> tuple[int, dict]:
        """Hold a waveform on a DAC output (the board's waveform engine).
        Checked here like a DC level; sent only by a client that speaks the
        bench waveform request (`hold_wave`), which INFO's `waveforms`
        advertises."""
        import bench_waveforms as W  # noqa: PLC0415
        info = self.client.info
        if channel not in (0, 1) or isinstance(channel, bool):
            return 400, {"error": "channel must be 0 or 1"}
        if info is None:
            return 503, {"error": "no INFO from the board yet"}
        if shape == "dc":
            return self.set_dac(channel, values.get("offset_v"), lease_ms)
        errors = W.validate(shape, values, info.to_dict())
        hold_wave = getattr(self.client, "hold_wave", None)
        if not errors and hold_wave is None:
            errors = ["this host tool cannot send waveforms to this board yet"]
        if errors:
            text = "Rejected by the host, not sent: " + "; ".join(errors)
            self.client.event("refused", f"{P.dac_name(channel)}: {text}", channel=channel)
            return 400, {"error": text, **self._message(channel, False, text)}
        try:
            r = hold_wave(channel, shape, values, lease_ms)
        except (BenchError, OSError) as e:
            return 502, {"error": str(e), **self._message(channel, False, str(e))}
        label = W.SHAPE_LABELS.get(shape, shape)
        text = (f"Board accepted {label}; holding with lease keepalive" if r.ok
                else f"Board answered: {r.result_name}")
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

    def set_kg50(self, input_) -> tuple[int, dict]:
        """Select the KG50 input from the bench (0 P8/CH1, 1 P6/CH9)."""
        if input_ not in (0, 1) or isinstance(input_, bool):
            return 400, {"error": "input must be 0 (P8/CH1) or 1 (P6/CH9)"}
        try:
            r = self.client.set_kg50(input_)
        except (BenchError, OSError) as e:
            return 502, {"error": str(e)}
        text = (f"KG50 input {P.kg50_input_name(input_)}: {r.result_name}"
                + ((" (saved)" if r.durable else " (not saved)") if r.ok else ""))
        return 200, {"result": r.to_dict(), "ok": r.ok, "message": text}

    def sim_network(self, up) -> tuple[int, dict]:
        if self.sim_board is None:
            return 404, {"error": "only in --simulate"}
        if not isinstance(up, bool):
            return 400, {"error": "network_up must be true or false"}
        self.sim_board.set_network_up(up)
        self.client.event("sim", f"simulated CAN traffic {'on' if up else 'off'}")
        return 200, {"network_up": up}

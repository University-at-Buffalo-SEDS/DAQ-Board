"""A Python model of the DAQ's bench-link firmware (daq_bench_proto.c plus the
bench parts of the DAC control), speaking bytes through the same codec.

Behaviour copied from the firmware: silent until a CRC-valid request, requests
answered in order (queue of 4), a session ends after 5 s without a request
(stream stops, bench DAC outputs off), STREAM paced without backlog, SET_DAC
range-checked before anything changes (result 7), refused with result 8 while
the network is up, an identical SET_DAC refreshes the lease, a lapsed lease
turns the output off (off reason 4) and the network coming up turns bench
outputs off (off reason 6). Channel values are synthetic.
"""
from __future__ import annotations

import math
import random
import time
from collections import deque
from typing import Callable

import protocol as P

NETWORK_HOLD_MS = 3000  # CAN silent this long: network down.
REQUEST_QUEUE = 4
REQUEST_PAYLOAD_MAX = 16

# (MCP channel, unit, description) in SAMPLE order.
MCP_LAYOUT = (
    (0, 1, "P7 KG1000 load cell"),
    (1, 1, "AMP2/P8 KG50"),
    (2, 0, "P6/P5 input"),
    (3, 0, "P6/P5 input (not scanned)"),
    (4, 0, "P6/P5 input"),
    (5, 0, "P6/P5 input"),
    (6, 2, "HVAIN1 chamber"),
    (7, 0, "HVAIN2"),
    (9, 1, "P6 differential KG50"),
)
MCP_VREF = 2.2  # The current board's reference (nominal 2.4 V).


def dac_code(connector_v: float, info: P.Info) -> int:
    """Code for a connector level: pin = connector / gain (as the board does)."""
    pin = P.f32(P.f32(connector_v) / info.dac_gain)
    code = math.floor(pin * 4095.0 / info.dac_vref_nominal_v + 0.5)
    return max(info.dac_code_lo, min(info.dac_code_hi, code))


class _Dac:
    def __init__(self) -> None:
        self.active = False
        self.owner = 1
        self.off_reason = 0
        self.bench_result = 0
        self.bench_request_id = 0
        self.setpoint = math.nan
        self.code = 0
        self.lease_ms = 0
        self.refreshed_ms = 0

    def output_v(self, info: P.Info) -> float:
        """Data register, pin volts."""
        return self.code * info.dac_vref_nominal_v / 4095.0 if self.active else math.nan

    def connector_v(self, info: P.Info) -> float:
        return self.output_v(info) * info.dac_gain


class SimBoard:
    def __init__(self, info: P.Info | None = None, seed: int = 1, reply_version: int = P.VERSION,
                 dac_service_ms: int = 0) -> None:
        self.info = info or P.default_info()
        self.decoder = P.Decoder()
        self.rng = random.Random(seed)
        self.reply_version = reply_version
        self.dac_service_ms = dac_service_ms
        self.queue: deque[P.Frame] = deque()
        self.requests_dropped = 0
        self.active = False
        self.last_rx_ms = 0
        self.stream_hz = 0
        self.stream_seq = 0
        self.next_stream_ms = 0
        self.sample_counter = 0
        self.dac = [_Dac(), _Dac()]
        self.network_up = False
        self.station_owned = [False, False]
        self.flight_state: int | None = None  # None: no cached state (bench case).
        self.pending: tuple[int, P.SetDac, int] | None = None
        self.boot_ms: int | None = None
        self.tx_log: list[P.Frame] = []  # Every frame sent (tests).
        self.session_ends = 0

    # -- environment controls ----------------------------------------------------
    def set_network_up(self, up: bool, now_ms: int = 0) -> None:
        self.network_up = bool(up)
        if up:
            for d in self.dac:
                if d.active and d.owner == 1:
                    self._off(d, 6)

    def bench_gate(self) -> int:
        if not self.info.dac_control:
            return P.RESULT_DAC_UNAVAILABLE
        if self.network_up:
            return P.RESULT_REFUSED_NETWORK
        if self.flight_state is None or self.flight_state == 0xFF:
            return P.RESULT_OK
        return P.RESULT_OK if self.flight_state in (0, 1) else P.RESULT_REFUSED_STATE

    # -- byte interface ------------------------------------------------------------
    def rx(self, data: bytes, now_ms: int) -> None:
        self._uptime(now_ms)
        for f in self.decoder.feed(data):
            if f.type & P.REPLY:
                continue  # Our own replies echoed back are not requests.
            self.active = True
            self.last_rx_ms = now_ms
            if len(self.queue) >= REQUEST_QUEUE:
                self.requests_dropped += 1
                continue
            self.queue.append(f)

    def poll(self, now_ms: int) -> bytes:
        """At most one frame, like daq_bench_server_poll."""
        self._service(now_ms)
        if not self.active:
            return b""
        if now_ms - self.last_rx_ms >= P.SESSION_TIMEOUT_MS:
            self.active = False
            self.stream_hz = 0
            self.queue.clear()
            self.pending = None
            self.session_ends += 1
            for d in self.dac:
                if d.active and d.owner == 1:
                    self._off(d, 1)
            return b""
        if self.pending:
            seq, req, started = self.pending
            if now_ms - started >= self.dac_service_ms:
                self.pending = None
                return self._apply(seq, req, now_ms)
        while self.queue:
            f = self.queue.popleft()
            out = self._handle(f, now_ms)
            if out:
                return out
        if self.stream_hz and now_ms - self.next_stream_ms >= 0:
            period = 1000 // self.stream_hz
            self.next_stream_ms += period
            if now_ms - self.next_stream_ms >= 0:
                self.next_stream_ms = now_ms + period
            return self._frame(P.SAMPLE, self.stream_seq, P.encode_sample(self._sample(now_ms)))
        return b""

    # -- internals -------------------------------------------------------------------
    def _uptime(self, now_ms: int) -> int:
        if self.boot_ms is None:
            self.boot_ms = now_ms - 12_345
        return now_ms - self.boot_ms

    def _frame(self, type_: int, seq: int, payload: bytes) -> bytes:
        self.tx_log.append(P.Frame(self.reply_version, type_, seq, payload))
        return P.encode_frame(type_, seq, payload, version=self.reply_version)

    def _error(self, code: int, type_: int, seq: int) -> bytes:
        return self._frame(P.ERROR, seq, P.encode_error(code, type_, P.VERSION))

    def _off(self, d: _Dac, reason: int) -> None:
        d.active = False
        d.off_reason = reason
        d.code = 0
        d.setpoint = math.nan

    def _service(self, now_ms: int) -> None:
        for d in self.dac:
            if d.active and d.owner == 1 and now_ms - d.refreshed_ms >= d.lease_ms:
                self._off(d, 4)

    def _handle(self, f: P.Frame, now_ms: int) -> bytes:
        if f.version != P.VERSION:
            return self._error(P.ERR_VERSION, f.type, f.seq)
        if len(f.payload) > REQUEST_PAYLOAD_MAX:
            return self._error(P.ERR_BAD_LENGTH, f.type, f.seq)
        if f.type == P.HELLO:
            return self._frame(P.INFO, f.seq, P.encode_info(self.info))
        if f.type == P.GET_STATUS:
            return self._frame(P.STATUS, f.seq, P.encode_status(self._status(now_ms)))
        if f.type == P.READ:
            return self._frame(P.SAMPLE, f.seq, P.encode_sample(self._sample(now_ms)))
        if f.type == P.STREAM:
            if len(f.payload) != P.STREAM_BYTES:
                return self._error(P.ERR_BAD_LENGTH, f.type, f.seq)
            rate = P.parse_stream(f.payload)
            if rate > P.STREAM_MAX_HZ:
                return self._error(P.ERR_BAD_VALUE, f.type, f.seq)
            self.stream_hz, self.stream_seq, self.next_stream_ms = rate, f.seq, now_ms
            return self._frame(P.STREAM_ACK, f.seq, P.build_stream(rate))
        if f.type == P.SET_DAC:
            if len(f.payload) != P.SET_DAC_BYTES:
                return self._error(P.ERR_BAD_LENGTH, f.type, f.seq)
            r = P.parse_set_dac(f.payload)
            if r.channel >= 2 or f.payload[1] > 1 or (r.enable and not math.isfinite(r.volts)):
                return self._error(P.ERR_BAD_VALUE, f.type, f.seq)
            if self.pending:
                return self._error(P.ERR_BUSY, f.type, f.seq)
            if not self.info.dac_control:
                return self._result(f.seq, r, P.RESULT_DAC_UNAVAILABLE)
            if r.enable:
                lo = self.info.dac_min_v - P.LIMIT_TOLERANCE_V
                hi = self.info.dac_max_v + P.LIMIT_TOLERANCE_V
                if not lo <= P.f32(r.volts / self.info.dac_gain) * self.info.dac_gain <= hi:
                    return self._result(f.seq, r, P.RESULT_OUT_OF_RANGE)
            if self.dac_service_ms:
                self.pending = (f.seq, r, now_ms)
                return b""
            return self._apply(f.seq, r, now_ms)
        return self._error(P.ERR_UNKNOWN_TYPE, f.type, f.seq)

    def _result(self, seq: int, r: P.SetDac, result: int, applied: float = math.nan,
                code: int = 0) -> bytes:
        return self._frame(P.DAC_RESULT, seq, P.encode_dac_result(
            P.DacResult(r.channel, result, r.enable, r.volts, applied, r.request_id, code)))

    def _apply(self, seq: int, r: P.SetDac, now_ms: int) -> bytes:
        d = self.dac[r.channel]
        station = self.station_owned[r.channel]
        if not r.enable:
            if not station and d.active and d.owner == 1:
                self._off(d, 1)
            if not station:
                d.bench_result, d.bench_request_id = P.RESULT_OK, r.request_id
            return self._result(seq, r, P.RESULT_OK)
        gate = self.bench_gate()
        if gate == P.RESULT_OK and station:
            gate = P.RESULT_REFUSED_NETWORK
        if gate != P.RESULT_OK:
            d.bench_result, d.bench_request_id = gate, r.request_id
            return self._result(seq, r, gate)
        lease = r.lease_ms or self.info.lease_default_ms
        lease = max(self.info.lease_min_ms, min(self.info.lease_max_ms, lease))
        d.active, d.owner, d.off_reason = True, 1, 0
        d.setpoint = r.volts
        d.code = dac_code(r.volts, self.info)
        d.lease_ms, d.refreshed_ms = lease, now_ms
        d.bench_result, d.bench_request_id = P.RESULT_OK, r.request_id
        return self._result(seq, r, P.RESULT_OK, P.f32(d.connector_v(self.info)), d.code)

    def _readback(self, c: int) -> float:
        out = self.dac[c].output_v(self.info)
        return out + self.rng.gauss(0.0, 0.0015) if math.isfinite(out) else math.nan

    def _status(self, now_ms: int) -> P.Status:
        vdda = 3.298 + self.rng.gauss(0, 0.002)
        dacs = []
        for c, d in enumerate(self.dac):
            dacs.append(P.DacStatus(d.active, d.owner, d.off_reason, d.bench_result,
                                    d.bench_request_id, d.setpoint if d.active else None,
                                    d.output_v(self.info) if d.active else None,
                                    self._readback(c) if d.active else None, d.code))
        lo = max(self.info.dac_code_lo, math.ceil(self.info.dac_pin_min_v * 4095 / vdda))
        hi = min(self.info.dac_code_hi, math.floor(self.info.dac_pin_max_v * 4095 / vdda))
        return P.Status(self._uptime(now_ms), self.network_up, self.flight_state is not None,
                        0xFF if self.flight_state is None else self.flight_state, self.bench_gate(),
                        vdda, lo, hi, 0, self.decoder.frames_ok, self.decoder.frames_bad, dacs)

    def _sample(self, now_ms: int) -> P.Sample:
        self.sample_counter += 1
        t = now_ms / 1000.0
        g = self.rng.gauss
        mcp = []
        for ch, unit, _desc in MCP_LAYOUT:
            if ch == 3:
                mcp.append(P.McpEntry(ch, 0, unit, None, 0, None, None, None))
                continue
            if ch == 0:    # KG1000 bridge: ~12 kg on the stand, noisy.
                kg = 12.0 + 0.4 * math.sin(t / 7.0) + g(0, 0.25)
                pin = 0.0011 + kg * 2.0e-5 + g(0, 2e-6)
                value, cal = pin / 16.0, kg
            elif ch in (1, 9):  # KG50.
                kg = 3.1 + 0.05 * math.sin(t / 3.0) + g(0, 0.03)
                pin = 0.0004 + kg * 1.2e-4
                value, cal = pin / 16.0, kg
            elif ch == 6:   # Chamber pressure, ambient.
                pin = 0.0465 + g(0, 0.0004)
                value = pin * 11.0
                cal = max(0.0, (value - 0.5) / 4.0 * 1000.0)
            elif ch == 7:
                pin = 0.0030 + g(0, 0.0003)
                value = cal = pin * 11.0
            else:           # Loose single-ended inputs.
                pin = 0.30 * ch + 0.02 * math.sin(t + ch) + g(0, 0.001)
                value = cal = pin
            code = int(round(pin / MCP_VREF * (1 << 23)))
            flags = P.MCP_VALID
            if code >= (1 << 23) - 1:
                flags |= P.MCP_OVER_HIGH
            age = int(self.rng.uniform(0, 8)) if ch != 9 else 40 + int(self.rng.uniform(0, 20))
            mcp.append(P.McpEntry(ch, flags, unit, age, code, pin, value, cal))
        out = [self.dac[c].output_v(self.info) for c in range(2)]
        rb = [self._readback(c) for c in range(2)]
        analog = []
        for i in range(8):
            if i == 0:  # A loopback jumper P10 OUT1 -> SAR_IN1 (simulated): connector volts.
                analog.append(rb[0] * self.info.dac_gain if math.isfinite(rb[0]) else abs(g(0, 0.002)))
            else:
                analog.append(0.05 * i + g(0, 0.002))
        isense_v = [0.412 + g(0, 0.003), 0.205 + g(0, 0.003)]
        analog += isense_v + [v / 0.33 for v in isense_v]
        vin = 12.4 + 0.05 * math.sin(t / 11.0) + g(0, 0.01)
        iin = 0.31 + g(0, 0.004)
        analog += [vin / 11.0, iin * 0.5, vin, iin, 1.65 + g(0, 0.001)]
        return P.Sample(self._uptime(now_ms), self.sample_counter, 27.3 + g(0, 0.05),
                        3.298 + g(0, 0.002), mcp, analog, out, rb)


class SimulatorTransport:
    """Transport whose far end is a SimBoard. `clock` returns seconds; `sleep`
    waits (tests pass a fake clock whose sleep advances it)."""

    name = "simulator"

    def __init__(self, board: SimBoard | None = None, clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep) -> None:
        self.board = board or SimBoard()
        self.clock = clock
        self.sleep = sleep
        self.closed = False

    def now_ms(self) -> int:
        return int(self.clock() * 1000)

    def write(self, data: bytes) -> None:
        if self.closed:
            raise OSError("simulator closed")
        self.board.rx(bytes(data), self.now_ms())

    def read(self, timeout: float) -> bytes:
        deadline = self.clock() + max(0.0, timeout)
        while True:
            out = bytearray()
            while True:
                frame = self.board.poll(self.now_ms())
                if not frame:
                    break
                out += frame
            if out or self.clock() >= deadline:
                return bytes(out)
            self.sleep(min(0.002, max(0.0, deadline - self.clock())) or 0.0005)

    def close(self) -> None:
        self.closed = True

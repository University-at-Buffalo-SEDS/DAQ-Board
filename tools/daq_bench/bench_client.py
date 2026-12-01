"""Host side of the bench link: requests, replies, streaming and DAC holds."""
from __future__ import annotations

import dataclasses
import random
import threading
import time
from collections import deque
from dataclasses import dataclass
from typing import Callable

import protocol as P

SESSION_PING_S = 1.5  # Well inside the board's 5 s session timeout.
BUSY_RETRY_S = 0.05


class BenchError(RuntimeError):
    """The board refused or did not answer a request."""


class BenchTimeout(BenchError):
    pass


@dataclass
class Hold:
    channel: int
    volts: float
    lease_ms: int
    interval_s: float
    next_due: float
    sent: int = 0
    last: P.DacResult | None = None
    wave: P.SetWave | None = None  # A SET_WAVE hold; None: a SET_DAC level.


class BenchClient:
    def __init__(self, transport, timeout: float = 0.5, retries: int = 2,
                 clock: Callable[[], float] = time.monotonic, keepalive_thread: bool = True) -> None:
        self.t = transport
        self.timeout = timeout
        self.retries = retries
        self.clock = clock
        self.decoder = P.Decoder()
        self.lock = threading.RLock()
        self._seq = 0
        self._rid = random.SystemRandom().randrange(1, 1 << 30)
        self.info: P.Info | None = None
        self.stream_seq: int | None = None
        self.stream_hz = 0
        self.samples: deque[P.Sample] = deque(maxlen=2000)
        self.last_request = -1e9
        self.failure: Exception | None = None
        self.holds: dict[int, Hold] = {}
        self.events: deque[dict] = deque(maxlen=200)
        self.on_event: Callable[[dict], None] | None = None
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._want_thread = keepalive_thread

    # ---- low level -------------------------------------------------------------------
    def _next_seq(self) -> int:
        while True:
            self._seq = (self._seq + 1) & 0xFF
            if self._seq != self.stream_seq:
                return self._seq

    def next_request_id(self) -> int:
        with self.lock:
            self._rid = self._rid + 1 if self._rid < 0xFFFFFFFF else 1
            return self._rid

    def event(self, kind: str, message: str, **extra) -> dict:
        e = {"time": time.time(), "kind": kind, "message": message, **extra}
        self.events.append(e)
        if self.on_event:
            self.on_event(e)
        return e

    def _fail(self, exc: Exception) -> Exception:
        self.failure = exc
        self.event("error", str(exc))
        return exc

    def _frames(self, timeout: float) -> list[P.Frame]:
        data = self.t.read(timeout)
        frames = self.decoder.feed(data) if data else []
        for f in frames:
            if f.version != P.VERSION:
                raise self._fail(P.VersionMismatch(
                    f"board replied with protocol version {f.version}; this tool speaks {P.VERSION}"))
            if f.type == P.ERROR and len(f.payload) == P.ERROR_BYTES and f.payload[0] == P.ERR_VERSION:
                raise self._fail(P.VersionMismatch(
                    f"board reports a version mismatch (board protocol {f.payload[2]}, tool {P.VERSION})"))
        return frames

    def _route(self, f: P.Frame) -> None:
        """Frames nobody is waiting for: stream samples, stale replies, echoes."""
        if f.type == P.SAMPLE and self.stream_seq is not None and f.seq == self.stream_seq:
            try:
                self.samples.append(P.parse_sample(f.payload))
            except P.ProtocolError as e:
                self.event("error", f"bad SAMPLE: {e}")

    def request(self, type_: int, payload: bytes = b"", expect: int | None = None,
                retries: int | None = None) -> P.Frame:
        """Send one request and return its reply (`expect` type). Retries on
        timeout and on ERROR busy; raises BenchError on other ERROR replies."""
        if self.failure is not None:
            raise BenchError(f"link stopped after: {self.failure}")
        expect = type_ | P.REPLY if expect is None else expect
        attempts = (self.retries if retries is None else retries) + 1
        with self.lock:
            for attempt in range(attempts):
                seq = self._next_seq()
                self.t.write(P.encode_frame(type_, seq, payload))
                self.last_request = self.clock()
                deadline = self.clock() + self.timeout
                while True:
                    left = deadline - self.clock()
                    if left <= 0:
                        break
                    got = None
                    for f in self._frames(min(left, 0.05)):
                        if not f.type & P.REPLY:
                            continue  # Our own request echoed (loopback wiring).
                        if f.seq == seq and f.type in (expect, P.ERROR) and got is None:
                            got = f
                        else:
                            self._route(f)
                    if got is None:
                        continue
                    if got.type == expect:
                        return got
                    err = P.parse_error(got.payload)
                    if err.code == P.ERR_BUSY and attempt + 1 < attempts:
                        time.sleep(BUSY_RETRY_S)
                        break
                    raise BenchError(f"board error for {P.TYPE_NAMES.get(type_, type_)}: {err.name}")
            raise BenchTimeout(f"no {P.TYPE_NAMES.get(expect, expect)} reply after {attempts} attempt(s)")

    # ---- requests ------------------------------------------------------------------------
    def hello(self) -> P.Info:
        info = P.parse_info(self.request(P.HELLO).payload)
        if info.protocol_version != P.VERSION:
            raise self._fail(P.VersionMismatch(
                f"board protocol {info.protocol_version}, tool {P.VERSION}"))
        self.info = info
        if self._want_thread and self._thread is None:
            self._thread = threading.Thread(target=self._keepalive_loop, name="dac-keepalive",
                                            daemon=True)
            self._thread.start()
        return info

    def require_info(self) -> P.Info:
        return self.info if self.info is not None else self.hello()

    def status(self) -> P.Status:
        return P.parse_status(self.request(P.GET_STATUS).payload)

    def read(self) -> P.Sample:
        return P.parse_sample(self.request(P.READ).payload)

    def stream_start(self, rate_hz: int) -> int:
        info = self.require_info()
        if not 1 <= rate_hz <= info.stream_max_hz:
            raise BenchError(f"stream rate must be 1..{info.stream_max_hz} Hz")
        with self.lock:
            f = self.request(P.STREAM, P.build_stream(rate_hz))
            self.stream_seq, self.stream_hz = f.seq, P.parse_stream(f.payload)
            return self.stream_hz

    def stream_stop(self) -> None:
        with self.lock:
            self.stream_seq, self.stream_hz = None, 0
            self.request(P.STREAM, P.build_stream(0))

    def poll_samples(self, timeout: float = 0.1) -> list[P.Sample]:
        """Collect streamed samples for up to `timeout`; pings the session
        (GET_STATUS) so a stream outlives the board's 5 s request timeout."""
        if self.failure is not None:
            raise BenchError(f"link stopped after: {self.failure}")
        with self.lock:
            if self.clock() - self.last_request >= SESSION_PING_S:
                self.status()
            if not self.samples:
                for f in self._frames(timeout):
                    if f.type & P.REPLY:
                        self._route(f)
            out = list(self.samples)
            self.samples.clear()
            return out

    @staticmethod
    def _require_board_outputs(info: P.Info) -> None:
        """Before minor 3 the board numbered the DAC by MCU channel, so
        channel 0 drove PA4 / P10 pin 2 rather than OUT1 (pin 5). Never drive
        such a board: turning an output off is still allowed."""
        if info.minor < P.BOARD_OUTPUT_MINOR:
            raise BenchError(f"this firmware (protocol 2.{info.minor}) numbers the DAC by MCU channel, so "
                             "channel 0 would drive PA4 / P10 pin 2 instead of OUT1 (P10 pin 5), and its "
                             "readbacks may both show one output: update the DAQ firmware before driving the DAC")

    def set_dac(self, channel: int, volts: float, lease_ms: int | None = None) -> P.DacResult:
        """One SET_DAC with enable=1. The level is checked against the board's
        INFO limits first; LimitError means nothing was sent."""
        info = self.require_info()
        self._require_board_outputs(info)
        P.check_dac_level(volts, info)
        lease = self._lease(lease_ms)
        rid = self.next_request_id()
        f = self.request(P.SET_DAC, P.build_set_dac(channel, True, volts, lease, rid))
        r = P.parse_dac_result(f.payload)
        if r.request_id != rid or r.channel != channel:
            raise BenchError("DAC_RESULT does not match the request")
        return r

    def set_wave(self, wave: P.SetWave) -> P.DacResult:
        """One SET_WAVE with enable=1 (protocol minor 1). The waveform must be
        one INFO lists and every level it plays inside INFO's connector
        window (LimitError: nothing was sent). Repeating the identical
        request renews the lease without restarting the waveform."""
        info = self.require_info()
        if info.minor < 1:
            raise BenchError("this firmware does not support SET_WAVE (protocol 2.0): update the DAQ firmware")
        self._require_board_outputs(info)
        if not info.wave_mask >> wave.waveform & 1:
            raise BenchError(f"the board does not accept a {P.WAVEFORMS[wave.waveform] if wave.waveform < len(P.WAVEFORMS) else wave.waveform} "
                             f"waveform over the bench (accepts: {', '.join(info.waveforms) or 'none'})")
        P.check_wave(wave, info)
        rid = self.next_request_id()
        w = dataclasses.replace(wave, enable=True, lease_ms=self._lease(wave.lease_ms), request_id=rid)
        f = self.request(P.SET_WAVE, P.build_set_wave(w), expect=P.DAC_RESULT)
        r = P.parse_dac_result(f.payload)
        if r.request_id != rid or r.channel != wave.channel:
            raise BenchError("DAC_RESULT does not match the request")
        return r

    def hold_wave(self, channel: int, shape: str | int, values: dict,
                  lease_ms: int | None = None) -> P.DacResult:
        """Hold a waveform given as the station's/UI's fields (see
        P.wave_from_values and bench_waveforms.py), with lease keepalive."""
        return self.hold_set_wave(P.wave_from_values(channel, shape, values, lease_ms))

    def hold_set_wave(self, wave: P.SetWave) -> P.DacResult:
        """set_wave() and keep it: the identical request is repeated about
        every lease/3 (the board keeps the waveform's phase) until
        release() or close()."""
        lease = self._lease(wave.lease_ms)
        wave = dataclasses.replace(wave, lease_ms=lease)
        r = self.set_wave(wave)
        ch = wave.channel
        name = P.WAVEFORMS[wave.waveform]
        with self.lock:
            if r.ok:
                self.holds[ch] = Hold(ch, float(wave.offset_v), lease, lease / 3000.0,
                                      self.clock() + lease / 3000.0, 1, r, wave)
                self.event("dac", f"{P.dac_name(ch)} {name} offset {wave.offset_v:.4f} V amplitude "
                           f"{wave.amplitude_v:.4f} V (lease {lease} ms)", channel=ch)
            else:
                self.holds.pop(ch, None)
                self.event("refused", f"{P.dac_name(ch)} {name}: {r.result_name}", channel=ch)
        return r

    def set_kg50(self, input_: int | str) -> P.Kg50Result:
        """Select the KG50 input (0/"p8": AMP2 on CH1, 1/"p6": the P6
        differential on CH9), protocol minor 2. Allowed only while the
        network is down (as the bench DAC); the board applies and persists it
        exactly like the station's selection, and the station re-asserts its
        own as soon as it is connected."""
        info = self.require_info()
        if info.minor < 2:
            raise BenchError("this firmware cannot switch the KG50 input from the bench (protocol "
                             f"2.{info.minor}): update the DAQ firmware")
        value = P.KG50_INPUT_ARGS.get(str(input_).lower(), input_) if isinstance(input_, str) else input_
        if value not in (0, 1):
            raise BenchError(f"KG50 input must be p8 (CH1) or p6 (CH9), not {input_!r}")
        r = P.parse_kg50_result(self.request(P.SET_KG50, P.build_set_kg50(value), expect=P.KG50_RESULT).payload)
        self.event("kg50" if r.ok else "refused",
                   f"KG50 input {P.kg50_input_name(value)}: {r.result_name}"
                   + (" (saved)" if r.ok and r.durable else ""))
        return r

    def off(self, channel: int) -> P.DacResult:
        self.holds.pop(channel, None)
        self.require_info()
        rid = self.next_request_id()
        f = self.request(P.SET_DAC, P.build_set_dac(channel, False, 0.0, 0, rid))
        return P.parse_dac_result(f.payload)

    def _lease(self, lease_ms: int | None) -> int:
        info = self.require_info()
        lease = info.lease_default_ms if not lease_ms else int(lease_ms)
        return max(info.lease_min_ms, min(info.lease_max_ms, lease))

    # ---- holds (lease keepalive) ------------------------------------------------------------
    def hold(self, channel: int, volts: float, lease_ms: int | None = None) -> P.DacResult:
        """Set a level and keep it: the identical SET_DAC is repeated with a
        fresh request id about every lease/3 until release() or close()."""
        lease = self._lease(lease_ms)
        r = self.set_dac(channel, volts, lease)
        with self.lock:
            if r.ok:
                self.holds[channel] = Hold(channel, float(volts), lease, lease / 3000.0,
                                           self.clock() + lease / 3000.0, 1, r)
                self.event("dac", f"{P.dac_name(channel)} set to {volts:.4f} V (lease {lease} ms)",
                           channel=channel)
            else:
                self.holds.pop(channel, None)
                self.event("refused", f"{P.dac_name(channel)} {volts:.4f} V: {r.result_name}",
                           channel=channel)
        return r

    def release(self, channel: int) -> P.DacResult:
        r = self.off(channel)
        self.event("dac", f"{P.dac_name(channel)} off ({r.result_name})", channel=channel)
        return r

    def keepalive_tick(self) -> int:
        """Refresh every hold that is due; returns how many were sent."""
        sent = 0
        now = self.clock()
        for ch, h in list(self.holds.items()):
            if now < h.next_due:
                continue
            try:
                r = self.set_wave(h.wave) if h.wave is not None else self.set_dac(ch, h.volts, h.lease_ms)
            except P.VersionMismatch:
                self.holds.clear()
                raise
            except (BenchError, OSError) as e:
                self.event("error", f"{P.dac_name(ch)} keepalive failed: {e}", channel=ch)
                h.next_due = now + min(h.interval_s, 0.25)
                continue
            sent += 1
            h.sent += 1
            h.last = r
            h.next_due = now + h.interval_s
            if not r.ok:
                self.holds.pop(ch, None)
                self.event("refused", f"{P.dac_name(ch)} hold dropped: {r.result_name}", channel=ch)
        return sent

    def _keepalive_loop(self) -> None:
        while not self._stop.wait(0.05):
            if not self.holds or self.failure is not None:
                continue
            try:
                self.keepalive_tick()
            except Exception as e:  # noqa: BLE001 - keep the thread alive; reported as an event
                self.event("error", f"keepalive: {e}")

    def close(self, off: bool = True) -> None:
        """Stop the keepalive, stop a stream and turn off every output this
        client held (the board's lease would do it anyway)."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=2)
        if off and self.failure is None and self.info is not None:
            for ch in list(self.holds):
                try:
                    self.off(ch)
                except (BenchError, OSError):
                    pass
            if self.stream_seq is not None:
                try:
                    self.stream_stop()
                except (BenchError, OSError):
                    pass
        self.holds.clear()

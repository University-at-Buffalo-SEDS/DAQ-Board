"""DAQ ST-Link bench link codec, protocol version 2 (stdlib only).

Version 2: every DAC level (SET_DAC, DAC_RESULT, STATUS setpoint) is in P10
CONNECTOR volts, and INFO reports the board's output gain (connector volts
per DAC-pin volt) with the connector and derived pin windows.

docs/stlink-bench.md is the normative text; Core/Src/daq_bench_proto.c is the
firmware side. Everything here is pure: no I/O, no clocks.
"""
from __future__ import annotations

import math
import struct
import zlib
from dataclasses import dataclass, field, asdict
from typing import Any

VERSION = 2
SYNC = b"\xA5\x5A"
HEADER_BYTES = 7
CRC_BYTES = 4
PAYLOAD_MAX = 320
FRAME_MAX = HEADER_BYTES + PAYLOAD_MAX + CRC_BYTES

# Requests (host -> board) and replies (request | 0x80).
HELLO = 0x01
GET_STATUS = 0x02
READ = 0x03
STREAM = 0x04
SET_DAC = 0x05
REPLY = 0x80
INFO = 0x81
STATUS = 0x82
SAMPLE = 0x83
STREAM_ACK = 0x84
DAC_RESULT = 0x85
ERROR = 0xFF

TYPE_NAMES = {
    HELLO: "HELLO", GET_STATUS: "GET_STATUS", READ: "READ", STREAM: "STREAM", SET_DAC: "SET_DAC",
    INFO: "INFO", STATUS: "STATUS", SAMPLE: "SAMPLE", STREAM_ACK: "STREAM_ACK",
    DAC_RESULT: "DAC_RESULT", ERROR: "ERROR",
}

# ERROR codes.
ERR_VERSION = 1
ERR_UNKNOWN_TYPE = 2
ERR_BAD_LENGTH = 3
ERR_BAD_VALUE = 4
ERR_BUSY = 5
ERROR_NAMES = {
    ERR_VERSION: "version mismatch",
    ERR_UNKNOWN_TYPE: "unknown type",
    ERR_BAD_LENGTH: "bad length",
    ERR_BAD_VALUE: "bad value",
    ERR_BUSY: "busy (a SET_DAC is still being applied)",
}

# DAC_RESULT result byte (daq_dac_result_t plus the bench's own two).
RESULT_OK = 0
RESULT_REFUSED_STATE = 1
RESULT_REFUSED_UNKNOWN_STATE = 2
RESULT_BAD_REQUEST = 3
RESULT_HARDWARE_ERROR = 4
RESULT_NOT_READY = 5
RESULT_TABLE_MISMATCH = 6
RESULT_OUT_OF_RANGE = 7
RESULT_REFUSED_NETWORK = 8
RESULT_DAC_UNAVAILABLE = 0xF0
RESULT_DAC_TIMEOUT = 0xF1
RESULT_NAMES = {
    0: "ok",
    1: "refused: flight state",
    2: "refused: unknown flight state",
    3: "bad request",
    4: "hardware error",
    5: "not ready",
    6: "table mismatch",
    7: "out of range",
    8: "refused: network up / station owns channel",
    0xF0: "DAC control not built",
    0xF1: "DAC service timeout",
}

OFF_REASONS = {
    0: "none",
    1: "commanded",
    2: "flight state",
    3: "abort",
    4: "lease expired",
    5: "hardware",
    6: "network",
}
OWNER_NAMES = {0: "network", 1: "bench"}
UNIT_NAMES = {0: "V", 1: "kg", 2: "psi"}

MCP_VALID = 0x01
MCP_OVER_HIGH = 0x02
MCP_OVER_LOW = 0x04
AGE_UNKNOWN = 0xFFFF

MCP_CHANNELS = 9
ANALOG_VALUES = 17
DAC_CHANNELS = 2
ANALOG_NAMES = (
    "SAR_IN1", "SAR_IN2", "SAR_IN3", "SAR_IN4", "SAR_IN5", "SAR_IN6", "SAR_IN7", "SAR_IN8",
    "ISENSE1_V", "ISENSE2_V", "ISENSE1_A", "ISENSE2_A",
    "VMON_PIN_V", "IMON_PIN_V", "VIN_V", "IIN_A", "ADC1_AUX_V",
)
ANALOG_UNITS = ("V",) * 10 + ("A", "A") + ("V", "V", "V", "A", "V")

INFO_BYTES = 44
STATUS_BYTES = 32 + 2 * 24
SAMPLE_BYTES = 16 + 1 + MCP_CHANNELS * 22 + 1 + 4 * ANALOG_VALUES + 1 + 16
SET_DAC_BYTES = 12
DAC_RESULT_BYTES = 20
STREAM_BYTES = 2
ERROR_BYTES = 3

STREAM_MAX_HZ = 20
SESSION_TIMEOUT_MS = 5000
DAC_REPLY_TIMEOUT_MS = 500
LIMIT_TOLERANCE_V = 1e-6


class ProtocolError(ValueError):
    """A malformed payload, or a reply the host cannot accept."""


class VersionMismatch(ProtocolError):
    """The board speaks another protocol version: refuse to continue."""


class LimitError(ValueError):
    """A DAC level outside the board's limits (or not finite)."""


def crc32(data: bytes) -> int:
    return zlib.crc32(data) & 0xFFFFFFFF


def f32(value: float) -> float:
    """`value` rounded to IEEE binary32, as the board stores it."""
    return struct.unpack("<f", struct.pack("<f", value))[0]


@dataclass
class Frame:
    version: int
    type: int
    seq: int
    payload: bytes = b""


def encode_frame(type: int, seq: int, payload: bytes = b"", version: int = VERSION) -> bytes:
    payload = bytes(payload)
    if len(payload) > PAYLOAD_MAX:
        raise ProtocolError(f"payload of {len(payload)} bytes exceeds {PAYLOAD_MAX}")
    for name, v in (("type", type), ("seq", seq), ("version", version)):
        if not 0 <= int(v) <= 0xFF:
            raise ProtocolError(f"{name} {v} does not fit a byte")
    body = struct.pack("<BBBH", version, type, seq, len(payload)) + payload
    return SYNC + body + struct.pack("<I", crc32(body))


class Decoder:
    """Stream decoder with the firmware's resynchronisation: a length above
    PAYLOAD_MAX or a CRC mismatch drops one byte and rescans, so noise or a
    partial frame costs only its own bytes. Frames of any version are
    returned; the caller checks `version`."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.frames_ok = 0
        self.frames_bad = 0

    def reset(self) -> None:
        self._buf.clear()

    @property
    def pending(self) -> int:
        return len(self._buf)

    def feed(self, data: bytes) -> list[Frame]:
        self._buf += data
        frames: list[Frame] = []
        buf = self._buf
        while True:
            start = buf.find(SYNC)
            if start < 0:
                # Keep a trailing 0xA5: it may be the first half of a sync pair.
                keep = 1 if buf[-1:] == SYNC[:1] else 0
                del buf[: len(buf) - keep]
                break
            if start:
                del buf[:start]
            if len(buf) < HEADER_BYTES:
                break
            length = buf[5] | (buf[6] << 8)
            if length > PAYLOAD_MAX:
                self.frames_bad += 1
                del buf[:1]
                continue
            need = HEADER_BYTES + length + CRC_BYTES
            if len(buf) < need:
                break
            (crc,) = struct.unpack_from("<I", buf, HEADER_BYTES + length)
            if crc != crc32(bytes(buf[2:HEADER_BYTES + length])):
                self.frames_bad += 1
                del buf[:1]
                continue
            self.frames_ok += 1
            frames.append(Frame(buf[2], buf[3], buf[4], bytes(buf[HEADER_BYTES:HEADER_BYTES + length])))
            del buf[:need]
        return frames


def _need(payload: bytes, size: int, what: str) -> bytes:
    payload = bytes(payload)
    if len(payload) != size:
        raise ProtocolError(f"{what} payload is {len(payload)} bytes, expected {size}")
    return payload


def _finite_or_none(v: float) -> float | None:
    return v if math.isfinite(v) else None


# ---- requests -----------------------------------------------------------------

def build_stream(rate_hz: int) -> bytes:
    rate_hz = int(rate_hz)
    if not 0 <= rate_hz <= STREAM_MAX_HZ:
        raise ProtocolError(f"stream rate {rate_hz} Hz outside 0..{STREAM_MAX_HZ}")
    return struct.pack("<H", rate_hz)


def parse_stream(payload: bytes) -> int:
    """STREAM request or STREAM_ACK payload: the rate in Hz."""
    return struct.unpack("<H", _need(payload, STREAM_BYTES, "STREAM"))[0]


def build_set_dac(channel: int, enable: bool, volts: float, lease_ms: int, request_id: int) -> bytes:
    """`volts` is the level at the P10 connector (the board divides by its gain)."""
    if channel not in (0, 1):
        raise ProtocolError(f"DAC channel {channel} is not 0 or 1")
    if not 0 <= int(lease_ms) <= 0xFFFF:
        raise ProtocolError(f"lease {lease_ms} ms does not fit u16")
    if not 0 < int(request_id) <= 0xFFFFFFFF:
        raise ProtocolError("request id must be a nonzero u32")
    volts = float(volts)
    if enable and not math.isfinite(volts):
        raise ProtocolError("DAC level must be finite")
    return struct.pack("<BBHfI", channel, 1 if enable else 0, int(lease_ms), volts, int(request_id))


@dataclass
class SetDac:
    channel: int
    enable: bool
    lease_ms: int
    volts: float
    request_id: int


def parse_set_dac(payload: bytes) -> SetDac:
    channel, enable, lease, volts, rid = struct.unpack("<BBHfI", _need(payload, SET_DAC_BYTES, "SET_DAC"))
    return SetDac(channel, bool(enable), lease, volts, rid)


# ---- INFO -----------------------------------------------------------------------

@dataclass
class Info:
    protocol_version: int
    board_kind: int
    dac_channels: int
    mcp_channels: int
    dac_min_v: float          # P10 connector volts.
    dac_max_v: float          # P10 connector volts.
    dac_vref_nominal_v: float
    dac_code_lo: int
    dac_code_hi: int
    lease_min_ms: int
    lease_max_ms: int
    lease_default_ms: int
    stream_max_hz: int
    dac_control: bool
    analog_values: int
    payload_max: int
    dac_gain: float           # Connector volts per DAC-pin volt.
    dac_pin_min_v: float      # dac_min_v / dac_gain.
    dac_pin_max_v: float      # dac_max_v / dac_gain.

    def to_dict(self) -> dict:
        return asdict(self)


_INFO = struct.Struct("<BBBBfffHHHHHHBBHfff")


def encode_info(info: Info) -> bytes:
    return _INFO.pack(info.protocol_version, info.board_kind, info.dac_channels, info.mcp_channels,
                      info.dac_min_v, info.dac_max_v, info.dac_vref_nominal_v, info.dac_code_lo,
                      info.dac_code_hi, info.lease_min_ms, info.lease_max_ms, info.lease_default_ms,
                      info.stream_max_hz, 1 if info.dac_control else 0, info.analog_values,
                      info.payload_max, info.dac_gain, info.dac_pin_min_v, info.dac_pin_max_v)


def parse_info(payload: bytes) -> Info:
    v = _INFO.unpack(_need(payload, INFO_BYTES, "INFO"))
    return Info(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12],
                bool(v[13] & 1), v[14], v[15], v[16], v[17], v[18])


def default_info(dac_control: bool = True) -> Info:
    """The firmware's constants (used by the simulator only; a connected host
    always takes the limits from the board's INFO)."""
    return Info(VERSION, 1, DAC_CHANNELS, MCP_CHANNELS, f32(0.10), f32(2.00), f32(3.3), 63, 1240,
                1000, 10000, 3000, STREAM_MAX_HZ, dac_control, ANALOG_VALUES, PAYLOAD_MAX,
                2.0, f32(0.05), f32(1.00))


# ---- STATUS ---------------------------------------------------------------------

@dataclass
class DacStatus:
    active: bool
    owner: int
    off_reason: int
    bench_result: int
    bench_request_id: int
    setpoint_v: float | None
    output_v: float | None
    readback_v: float | None
    code: int

    @property
    def owner_name(self) -> str:
        return OWNER_NAMES.get(self.owner, f"owner {self.owner}")

    @property
    def off_reason_name(self) -> str:
        return OFF_REASONS.get(self.off_reason, f"reason {self.off_reason}")


@dataclass
class Status:
    uptime_ms: int
    network_up: bool
    flight_state_known: bool
    flight_state: int
    bench_gate: int
    vdda_v: float | None
    guard_lo: int
    guard_hi: int
    guard_clamps: int
    frames_ok: int
    frames_bad: int
    dac: list[DacStatus] = field(default_factory=list)

    @property
    def bench_gate_name(self) -> str:
        return result_name(self.bench_gate)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["bench_gate_name"] = self.bench_gate_name
        for c, ch in zip(d["dac"], self.dac):
            c["owner_name"] = ch.owner_name
            c["off_reason_name"] = ch.off_reason_name
        return d


_STATUS_HEAD = struct.Struct("<IBBBBfHHIIII")
_STATUS_DAC = struct.Struct("<BBBBIfffHH")


def _f(v: float | None) -> float:
    return math.nan if v is None else v


def encode_status(s: Status) -> bytes:
    out = bytearray(_STATUS_HEAD.pack(s.uptime_ms, int(s.network_up), int(s.flight_state_known),
                                      s.flight_state, s.bench_gate, _f(s.vdda_v), s.guard_lo,
                                      s.guard_hi, s.guard_clamps, s.frames_ok, s.frames_bad, 0))
    for c in range(DAC_CHANNELS):
        d = s.dac[c]
        out += _STATUS_DAC.pack(int(d.active), d.owner, d.off_reason, d.bench_result,
                                d.bench_request_id, _f(d.setpoint_v), _f(d.output_v),
                                _f(d.readback_v), d.code, 0)
    return bytes(out)


def parse_status(payload: bytes) -> Status:
    p = _need(payload, STATUS_BYTES, "STATUS")
    h = _STATUS_HEAD.unpack_from(p, 0)
    dacs = []
    for c in range(DAC_CHANNELS):
        d = _STATUS_DAC.unpack_from(p, 32 + 24 * c)
        dacs.append(DacStatus(bool(d[0]), d[1], d[2], d[3], d[4], _finite_or_none(d[5]),
                              _finite_or_none(d[6]), _finite_or_none(d[7]), d[8]))
    return Status(h[0], bool(h[1]), bool(h[2]), h[3], h[4], _finite_or_none(h[5]), h[6], h[7], h[8],
                  h[9], h[10], dacs)


# ---- SAMPLE ---------------------------------------------------------------------

@dataclass
class McpEntry:
    channel: int
    flags: int
    unit: int
    age_ms: int | None  # None: older than 65534 ms or never converted.
    code: int
    pin_v: float | None
    value: float | None
    calibrated: float | None

    @property
    def valid(self) -> bool:
        return bool(self.flags & MCP_VALID)

    @property
    def over_high(self) -> bool:
        return bool(self.flags & MCP_OVER_HIGH)

    @property
    def over_low(self) -> bool:
        return bool(self.flags & MCP_OVER_LOW)

    @property
    def unit_name(self) -> str:
        return UNIT_NAMES.get(self.unit, f"unit {self.unit}")

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(valid=self.valid, over_high=self.over_high, over_low=self.over_low,
                 unit_name=self.unit_name)
        return d


@dataclass
class Sample:
    uptime_ms: int
    counter: int
    mcp_temp_c: float | None
    vdda_v: float | None
    mcp: list[McpEntry]
    analog: list[float | None]
    dac_output_v: list[float | None]
    dac_readback_v: list[float | None]

    @property
    def analog_named(self) -> dict[str, float | None]:
        return dict(zip(ANALOG_NAMES, self.analog))

    def to_dict(self) -> dict:
        return {
            "uptime_ms": self.uptime_ms, "counter": self.counter, "mcp_temp_c": self.mcp_temp_c,
            "vdda_v": self.vdda_v, "mcp": [m.to_dict() for m in self.mcp],
            "analog": [{"name": n, "unit": u, "value": v}
                       for n, u, v in zip(ANALOG_NAMES, ANALOG_UNITS, self.analog)],
            "dac_output_v": list(self.dac_output_v), "dac_readback_v": list(self.dac_readback_v),
        }


_MCP = struct.Struct("<BBBBHiff f".replace(" ", ""))


def encode_sample(s: Sample) -> bytes:
    if len(s.mcp) != MCP_CHANNELS or len(s.analog) != ANALOG_VALUES:
        raise ProtocolError("SAMPLE needs 9 MCP entries and 17 analog values")
    out = bytearray(struct.pack("<IIff", s.uptime_ms, s.counter, _f(s.mcp_temp_c), _f(s.vdda_v)))
    out.append(MCP_CHANNELS)
    for m in s.mcp:
        out += _MCP.pack(m.channel, m.flags, m.unit, 0, AGE_UNKNOWN if m.age_ms is None else m.age_ms,
                         m.code, _f(m.pin_v), _f(m.value), _f(m.calibrated))
    out.append(ANALOG_VALUES)
    out += struct.pack("<17f", *(_f(v) for v in s.analog))
    out.append(DAC_CHANNELS)
    for c in range(DAC_CHANNELS):
        out += struct.pack("<ff", _f(s.dac_output_v[c]), _f(s.dac_readback_v[c]))
    return bytes(out)


def parse_sample(payload: bytes) -> Sample:
    p = _need(payload, SAMPLE_BYTES, "SAMPLE")
    uptime, counter, temp, vdda = struct.unpack_from("<IIff", p, 0)
    if p[16] != MCP_CHANNELS or p[215] != ANALOG_VALUES or p[284] != DAC_CHANNELS:
        raise ProtocolError(f"SAMPLE counts {p[16]}/{p[215]}/{p[284]}, expected 9/17/2")
    mcp = []
    for i in range(MCP_CHANNELS):
        ch, flags, unit, _r, age, code, pin, value, cal = _MCP.unpack_from(p, 17 + 22 * i)
        mcp.append(McpEntry(ch, flags, unit, None if age == AGE_UNKNOWN else age, code,
                            _finite_or_none(pin), _finite_or_none(value), _finite_or_none(cal)))
    analog = [_finite_or_none(v) for v in struct.unpack_from("<17f", p, 216)]
    dac = struct.unpack_from("<4f", p, 285)
    return Sample(uptime, counter, _finite_or_none(temp), _finite_or_none(vdda), mcp, analog,
                  [_finite_or_none(dac[0]), _finite_or_none(dac[2])],
                  [_finite_or_none(dac[1]), _finite_or_none(dac[3])])


# ---- DAC_RESULT / ERROR -----------------------------------------------------------

@dataclass
class DacResult:
    channel: int
    result: int
    enable: bool
    requested_v: float | None
    applied_v: float | None
    request_id: int
    code: int

    @property
    def ok(self) -> bool:
        return self.result == RESULT_OK

    @property
    def result_name(self) -> str:
        return result_name(self.result)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["result_name"] = self.result_name
        return d


_DAC_RESULT = struct.Struct("<BBBBffIHH")


def encode_dac_result(r: DacResult) -> bytes:
    return _DAC_RESULT.pack(r.channel, r.result, int(r.enable), 0, _f(r.requested_v),
                            _f(r.applied_v), r.request_id, r.code, 0)


def parse_dac_result(payload: bytes) -> DacResult:
    v = _DAC_RESULT.unpack(_need(payload, DAC_RESULT_BYTES, "DAC_RESULT"))
    return DacResult(v[0], v[1], bool(v[2]), _finite_or_none(v[4]), _finite_or_none(v[5]), v[6], v[7])


@dataclass
class ErrorReply:
    code: int
    request_type: int
    board_version: int

    @property
    def name(self) -> str:
        return ERROR_NAMES.get(self.code, f"error {self.code}")


def encode_error(code: int, request_type: int, board_version: int = VERSION) -> bytes:
    return bytes((code, request_type, board_version))


def parse_error(payload: bytes) -> ErrorReply:
    p = _need(payload, ERROR_BYTES, "ERROR")
    return ErrorReply(p[0], p[1], p[2])


def result_name(code: int) -> str:
    return RESULT_NAMES.get(code, f"result {code:#x}")


# ---- limits -----------------------------------------------------------------------

def _limit(limits: Any, name: str) -> float:
    v = limits[name] if isinstance(limits, dict) else getattr(limits, name)
    return float(v)


def check_dac_level(volts: float, limits: Any) -> None:
    """Raise LimitError unless `volts` (P10 connector volts) is a finite DC
    level the board accepts: within the connector window [dac_min_v,
    dac_max_v] of `limits` (an Info or a dict from INFO)
    with the firmware's 1e-6 V tolerance, compared after rounding to binary32
    as the level travels in SET_DAC."""
    if isinstance(volts, bool) or not isinstance(volts, (int, float)):
        raise LimitError(f"DAC level {volts!r} is not a number")
    try:
        v = float(volts)
    except OverflowError:
        v = math.inf
    lo, hi = _limit(limits, "dac_min_v"), _limit(limits, "dac_max_v")
    if not math.isfinite(v):
        raise LimitError(f"DAC level {v} is not finite")
    try:
        wire = f32(v)
    except OverflowError:
        wire = math.inf
    if not (lo - LIMIT_TOLERANCE_V <= wire <= hi + LIMIT_TOLERANCE_V):
        raise LimitError(f"DAC level {v:g} V is outside the board's limit {lo:.2f}..{hi:.2f} V "
                         "at the P10 connector")

"""DAQ ST-Link bench link codec, protocol version 2.1 (stdlib only).

Version 2: every DAC level (SET_DAC, DAC_RESULT, STATUS setpoint) is in P10
CONNECTOR volts, and INFO reports the board's output gain (connector volts
per DAC-pin volt) with the connector and derived pin windows.

Minor 1 (same frame version 2; payloads grow, a 2.0 board's shorter
payloads still parse with the new fields None/0): INFO + the waveforms and
limits SET_WAVE accepts; STATUS + acquisition health (why a part is not
running) and each DAC channel's applied waveform; SAMPLE + a reason for every
invalid MCP3564R entry and the commanded DAC levels; SET_WAVE (0x06).

Minor 3 (no layout change): DAC channel c is the BOARD output OUTc+1, as
on every other interface (Core/Inc/daq_dac_map.h): 0 = OUT1 = P10 pin 5
(PA5), 1 = OUT2 = P10 pin 2 (PA4). Before minor 3, c was MCU channel DAC1
OUTc+1, so 0 drove PA4 / P10 pin 2; the client refuses to drive the DAC of
such a board (BOARD_OUTPUT_MINOR).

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
MINOR = 3
# First minor whose DAC channel index is the board output (see above).
BOARD_OUTPUT_MINOR = 3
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
SET_WAVE = 0x06  # Minor 1; answered with DAC_RESULT.
SET_KG50 = 0x07  # Minor 2; answered with KG50_RESULT.
REPLY = 0x80
INFO = 0x81
STATUS = 0x82
SAMPLE = 0x83
STREAM_ACK = 0x84
DAC_RESULT = 0x85
KG50_RESULT = 0x87
ERROR = 0xFF

TYPE_NAMES = {
    HELLO: "HELLO", GET_STATUS: "GET_STATUS", READ: "READ", STREAM: "STREAM", SET_DAC: "SET_DAC",
    SET_WAVE: "SET_WAVE", SET_KG50: "SET_KG50", KG50_RESULT: "KG50_RESULT",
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


@dataclass(frozen=True)
class DacOutput:
    """A board DAC output: its name, P10 pin and the MCU pin behind it."""
    name: str
    p10_pin: int
    mcu_pin: str


# Index c = wire channel c (minor >= 3). Mirrors Core/Inc/daq_dac_map.h,
# which owns the mapping (tests/test_daq_bench_tool.py keeps them equal).
DAC_OUTPUTS = (DacOutput("OUT1", 5, "PA5"), DacOutput("OUT2", 2, "PA4"))


def dac_name(c: int) -> str:
    return DAC_OUTPUTS[c].name


def dac_label(c: int) -> str:
    """For example 'OUT1 (P10 pin 5, PA5)'."""
    o = DAC_OUTPUTS[c]
    return f"{o.name} (P10 pin {o.p10_pin}, {o.mcu_pin})"
ANALOG_NAMES = (
    "SAR_IN1", "SAR_IN2", "SAR_IN3", "SAR_IN4", "SAR_IN5", "SAR_IN6", "SAR_IN7", "SAR_IN8",
    "ISENSE1_V", "ISENSE2_V", "ISENSE1_A", "ISENSE2_A",
    "VMON_PIN_V", "IMON_PIN_V", "VIN_V", "IIN_A", "ADC1_AUX_V",
)
ANALOG_UNITS = ("V",) * 10 + ("A", "A") + ("V", "V", "V", "A", "V")

# Version 2.0 payload lengths, then the minor-1 lengths (a later minor may
# append more: parsers accept the 2.0 length or anything from the 2.1 one).
INFO_BASE_BYTES = 44
STATUS_BASE_BYTES = 32 + 2 * 24
SAMPLE_BASE_BYTES = 16 + 1 + MCP_CHANNELS * 22 + 1 + 4 * ANALOG_VALUES + 1 + 16
INFO_BYTES = INFO_BASE_BYTES + 44
STATUS_ACQ_BYTES = 64
STATUS_WAVE_BYTES = 40
STATUS_MINOR1_BYTES = STATUS_BASE_BYTES + STATUS_ACQ_BYTES + 2 * STATUS_WAVE_BYTES
STATUS_MINOR2_BYTES = 16
STATUS_BYTES = STATUS_MINOR1_BYTES + STATUS_MINOR2_BYTES
SET_KG50_BYTES = 4
KG50_RESULT_BYTES = 4
SAMPLE_BYTES = SAMPLE_BASE_BYTES + 12
SET_DAC_BYTES = 12
SET_WAVE_BYTES = 40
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


def _need_ext(payload: bytes, base: int, full: int, what: str) -> bytes:
    """A 2.0 payload (`base` bytes) or a minor-1 or later one (>= `full`)."""
    payload = bytes(payload)
    if len(payload) != base and len(payload) < full:
        raise ProtocolError(f"{what} payload is {len(payload)} bytes, expected {base} or at least {full}")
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


# ---- SET_WAVE (minor 1) -----------------------------------------------------------

# daq_dac_waveform_t; ARBITRARY (8) needs a station table upload and is never
# accepted over the bench.
WAVEFORMS = ("dc", "square", "sine", "triangle", "staircase", "sawtooth", "chirp", "noise", "arbitrary")
WAVE_DC, WAVE_SQUARE, WAVE_SINE, WAVE_TRIANGLE, WAVE_STAIRCASE, WAVE_SAWTOOTH, WAVE_CHIRP, WAVE_NOISE = range(8)
FLAG_RAMP_DOWN = 0x01  # Sawtooth falls.
FLAG_LOG_SWEEP = 0x02  # Chirp sweeps logarithmically.
CLAMP_NAMES = {0x01: "offset", 0x02: "amplitude", 0x04: "frequency", 0x08: "steps", 0x10: "dwell",
               0x20: "lease", 0x40: "duty", 0x80: "sweep"}
_SET_WAVE = struct.Struct("<BBBBHHHHffffIII")


@dataclass
class SetWave:
    """One SET_WAVE, with the station's parameters: levels in P10 connector
    volts (amplitude is the peak), phase and duty as x65536 fractions."""
    channel: int
    enable: bool
    waveform: int
    amplitude_v: float = 0.0
    offset_v: float = 0.0
    frequency_hz: float = 0.0       # Periodic/chirp start; noise: sample rate.
    frequency_stop_hz: float = 0.0  # Chirp.
    steps: int = 0                  # Staircase.
    dwell_ms: int = 0               # Staircase.
    sweep_ms: int = 0               # Chirp.
    phase_q16: int = 0              # Periodic and chirp start phase.
    duty_q16: int = 0               # Square.
    flags: int = 0                  # FLAG_RAMP_DOWN (sawtooth) / FLAG_LOG_SWEEP (chirp).
    lease_ms: int = 0               # 0 = board default.
    request_id: int = 0


def waveform_number(name: str | int) -> int:
    if isinstance(name, int):
        return name
    try:
        return WAVEFORMS.index(str(name).lower())
    except ValueError:
        raise ProtocolError(f"unknown waveform {name!r}; one of {', '.join(WAVEFORMS[:8])}") from None


def phase_q16(degrees: float) -> int:
    """Start phase in degrees -> turns x65536, as the station rounds it."""
    return int(round((float(degrees) % 360.0) / 360.0 * 65536.0)) % 65536


def duty_q16(percent: float) -> int:
    return int(round(float(percent) / 100.0 * 65536.0))


def build_set_wave(w: SetWave) -> bytes:
    if w.channel not in (0, 1):
        raise ProtocolError(f"DAC channel {w.channel} is not 0 or 1")
    if not 0 < int(w.request_id) <= 0xFFFFFFFF:
        raise ProtocolError("request id must be a nonzero u32")
    if w.enable and not 0 <= w.waveform < WAVEFORMS.index("arbitrary"):
        raise ProtocolError("SET_WAVE takes a built-in waveform (dc..noise); arbitrary tables are the station's")
    values = (w.amplitude_v, w.offset_v, w.frequency_hz, w.frequency_stop_hz)
    if w.enable and not all(math.isfinite(float(v)) for v in values):
        raise ProtocolError("waveform levels and frequencies must be finite")
    for name, v, top in (("lease_ms", w.lease_ms, 0xFFFF), ("steps", w.steps, 0xFFFF),
                         ("phase_q16", w.phase_q16, 0xFFFF), ("duty_q16", w.duty_q16, 0xFFFF),
                         ("dwell_ms", w.dwell_ms, 0xFFFFFFFF), ("sweep_ms", w.sweep_ms, 0xFFFFFFFF)):
        if not 0 <= int(v) <= top:
            raise ProtocolError(f"{name} {v} out of range")
    return _SET_WAVE.pack(w.channel, 1 if w.enable else 0, w.waveform if w.enable else 0, w.flags,
                          int(w.lease_ms), int(w.steps), int(w.phase_q16), int(w.duty_q16),
                          float(w.amplitude_v), float(w.offset_v), float(w.frequency_hz),
                          float(w.frequency_stop_hz), int(w.dwell_ms), int(w.sweep_ms), int(w.request_id))


def parse_set_wave(payload: bytes) -> SetWave:
    v = _SET_WAVE.unpack(_need(payload, SET_WAVE_BYTES, "SET_WAVE"))
    return SetWave(channel=v[0], enable=bool(v[1]), waveform=v[2], flags=v[3], lease_ms=v[4], steps=v[5],
                   phase_q16=v[6], duty_q16=v[7], amplitude_v=v[8], offset_v=v[9], frequency_hz=v[10],
                   frequency_stop_hz=v[11], dwell_ms=v[12], sweep_ms=v[13], request_id=v[14])


def wave_from_values(channel: int, shape: str | int, values: dict, lease_ms: int | None = None) -> SetWave:
    """A SET_WAVE from the station's/UI's field names (bench_waveforms.py):
    offset_v, amplitude_v (peak), frequency_hz, steps, dwell_ms, phase_deg,
    duty_pct, ramp_down, stop_hz, sweep_s, log_sweep. Fields a shape does not
    use are left zero, as the station sends them."""
    w = waveform_number(shape)
    periodic = w in (WAVE_SQUARE, WAVE_SINE, WAVE_TRIANGLE, WAVE_SAWTOOTH)
    get = lambda key, default: values.get(key, default)  # noqa: E731
    return SetWave(
        channel=channel, enable=True, waveform=w,
        amplitude_v=float(get("amplitude_v", 0.0)) if w != WAVE_DC else 0.0,
        offset_v=float(get("offset_v", 0.0)),
        frequency_hz=float(get("frequency_hz", 1.0)) if w not in (WAVE_DC, WAVE_STAIRCASE) else 0.0,
        frequency_stop_hz=float(get("stop_hz", get("frequency_stop_hz", 0.0))) if w == WAVE_CHIRP else 0.0,
        steps=int(get("steps", 8)) if w == WAVE_STAIRCASE else 0,
        dwell_ms=int(get("dwell_ms", 1000)) if w == WAVE_STAIRCASE else 0,
        sweep_ms=int(round(float(get("sweep_s", 10.0)) * 1000)) if w == WAVE_CHIRP else 0,
        phase_q16=phase_q16(float(get("phase_deg", 0.0))) if periodic or w == WAVE_CHIRP else 0,
        duty_q16=duty_q16(float(get("duty_pct", 50.0))) if w == WAVE_SQUARE else 0,
        flags=(FLAG_RAMP_DOWN if w == WAVE_SAWTOOTH and get("ramp_down", False) else 0) |
              (FLAG_LOG_SWEEP if w == WAVE_CHIRP and get("log_sweep", False) else 0),
        lease_ms=int(lease_ms or 0))


def check_wave(w: SetWave, limits: Any) -> None:
    """Raise LimitError unless every level the wave plays (DC: the offset;
    others: offset -/+ amplitude, amplitude >= 0) is inside the board's
    connector window, as the board checks it (binary32 on the wire). Timing
    values outside INFO's ranges are clamped by the board, not refused."""
    if w.waveform == WAVE_DC:
        check_dac_level(w.offset_v, limits)
        return
    a = f32(float(w.amplitude_v)) if math.isfinite(float(w.amplitude_v)) else math.inf
    if not a >= 0:
        raise LimitError("amplitude is a peak value and cannot be negative")
    o = float(w.offset_v)
    lo, hi = _limit(limits, "dac_min_v"), _limit(limits, "dac_max_v")
    check_dac_level(o, limits)
    wire_o = f32(o)
    if not (wire_o - a >= lo - LIMIT_TOLERANCE_V and wire_o + a <= hi + LIMIT_TOLERANCE_V):
        raise LimitError(f"waveform {o - a:g}..{o + a:g} V (offset {o:g} V, amplitude {a:g} V) leaves the "
                         f"board's limit {lo:.2f}..{hi:.2f} V at the P10 connector")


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
    # Minor 1 (None/0 from a 2.0 board): what SET_WAVE accepts. Build wave
    # controls from these, never from constants in the host.
    minor: int = 0
    wave_mask: int = 0        # Bit w: waveform w (WAVEFORMS) accepted by SET_WAVE.
    wave_flags: int = 0       # FLAG_RAMP_DOWN | FLAG_LOG_SWEEP accepted.
    frequency_hz: tuple[float, float] | None = None    # Periodic / chirp start and stop.
    noise_rate_hz: tuple[float, float] | None = None   # Noise sample rate.
    steps: tuple[int, int] | None = None               # Staircase steps.
    dwell_ms: tuple[int, int] | None = None            # Staircase dwell per step.
    sweep_ms: tuple[int, int] | None = None            # Chirp sweep time.
    duty_q16: tuple[int, int] | None = None            # Square duty, x65536.

    @property
    def waveforms(self) -> list[str]:
        """Names of the waveforms SET_WAVE accepts (empty on a 2.0 board)."""
        return [WAVEFORMS[w] for w in range(len(WAVEFORMS)) if self.wave_mask >> w & 1]

    @property
    def wave_limits(self) -> dict[str, list[float]]:
        """Ranges for every shape, keyed by the UI/station field names
        (bench_waveforms.py): frequency Hz, steps, dwell ms, sweep s, duty %."""
        if self.minor < 1:
            return {}
        return {"frequency_hz": list(self.frequency_hz), "stop_hz": list(self.frequency_hz),
                "steps": list(self.steps), "dwell_ms": list(self.dwell_ms),
                "sweep_s": [self.sweep_ms[0] / 1000.0, self.sweep_ms[1] / 1000.0],
                "duty_pct": [round(self.duty_q16[0] * 100 / 65536, 1), round(self.duty_q16[1] * 100 / 65536, 1)]}

    def to_dict(self) -> dict:
        d = asdict(self)
        # For UIs: each shape SET_WAVE accepts, with its firmware id and the
        # limits that differ from wave_limits (noise: its sample-rate range).
        d["waveforms"] = [{"name": name, "id": WAVEFORMS.index(name),
                           "limits": {"frequency_hz": list(self.noise_rate_hz)} if name == "noise" else {}}
                          for name in self.waveforms]
        d["wave_limits"] = self.wave_limits
        return d


_INFO = struct.Struct("<BBBBfffHHHHHHBBHfff")
_INFO_EXT = struct.Struct("<BBHffffHHIIIIHH")


def encode_info(info: Info) -> bytes:
    out = _INFO.pack(info.protocol_version, info.board_kind, info.dac_channels, info.mcp_channels,
                     info.dac_min_v, info.dac_max_v, info.dac_vref_nominal_v, info.dac_code_lo,
                     info.dac_code_hi, info.lease_min_ms, info.lease_max_ms, info.lease_default_ms,
                     info.stream_max_hz, 1 if info.dac_control else 0, info.analog_values,
                     info.payload_max, info.dac_gain, info.dac_pin_min_v, info.dac_pin_max_v)
    if info.minor < 1:
        return out
    z = (0, 0)
    return out + _INFO_EXT.pack(info.minor, info.wave_flags, info.wave_mask,
                                *(info.frequency_hz or z), *(info.noise_rate_hz or z),
                                *(info.steps or z), *(info.dwell_ms or z), *(info.sweep_ms or z),
                                *(info.duty_q16 or z))


def parse_info(payload: bytes) -> Info:
    p = _need_ext(payload, INFO_BASE_BYTES, INFO_BYTES, "INFO")
    v = _INFO.unpack_from(p, 0)
    info = Info(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7], v[8], v[9], v[10], v[11], v[12],
                bool(v[13] & 1), v[14], v[15], v[16], v[17], v[18])
    if len(p) >= INFO_BYTES:
        x = _INFO_EXT.unpack_from(p, INFO_BASE_BYTES)
        info.minor, info.wave_flags, info.wave_mask = x[0], x[1], x[2]
        info.frequency_hz, info.noise_rate_hz = (x[3], x[4]), (x[5], x[6])
        info.steps, info.dwell_ms, info.sweep_ms, info.duty_q16 = (x[7], x[8]), (x[9], x[10]), (x[11], x[12]), (x[13], x[14])
    return info


def default_info(dac_control: bool = True) -> Info:
    """The firmware's constants (used by the simulator only; a connected host
    always takes the limits from the board's INFO)."""
    return Info(VERSION, 1, DAC_CHANNELS, MCP_CHANNELS, f32(0.10), f32(2.00), f32(3.3), 125, 2481,
                1000, 10000, 3000, STREAM_MAX_HZ, dac_control, ANALOG_VALUES, PAYLOAD_MAX,
                1.0, f32(0.10), f32(2.00))


def current_info(dac_control: bool = True) -> Info:
    """default_info() as the current firmware reports it: this minor, with
    the SET_WAVE waveforms and limits (Core/Inc/daq_dac_wave.h). The
    simulator's default board."""
    i = default_info(dac_control)
    i.minor, i.wave_mask, i.wave_flags = MINOR, 0xFF, FLAG_RAMP_DOWN | FLAG_LOG_SWEEP
    i.frequency_hz, i.noise_rate_hz = (f32(0.01), 10000.0), (1.0, 200000.0)
    i.steps, i.dwell_ms, i.sweep_ms, i.duty_q16 = (2, 256), (10, 20000), (100, 600000), (656, 64880)
    return i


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


# Acquisition parts (AcqStatus.ready/tried, Sample.acq_ready).
PART_ADC = 0x01  # STM32 ADC1/ADC4 analog path (SAR inputs, supply, DAC readback).
PART_MCP = 0x02  # MCP3564R (load cells, HVAIN, P6).
NO_VALUE_U8 = 0xFF
NO_AGE = 0xFFFFFFFF

BOARD_INIT_STATUS = {
    0: "ok",
    1: "STM32 ADC1 calibration failed",
    2: "STM32 ADC4 calibration failed",
    3: "DAC init failed",
    4: "MCP3564R init failed",
    NO_VALUE_U8: "not attempted yet",
}
MCP_INIT_STATUS = {
    0: "ok",
    2: "MCP3564R device setup failed (SPI transfer error/timeout in HAL)",
    3: "MCP3564R did not answer (no valid STATUS byte: device absent, unpowered or MISO stuck)",
    4: "+12VA_EN (PC4) read back low after being driven high",
    NO_VALUE_U8: "not attempted yet",
}
MCP_INIT_HINT = {
    2: "SPI2/GPDMA setup problem: check the build's SPI2 configuration; the board retries with backoff.",
    3: "check that the board has its main supply (not ST-Link power alone): the MCP3564R and +12VA "
       "need it; then the ADC_NCS/SPI2 wiring. The board retries with backoff.",
    4: "PC4 is held low (short, or rail fault on U17 SHDN); measure +12VA. The board retries with backoff.",
}
SAMPLE_STATUS = {0: "ok", 1: "ADC1 read failed", 2: "ADC4 read failed", 3: "DAC readback failed",
                 4: "MCP3564R read failed", 5: "internal error", NO_VALUE_U8: "no sample pass yet"}

# SAMPLE entry byte 3 (minor 1): why an MCP3564R entry has no current value.
REASON_NONE = 0
REASON_NOT_STARTED = 1
REASON_MCP_FAULT = 2
REASON_MCP_RECOVERING = 3
REASON_NO_SAMPLE = 4
REASON_STALE = 5
REASON_NOT_SELECTED = 6
REASON_NAMES = {
    REASON_NONE: "ok",
    REASON_NOT_STARTED: "acquisition not initialised",
    REASON_MCP_FAULT: "MCP3564R fault",
    REASON_MCP_RECOVERING: "MCP3564R recovering",
    REASON_NO_SAMPLE: "no sample yet",
    REASON_STALE: "stale (older than 65.5 s)",
    REASON_NOT_SELECTED: "not selected: the KG50 input is P8 (CH1); CH9 is converted only when the P6 "
                         "differential is the KG50 input (its legs are CH2/CH3)",
}


@dataclass
class AcqStatus:
    """Acquisition health (STATUS minor 1). Statuses are 0xFF before their
    first attempt; ages are None when nothing was ever sampled."""
    ready: int
    tried: int
    mcp_engine_state: int
    mcp_dma_busy: bool
    mcp_recovery_needed: bool
    board_init_status: int    # BOARD_INIT_STATUS (g_daq_board_init_status)
    mcp_init_status: int      # MCP_INIT_STATUS (g_mcp3564r_init_status)
    en12v_readback: int       # 0/1, 0xFF none (g_mcp3564r_12v_enable_readback)
    sample_status: int        # SAMPLE_STATUS (g_daq_board_sample_status)
    mcp_last_status: int | None  # STATUS byte of the latest device setup (0x13/0x17 healthy)
    init_attempts: int
    init_failures: int
    sample_ok: int
    sample_fail: int
    retry_in_ms: int          # until the next bring-up retry; 0 none pending
    mcp_sample_age_ms: int | None
    analog_sample_age_ms: int | None
    mcp_frames: int
    mcp_scans_timed_out: int  # DRDY never came: no conversions (analog supply?)
    mcp_status_faults: int
    mcp_recoveries: int
    mcp_recovery_failures: int
    mcp_dma_timeouts: int

    @property
    def adc_running(self) -> bool:
        return bool(self.ready & PART_ADC)

    @property
    def mcp_running(self) -> bool:
        return bool(self.ready & PART_MCP)

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(adc_running=self.adc_running, mcp_running=self.mcp_running,
                 board_init_status_name=BOARD_INIT_STATUS.get(self.board_init_status, f"status {self.board_init_status}"),
                 mcp_init_status_name=MCP_INIT_STATUS.get(self.mcp_init_status, f"status {self.mcp_init_status}"),
                 problems=acquisition_problems(self))
        return d


@dataclass
class WaveStatus:
    """The applied waveform of an active DAC channel (STATUS minor 1), P10
    connector volts; all zero while the channel is off."""
    waveform: int
    flags: int
    clamp_flags: int          # Timing values the board clamped (CLAMP_NAMES).
    steps: int
    phase_q16: int
    duty_q16: int
    lease_ms: int
    amplitude_v: float | None
    offset_v: float | None
    frequency_hz: float | None
    frequency_stop_hz: float | None
    actual_frequency_hz: float | None
    dwell_ms: int
    sweep_ms: int

    @property
    def waveform_name(self) -> str:
        return WAVEFORMS[self.waveform] if self.waveform < len(WAVEFORMS) else f"waveform {self.waveform}"

    def to_dict(self) -> dict:
        d = asdict(self)
        d["waveform_name"] = self.waveform_name
        d["clamped"] = [n for b, n in CLAMP_NAMES.items() if self.clamp_flags & b]
        return d


KG50_INPUTS = {0: "P8 (CH1, AMP2)", 1: "P6 differential (CH9, PGA x16)"}
KG50_INPUT_ARGS = {"p8": 0, "ch1": 0, "p6": 1, "ch9": 1}
KG50_SOURCE_BITS = {0x1: "restored from flash", 0x2: "set by the station", 0x4: "set by the bench"}


def kg50_input_name(v: int | None) -> str:
    return "unknown" if v is None else KG50_INPUTS.get(v, f"input {v}")


@dataclass
class BoardLoad:
    """STATUS minor 2. `cpu_load_pct` is the DAQ's own thread CPU load over
    `cpu_window_ms` (ThreadX context-switch accounting; None before the first
    window). The acquisition cycle period is 2 ms."""
    kg50_input: int | None      # 0 P8/CH1, 1 P6 differential/CH9
    kg50_source: int            # KG50_SOURCE_BITS
    cpu_load_pct: float | None
    cpu_window_ms: int
    acq_cycle_ms: int
    acq_cycle_max_ms: int
    acq_overruns: int

    @property
    def kg50_input_name(self) -> str:
        return kg50_input_name(self.kg50_input)

    @property
    def kg50_source_name(self) -> str:
        names = [n for b, n in KG50_SOURCE_BITS.items() if self.kg50_source & b]
        return ", ".join(names) or "firmware default"

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(kg50_input_name=self.kg50_input_name, kg50_source_name=self.kg50_source_name)
        return d


@dataclass
class Kg50Result:
    result: int       # 0 ok, 1/2 refused (flight state), 8 refused (network up), 0xF0 not supported
    requested: int
    durable: bool     # flash now holds the selection (it survives a reboot)

    @property
    def ok(self) -> bool:
        return self.result == RESULT_OK

    @property
    def result_name(self) -> str:
        return result_name(self.result)

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(result_name=self.result_name, requested_name=kg50_input_name(self.requested))
        return d


def build_set_kg50(input_: int) -> bytes:
    if input_ not in (0, 1):
        raise ProtocolError(f"KG50 input {input_} is not 0 (P8/CH1) or 1 (P6/CH9)")
    return bytes((input_, 0, 0, 0))


def parse_set_kg50(payload: bytes) -> int:
    return _need(payload, SET_KG50_BYTES, "SET_KG50")[0]


def encode_kg50_result(r: Kg50Result) -> bytes:
    return bytes((r.result, r.requested, 1 if r.durable else 0, 0))


def parse_kg50_result(payload: bytes) -> Kg50Result:
    p = _need(payload, KG50_RESULT_BYTES, "KG50_RESULT")
    return Kg50Result(p[0], p[1], bool(p[2]))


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
    acq: AcqStatus | None = None          # Minor 1; None from a 2.0 board.
    wave: list[WaveStatus] = field(default_factory=list)  # Minor 1, per DAC channel.
    board: BoardLoad | None = None        # Minor 2: KG50 input, DAQ CPU load, acquisition cycle.

    @property
    def bench_gate_name(self) -> str:
        return result_name(self.bench_gate)

    def to_dict(self) -> dict:
        d = asdict(self)
        d["bench_gate_name"] = self.bench_gate_name
        if self.acq is not None:
            d["acq"] = self.acq.to_dict()
        d["wave"] = [w.to_dict() for w in self.wave]
        if self.board is not None:
            d["board"] = self.board.to_dict()
        for c, ch in zip(d["dac"], self.dac):
            c["owner_name"] = ch.owner_name
            c["off_reason_name"] = ch.off_reason_name
        return d


_STATUS_HEAD = struct.Struct("<IBBBBfHHIIII")
_STATUS_DAC = struct.Struct("<BBBBIfffHH")
_STATUS_ACQ = struct.Struct("<BBBBBBBBHH13I")
_STATUS_WAVE = struct.Struct("<BBBBHHHHfffffII")
_STATUS_MINOR2 = struct.Struct("<BBBBHHHHI")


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
    if s.acq is None:
        return bytes(out)
    a = s.acq
    engine = (a.mcp_engine_state & 0x0F) | (0x10 if a.mcp_dma_busy else 0) | (0x20 if a.mcp_recovery_needed else 0)
    age = lambda v: NO_AGE if v is None else v  # noqa: E731
    out += _STATUS_ACQ.pack(MINOR, a.ready, a.tried, engine, a.board_init_status, a.mcp_init_status,
                            a.en12v_readback, a.sample_status,
                            0xFFFF if a.mcp_last_status is None else a.mcp_last_status, 0,
                            a.init_attempts, a.init_failures, a.sample_ok, a.sample_fail, a.retry_in_ms,
                            age(a.mcp_sample_age_ms), age(a.analog_sample_age_ms), a.mcp_frames,
                            a.mcp_scans_timed_out, a.mcp_status_faults, a.mcp_recoveries,
                            a.mcp_recovery_failures, a.mcp_dma_timeouts)
    for c in range(DAC_CHANNELS):
        w = s.wave[c] if c < len(s.wave) else WaveStatus(0, 0, 0, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0)
        out += _STATUS_WAVE.pack(w.waveform, w.flags, w.clamp_flags, 0, w.steps, w.phase_q16, w.duty_q16,
                                 w.lease_ms, _f(w.amplitude_v), _f(w.offset_v), _f(w.frequency_hz),
                                 _f(w.frequency_stop_hz), _f(w.actual_frequency_hz), w.dwell_ms, w.sweep_ms)
    if s.board is None:
        return bytes(out)
    b = s.board
    out += _STATUS_MINOR2.pack(MINOR, 0xFF if b.kg50_input is None else b.kg50_input, b.kg50_source, 0,
                               0xFFFF if b.cpu_load_pct is None else int(round(b.cpu_load_pct * 10)),
                               b.cpu_window_ms, b.acq_cycle_ms, b.acq_cycle_max_ms, b.acq_overruns)
    return bytes(out)


def parse_status(payload: bytes) -> Status:
    p = _need_ext(payload, STATUS_BASE_BYTES, STATUS_MINOR1_BYTES, "STATUS")
    h = _STATUS_HEAD.unpack_from(p, 0)
    dacs = []
    for c in range(DAC_CHANNELS):
        d = _STATUS_DAC.unpack_from(p, 32 + 24 * c)
        dacs.append(DacStatus(bool(d[0]), d[1], d[2], d[3], d[4], _finite_or_none(d[5]),
                              _finite_or_none(d[6]), _finite_or_none(d[7]), d[8]))
    st = Status(h[0], bool(h[1]), bool(h[2]), h[3], h[4], _finite_or_none(h[5]), h[6], h[7], h[8],
                h[9], h[10], dacs)
    if len(p) < STATUS_MINOR1_BYTES:
        return st
    a = _STATUS_ACQ.unpack_from(p, STATUS_BASE_BYTES)
    age = lambda v: None if v == NO_AGE else v  # noqa: E731
    st.acq = AcqStatus(a[1], a[2], a[3] & 0x0F, bool(a[3] & 0x10), bool(a[3] & 0x20), a[4], a[5], a[6], a[7],
                       None if a[8] == 0xFFFF else a[8], a[10], a[11], a[12], a[13], a[14], age(a[15]),
                       age(a[16]), a[17], a[18], a[19], a[20], a[21], a[22])
    for c in range(DAC_CHANNELS):
        w = _STATUS_WAVE.unpack_from(p, STATUS_BASE_BYTES + STATUS_ACQ_BYTES + STATUS_WAVE_BYTES * c)
        st.wave.append(WaveStatus(w[0], w[1], w[2], w[4], w[5], w[6], w[7], _finite_or_none(w[8]),
                                  _finite_or_none(w[9]), _finite_or_none(w[10]), _finite_or_none(w[11]),
                                  _finite_or_none(w[12]), w[13], w[14]))
    if len(p) >= STATUS_BYTES:
        m = _STATUS_MINOR2.unpack_from(p, STATUS_MINOR1_BYTES)
        st.board = BoardLoad(None if m[1] == 0xFF else m[1], m[2], None if m[4] == 0xFFFF else m[4] / 10.0,
                             m[5], m[6], m[7], m[8])
    return st


def acquisition_problems(a: AcqStatus | None) -> list[tuple[str, str]]:
    """Plain (problem, hint) pairs for what is not running, or not converting."""
    if a is None:
        return []
    out: list[tuple[str, str]] = []
    retry = f" Next retry in {a.retry_in_ms / 1000:.1f} s (attempt {a.init_attempts})." if a.retry_in_ms else ""
    if a.ready == 0 and a.tried == 0:
        out.append(("acquisition not running: not initialised yet", "wait a second after reset and ask again."))
        return out
    if not a.adc_running:
        name = BOARD_INIT_STATUS.get(a.board_init_status, f"status {a.board_init_status}")
        out.append((f"STM32 analog acquisition not running: {name}",
                    "ADC calibration needs VDDA (+3V3A); check the analog supply." + retry))
    if not a.mcp_running and a.tried & PART_MCP:
        name = MCP_INIT_STATUS.get(a.mcp_init_status, f"status {a.mcp_init_status}")
        hint = MCP_INIT_HINT.get(a.mcp_init_status, "the board retries with backoff.")
        if a.mcp_last_status is not None and a.mcp_init_status == 3:
            hint = f"STATUS byte read 0x{a.mcp_last_status:02X} (healthy 0x13/0x17). " + hint
        prefix = "acquisition not running" if a.ready == 0 else "MCP3564R not running"
        out.append((f"{prefix}: {name}", hint + retry))
    elif a.mcp_running:
        if a.mcp_recovery_needed:
            out.append(("MCP3564R recovering from a fault (STATUS/DMA)",
                        f"{a.mcp_recovery_failures} failed re-initialisation(s); a persistent failure "
                        "means the device stopped answering."))
        elif a.mcp_sample_age_ms is None and a.mcp_scans_timed_out:
            out.append(("MCP3564R configured but no conversions arrive (DRDY never asserted)",
                        f"{a.mcp_scans_timed_out} scans timed out: check the analog supply (+12VA/AVDD) "
                        "and the ADC_IRQ line."))
    return out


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
    reason: int = REASON_NONE  # Minor 1 (always 0 from a 2.0 board).

    @property
    def reason_name(self) -> str:
        if self.reason == REASON_NONE and not self.valid:
            return "no value (board does not report why)"
        return REASON_NAMES.get(self.reason, f"reason {self.reason}")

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

    @property
    def engineering(self) -> bool:
        """Calibrated in kg or psi: `value` is then the raw volts behind it."""
        return self.unit in (1, 2)

    @property
    def raw_volts_where(self) -> str:
        """Where `value` is measured: load cells at the ADC pin (the
        calibration's input), the chamber PT at its connector."""
        return "ADC pin" if self.unit == 1 else "connector"

    def to_dict(self) -> dict:
        d = asdict(self)
        d.update(valid=self.valid, over_high=self.over_high, over_low=self.over_low,
                 unit_name=self.unit_name, reason_name=self.reason_name, raw_volts_where=self.raw_volts_where)
        return d


@dataclass
class Sample:
    uptime_ms: int
    counter: int
    mcp_temp_c: float | None
    vdda_v: float | None
    mcp: list[McpEntry]
    analog: list[float | None]
    dac_output_v: list[float | None]      # DAC data register, pin volts.
    dac_readback_v: list[float | None]    # ADC4 internal readback of DAC1_OUTc, pin volts.
    # Minor 1 (2.0 board: 0 / None).
    minor: int = 0
    acq_ready: int = 0                    # PART_* running.
    dac_active: int = 0                   # Bit c: DAC channel c on.
    dac_setpoint_v: list[float | None] = field(default_factory=lambda: [None, None])  # Commanded, P10 volts.
    kg50_input: int | None = None         # Minor 2: 0 P8/CH1, 1 P6 differential/CH9.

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
            "minor": self.minor, "acq_ready": self.acq_ready, "dac_active": self.dac_active,
            "dac_setpoint_v": list(self.dac_setpoint_v), "kg50_input": self.kg50_input,
        }


_MCP = struct.Struct("<BBBBHiff f".replace(" ", ""))


def encode_sample(s: Sample) -> bytes:
    if len(s.mcp) != MCP_CHANNELS or len(s.analog) != ANALOG_VALUES:
        raise ProtocolError("SAMPLE needs 9 MCP entries and 17 analog values")
    out = bytearray(struct.pack("<IIff", s.uptime_ms, s.counter, _f(s.mcp_temp_c), _f(s.vdda_v)))
    out.append(MCP_CHANNELS)
    for m in s.mcp:
        out += _MCP.pack(m.channel, m.flags, m.unit, m.reason, AGE_UNKNOWN if m.age_ms is None else m.age_ms,
                         m.code, _f(m.pin_v), _f(m.value), _f(m.calibrated))
    out.append(ANALOG_VALUES)
    out += struct.pack("<17f", *(_f(v) for v in s.analog))
    out.append(DAC_CHANNELS)
    for c in range(DAC_CHANNELS):
        out += struct.pack("<ff", _f(s.dac_output_v[c]), _f(s.dac_readback_v[c]))
    if s.minor >= 1:
        out += struct.pack("<BBBBff", s.minor, s.acq_ready, s.dac_active,
                           0xFF if s.kg50_input is None or s.minor < 2 else s.kg50_input,
                           _f(s.dac_setpoint_v[0]), _f(s.dac_setpoint_v[1]))
    return bytes(out)


def parse_sample(payload: bytes) -> Sample:
    p = _need_ext(payload, SAMPLE_BASE_BYTES, SAMPLE_BYTES, "SAMPLE")
    uptime, counter, temp, vdda = struct.unpack_from("<IIff", p, 0)
    if p[16] != MCP_CHANNELS or p[215] != ANALOG_VALUES or p[284] != DAC_CHANNELS:
        raise ProtocolError(f"SAMPLE counts {p[16]}/{p[215]}/{p[284]}, expected 9/17/2")
    mcp = []
    for i in range(MCP_CHANNELS):
        ch, flags, unit, reason, age, code, pin, value, cal = _MCP.unpack_from(p, 17 + 22 * i)
        mcp.append(McpEntry(ch, flags, unit, None if age == AGE_UNKNOWN else age, code,
                            _finite_or_none(pin), _finite_or_none(value), _finite_or_none(cal), reason))
    analog = [_finite_or_none(v) for v in struct.unpack_from("<17f", p, 216)]
    dac = struct.unpack_from("<4f", p, 285)
    s = Sample(uptime, counter, _finite_or_none(temp), _finite_or_none(vdda), mcp, analog,
               [_finite_or_none(dac[0]), _finite_or_none(dac[2])],
               [_finite_or_none(dac[1]), _finite_or_none(dac[3])])
    if len(p) >= SAMPLE_BYTES:
        s.minor, s.acq_ready, s.dac_active, kg50, sp0, sp1 = struct.unpack_from("<BBBBff", p, SAMPLE_BASE_BYTES)
        s.kg50_input = kg50 if s.minor >= 2 and kg50 != 0xFF else None
        s.dac_setpoint_v = [_finite_or_none(sp0), _finite_or_none(sp1)]
    return s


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

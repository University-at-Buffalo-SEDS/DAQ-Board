"""DAC waveform modes for the bench UI (pure, stdlib only).

The board decides which shapes the bench may play and their limits; this
module only turns what INFO reports into input fields, checks a request the
way the ground station does, and computes the commanded waveform for the
charts. Field names, labels, units and default ranges follow the ground
station's DAC panel (Seds-Ground-Station-Frontend daq_dac_model/drafts.rs and
daq_dac_panel/channel.rs) so both UIs read the same.

Capability: INFO's `waveforms` (absent or empty: DC only, and the UI hides
the mode selector). Accepted forms, so the UI follows whatever the firmware
reports: a list of shape names ("sine") or firmware ids (2), or of objects
{"name"|"id": ..., "limits": {field: [min, max]}}. An optional INFO
`wave_limits` {field: [min, max]} applies to every shape.

Protocol 2.1 firmware reports (protocol.Info.to_dict): `waveforms` as
[{"name", "id", "limits"}] for dc..noise (noise: its sample-rate range as
`frequency_hz`), and `wave_limits` with frequency_hz, stop_hz, steps,
dwell_ms, sweep_s and duty_pct from the board's waveform engine. The values
dict of a request uses the field keys below; bench_client.hold_wave turns
it into SET_WAVE (protocol.wave_from_values). A 2.0 board reports none.
"""
from __future__ import annotations

import math
import random
from dataclasses import dataclass, replace
from typing import Any, Optional

# Firmware ids (Core/Inc/daq_dac_wave.h daq_dac_waveform_t) -> ground-station wire names.
SHAPE_IDS = {0: "dc", 1: "square", 2: "sine", 3: "triangle", 4: "staircase", 5: "sawtooth",
             6: "chirp", 7: "noise", 8: "arbitrary"}
# Ground-station order and labels.
SHAPE_LABELS = {
    "dc": "DC", "sine": "Sine", "square": "Square", "triangle": "Triangle",
    "sawtooth": "Sawtooth / ramp", "staircase": "Staircase", "chirp": "Chirp (frequency sweep)",
    "noise": "Noise",
}
# "arbitrary" (equation / WAV upload) is the ground station's alone: not offered here.


@dataclass(frozen=True)
class Field:
    key: str
    label: str
    unit: str
    lo: float
    hi: float
    default: float
    kind: str = "float"   # float | int | bool
    decimals: int = 3


def _frequency_label(shape: str) -> str:
    return {"chirp": "Start frequency (Hz)", "noise": "Sample rate (S/s)"}.get(shape, "Frequency (Hz)")


def base_fields(shape: str, info: Optional[dict] = None) -> list[Field]:
    """The ground station's inputs for `shape`, in its order, with its ranges.
    Voltages are P10 connector volts limited to INFO's window."""
    lo_v = float((info or {}).get("dac_min_v", 0.10))
    hi_v = float((info or {}).get("dac_max_v", 2.00))
    mid = round((lo_v + hi_v) / 2, 2)
    periodic = shape in ("square", "sine", "triangle", "sawtooth")
    out = [Field("offset_v", "Level (V)" if shape == "dc" else "Offset / centre (V)", "V",
                 lo_v, hi_v, mid)]
    if shape != "dc":
        out.append(Field("amplitude_v", "Amplitude, peak (V)", "V", 0.0, (hi_v - lo_v) / 2,
                         round(min(0.25, (hi_v - lo_v) / 4), 2)))
    if shape not in ("dc", "staircase"):
        out.append(Field("frequency_hz", _frequency_label(shape), "Hz", 0.01,
                         200_000.0 if shape == "noise" else 10_000.0, 1.0, decimals=2))
    if shape == "staircase":
        out.append(Field("steps", "Steps (2–256)", "", 2, 256, 8, "int", 0))
        out.append(Field("dwell_ms", "Dwell per step (ms)", "ms", 10, 20_000, 500, "int", 0))
    if periodic or shape == "chirp":
        out.append(Field("phase_deg", "Start phase (°)", "°", 0.0, 360.0, 0.0, decimals=1))
    if shape == "square":
        out.append(Field("duty_pct", "Duty, high (%)", "%", 1.0, 99.0, 50.0, decimals=1))
    if shape == "sawtooth":
        out.append(Field("ramp_down", "Ramp down", "", 0, 1, 0, "bool", 0))
    if shape == "chirp":
        out.append(Field("stop_hz", "Stop frequency (Hz)", "Hz", 0.01, 10_000.0, 100.0, decimals=2))
        out.append(Field("sweep_s", "Sweep time (s)", "s", 0.1, 600.0, 10.0, decimals=1))
        out.append(Field("log_sweep", "Logarithmic sweep", "", 0, 1, 0, "bool", 0))
    return out


def _shape_name(entry: Any) -> Optional[str]:
    if isinstance(entry, dict):
        entry = entry.get("name", entry.get("wire", entry.get("id")))
    if isinstance(entry, bool):
        return None
    if isinstance(entry, int):
        return SHAPE_IDS.get(entry)
    if isinstance(entry, str):
        return entry.strip().lower()
    return None


def supported_shapes(info: Optional[dict]) -> list[str]:
    """Shapes the board reports for the bench, in the ground station's order,
    DC first. [] when the board reports no waveform support."""
    reported = (info or {}).get("waveforms") or []
    names = {n for n in (_shape_name(e) for e in reported) if n in SHAPE_LABELS}
    if not names - {"dc"}:
        return []
    return [s for s in SHAPE_LABELS if s in names or s == "dc"]


def fields_for(shape: str, info: Optional[dict]) -> list[Field]:
    """base_fields narrowed by the limits the board reports."""
    limits = dict((info or {}).get("wave_limits") or {})
    for e in (info or {}).get("waveforms") or []:
        if isinstance(e, dict) and _shape_name(e) == shape:
            limits.update(e.get("limits") or {})
    out = []
    for f in base_fields(shape, info):
        lim = limits.get(f.key)
        if isinstance(lim, (list, tuple)) and len(lim) == 2:
            lo, hi = max(f.lo, float(lim[0])), min(f.hi, float(lim[1]))
            if lo <= hi:
                f = replace(f, lo=lo, hi=hi, default=min(max(f.default, lo), hi))
        out.append(f)
    return out


def validate(shape: str, values: dict, info: Optional[dict]) -> list[str]:
    """Problems with a request (empty: it may be sent). Same rule as the
    ground station: the whole waveform stays inside the connector window."""
    if shape not in supported_shapes(info) and shape != "dc":
        return [f"the board does not offer {SHAPE_LABELS.get(shape, shape)} on the bench"]
    errors = []
    for f in fields_for(shape, info):
        v = values.get(f.key, f.default)
        if f.kind == "bool":
            continue
        if isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v):
            errors.append(f"{f.label}: not a number")
        elif not f.lo - 1e-9 <= v <= f.hi + 1e-9:
            errors.append(f"{f.label}: {v:g} is outside {f.lo:g}–{f.hi:g} {f.unit}".rstrip())
    if not errors and shape != "dc":
        off, amp = float(values.get("offset_v")), float(values.get("amplitude_v", 0.0))
        lo_v = float((info or {}).get("dac_min_v", 0.10))
        hi_v = float((info or {}).get("dac_max_v", 2.00))
        if off - amp < lo_v - 1e-6 or off + amp > hi_v + 1e-6:
            errors.append(f"offset ± amplitude spans {off - amp:.3f}–{off + amp:.3f} V, outside the "
                          f"board's {lo_v:.2f}–{hi_v:.2f} V at the P10 connector")
    return errors


def unit_shape(shape: str, x: float, values: dict) -> float:
    """-1..1 at phase x (turns) for the periodic shapes."""
    x %= 1.0
    if shape == "sine":
        return math.sin(2 * math.pi * x)
    if shape == "square":
        return 1.0 if x < values.get("duty_pct", 50.0) / 100.0 else -1.0
    if shape == "triangle":
        return 4 * x - 1 if x < 0.5 else 3 - 4 * x
    if shape == "sawtooth":
        v = 2 * x - 1
        return -v if values.get("ramp_down") else v
    return 0.0


def commanded(shape: str, values: dict, t_s: list[float], seed: int = 1) -> list[float]:
    """The commanded connector level at each time (seconds since the start)."""
    off = float(values.get("offset_v", 0.0))
    amp = float(values.get("amplitude_v", 0.0))
    ph = float(values.get("phase_deg", 0.0)) / 360.0
    f = float(values.get("frequency_hz", 1.0))
    if shape == "dc":
        return [off for _ in t_s]
    if shape == "staircase":
        n, dwell = max(2, int(values.get("steps", 8))), max(1e-3, values.get("dwell_ms", 500) / 1000.0)
        return [off - amp + 2 * amp * (int(t / dwell) % n) / (n - 1) for t in t_s]
    if shape == "chirp":
        f1, sweep = float(values.get("stop_hz", f)), max(0.1, float(values.get("sweep_s", 10.0)))
        out = []
        for t in t_s:
            tau = t % sweep
            if values.get("log_sweep") and f > 0 and f1 > 0 and f1 != f:
                k = math.log(f1 / f) / sweep
                cyc = f * (math.exp(k * tau) - 1) / k
            else:
                cyc = f * tau + (f1 - f) * tau * tau / (2 * sweep)
            out.append(off + amp * math.sin(2 * math.pi * (cyc + ph)))
        return out
    if shape == "noise":
        rng = random.Random(seed)
        rate = max(f, 1e-3)
        table = [rng.uniform(-1, 1) for _ in range(256)]
        return [off + amp * table[int(t * rate) % 256] for t in t_s]
    return [off + amp * unit_shape(shape, f * t + ph, values) for t in t_s]

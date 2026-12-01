"""Find the ST-Link virtual COM port to use, so --port is rarely needed.

ST-Links are recognised from what the OS reports through pyserial's
list_ports: STMicroelectronics' USB vendor id 0x0483 with an ST-Link product
id, or "STLINK"/"ST-LINK" in the product, description or manufacturer
(/dev/ttyACM* on Linux, /dev/cu.usbmodem* on macOS, COMx on Windows).

  * --serial SN (or --port) picks one explicitly;
  * exactly one ST-Link: use it;
  * several: ask each with a HELLO (the DAQ is silent until it gets a valid
    request, so asking is harmless) and use the only one that answers as a
    DAQ; otherwise the last port used (remembered per user), otherwise ask
    on a terminal or fail listing them;
  * none: say why that usually happens.

Everything here except list_stlinks()/probe_port() is pure, for tests.
"""
from __future__ import annotations

import json
import os
import sys
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Callable, Optional, Sequence

ST_VID = 0x0483
# ST-LINK/V2-1, V2-1 (no mass storage), V3 (E/MINIE, SET, two VCPs, no MSD), V3PWR.
STLINK_PIDS = {0x374B, 0x3752, 0x374E, 0x374F, 0x3753, 0x3754, 0x3757}
NAME_MARKS = ("STLINK", "ST-LINK", "ST LINK")


class DiscoveryError(RuntimeError):
    """No usable port; the message says what to check."""


@dataclass(frozen=True)
class PortInfo:
    device: str
    description: str = ""
    vid: Optional[int] = None
    pid: Optional[int] = None
    serial_number: Optional[str] = None
    manufacturer: Optional[str] = None
    product: Optional[str] = None

    @property
    def is_stlink(self) -> bool:
        if self.vid == ST_VID and self.pid in STLINK_PIDS:
            return True
        text = " ".join(x for x in (self.product, self.description, self.manufacturer) if x).upper()
        return any(m in text for m in NAME_MARKS) and self.vid in (None, ST_VID)

    def label(self) -> str:
        ids = f" [{self.vid:04X}:{self.pid:04X}]" if self.vid is not None and self.pid is not None else ""
        sn = f" SN {self.serial_number}" if self.serial_number else ""
        return f"{self.device}  {self.product or self.description or 'serial port'}{ids}{sn}"


def from_pyserial(p) -> PortInfo:
    return PortInfo(p.device, p.description or "", getattr(p, "vid", None), getattr(p, "pid", None),
                    getattr(p, "serial_number", None), getattr(p, "manufacturer", None),
                    getattr(p, "product", None))


def list_all(comports: Optional[Callable] = None) -> list[PortInfo]:
    """Every serial port the OS reports (needs pyserial). Opens nothing."""
    if comports is None:
        from bench_transport import _import_serial  # noqa: PLC0415
        _import_serial()
        from serial.tools.list_ports import comports  # noqa: PLC0415
    return sorted((from_pyserial(p) for p in comports()), key=lambda p: p.device)


def stlinks(ports: Sequence[PortInfo]) -> list[PortInfo]:
    return [p for p in ports if p.is_stlink]


def no_stlink_message(ports: Sequence[PortInfo], platform: str = sys.platform) -> str:
    lines = ["No ST-Link virtual COM port found."]
    if ports:
        lines.append("Serial ports present (none is an ST-Link): " + ", ".join(p.device for p in ports)
                     + ". Pass --port to use one anyway.")
    lines += [
        "- Use an STLINK-V3MINIE (or V3SET/V3PWR) with the STDC14 cable on J4; ST-LINK/V2 and "
        "clones have no virtual COM port on that connector.",
        "- Check the USB cable carries data and the ST-Link's LED is on.",
    ]
    if platform.startswith("linux"):
        lines.append("- Linux: the port is /dev/ttyACM*; to open it you need its group "
                     "(`sudo usermod -aG dialout $USER` on Debian/Ubuntu/Fedora, `uucp` on Arch), "
                     "then log in again, or install ST's udev rules.")
    elif platform == "darwin":
        lines.append("- macOS: the port is /dev/cu.usbmodem*; no driver is needed.")
    elif platform.startswith("win"):
        lines.append("- Windows: install ST's STSW-LINK009 driver; the port is COMx in Device Manager.")
    lines.append("Or run with --simulate to try the tool without hardware.")
    return "\n".join(lines)


def _match(ports: Sequence[PortInfo], key: str) -> list[PortInfo]:
    k = key.strip().lower()
    exact = [p for p in ports if (p.serial_number or "").lower() == k or p.device.lower() == k]
    return exact or [p for p in ports if (p.serial_number or "").lower().startswith(k)]


@dataclass
class Choice:
    port: PortInfo
    reason: str


def choose(ports: Sequence[PortInfo], *, serial: Optional[str] = None,
           probe: Optional[Callable[[str], bool]] = None, remembered: Optional[dict] = None,
           ask: Optional[Callable[[list[PortInfo]], Optional[PortInfo]]] = None,
           platform: str = sys.platform) -> Choice:
    """Pick the port. `probe(device)` -> True when a DAQ answers there; `ask`
    lets a person choose (None when not interactive)."""
    cands = stlinks(ports)
    if serial:
        hits = _match(cands, serial) or _match(ports, serial)
        if len(hits) == 1:
            return Choice(hits[0], f"matches --serial {serial}")
        if not hits:
            listing = "\n".join("  " + p.label() for p in cands) or "  (no ST-Link connected)"
            raise DiscoveryError(f"no ST-Link matches --serial {serial}. ST-Links:\n{listing}")
        cands = hits
    if not cands:
        raise DiscoveryError(no_stlink_message(ports, platform))
    if len(cands) == 1:
        return Choice(cands[0], "the only ST-Link connected")
    if probe is not None:
        daqs = [p for p in cands if _safe_probe(probe, p.device)]
        if len(daqs) == 1:
            return Choice(daqs[0], f"the only one of {len(cands)} ST-Links that answers as a DAQ")
        if daqs:
            cands = daqs
    if remembered:
        for p in cands:
            if (remembered.get("serial_number") and p.serial_number == remembered["serial_number"]) or \
                    (not remembered.get("serial_number") and p.device == remembered.get("device")):
                return Choice(p, "the port used last time")
    if ask is not None:
        p = ask(list(cands))
        if p is not None:
            return Choice(p, "chosen")
    listing = "\n".join("  " + p.label() for p in cands)
    raise DiscoveryError(f"{len(cands)} ST-Links found; pick one with --serial SN or --port:\n{listing}")


def _safe_probe(probe: Callable[[str], bool], device: str) -> bool:
    try:
        return bool(probe(device))
    except Exception:  # noqa: BLE001 - a busy or foreign port is just "not a DAQ".
        return False


def probe_port(device: str, timeout: float = 0.3) -> bool:
    """True when a DAQ bench link answers HELLO on `device`. Sends one HELLO
    (twice at most); nothing that changes the board."""
    from bench_client import BenchClient  # noqa: PLC0415
    from bench_transport import SerialTransport  # noqa: PLC0415
    t = SerialTransport(device)
    try:
        c = BenchClient(t, timeout=timeout, retries=1, keepalive_thread=False)
        try:
            return c.hello() is not None
        finally:
            c.close(off=False)
    finally:
        t.close()


def ask_terminal(cands: list[PortInfo], stdin=None, out=None) -> Optional[PortInfo]:
    stdin = stdin or sys.stdin
    out = out or sys.stderr
    if not stdin.isatty():
        return None
    print("Several ST-Links are connected:", file=out)
    for i, p in enumerate(cands, 1):
        print(f"  {i}) {p.label()}", file=out)
    while True:
        print(f"Use which one [1-{len(cands)}]? ", end="", file=out, flush=True)
        line = stdin.readline()
        if not line:
            return None
        try:
            n = int(line.strip())
        except ValueError:
            continue
        if 1 <= n <= len(cands):
            return cands[n - 1]


# ---- remembered port (a per-user convenience) ------------------------------------------

def config_path(env: Optional[dict] = None, platform: str = sys.platform) -> Path:
    env = os.environ if env is None else env
    if env.get("DAQ_BENCH_CONFIG"):
        return Path(env["DAQ_BENCH_CONFIG"]).expanduser()
    home = Path(env.get("HOME") or env.get("USERPROFILE") or Path.home())
    if platform.startswith("win"):
        base = Path(env.get("APPDATA") or home / "AppData" / "Roaming")
    elif platform == "darwin":
        base = home / "Library" / "Application Support"
    else:
        base = Path(env.get("XDG_CONFIG_HOME") or home / ".config")
    return base / "daq_bench" / "config.json"


def load_remembered(path: Optional[Path] = None) -> Optional[dict]:
    try:
        data = json.loads((path or config_path()).read_text(encoding="utf-8"))
        last = data.get("last_port")
        return last if isinstance(last, dict) and last.get("device") else None
    except (OSError, ValueError, AttributeError):
        return None


def remember(port: PortInfo, path: Optional[Path] = None) -> None:
    path = path or config_path()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        tmp = path.with_suffix(".tmp")
        tmp.write_text(json.dumps({"last_port": {k: v for k, v in asdict(port).items()
                                                 if k in ("device", "serial_number", "product")}},
                                  indent=1), encoding="utf-8")
        os.replace(tmp, path)
    except OSError:
        pass  # Only a convenience.


def discover(serial: Optional[str] = None, interactive: bool = True, probe: bool = True,
             comports: Optional[Callable] = None) -> Choice:
    ports = list_all(comports)
    return choose(ports, serial=serial, probe=probe_port if probe else None,
                  remembered=load_remembered(), ask=ask_terminal if interactive else None)

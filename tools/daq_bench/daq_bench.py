#!/usr/bin/env python3
"""Operate the DAQ board over the ST-Link virtual COM port (USART1, 115200 8N1).

  daq_bench.py ui                        (finds the ST-Link by itself)
  daq_bench.py info|status|read          (--port PORT or --serial SN to pick one)
  daq_bench.py --port COM5 stream --rate 10 --count 50 [--csv FILE]
  daq_bench.py --port /dev/cu.usbmodem1 set-dac --channel 0 --volts 1.0 [--hold 30]
  daq_bench.py --port /dev/ttyACM0 set-wave --channel 1 --waveform sine --offset 1.0 --amplitude 0.5 --frequency 10
  daq_bench.py --port /dev/ttyACM0 off [--channel 0]
  daq_bench.py --port /dev/ttyACM0 ui     (desktop app; `ui --web` for the browser page)
  daq_bench.py --simulate <command>      (no hardware; Python model of the firmware)
  daq_bench.py --list-ports

Runs inside the repository's .venv, created and filled from
tools/daq_bench/requirements.txt on first use (--no-venv or
DAQ_BENCH_NO_VENV=1 to use the current Python). Without --port the ST-Link
virtual COM port is found automatically (see bench_discover.py).

See tools/daq_bench/README.md and docs/stlink-bench.md.
"""
from __future__ import annotations

import argparse
import json
import signal
import sys
import threading
import webbrowser
from pathlib import Path

HERE = Path(__file__).resolve().parent
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))

import protocol as P  # noqa: E402
from bench_client import BenchClient, BenchError  # noqa: E402
from bench_sim import SimBoard, SimulatorTransport  # noqa: E402
from bench_transport import SerialTransport  # noqa: E402
import bench_discover  # noqa: E402


# Board outputs, as on every interface (protocol minor 3, Core/Inc/daq_dac_map.h).
CHANNEL_HELP = ", ".join(f"{c} = {P.dac_label(c)}" for c in range(P.DAC_CHANNELS))


def parse_args(argv):
    ap = argparse.ArgumentParser(prog="daq_bench.py", description=__doc__.split("\n\n")[0])
    ap.add_argument("--port", help="serial port of the ST-Link VCP (e.g. /dev/ttyACM0, COM5); "
                    "default: found automatically")
    ap.add_argument("--serial", "--probe", dest="serial", metavar="SN",
                    help="with several ST-Links: use the one with this USB serial number (or prefix)")
    ap.add_argument("--simulate", action="store_true", help="talk to the built-in board simulator")
    ap.add_argument("--list-ports", action="store_true", help="list serial ports and exit")
    ap.add_argument("--timeout", type=float, default=0.5, help="reply timeout, s (default 0.5)")
    ap.add_argument("--retries", type=int, default=2, help="retries per request (default 2)")
    ap.add_argument("--json", action="store_true", help="print JSON instead of text")
    ap.add_argument("--no-venv", action="store_true",
                    help="use the current Python instead of the repository's .venv")
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument("--json", action="store_true", default=argparse.SUPPRESS,
                        help="print JSON instead of text")
    sub = ap.add_subparsers(dest="command")

    def add(name, **kw):
        return sub.add_parser(name, parents=[common], **kw)

    add("info", help="HELLO: protocol version and the board's DAC limits")
    add("status", help="GET_STATUS: network/gate state and DAC channels")
    add("read", help="READ: one sample of every channel")
    s = add("stream", help="stream samples")
    s.add_argument("--rate", type=int, default=10, help="Hz, 1..stream max from INFO (default 10)")
    s.add_argument("--count", type=int, default=0, help="samples to print (0 = until Ctrl-C)")
    s.add_argument("--csv", type=Path, help="also record to this new CSV file (never overwritten)")
    d = add("set-dac", help="drive a DC level (held with lease keepalives)")
    d.add_argument("--channel", type=int, choices=(0, 1), required=True, help=CHANNEL_HELP)
    d.add_argument("--volts", type=float, required=True, help="P10 connector volts within the INFO limits (the board divides by its gain)")
    d.add_argument("--lease-ms", type=int, default=0, help="lease (0 = board default)")
    d.add_argument("--hold", type=float, default=None,
                   help="seconds to hold, then turn off (default: until Ctrl-C; 0 = set once "
                        "and leave it to the lease)")
    w = add("set-wave", help="drive a waveform (the station's set; held with lease keepalives)")
    w.add_argument("--channel", type=int, choices=(0, 1), required=True, help=CHANNEL_HELP)
    w.add_argument("--waveform", required=True, choices=P.WAVEFORMS[:8], help="built-in waveform")
    w.add_argument("--offset", type=float, required=True, help="offset (DC: the level), P10 connector volts")
    w.add_argument("--amplitude", type=float, default=0.0, help="peak amplitude, P10 connector volts")
    w.add_argument("--frequency", type=float, default=1.0,
                   help="Hz: periodic frequency, chirp start, noise sample rate (default 1)")
    w.add_argument("--frequency-stop", type=float, default=0.0, help="chirp end frequency, Hz")
    w.add_argument("--sweep-s", type=float, default=0.0, help="chirp sweep time, s")
    w.add_argument("--log-sweep", action="store_true", help="chirp sweeps logarithmically")
    w.add_argument("--steps", type=int, default=8, help="staircase steps (default 8)")
    w.add_argument("--dwell-ms", type=int, default=1000, help="staircase dwell per step, ms (default 1000)")
    w.add_argument("--phase-deg", type=float, default=0.0, help="start phase, degrees (periodic, chirp)")
    w.add_argument("--duty-pct", type=float, default=50.0, help="square high time, percent (default 50)")
    w.add_argument("--ramp-down", action="store_true", help="sawtooth falls instead of rising")
    w.add_argument("--lease-ms", type=int, default=0, help="lease (0 = board default)")
    w.add_argument("--hold", type=float, default=None,
                   help="seconds to hold, then turn off (default: until Ctrl-C; 0 = set once)")
    k = add("kg50-input", help="select the KG50 input: p8 (AMP2, CH1) or p6 (P6 differential, CH9)")
    k.add_argument("input", choices=sorted(P.KG50_INPUT_ARGS), help="p8/ch1 or p6/ch9")
    o = add("off", help="turn a bench DAC output off")
    o.add_argument("--channel", type=int, choices=(0, 1), help="default: both")
    u = add("ui", help="desktop UI with live charts (--web: browser page on 127.0.0.1)")
    u.add_argument("--web", action="store_true", help="serve the browser page instead of the desktop app")
    u.add_argument("--http-port", type=int, default=8765, help="--web: 0 = any free port (default 8765)")
    u.add_argument("--rate", type=int, default=P.STREAM_MAX_HZ,
                   help=f"stream rate, Hz (default {P.STREAM_MAX_HZ}, the firmware's maximum)")
    u.add_argument("--history", type=float, default=600, help="seconds kept for plots (default 600)")
    u.add_argument("--record-dir", type=Path, default=Path.cwd(), help="where Record CSV writes")
    u.add_argument("--no-browser", action="store_true", help="--web: do not open a browser")
    args = ap.parse_args(argv)
    if not args.list_ports and not args.command:
        ap.error("a command is required (info, status, read, stream, set-dac, set-wave, kg50-input, off, ui)")
    return args


def resolve_port(args, err=None) -> None:
    """Fill args.port from the ST-Link discovery when it was not given.
    Raises bench_discover.DiscoveryError with advice when there is no answer."""
    err = err or sys.stderr
    args.port_info = None
    if args.simulate or args.port:
        return
    choice = bench_discover.discover(args.serial, interactive=sys.stdin.isatty())
    args.port, args.port_info = choice.port.device, choice.port
    print(f"using {choice.port.label()} ({choice.reason})", file=err, flush=True)


def open_client(args) -> tuple[BenchClient, SimBoard | None]:
    if args.simulate:
        board = SimBoard()
        return BenchClient(SimulatorTransport(board), args.timeout, args.retries), board
    return BenchClient(SerialTransport(args.port), args.timeout, args.retries), None


def remember_port(args) -> None:
    if not args.simulate and args.port:
        bench_discover.remember(getattr(args, "port_info", None) or bench_discover.PortInfo(args.port))


def fmt(v, digits=4):
    return "-" if v is None else f"{v:.{digits}f}"


def print_info(info: P.Info, out) -> None:
    print(f"protocol v{info.protocol_version}, board kind {info.board_kind}, "
          f"{info.dac_channels} DAC / {info.mcp_channels} MCP / {info.analog_values} analog", file=out)
    print(f"DAC limits {info.dac_min_v:.2f}..{info.dac_max_v:.2f} V at the P10 connector, output gain "
          f"x{info.dac_gain:g} (pin {info.dac_pin_min_v:.3f}..{info.dac_pin_max_v:.3f} V, codes "
          f"{info.dac_code_lo}..{info.dac_code_hi}, nominal ref {info.dac_vref_nominal_v:.2f} V)", file=out)
    print(f"lease {info.lease_min_ms}..{info.lease_max_ms} ms (default {info.lease_default_ms}), "
          f"stream <= {info.stream_max_hz} Hz, bench DAC control "
          f"{'built' if info.dac_control else 'NOT built'}", file=out)
    if info.minor >= 1:
        print(f"protocol minor {info.minor}: SET_WAVE waveforms {', '.join(info.waveforms) or 'none'}; "
              f"frequency {info.frequency_hz[0]:g}..{info.frequency_hz[1]:g} Hz, noise rate "
              f"{info.noise_rate_hz[0]:g}..{info.noise_rate_hz[1]:g} Hz, steps {info.steps[0]}..{info.steps[1]}, "
              f"dwell {info.dwell_ms[0]}..{info.dwell_ms[1]} ms, sweep {info.sweep_ms[0]}..{info.sweep_ms[1]} ms, "
              f"duty {info.duty_q16[0] * 100 / 65536:.0f}..{info.duty_q16[1] * 100 / 65536:.0f} %", file=out)
    else:
        print("firmware speaks protocol 2.0: no SET_WAVE and no acquisition diagnostics", file=out)


def print_acquisition(a: P.AcqStatus | None, out) -> None:
    if a is None:
        print("acquisition: not reported (protocol 2.0 firmware; docs/stlink-bench.md shows the SWD reads)",
              file=out)
        return
    parts = [n for b, n in ((P.PART_ADC, "STM32 ADC"), (P.PART_MCP, "MCP3564R")) if a.ready & b]
    print(f"acquisition: {'running: ' + ', '.join(parts) if parts else 'NOT running'}; "
          f"init attempts {a.init_attempts} ({a.init_failures} failed), samples {a.sample_ok} ok / "
          f"{a.sample_fail} failed", file=out)
    for problem, hint in P.acquisition_problems(a):
        print(f"  {problem}", file=out)
        print(f"    hint: {hint}", file=out)
    age = lambda v: "never" if v is None else f"{v} ms ago"  # noqa: E731
    status_byte = "-" if a.mcp_last_status is None else f"0x{a.mcp_last_status:02X}"
    print(f"  codes: board init {a.board_init_status}, MCP init {a.mcp_init_status}, +12VA_EN readback "
          f"{a.en12v_readback}, MCP STATUS byte {status_byte}, sample status {a.sample_status}", file=out)
    print(f"  MCP3564R: last sample {age(a.mcp_sample_age_ms)}, engine state {a.mcp_engine_state}, DMA "
          f"{'busy' if a.mcp_dma_busy else 'idle'}{', recovery pending' if a.mcp_recovery_needed else ''}; "
          f"frames {a.mcp_frames}, scans timed out {a.mcp_scans_timed_out}, STATUS faults "
          f"{a.mcp_status_faults}, recoveries {a.mcp_recoveries} ({a.mcp_recovery_failures} failed), "
          f"DMA timeouts {a.mcp_dma_timeouts}", file=out)
    print(f"  STM32 analog: last reading {age(a.analog_sample_age_ms)}", file=out)


def wave_text(w: P.WaveStatus) -> str:
    if w.waveform == P.WAVE_DC:
        return "DC"
    text = f"{w.waveform_name} offset {fmt(w.offset_v)} V amplitude {fmt(w.amplitude_v)} V"
    if w.waveform == P.WAVE_STAIRCASE:
        text += f", {w.steps} steps x {w.dwell_ms} ms"
    elif w.waveform == P.WAVE_CHIRP:
        text += (f", {fmt(w.frequency_hz, 3)}..{fmt(w.frequency_stop_hz, 3)} Hz over {w.sweep_ms} ms"
                 f"{' log' if w.flags & P.FLAG_LOG_SWEEP else ''}")
    else:
        text += f", {fmt(w.frequency_hz, 3)} Hz (actual {fmt(w.actual_frequency_hz, 3)})"
    if w.waveform == P.WAVE_SQUARE:
        text += f", duty {w.duty_q16 * 100 / 65536:.1f} %"
    if w.waveform == P.WAVE_SAWTOOTH and w.flags & P.FLAG_RAMP_DOWN:
        text += ", ramp down"
    if w.clamp_flags:
        text += " [clamped: " + ", ".join(n for b, n in P.CLAMP_NAMES.items() if w.clamp_flags & b) + "]"
    return text


def print_status(s: P.Status, out) -> None:
    print(f"uptime {s.uptime_ms / 1000:.1f} s, network {'UP' if s.network_up else 'down'}, "
          f"flight state {s.flight_state if s.flight_state_known else 'none'}, "
          f"bench gate: {s.bench_gate_name}", file=out)
    print(f"VDDA {fmt(s.vdda_v, 3)} V, guard codes {s.guard_lo}..{s.guard_hi}, clamps {s.guard_clamps}, "
          f"frames {s.frames_ok} ok / {s.frames_bad} bad", file=out)
    for c, d in enumerate(s.dac):
        state = f"ON ({d.owner_name})" if d.active else f"off ({d.off_reason_name})"
        print(f"{P.dac_label(c)}: {state} setpoint {fmt(d.setpoint_v)} V (connector) data register "
              f"{fmt(d.output_v)} V readback {fmt(d.readback_v)} V (pin) code {d.code} last bench "
              f"{P.result_name(d.bench_result)}"
              f" #{d.bench_request_id}", file=out)
        if d.active and c < len(s.wave):
            print(f"  waveform: {wave_text(s.wave[c])}", file=out)
    print_acquisition(s.acq, out)
    if s.board is not None:
        b = s.board
        cpu = "-" if b.cpu_load_pct is None else f"{b.cpu_load_pct:.1f} %"
        print(f"KG50 input: {b.kg50_input_name} ({b.kg50_source_name}); DAQ CPU {cpu} over "
              f"{b.cpu_window_ms / 1000:.1f} s; acquisition cycle {b.acq_cycle_ms} ms (worst "
              f"{b.acq_cycle_max_ms} ms, period 2 ms), {b.acq_overruns} overruns", file=out)


def print_sample(s: P.Sample, out) -> None:
    print(f"sample {s.counter} at {s.uptime_ms / 1000:.3f} s, VDDA {fmt(s.vdda_v, 3)} V, "
          f"MCP {fmt(s.mcp_temp_c, 1)} C", file=out)
    for m in s.mcp:
        bad = not m.valid or m.reason != P.REASON_NONE
        flags = (f" INVALID ({m.reason_name})" if bad else "") + (" OVER-HIGH" if m.over_high else "") + \
                (" OVER-LOW" if m.over_low else "")
        age = "old" if m.age_ms is None else f"{m.age_ms} ms"
        if m.engineering:
            # kg / psi with the raw volts it was calibrated from.
            print(f"  CH{m.channel}: {fmt(m.calibrated, 3)} {m.unit_name}  raw {fmt(m.value, 6)} V "
                  f"({m.raw_volts_where})  pin {fmt(m.pin_v, 6)} V  code {m.code}  age {age}{flags}", file=out)
        else:
            print(f"  CH{m.channel}: pin {fmt(m.pin_v, 6)} V value {fmt(m.value, 6)} cal "
                  f"{fmt(m.calibrated, 3)} {m.unit_name} code {m.code} age {age}{flags}", file=out)
    print("  " + "  ".join(f"{n}={fmt(v)}" for n, v in s.analog_named.items()), file=out)
    for c in range(P.DAC_CHANNELS):
        commanded = f"commanded {fmt(s.dac_setpoint_v[c])} V (P10) " if s.minor >= 1 else ""
        print(f"  {P.dac_label(c)}: {commanded}data {fmt(s.dac_output_v[c])} V readback "
              f"{fmt(s.dac_readback_v[c])} V (pin, ADC4 internal)", file=out)


def print_read(client: BenchClient, args, out) -> None:
    """READ, plus the acquisition problems when an MCP entry is invalid."""
    s = client.read()
    emit(args, s, print_sample, out)
    if args.json or all(m.valid and m.reason == P.REASON_NONE for m in s.mcp):
        return
    st = client.status()
    problems = P.acquisition_problems(st.acq)
    for problem, hint in problems:
        print(f"{problem}\n  hint: {hint}", file=out)
    if st.acq is None:
        print("invalid MCP3564R entries: this firmware (protocol 2.0) does not report why; "
              "docs/stlink-bench.md (troubleshooting) shows the SWD reads", file=out)


def emit(args, obj, printer, out) -> None:
    if args.json:
        from bench_app import clean  # noqa: PLC0415
        print(json.dumps(clean(obj.to_dict()), allow_nan=False), file=out)
    else:
        printer(obj, out)


def cmd_stream(args, client: BenchClient, out, stop: threading.Event) -> int:
    from bench_app import Recorder, flatten  # noqa: PLC0415
    rec = Recorder(args.csv) if args.csv else None
    try:
        client.stream_start(args.rate)
        got = 0
        while not stop.is_set() and (args.count <= 0 or got < args.count):
            for s in client.poll_samples(0.1):
                got += 1
                if rec:
                    rec.write(flatten(s, client.info.dac_gain if client.info else None))
                emit(args, s, print_sample, out)
                if args.count and got >= args.count:
                    break
        client.stream_stop()
    finally:
        if rec:
            rec.close()
    return 0


def cmd_set_dac(args, client: BenchClient, out, stop: threading.Event) -> int:
    info = client.require_info()
    try:
        P.check_dac_level(args.volts, info)
    except P.LimitError as e:
        print(f"refused by the host, nothing sent: {e}", file=sys.stderr)
        return 2
    if args.hold == 0:
        r = client.set_dac(args.channel, args.volts, args.lease_ms)
        emit(args, r, lambda r, o: print(f"{P.dac_name(r.channel)}: {r.result_name}, applied "
                                         f"{fmt(r.applied_v)} V at the connector, code {r.code}",
                                         file=o), out)
        return 0 if r.ok else 3
    r = client.hold(args.channel, args.volts, args.lease_ms)
    emit(args, r, lambda r, o: print(f"{P.dac_name(r.channel)}: {r.result_name}, applied "
                                     f"{fmt(r.applied_v)} V at the connector, code {r.code}",
                                     file=o), out)
    if not r.ok:
        return 3
    end = None if args.hold is None else client.clock() + args.hold
    if not args.json:
        print("holding" + (" until Ctrl-C" if end is None else f" for {args.hold:g} s") +
              "; the output turns off on exit", file=out)
    while not stop.is_set() and (end is None or client.clock() < end):
        if args.channel not in client.holds:
            print(f"hold lost: {client.events[-1]['message'] if client.events else 'refused'}",
                  file=sys.stderr)
            return 3
        stop.wait(0.05)
    return 0


def wave_from_args(args) -> P.SetWave:
    return P.wave_from_values(args.channel, args.waveform, {
        "offset_v": args.offset, "amplitude_v": args.amplitude, "frequency_hz": args.frequency,
        "stop_hz": args.frequency_stop, "sweep_s": args.sweep_s, "log_sweep": args.log_sweep,
        "steps": args.steps, "dwell_ms": args.dwell_ms, "phase_deg": args.phase_deg,
        "duty_pct": args.duty_pct, "ramp_down": args.ramp_down}, args.lease_ms)


def cmd_set_wave(args, client: BenchClient, out, stop: threading.Event) -> int:
    info = client.require_info()
    wave = wave_from_args(args)
    try:
        P.check_wave(wave, info)
    except P.LimitError as e:
        print(f"refused by the host, nothing sent: {e}", file=sys.stderr)
        return 2
    show = lambda r, o: print(f"{P.dac_name(r.channel)}: {r.result_name} ({args.waveform})", file=o)  # noqa: E731
    r = client.set_wave(wave) if args.hold == 0 else client.hold_set_wave(wave)
    emit(args, r, show, out)
    if not r.ok or args.hold == 0:
        return 0 if r.ok else 3
    end = None if args.hold is None else client.clock() + args.hold
    if not args.json:
        print("holding" + (" until Ctrl-C" if end is None else f" for {args.hold:g} s") +
              "; the output turns off on exit", file=out)
    while not stop.is_set() and (end is None or client.clock() < end):
        if args.channel not in client.holds:
            print(f"hold lost: {client.events[-1]['message'] if client.events else 'refused'}",
                  file=sys.stderr)
            return 3
        stop.wait(0.05)
    return 0


def run(argv=None, out=sys.stdout, stop: threading.Event | None = None,
        client_factory=None) -> int:
    args = parse_args(argv)
    stop = stop or threading.Event()
    if args.list_ports:
        try:
            ports = bench_discover.list_all()
        except RuntimeError as e:
            print(e, file=sys.stderr)
            return 1
        for p in ports:
            print(f"{p.label()}{'  <- ST-Link' if p.is_stlink else ''}", file=out)
        if not ports:
            print("no serial ports found", file=out)
        return 0
    if args.command == "ui" and not args.web and client_factory is None:
        return cmd_desktop(args, out)
    if client_factory is None:
        try:
            resolve_port(args)
        except bench_discover.DiscoveryError as e:
            print(e, file=sys.stderr)
            return 1
        except RuntimeError as e:  # pyserial missing.
            print(e, file=sys.stderr)
            return 1
    try:
        client, board = (client_factory or open_client)(args)
    except (RuntimeError, OSError) as e:
        print(f"cannot open {args.port}: {e}", file=sys.stderr)
        return 1
    try:
        info = client.hello()
        if client_factory is None:
            remember_port(args)
        if args.command == "info":
            emit(args, info, print_info, out)
        elif args.command == "status":
            emit(args, client.status(), print_status, out)
        elif args.command == "read":
            print_read(client, args, out)
        elif args.command == "stream":
            return cmd_stream(args, client, out, stop)
        elif args.command == "set-dac":
            return cmd_set_dac(args, client, out, stop)
        elif args.command == "kg50-input":
            r = client.set_kg50(args.input)
            emit(args, r, lambda r, o: print(
                f"KG50 input {P.kg50_input_name(r.requested)}: {r.result_name}"
                + ((" (saved; the station re-asserts its own selection once connected)" if r.durable
                    else " (not saved: lost at reboot)") if r.ok else ""), file=o), out)
            return 0 if r.ok else 3
        elif args.command == "set-wave":
            return cmd_set_wave(args, client, out, stop)
        elif args.command == "off":
            for c in ((args.channel,) if args.channel is not None else (0, 1)):
                r = client.off(c)
                emit(args, r, lambda r, o: print(f"{P.dac_name(r.channel)} off: {r.result_name}", file=o), out)
        elif args.command == "ui":
            return cmd_ui(args, client, board, out, stop)
        return 0
    except KeyboardInterrupt:
        return 130
    except P.VersionMismatch as e:
        print(f"protocol version mismatch, stopping: {e}", file=sys.stderr)
        return 4
    except (BenchError, P.ProtocolError, OSError, FileExistsError) as e:
        print(f"error: {e}", file=sys.stderr)
        return 1
    finally:
        client.close()
        client.t.close()


def cmd_ui(args, client, board, out, stop) -> int:
    from bench_web import BenchApp, make_server  # noqa: PLC0415
    app = BenchApp(client, rate_hz=args.rate, history_s=args.history, record_dir=args.record_dir,
                   port_name="simulator" if board else args.port, sim_board=board)
    app.start()
    server = make_server(app, args.http_port)
    url = f"http://127.0.0.1:{server.server_port}/"
    print(f"DAQ bench UI: {url} (Ctrl-C to stop; DAC outputs are turned off on exit)", file=out,
          flush=True)
    if not args.no_browser:
        webbrowser.open(url)
    t = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.25}, daemon=True)
    t.start()
    try:
        while not stop.wait(0.25):
            pass
    finally:
        server.shutdown()
        server.server_close()
        app.close()
    return 0


def desktop_start(args) -> tuple[str | None, str]:
    """(port to connect at start, or None; a line for the UI's status). The
    UI opens even when no ST-Link is found, with a port picker and Rescan."""
    if args.simulate:
        return "simulator", "simulator"
    if args.port:
        return args.port, f"using {args.port} (--port)"
    try:
        choice = bench_discover.discover(args.serial, interactive=False)
    except (bench_discover.DiscoveryError, RuntimeError) as e:
        return None, str(e)
    return choice.port.device, f"using {choice.port.label()} ({choice.reason})"


def cmd_desktop(args, out) -> int:
    try:
        import bench_qt  # noqa: PLC0415
    except ImportError as e:
        print(f"the desktop UI needs PySide6, pyqtgraph and numpy ({e}). Run without --no-venv so "
              "daq_bench.py installs them into the repository's .venv, or use `ui --web`.",
              file=sys.stderr)
        return 1
    from bench_app import BenchApp  # noqa: PLC0415

    def make_app(port: str) -> BenchApp:
        """A session on `port` ("simulator" for the built-in model)."""
        if port == "simulator":
            board = SimBoard()
            client = BenchClient(SimulatorTransport(board), args.timeout, args.retries)
        else:
            board = None
            client = BenchClient(SerialTransport(port), args.timeout, args.retries)
        return BenchApp(client, rate_hz=args.rate, history_s=args.history, record_dir=args.record_dir,
                        port_name="simulator" if board else port, sim_board=board)

    port, note = desktop_start(args)
    print(note, file=sys.stderr, flush=True)
    return bench_qt.run_gui(make_app, port, note, simulate=args.simulate,
                            record_dir=args.record_dir, history_s=args.history, out=out)


def _interrupt(*_):
    raise KeyboardInterrupt


def main(argv=None) -> int:
    # SIGTERM exits like Ctrl-C, so held outputs are turned off on the way out.
    if hasattr(signal, "SIGTERM"):
        signal.signal(signal.SIGTERM, _interrupt)
    try:
        return run(argv)
    except KeyboardInterrupt:
        return 130


if __name__ == "__main__":
    import venv_bootstrap  # noqa: E402
    raise SystemExit(main(venv_bootstrap.ensure_and_reexec(Path(__file__).resolve(), sys.argv[1:])))

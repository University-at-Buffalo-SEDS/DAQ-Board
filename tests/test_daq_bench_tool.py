"""Host tool for the ST-Link bench link (tools/daq_bench): codec, simulator,
client, CLI, the UI-independent session (bench_app), the venv bootstrap and
the web UI endpoints. Standard library only: no hardware, pyserial or Qt
(the desktop UI and its numpy plot code are in test_daq_bench_gui.py)."""
import contextlib
import io
import json
import math
import struct
import sys
import tempfile
import threading
import unittest
import urllib.error
import urllib.request
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools/daq_bench"
if str(TOOL) not in sys.path:
    sys.path.insert(0, str(TOOL))

import protocol as P  # noqa: E402
from bench_client import BenchClient, BenchError  # noqa: E402
from bench_sim import SimBoard, SimulatorTransport  # noqa: E402
from bench_transport import LoopbackTransport  # noqa: E402
import bench_app  # noqa: E402
import bench_discover as D  # noqa: E402
import bench_waveforms as W  # noqa: E402
import bench_web  # noqa: E402
import venv_bootstrap  # noqa: E402
import daq_bench  # noqa: E402


class FakeClock:
    def __init__(self, t=100.0):
        self.t = t

    def __call__(self):
        return self.t

    def sleep(self, dt):
        self.t += max(dt, 0.0005)


def sim(clock=None, **board_kw):
    clock = clock or FakeClock()
    board = SimBoard(**board_kw)
    transport = SimulatorTransport(board, clock=clock, sleep=clock.sleep)
    client = BenchClient(transport, timeout=0.3, retries=1, clock=clock, keepalive_thread=False)
    return client, board, clock


def sample_fixture():
    mcp = [P.McpEntry(ch, P.MCP_VALID | (P.MCP_OVER_HIGH if ch == 6 else 0), ch % 3,
                      None if ch == 3 else ch * 10, -ch * 1000 if ch % 2 else ch * 1000,
                      0.25 * ch, 0.5 * ch, 1.5 * ch)
           for ch in (0, 1, 2, 3, 4, 5, 6, 7, 9)]
    return P.Sample(1234, 56, 27.5, 3.25, mcp, [float(i) / 4 for i in range(17)],
                    [1.0, None], [0.998046875, None])


def minor1_info():
    i = P.default_info()
    i.minor, i.wave_mask, i.wave_flags = 1, 0xFF, 3
    i.frequency_hz, i.noise_rate_hz = (P.f32(0.01), 10000.0), (1.0, 200000.0)
    i.steps, i.dwell_ms, i.sweep_ms, i.duty_q16 = (2, 256), (10, 20000), (100, 600000), (656, 64880)
    return i


def acq_fixture(**kw):
    a = dict(ready=P.PART_ADC, tried=P.PART_ADC | P.PART_MCP, mcp_engine_state=0, mcp_dma_busy=False,
             mcp_recovery_needed=False, board_init_status=4, mcp_init_status=2, en12v_readback=1,
             sample_status=0, mcp_last_status=None, init_attempts=3, init_failures=3, sample_ok=500,
             sample_fail=0, retry_in_ms=400, mcp_sample_age_ms=None, analog_sample_age_ms=40,
             mcp_frames=0, mcp_scans_timed_out=0, mcp_status_faults=0, mcp_recoveries=0,
             mcp_recovery_failures=0, mcp_dma_timeouts=0)
    a.update(kw)
    return P.AcqStatus(**a)


def wave_fixture():
    return [P.WaveStatus(P.WAVE_SINE, 0, 0x04, 0, 16384, 0, 3000, 0.5, 1.0, 10.0, 0.0, 10.0, 0, 0),
            P.WaveStatus(0, 0, 0, 0, 0, 0, 0, 0.0, 0.0, 0.0, 0.0, 0.0, 0, 0)]


class Minor1Tests(unittest.TestCase):
    def test_sample_reasons_and_commanded_levels(self):
        s = sample_fixture()
        s.mcp[0] = P.McpEntry(0, 0, 1, None, 0, None, None, None, P.REASON_MCP_FAULT)
        s.minor, s.acq_ready, s.dac_active, s.dac_setpoint_v = 1, P.PART_ADC, 1, [1.25, None]
        raw = P.encode_sample(s)
        self.assertEqual(len(raw), P.SAMPLE_BYTES)
        back = P.parse_sample(raw)
        self.assertEqual(back, s)
        self.assertEqual(back.mcp[0].reason_name, "MCP3564R fault")
        old = P.parse_sample(raw[:P.SAMPLE_BASE_BYTES])  # a 2.0 board
        self.assertEqual((old.minor, old.dac_setpoint_v), (0, [None, None]))
        self.assertEqual(P.McpEntry(0, 0, 0, None, 0, None, None, None).reason_name,
                         "no value (board does not report why)")

    def test_set_wave_round_trip_and_host_checks(self):
        w = P.SetWave(channel=1, enable=True, waveform=P.WAVE_CHIRP, amplitude_v=0.5, offset_v=1.0,
                      frequency_hz=10.0, frequency_stop_hz=1000.0, sweep_ms=10000, phase_q16=P.phase_q16(90),
                      flags=P.FLAG_LOG_SWEEP, lease_ms=3000, request_id=7)
        raw = P.build_set_wave(w)
        self.assertEqual(len(raw), P.SET_WAVE_BYTES)
        self.assertEqual(P.parse_set_wave(raw), w)
        self.assertEqual(P.phase_q16(90), 16384)
        self.assertEqual(P.duty_q16(25), 16384)
        info = minor1_info()
        P.check_wave(w, info)
        for bad in (P.SetWave(0, True, P.WAVE_SINE, amplitude_v=0.95, offset_v=1.1),   # 2.05 V peak
                    P.SetWave(0, True, P.WAVE_SINE, amplitude_v=-0.1, offset_v=1.0),
                    P.SetWave(0, True, P.WAVE_DC, offset_v=2.01)):
            with self.assertRaises(P.LimitError):
                P.check_wave(bad, info)
        P.check_wave(P.SetWave(0, True, P.WAVE_SQUARE, amplitude_v=0.9, offset_v=1.05), info)  # 0.15..1.95
        with self.assertRaises(P.ProtocolError):
            P.build_set_wave(P.SetWave(0, True, 8, offset_v=1.0, request_id=1))  # arbitrary
        with self.assertRaises(P.ProtocolError):
            P.waveform_number("ramp")
        self.assertEqual(P.waveform_number("Staircase"), P.WAVE_STAIRCASE)

    def test_acquisition_problem_text(self):
        spi = P.acquisition_problems(acq_fixture(ready=0, board_init_status=1))
        self.assertEqual(spi[0][0], "STM32 analog acquisition not running: STM32 ADC1 calibration failed")
        self.assertEqual(spi[1][0], "acquisition not running: MCP3564R device setup failed "
                                    "(SPI transfer error/timeout in HAL)")
        self.assertIn("Next retry in 0.4 s", spi[1][1])
        mcp_only = P.acquisition_problems(acq_fixture())
        self.assertEqual([m[0] for m in mcp_only], ["MCP3564R not running: MCP3564R device setup failed "
                                                    "(SPI transfer error/timeout in HAL)"])
        absent = P.acquisition_problems(acq_fixture(mcp_init_status=3, mcp_last_status=0xFF))
        self.assertTrue(absent[0][0].startswith("MCP3564R not running: MCP3564R did not answer"))
        self.assertIn("0xFF", absent[0][1])
        adc = P.acquisition_problems(acq_fixture(ready=P.PART_MCP, board_init_status=1))
        self.assertEqual(adc[0][0], "STM32 analog acquisition not running: STM32 ADC1 calibration failed")
        quiet = P.acquisition_problems(acq_fixture(ready=3, mcp_init_status=0, mcp_scans_timed_out=50))
        self.assertIn("DRDY", quiet[0][0])
        self.assertEqual(P.acquisition_problems(acq_fixture(ready=3, mcp_init_status=0,
                                                            mcp_sample_age_ms=2)), [])
        self.assertEqual(P.acquisition_problems(None), [])

    def test_cli_status_and_read_print_reasons(self):
        st = P.Status(99, False, False, 0xFF, 0, 3.3, 125, 2481, 0, 10, 2, [
            P.DacStatus(True, 1, 0, 0, 77, 1.0, 0.5, 0.5, 0),
            P.DacStatus(False, 0, 0, 0, 0, None, None, None, 0)], acq_fixture(ready=0, board_init_status=2),
            wave_fixture())
        out = io.StringIO()
        daq_bench.print_status(P.parse_status(P.encode_status(st)), out)
        text = out.getvalue()
        self.assertIn("acquisition: NOT running", text)
        self.assertIn("acquisition not running: MCP3564R device setup failed (SPI", text)
        self.assertIn("hint: SPI2/GPDMA", text)
        self.assertIn("waveform: sine offset 1.0000 V amplitude 0.5000 V", text)
        self.assertIn("[clamped: frequency]", text)
        s = sample_fixture()
        s.mcp[2] = P.McpEntry(2, 0, 0, None, 0, None, None, None, P.REASON_NOT_STARTED)
        s.minor, s.dac_setpoint_v = 1, [1.0, None]
        out = io.StringIO()
        daq_bench.print_sample(s, out)
        self.assertIn("CH2: pin - V", out.getvalue())
        self.assertIn("INVALID (acquisition not initialised)", out.getvalue())
        self.assertIn("OUT1 (P10 pin 5, PA5): commanded 1.0000 V (P10)", out.getvalue())
        self.assertIn("OUT2 (P10 pin 2, PA4): commanded - V (P10)", out.getvalue())
        out = io.StringIO()
        daq_bench.print_acquisition(None, out)
        self.assertIn("protocol 2.0", out.getvalue())

    def test_ui_capability_and_field_mapping(self):
        import bench_waveforms as W
        d = minor1_info().to_dict()
        self.assertEqual(W.supported_shapes(d), ["dc", "sine", "square", "triangle", "sawtooth",
                                                 "staircase", "chirp", "noise"])
        self.assertEqual(W.supported_shapes(P.default_info().to_dict()), [])  # a 2.0 board
        noise = {f.key: (f.lo, f.hi) for f in W.fields_for("noise", d)}
        self.assertEqual(noise["frequency_hz"], (1.0, 200000.0))
        stairs = {f.key: (f.lo, f.hi) for f in W.fields_for("staircase", d)}
        self.assertEqual((stairs["steps"], stairs["dwell_ms"]), ((2, 256), (10, 20000)))
        chirp = P.wave_from_values(1, "chirp", {"offset_v": 1.0, "amplitude_v": 0.5, "frequency_hz": 10.0,
                                                "stop_hz": 1000.0, "sweep_s": 10.0, "log_sweep": True,
                                                "phase_deg": 90.0}, 3000)
        self.assertEqual((chirp.waveform, chirp.frequency_stop_hz, chirp.sweep_ms, chirp.flags, chirp.phase_q16,
                          chirp.lease_ms, chirp.steps), (P.WAVE_CHIRP, 1000.0, 10000, P.FLAG_LOG_SWEEP, 16384, 3000, 0))
        sq = P.wave_from_values(0, "square", {"offset_v": 1.05, "amplitude_v": 0.9, "frequency_hz": 50.0,
                                              "duty_pct": 25.0, "ramp_down": True})
        self.assertEqual((sq.duty_q16, sq.flags, sq.lease_ms), (16384, 0, 0))
        st = P.wave_from_values(0, "staircase", {"offset_v": 1.0, "amplitude_v": 0.5, "steps": 4,
                                                 "dwell_ms": 250, "frequency_hz": 9.0})
        self.assertEqual((st.steps, st.dwell_ms, st.frequency_hz), (4, 250, 0.0))

    def test_hold_wave_sends_set_wave_and_renews_the_lease(self):
        client, _board, clock = sim()
        client.hello()
        client.info = minor1_info()
        client.info.minor = P.MINOR  # Board-output channel numbering (minor 3).
        sent = []

        def fake_request(type_, payload=b"", expect=None, retries=None):
            w = P.parse_set_wave(payload)
            sent.append((type_, expect, w))
            return P.Frame(P.VERSION, P.DAC_RESULT, 1, P.encode_dac_result(
                P.DacResult(w.channel, 0, True, w.offset_v, None, w.request_id, 0)))

        client.request = fake_request
        r = client.hold_wave(1, "sine", {"offset_v": 1.0, "amplitude_v": 0.5, "frequency_hz": 10.0})
        self.assertTrue(r.ok)
        self.assertEqual((sent[0][0], sent[0][1], sent[0][2].waveform, sent[0][2].lease_ms),
                         (P.SET_WAVE, P.DAC_RESULT, P.WAVE_SINE, 3000))
        clock.t += 1.1
        self.assertEqual(client.keepalive_tick(), 1)
        first, again = sent[0][2], sent[1][2]
        self.assertNotEqual(first.request_id, again.request_id)
        self.assertEqual((again.waveform, again.amplitude_v, again.frequency_hz), (first.waveform, 0.5, 10.0))
        with self.assertRaises(P.LimitError):
            client.hold_wave(0, "sine", {"offset_v": 1.9, "amplitude_v": 0.5, "frequency_hz": 1.0})

    def test_kg50_selection_codec_and_reasons(self):
        self.assertEqual(P.parse_set_kg50(P.build_set_kg50(1)), 1)
        with self.assertRaises(P.ProtocolError):
            P.build_set_kg50(2)
        r = P.parse_kg50_result(P.encode_kg50_result(P.Kg50Result(8, 1, False)))
        self.assertEqual((r.ok, r.result_name, r.requested), (False, P.RESULT_NAMES[8], 1))
        self.assertTrue(P.parse_kg50_result(bytes((0, 0, 1, 0))).durable)
        e = P.McpEntry(9, 0, 1, None, 0, None, None, None, P.REASON_NOT_SELECTED)
        self.assertTrue(e.reason_name.startswith("not selected: the KG50 input is P8 (CH1)"))
        s = sample_fixture()
        s.minor, s.kg50_input = 2, 0
        self.assertEqual(P.parse_sample(P.encode_sample(s)).kg50_input, 0)
        s.minor = 1  # a 2.1 board: byte 304 is reserved
        self.assertIsNone(P.parse_sample(P.encode_sample(s)).kg50_input)

    def test_cli_kg50_and_raw_volts_output(self):
        out = io.StringIO()
        st = P.Status(99, False, False, 0xFF, 0, 3.3, 125, 2481, 0, 10, 2, [
            P.DacStatus(False, 0, 0, 0, 0, None, None, None, 0)] * 2, acq_fixture(ready=3, mcp_init_status=0,
                                                                         mcp_sample_age_ms=1),
            wave_fixture(), P.BoardLoad(0, 0x1, 23.4, 1000, 1, 2, 0))
        daq_bench.print_status(st, out)
        self.assertIn("KG50 input: P8 (CH1, AMP2) (restored from flash); DAQ CPU 23.4 % over 1.0 s; "
                      "acquisition cycle 1 ms (worst 2 ms, period 2 ms), 0 overruns", out.getvalue())
        s = sample_fixture()
        s.mcp[0] = P.McpEntry(0, P.MCP_VALID, 1, 5, 123456, 0.0123, 0.0122, 12.5)
        s.mcp[6] = P.McpEntry(6, P.MCP_VALID, 2, 5, 222, 0.41, 4.51, 350.0)
        out = io.StringIO()
        daq_bench.print_sample(s, out)
        self.assertIn("CH0: 12.500 kg  raw 0.012200 V (ADC pin)  pin 0.012300 V  code 123456", out.getvalue())
        self.assertIn("CH6: 350.000 psi  raw 4.510000 V (connector)", out.getvalue())
        import bench_app
        row = bench_app.flatten(s)
        self.assertEqual((row["mcp0_v"], row["mcp0_code"], row["mcp6_v"]), (0.0122, 123456, 4.51))
        self.assertIn("mcp0_code", bench_app.CSV_COLUMNS)
        keys = [k["key"] for k in bench_app.series_keys()]
        self.assertEqual(keys.index("mcp0_v"), keys.index("mcp0_cal") + 1)
        self.assertTrue(next(k for k in bench_app.series_keys() if k["key"] == "mcp9_v")["show"])
        # A 2.1 board cannot switch the input: said plainly, nothing sent.
        client, _board, _clock = sim()
        client.hello()
        with self.assertRaises(BenchError):
            client.set_kg50("p6")

    def test_client_refuses_set_wave_on_2_0_firmware(self):
        client, _board, _clock = sim()
        client.hello()
        with self.assertRaises(BenchError):
            client.set_wave(P.SetWave(0, True, P.WAVE_SINE, amplitude_v=0.1, offset_v=1.0, frequency_hz=1.0))


class CodecTests(unittest.TestCase):
    def test_crc_matches_zlib_and_golden_frame(self):
        self.assertEqual(P.crc32(b"123456789"), 0xCBF43926)
        frame = P.encode_frame(P.HELLO, 7)
        self.assertEqual(frame, bytes.fromhex("a55a0201070000") + bytes([0x9D, 0xD5, 0x11, 0x01]))
        body = frame[2:-4]
        self.assertEqual(struct.unpack("<I", frame[-4:])[0], zlib.crc32(body))
        payload = P.build_stream(10)
        frame = P.encode_frame(P.STREAM, 7, payload)
        self.assertEqual(frame.hex(), "a55a02040702000a005070a473")

    def test_round_trip_every_message(self):
        info = P.default_info()
        self.assertEqual(P.parse_info(P.encode_info(info)), info)
        self.assertEqual(len(P.encode_info(info)), P.INFO_BASE_BYTES)  # minor 0: a 2.0 board
        info1 = minor1_info()
        self.assertEqual(len(P.encode_info(info1)), P.INFO_BYTES)
        self.assertEqual(P.parse_info(P.encode_info(info1)), info1)
        st = P.Status(99, True, False, 0xFF, 8, 3.3125, 125, 2481, 0, 10, 2, [
            P.DacStatus(True, 1, 0, 0, 77, 1.25, 0.625244140625, 0.62353515625, 776),
            P.DacStatus(False, 0, 6, 8, 78, None, None, None, 0)])
        raw = P.encode_status(st)
        self.assertEqual(len(raw), P.STATUS_BASE_BYTES)  # a 2.0 board: no acquisition block
        self.assertEqual(P.parse_status(raw), st)
        st.acq, st.wave = acq_fixture(), wave_fixture()
        raw = P.encode_status(st)
        self.assertEqual(len(raw), P.STATUS_MINOR1_BYTES)  # a 2.1 board
        self.assertEqual(P.parse_status(raw), st)
        st.board = P.BoardLoad(1, 0x6, 12.5, 1002, 1, 3, 7)
        raw = P.encode_status(st)
        self.assertEqual(len(raw), P.STATUS_BYTES)
        back = P.parse_status(raw)
        self.assertEqual(back, st)
        self.assertEqual((back.board.kg50_input_name, back.board.kg50_source_name),
                         ("P6 differential (CH9, PGA x16)", "set by the station, set by the bench"))
        s = sample_fixture()
        raw = P.encode_sample(s)
        self.assertEqual(len(raw), P.SAMPLE_BASE_BYTES)  # minor 0, as a 2.0 board sends it
        back = P.parse_sample(raw)
        self.assertEqual(back, s)
        self.assertEqual(back.mcp[3].age_ms, None)
        self.assertTrue(back.mcp[6].over_high)
        self.assertEqual(back.mcp[8].channel, 9)
        self.assertEqual(len(back.analog_named), 17)
        r = P.DacResult(1, 7, True, 2.5, None, 42, 0)
        self.assertEqual(P.parse_dac_result(P.encode_dac_result(r)), r)
        sd = P.parse_set_dac(P.build_set_dac(1, True, 1.5, 2000, 9))
        self.assertEqual((sd.channel, sd.enable, sd.lease_ms, sd.volts, sd.request_id), (1, True, 2000, 1.5, 9))
        self.assertEqual(P.parse_stream(P.build_stream(20)), 20)
        e = P.parse_error(P.encode_error(1, P.HELLO, 1))
        self.assertEqual((e.code, e.request_type, e.board_version), (1, P.HELLO, 1))
        for t, payload in ((P.HELLO, b""), (P.SAMPLE, P.encode_sample(s)), (P.ERROR, b"\x05\x05\x01")):
            frames = P.Decoder().feed(P.encode_frame(t, 200, payload))
            self.assertEqual(frames, [P.Frame(P.VERSION, t, 200, payload)])

    def test_strict_lengths(self):
        with self.assertRaises(P.ProtocolError):
            P.encode_frame(P.READ, 1, bytes(P.PAYLOAD_MAX + 1))
        big = P.encode_frame(P.READ, 1, bytes(P.PAYLOAD_MAX))
        self.assertEqual(len(P.Decoder().feed(big)[0].payload), P.PAYLOAD_MAX)
        for parse, n in ((P.parse_dac_result, P.DAC_RESULT_BYTES),
                         (P.parse_error, P.ERROR_BYTES), (P.parse_set_dac, P.SET_DAC_BYTES),
                         (P.parse_set_wave, P.SET_WAVE_BYTES), (P.parse_stream, P.STREAM_BYTES)):
            for bad in (n - 1, n + 1):
                with self.assertRaises(P.ProtocolError, msg=parse.__name__):
                    parse(bytes(bad))
        # Extended replies: the 2.0 length, or the minor-1 length and longer
        # (a later minor appends); anything between is refused.
        for parse, base, full in ((P.parse_info, P.INFO_BASE_BYTES, P.INFO_BYTES),
                                  (P.parse_status, P.STATUS_BASE_BYTES, P.STATUS_MINOR1_BYTES),
                                  (P.parse_sample, P.SAMPLE_BASE_BYTES, P.SAMPLE_BYTES)):
            for bad in (base - 1, base + 1, full - 1):
                with self.assertRaises(P.ProtocolError, msg=parse.__name__):
                    parse(bytes(bad))
        for n in (P.INFO_BYTES, P.INFO_BYTES + 4):
            P.parse_info(bytes(n))
        with self.assertRaises(P.ProtocolError):
            P.build_stream(21)
        with self.assertRaises(P.ProtocolError):
            P.build_set_dac(0, True, 1.0, 3000, 0)  # Request id 0.
        with self.assertRaises(P.ProtocolError):
            P.build_set_dac(2, True, 1.0, 3000, 1)

    def test_resync_over_garbage_corruption_and_split_delivery(self):
        good1 = P.encode_frame(P.INFO, 1, P.encode_info(P.default_info()))
        good2 = P.encode_frame(P.STATUS, 2, bytes(P.STATUS_BYTES))
        corrupt = bytearray(P.encode_frame(P.READ, 3))
        corrupt[-1] ^= 0xFF
        too_long = b"\xA5\x5A\x01\x03\x04" + struct.pack("<H", P.PAYLOAD_MAX + 1)
        # A sync pair hidden inside a frame whose CRC fails must still be found.
        nested = bytearray(P.encode_frame(P.HELLO, 9, b"xx" + good2))
        nested[-2] ^= 1
        stream = b"\x00\xA5\x13garbage\xA5" + good1 + bytes(corrupt) + too_long + good2 + bytes(nested) + good1
        d = P.Decoder()
        frames = d.feed(stream)
        self.assertEqual([(f.type, f.seq) for f in frames],
                         [(P.INFO, 1), (P.STATUS, 2), (P.STATUS, 2), (P.INFO, 1)])
        self.assertGreaterEqual(d.frames_bad, 3)
        self.assertEqual(d.frames_ok, 4)
        d2 = P.Decoder()
        split = [f for b in stream for f in d2.feed(bytes([b]))]
        self.assertEqual([(f.type, f.seq, f.payload) for f in split],
                         [(f.type, f.seq, f.payload) for f in frames])
        self.assertEqual((d2.frames_ok, d2.frames_bad), (d.frames_ok, d.frames_bad))
        d3 = P.Decoder()
        self.assertEqual(d3.feed(good1[:5]), [])
        self.assertEqual(len(d3.feed(good1[5:])), 1)

    def test_dac_limits_at_the_boundaries(self):
        limits = P.default_info()
        for ok in (0.10, 2.00, 1.0, 0.1000005, 2.0000005):
            P.check_dac_level(ok, limits)
            P.check_dac_level(ok, {"dac_min_v": 0.1, "dac_max_v": 2.0})
        for bad in (0.0999999 - 1e-6, 0.0999989, 2.0000011, math.nan, math.inf, -math.inf, 0.0, -1.0,
                    2.5, 1e300, "1.0", None):
            with self.assertRaises(P.LimitError, msg=repr(bad)):
                P.check_dac_level(bad, limits)
        # The task's named edge values against the board's 0.10..2.00.
        with self.assertRaises(P.LimitError):
            P.check_dac_level(2.0000011, limits)
        narrow = P.default_info()
        narrow.dac_min_v, narrow.dac_max_v = 0.5, 1.0
        with self.assertRaises(P.LimitError):
            P.check_dac_level(1.5, narrow)  # Limits come from INFO, not constants.

    def test_named_edge_value_below_minimum(self):
        # 0.0999999 V is 1e-7 below 0.10, inside the firmware's 1e-6 V
        # tolerance: the board accepts it, so the host does too.
        P.check_dac_level(0.0999999, P.default_info())
        with self.assertRaises(P.LimitError):
            P.check_dac_level(0.099998, P.default_info())


class VersionTests(unittest.TestCase):
    def test_reply_with_another_version_stops_the_client(self):
        lb = LoopbackTransport(echo=True)  # Our own request echoes back and is ignored.
        lb.inject(P.encode_frame(P.INFO, 1, P.encode_info(P.default_info()), version=1))
        client = BenchClient(lb, timeout=0.2, retries=0, keepalive_thread=False)
        with self.assertRaises(P.VersionMismatch):
            client.hello()
        with self.assertRaises(BenchError):
            client.status()  # Refuses to continue.

    def test_error_code_1_is_a_version_mismatch(self):
        lb = LoopbackTransport(echo=False)
        lb.inject(P.encode_frame(P.ERROR, 1, P.encode_error(P.ERR_VERSION, P.HELLO, 3)))
        with self.assertRaises(P.VersionMismatch):
            BenchClient(lb, timeout=0.2, retries=0, keepalive_thread=False).hello()

    def test_simulator_answers_a_foreign_version_with_error_1(self):
        board = SimBoard()
        board.rx(P.encode_frame(P.HELLO, 4, version=1), 0)
        frames = P.Decoder().feed(board.poll(1))
        self.assertEqual(frames[0].type, P.ERROR)
        self.assertEqual(P.parse_error(frames[0].payload).code, P.ERR_VERSION)
        client, board, _ = sim(reply_version=1)
        with self.assertRaises(P.VersionMismatch):
            client.hello()

    def test_loopback_echo_alone_times_out(self):
        client = BenchClient(LoopbackTransport(), timeout=0.05, retries=1, keepalive_thread=False)
        with self.assertRaises(BenchError):
            client.hello()


class SimulatorTests(unittest.TestCase):
    def test_silent_until_a_valid_frame(self):
        board = SimBoard()
        board.rx(b"\xA5\x5A\x01garbage" + bytes(range(256)), 0)
        self.assertEqual(board.poll(10), b"")
        board.rx(P.encode_frame(P.INFO, 1, P.encode_info(P.default_info())), 20)  # A reply type.
        self.assertEqual(board.poll(30), b"")
        board.rx(P.encode_frame(P.HELLO, 2), 40)
        self.assertEqual(P.Decoder().feed(board.poll(41))[0].type, P.INFO)

    def test_range_refusal_leaves_output_unchanged(self):
        client, board, _ = sim()
        self.assertTrue(client.set_dac(0, 1.0).ok)
        rid = client.next_request_id()
        f = client.request(P.SET_DAC, P.build_set_dac(0, True, 2.5, 0, rid))  # Bypasses the host check.
        r = P.parse_dac_result(f.payload)
        self.assertEqual(r.result, P.RESULT_OUT_OF_RANGE)
        self.assertIsNone(r.applied_v)
        st = client.status().dac[0]
        self.assertTrue(st.active)
        self.assertAlmostEqual(st.setpoint_v, 1.0, places=6)  # Connector volts.
        self.assertEqual(st.code, 1241)  # Pin 1.00 V at gain 1.
        with self.assertRaises(P.LimitError):
            client.set_dac(0, 2.0000011)

    def test_network_up_refuses_and_turns_bench_outputs_off(self):
        client, board, _ = sim()
        self.assertTrue(client.set_dac(1, 1.5).ok)
        board.set_network_up(True)
        st = client.status()
        self.assertTrue(st.network_up)
        self.assertEqual(st.bench_gate, P.RESULT_REFUSED_NETWORK)
        self.assertFalse(st.dac[1].active)
        self.assertEqual(st.dac[1].off_reason, 6)
        self.assertEqual(P.OFF_REASONS[st.dac[1].off_reason], "network")
        r = client.set_dac(1, 1.5)
        self.assertEqual(r.result, 8)
        self.assertFalse(client.status().dac[1].active)
        board.set_network_up(False)
        self.assertTrue(client.set_dac(1, 1.5).ok)

    def test_lease_expiry(self):
        client, board, clock = sim()
        self.assertTrue(client.set_dac(0, 0.5, lease_ms=1000).ok)
        clock.t += 0.9
        self.assertTrue(client.status().dac[0].active)
        clock.t += 0.2
        d = client.status().dac[0]
        self.assertFalse(d.active)
        self.assertEqual(d.off_reason, 4)

    def test_session_timeout_goes_silent_and_turns_off(self):
        client, board, clock = sim()
        self.assertTrue(client.set_dac(0, 1.2, lease_ms=10000).ok)
        client.stream_start(20)
        self.assertTrue(client.poll_samples(0.2))
        clock.t += 5.1
        self.assertEqual(client.t.read(0.5), b"")  # Session over: no stream, nothing sent.
        self.assertFalse(board.active)
        self.assertFalse(board.dac[0].active)
        self.assertEqual(board.session_ends, 1)
        client.stream_seq = None
        self.assertFalse(client.status().dac[0].active)  # A new request opens a new session.

    def test_dac_service_delay_and_busy(self):
        client, board, clock = sim(dac_service_ms=50)
        self.assertTrue(client.set_dac(0, 1.0).ok)
        board.rx(P.encode_frame(P.SET_DAC, 1, P.build_set_dac(0, True, 1.0, 0, 5)) +
                 P.encode_frame(P.SET_DAC, 2, P.build_set_dac(0, True, 1.0, 0, 6)), client.t.now_ms())
        frames = P.Decoder().feed(client.t.read(0.01))
        self.assertEqual(frames[0].type, P.ERROR)
        self.assertEqual(P.parse_error(frames[0].payload).code, P.ERR_BUSY)

    def test_loopback_on_analog_channel_and_readback(self):
        client, board, _ = sim()
        client.set_dac(0, 1.5)
        s = client.read()
        # At gain 1, 1.5 V at the connector is 1.5 V at the pin: floor(1.5 * 4095 / 3.3 + 0.5).
        self.assertEqual(board.dac[0].code, 1861)
        self.assertAlmostEqual(s.dac_output_v[0], 1861 * 3.3 / 4095, places=5)
        self.assertAlmostEqual(s.dac_readback_v[0], 1.5, delta=0.01)  # Pin volts.
        self.assertAlmostEqual(s.analog_named["SAR_IN1"], 1.5, delta=0.02)  # Jumper from P10.
        self.assertIsNone(s.dac_output_v[1])
        kg = [client.read().mcp[0].calibrated for _ in range(20)]
        self.assertTrue(5 < min(kg) and max(kg) < 20 and len(set(kg)) > 1)  # Noisy load cell.


class ClientTests(unittest.TestCase):
    def test_board_numbered_dac_only(self):
        """Minor 3: channel c is board output OUTc+1. An older board numbers
        the DAC by MCU channel (0 = PA4 = P10 pin 2), so the tool never drives
        it; turning outputs off still works."""
        for minor in (0, 1, 2):
            info = P.current_info()
            info.minor = minor
            client, board, _clock = sim(info=info)
            with self.assertRaisesRegex(BenchError, "numbers the DAC by MCU channel"):
                client.hold(0, 1.0)
            with self.assertRaises(BenchError):
                client.hold_wave(1, "sine", {"offset_v": 1.0, "amplitude_v": 0.2, "frequency_hz": 1.0})
            self.assertFalse(board.dac[0].active or board.dac[1].active)
            self.assertEqual(board.dac[0].bench_request_id, 0)
            self.assertTrue(client.off(0).ok)
        client, board, _clock = sim()
        self.assertEqual(client.hello().minor, P.BOARD_OUTPUT_MINOR)
        self.assertTrue(client.hold(0, 1.0).ok and board.dac[0].active and not board.dac[1].active)
        client.close()

    def test_output_names_mirror_the_firmware_map(self):
        # Core/Inc/daq_dac_map.h owns the mapping; the tool mirrors it.
        import re
        header = (ROOT / "Core/Inc/daq_dac_map.h").read_text()
        rows = re.findall(r"\{\.mcu_channel = (\d)U, \.mcu_pin = (\d)U, \.p10_pin = (\d)U\}", header)
        self.assertEqual([(f"PA{pin}", int(p10)) for _mcu, pin, p10 in rows],
                         [(o.mcu_pin, o.p10_pin) for o in P.DAC_OUTPUTS])
        self.assertEqual([P.dac_label(c) for c in range(P.DAC_CHANNELS)],
                         ["OUT1 (P10 pin 5, PA5)", "OUT2 (P10 pin 2, PA4)"])
        proto = (ROOT / "Core/Inc/daq_bench_proto.h").read_text()
        self.assertIn(f"#define DAQ_BENCH_MINOR {P.MINOR}U", proto)
        labels = {k["key"]: k["label"] for k in bench_app.series_keys()}
        self.assertEqual(labels["dac0_cmd_v"], "OUT1 commanded (P10 pin 5)")
        self.assertEqual(labels["dac1_rb_v"], "OUT2 readback (P10 pin 2)")
        self.assertIn("0 = OUT1 (P10 pin 5, PA5), 1 = OUT2 (P10 pin 2, PA4)", daq_bench.CHANNEL_HELP)

    def test_hold_keepalive_and_off_on_close(self):
        client, board, clock = sim()
        r = client.hold(0, 1.0, lease_ms=1500)
        self.assertTrue(r.ok)
        ids = {board.dac[0].bench_request_id}
        for _ in range(12):  # 6 s, four leases.
            clock.t += 0.5
            client.keepalive_tick()
            ids.add(board.dac[0].bench_request_id)
            self.assertTrue(client.status().dac[0].active)
        self.assertGreaterEqual(len(ids), 10)  # A fresh request id each time (~every 0.5 s).
        self.assertEqual(client.holds[0].interval_s, 0.5)
        client.close()
        d = client.status().dac[0]
        self.assertFalse(d.active)
        self.assertEqual(d.off_reason, 1)

    def test_hold_dropped_when_network_comes_up(self):
        client, board, clock = sim()
        client.hold(1, 1.0)
        board.set_network_up(True)
        clock.t += 1.1
        client.keepalive_tick()
        self.assertNotIn(1, client.holds)
        self.assertEqual(client.events[-1]["kind"], "refused")

    def test_keepalive_thread_real_time(self):
        board = SimBoard()
        client = BenchClient(SimulatorTransport(board), timeout=0.3)
        try:
            client.hello()
            client.hold(0, 0.8, lease_ms=1000)
            first = board.dac[0].bench_request_id
            threading.Event().wait(0.8)
            self.assertNotEqual(board.dac[0].bench_request_id, first)
            self.assertTrue(board.dac[0].active)
        finally:
            client.close()
        self.assertFalse(board.dac[0].active)

    def test_retry_after_a_lost_reply(self):
        client, board, clock = sim()

        class Lossy:
            def __init__(self, inner):
                self.inner, self.drop = inner, 1

            def write(self, data):
                if self.drop:
                    self.drop -= 1
                    return
                self.inner.write(data)

            def read(self, timeout):
                return self.inner.read(timeout)

        client.t = Lossy(client.t)
        self.assertEqual(client.hello().dac_code_hi, 2481)

    def test_stream_keeps_the_session_alive(self):
        client, board, clock = sim()
        client.stream_start(10)
        got = 0
        for _ in range(100):  # ~10 s of fake time.
            got += len(client.poll_samples(0.1))
        self.assertTrue(board.active)
        self.assertGreater(got, 50)
        client.stream_stop()


class CliTests(unittest.TestCase):
    def run_cli(self, *argv):
        out = io.StringIO()
        err = io.StringIO()
        old = sys.stderr
        sys.stderr = err
        try:
            rc = daq_bench.run(["--simulate", *argv], out=out)
        finally:
            sys.stderr = old
        return rc, out.getvalue(), err.getvalue()

    def test_commands(self):
        rc, out, _ = self.run_cli("info")
        self.assertEqual(rc, 0)
        self.assertIn("0.10..2.00 V", out)
        rc, out, _ = self.run_cli("--json", "status")
        self.assertEqual(json.loads(out)["bench_gate"], 0)
        rc, out, _ = self.run_cli("read")
        self.assertIn("CH9", out)
        rc, out, _ = self.run_cli("set-dac", "--channel", "1", "--volts", "1.25", "--hold", "0")
        self.assertEqual(rc, 0)
        self.assertIn("OUT2: ok", out)
        rc, out, _ = self.run_cli("set-dac", "--channel", "0", "--volts", "0.5", "--hold", "0.2")
        self.assertEqual(rc, 0)
        rc, out, _ = self.run_cli("off")
        self.assertEqual(out.count("off: ok"), 2)

    def test_out_of_range_is_refused_before_sending(self):
        for v in ("2.5", "0.05", "nan", "inf"):
            rc, out, err = self.run_cli("set-dac", "--channel", "0", "--volts", v)
            self.assertEqual(rc, 2, v)
            self.assertIn("nothing sent", err)

    def test_stream_and_exclusive_csv(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / "rec.csv"
            rc, out, _ = self.run_cli("--json", "stream", "--rate", "20", "--count", "3", "--csv", str(path))
            self.assertEqual(rc, 0)
            self.assertEqual(len(out.splitlines()), 3)
            lines = path.read_text().splitlines()
            self.assertEqual(len(lines), 4)
            self.assertTrue(lines[0].startswith("host_time,uptime_ms,counter,"))
            rc, _, err = self.run_cli("stream", "--count", "1", "--csv", str(path))
            self.assertEqual(rc, 1)
            self.assertEqual(len(path.read_text().splitlines()), 4)  # Not overwritten.

    def test_a_command_is_required(self):
        old = sys.stderr
        sys.stderr = io.StringIO()
        try:
            with self.assertRaises(SystemExit):
                daq_bench.parse_args([])
            self.assertIn("a command is required", sys.stderr.getvalue())
        finally:
            sys.stderr = old

class AppTests(unittest.TestCase):
    """bench_app: rows, series, CSV export of a window, without a UI."""

    def make_app(self, rows=0, start_ms=10_000, period_ms=50):
        client, board, clock = sim()
        app = bench_app.BenchApp(client, rate_hz=20, history_s=60, sim_board=board)
        s = sample_fixture()
        for i in range(rows):
            s.uptime_ms = start_ms + i * period_ms
            s.counter = i
            app.add_sample(s)
        return app

    def test_series_cover_every_channel_with_units(self):
        keys = {k["key"]: k for k in bench_app.series_keys({0: "kg", 6: "psi", 2: "V"})}
        for ch in (0, 1, 2, 3, 4, 5, 6, 7, 9):
            self.assertIn(f"mcp{ch}_cal", keys)
            self.assertIn(f"mcp{ch}_pin", keys)
        for name, unit in zip(P.ANALOG_NAMES, P.ANALOG_UNITS):
            self.assertEqual(keys[name]["unit"], unit)
        self.assertEqual(keys["mcp0_cal"]["unit"], "kg")
        self.assertEqual(keys["mcp6_cal"]["unit"], "psi")
        order = list(keys)
        for c in (0, 1):
            # No overlays: a readback is paired with (and charted right after)
            # its commanded series; the set point stays a CSV column of its own.
            self.assertNotIn("setpoint", keys[f"dac{c}_cmd_v"])
            self.assertNotIn("setpoint", keys[f"dac{c}_rb_v"])
            self.assertEqual(keys[f"dac{c}_rb_v"]["pair"], f"dac{c}_cmd_v")
            self.assertEqual(order.index(f"dac{c}_rb_v"), order.index(f"dac{c}_cmd_v") + 1)
            self.assertTrue(keys[f"dac{c}_cmd_v"]["show"] and keys[f"dac{c}_rb_v"]["show"])
            for col in (f"dac{c}_cmd_v", f"dac{c}_rb_v", f"dac{c}_set_v"):
                self.assertIn(col, bench_app.CSV_COLUMNS)
        self.assertFalse([k for k in keys.values() if "setpoint" in k])
        self.assertEqual(bench_app.COLUMNS[:4], ["n", "host_time", "uptime_ms", "counter"])
        self.assertEqual(len(set(bench_app.COLUMNS)), len(bench_app.COLUMNS))

    def test_flatten_dac_connector_volts_and_setpoint(self):
        row = bench_app.flatten(sample_fixture(), 2.0, [1.25, None])
        self.assertEqual(row["dac0_cmd_v"], 2.0)
        self.assertEqual(row["dac0_rb_v"], 0.998046875 * 2)
        self.assertEqual(row["dac0_set_v"], 1.25)
        self.assertIsNone(row["dac1_cmd_v"])
        self.assertIsNone(row["dac1_set_v"])
        self.assertIsNone(bench_app.flatten(sample_fixture())["dac0_cmd_v"])  # No INFO: no gain.

    def test_live_rows_carry_the_status_setpoint(self):
        client, board, clock = sim()
        app = bench_app.BenchApp(client, rate_hz=20, sim_board=board)
        app.start(poll_thread=False)
        self.assertTrue(client.hold(0, 1.25).ok)
        app.refresh_status()
        for _ in range(40):
            app.step(0.05)
        row = app.history[-1]
        self.assertAlmostEqual(row["dac0_set_v"], 1.25, places=5)
        self.assertAlmostEqual(row["dac0_cmd_v"], 1.25, delta=0.002)
        self.assertIsNone(row["dac1_set_v"])
        client.close()

    def test_history_after_returns_only_new_rows(self):
        app = self.make_app(rows=50)
        self.assertEqual([r["n"] for r in app.history_after(45)["rows"]], [46, 47, 48, 49, 50])
        self.assertEqual(app.history_after(50)["rows"], [])
        self.assertEqual(len(app.history_after(0)["rows"]), 50)
        self.assertEqual(len(app.history_after(-5)["rows"]), 50)

    def test_export_window_end_and_clear(self):
        app = self.make_app(rows=200)  # 10.000 .. 19.950 s board uptime.
        rows = app.export_rows(seconds=2)
        self.assertEqual(rows[-1]["uptime_ms"], 19_950)
        self.assertEqual(rows[0]["uptime_ms"], 18_000)  # (end - 2 s, end].
        self.assertEqual(len(rows), 40)
        rows = app.export_rows(seconds=1, end_ms=15_000)  # A paused view.
        self.assertEqual((rows[0]["uptime_ms"], rows[-1]["uptime_ms"]), (14_050, 15_000))
        rows = app.export_rows(seconds=600, after=190)  # Cleared after row 190.
        self.assertEqual([r["n"] for r in rows], list(range(191, 201)))
        self.assertEqual(len(app.export_rows()), 200)

    def test_export_after_a_board_restart_keeps_the_new_time_base(self):
        app = self.make_app(rows=20, start_ms=50_000)
        s = sample_fixture()
        for i in range(5):
            s.uptime_ms = 100 + i * 50
            app.add_sample(s)
        rows = app.export_rows(seconds=600)
        self.assertEqual([r["uptime_ms"] for r in rows], [100, 150, 200, 250, 300])

    def test_csv_text_matches_the_recorder_format(self):
        app = self.make_app(rows=3)
        text = bench_app.csv_text(app.export_rows())
        lines = text.splitlines()
        self.assertEqual(lines[0].split(","), bench_app.CSV_COLUMNS)
        self.assertEqual(len(lines), 4)
        first = dict(zip(bench_app.CSV_COLUMNS, lines[1].split(",")))
        self.assertEqual(first["uptime_ms"], "10000")
        self.assertEqual(first["SAR_IN2"], "0.25")
        self.assertEqual(first["dac1_out"], "")  # None -> empty cell.
        host = float(first["host_time"])
        self.assertLess(abs(host - app.history[0]["host_time"]), 0.001)
        with tempfile.TemporaryDirectory() as d:
            rec = bench_app.Recorder(Path(d) / "r.csv")
            for r in app.history:
                rec.write(r)
            rec.close()
            self.assertEqual((Path(d) / "r.csv").read_text().splitlines()[0], lines[0])


def port(dev, vid=None, pid=None, sn=None, product=None, desc="", maker=None):
    return D.PortInfo(dev, desc, vid, pid, sn, maker, product)


V3 = dict(vid=0x0483, pid=0x374E, product="STLINK-V3", maker="STMicroelectronics")


class DiscoveryTests(unittest.TestCase):
    """ST-Link discovery on fake list_ports data (no serial port is opened)."""

    def test_recognises_stlinks_only(self):
        yes = [port("/dev/ttyACM0", **V3),
               port("COM5", 0x0483, 0x3754),                             # V3 without MSD.
               port("/dev/cu.usbmodem1", 0x0483, 0x9999, product="STLINK-V3PWR"),
               port("COM7", desc="STMicroelectronics STLink Virtual COM Port (COM7)")]
        no = [port("/dev/ttyUSB0", 0x10C4, 0xEA60, product="CP2102 USB to UART"),
              port("/dev/ttyACM1", 0x2E8A, 0x000A, product="Pico"),
              port("/dev/ttyS0", desc="ttyS0"),
              port("/dev/ttyACM2", 0x1234, 0x5678, product="ST-LINK clone by someone else")]
        self.assertTrue(all(p.is_stlink for p in yes))
        self.assertFalse(any(p.is_stlink for p in no))

    def test_none(self):
        for plat, hint in (("linux", "dialout"), ("darwin", "cu.usbmodem"), ("win32", "STSW-LINK009")):
            with self.assertRaises(D.DiscoveryError) as cm:
                D.choose([port("/dev/ttyUSB0", 0x10C4, 0xEA60)], platform=plat)
            msg = str(cm.exception)
            self.assertIn("No ST-Link", msg)
            self.assertIn(hint, msg)
            self.assertIn("/dev/ttyUSB0", msg)  # Lists what is there.
            self.assertIn("STDC14", msg)
        with self.assertRaises(D.DiscoveryError):
            D.choose([])

    def test_one(self):
        ports = [port("/dev/ttyUSB0", 0x10C4, 0xEA60), port("/dev/ttyACM3", sn="0042", **V3)]
        c = D.choose(ports, probe=lambda d: self.fail("one ST-Link is not probed"))
        self.assertEqual(c.port.device, "/dev/ttyACM3")
        self.assertIn("only ST-Link", c.reason)

    def test_many(self):
        ports = [port("/dev/ttyACM0", sn="AAA1", **V3), port("/dev/ttyACM1", sn="BBB2", **V3)]
        # --serial (exact, prefix, or the device name).
        self.assertEqual(D.choose(ports, serial="BBB2").port.device, "/dev/ttyACM1")
        self.assertEqual(D.choose(ports, serial="aaa").port.device, "/dev/ttyACM0")
        self.assertEqual(D.choose(ports, serial="/dev/ttyACM1").port.device, "/dev/ttyACM1")
        with self.assertRaises(D.DiscoveryError) as cm:
            D.choose(ports, serial="ZZZ")
        self.assertIn("AAA1", str(cm.exception))
        # The only one that answers as a DAQ; a probe that raises is "no".
        def probe(dev):
            if dev == "/dev/ttyACM0":
                raise OSError("busy")
            return True
        c = D.choose(ports, probe=probe)
        self.assertEqual(c.port.device, "/dev/ttyACM1")
        self.assertIn("answers as a DAQ", c.reason)
        # Both (or neither) answer: the remembered one, else ask, else fail with a list.
        both = lambda d: True  # noqa: E731
        c = D.choose(ports, probe=both, remembered={"device": "/dev/ttyACM9", "serial_number": "BBB2"})
        self.assertEqual(c.port.device, "/dev/ttyACM1")  # Same probe, new device name.
        c = D.choose(ports, probe=lambda d: False, ask=lambda cands: cands[0])
        self.assertEqual((c.port.device, c.reason), ("/dev/ttyACM0", "chosen"))
        with self.assertRaises(D.DiscoveryError) as cm:
            D.choose(ports, probe=both, ask=None)
        self.assertIn("--serial", str(cm.exception))
        self.assertIn("/dev/ttyACM1", str(cm.exception))

    def test_terminal_prompt(self):
        cands = [port("/dev/ttyACM0", sn="A", **V3), port("/dev/ttyACM1", sn="B", **V3)]

        class Tty(io.StringIO):
            def isatty(self):
                return True
        self.assertEqual(D.ask_terminal(cands, Tty("x\n9\n2\n"), io.StringIO()).device, "/dev/ttyACM1")
        self.assertIsNone(D.ask_terminal(cands, io.StringIO("1\n"), io.StringIO()))  # Not a terminal.

    def test_from_pyserial_and_remembered_port(self):
        from types import SimpleNamespace
        fake = [SimpleNamespace(device="COM9", description="STLink Virtual COM Port", vid=0x0483,
                                pid=0x374E, serial_number="SN9", manufacturer="STMicroelectronics",
                                product=None),
                SimpleNamespace(device="COM1", description="Communications Port", vid=None, pid=None,
                                serial_number=None, manufacturer=None, product=None)]
        ports = D.list_all(lambda: fake)
        self.assertEqual([p.device for p in ports], ["COM1", "COM9"])
        self.assertEqual(D.stlinks(ports)[0].serial_number, "SN9")
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / "sub" / "config.json"
            self.assertIsNone(D.load_remembered(cfg))
            D.remember(ports[1], cfg)
            self.assertEqual(D.load_remembered(cfg), {"device": "COM9", "serial_number": "SN9",
                                                      "product": None})
            cfg.write_text("not json")
            self.assertIsNone(D.load_remembered(cfg))

    def test_config_locations(self):
        self.assertEqual(D.config_path({"DAQ_BENCH_CONFIG": "/x/c.json"}), Path("/x/c.json"))
        self.assertEqual(D.config_path({"HOME": "/h"}, "linux"), Path("/h/.config/daq_bench/config.json"))
        self.assertEqual(D.config_path({"HOME": "/h", "XDG_CONFIG_HOME": "/xdg"}, "linux"),
                         Path("/xdg/daq_bench/config.json"))
        self.assertEqual(D.config_path({"HOME": "/h"}, "darwin"),
                         Path("/h/Library/Application Support/daq_bench/config.json"))
        self.assertEqual(D.config_path({"USERPROFILE": "C:/u", "APPDATA": "C:/u/AppData/Roaming"}, "win32"),
                         Path("C:/u/AppData/Roaming/daq_bench/config.json"))

    def test_cli_resolves_the_port(self):
        args = daq_bench.parse_args(["info"])  # --port is optional now.
        self.assertIsNone(args.port)
        old = D.discover
        try:
            D.discover = lambda serial, interactive: D.Choice(port("/dev/ttyACM5", sn="Q", **V3), "only")
            err = io.StringIO()
            daq_bench.resolve_port(args, err)
            self.assertEqual(args.port, "/dev/ttyACM5")
            self.assertIn("using /dev/ttyACM5", err.getvalue())

            def none(serial, interactive):
                raise D.DiscoveryError("No ST-Link virtual COM port found.")
            D.discover = none
            old_err, sys.stderr = sys.stderr, io.StringIO()
            try:
                rc = daq_bench.run(["--no-venv", "info"], out=io.StringIO())
                self.assertEqual(rc, 1)
                self.assertIn("No ST-Link", sys.stderr.getvalue())
            finally:
                sys.stderr = old_err
        finally:
            D.discover = old


class WaveformTests(unittest.TestCase):
    """Waveform modes built from what INFO reports (bench_waveforms)."""
    INFO = {"dac_min_v": 0.1, "dac_max_v": 2.0}

    def test_capability_forms(self):
        self.assertEqual(W.supported_shapes(self.INFO), [])
        self.assertEqual(W.supported_shapes({**self.INFO, "waveforms": ["dc"]}), [])
        self.assertEqual(W.supported_shapes({**self.INFO, "waveforms": ["triangle", "sine"]}),
                         ["dc", "sine", "triangle"])  # Ground-station order, DC first.
        self.assertEqual(W.supported_shapes({**self.INFO, "waveforms": [2, 1, 8, 99, True]}),
                         ["dc", "sine", "square"])  # Firmware ids; uploads and junk ignored.
        self.assertEqual(W.supported_shapes({**self.INFO, "waveforms": [{"name": "chirp"}, {"id": 4}]}),
                         ["dc", "staircase", "chirp"])

    def test_fields_match_the_ground_station(self):
        labels = lambda sh: [f.label for f in W.fields_for(sh, self.INFO)]  # noqa: E731
        self.assertEqual(labels("dc"), ["Level (V)"])
        self.assertEqual(labels("square"), ["Offset / centre (V)", "Amplitude, peak (V)", "Frequency (Hz)",
                                            "Start phase (°)", "Duty, high (%)"])
        self.assertEqual(labels("staircase"), ["Offset / centre (V)", "Amplitude, peak (V)",
                                               "Steps (2–256)", "Dwell per step (ms)"])
        self.assertEqual(labels("chirp"), ["Offset / centre (V)", "Amplitude, peak (V)",
                                           "Start frequency (Hz)", "Start phase (°)",
                                           "Stop frequency (Hz)", "Sweep time (s)", "Logarithmic sweep"])
        self.assertEqual(labels("noise")[2], "Sample rate (S/s)")
        self.assertIn("Ramp down", labels("sawtooth"))
        f = {x.key: x for x in W.fields_for("sine", self.INFO)}
        self.assertEqual((f["frequency_hz"].lo, f["frequency_hz"].hi), (0.01, 10_000.0))
        self.assertEqual((f["offset_v"].lo, f["offset_v"].hi), (0.1, 2.0))  # INFO's connector window.

    def test_board_limits_narrow_the_fields(self):
        info = {**self.INFO, "waveforms": [{"name": "sine", "limits": {"frequency_hz": [0.1, 500]}}],
                "wave_limits": {"amplitude_v": [0, 0.5]}}
        f = {x.key: x for x in W.fields_for("sine", info)}
        self.assertEqual((f["frequency_hz"].lo, f["frequency_hz"].hi), (0.1, 500.0))
        self.assertEqual(f["amplitude_v"].hi, 0.5)

    def test_validation(self):
        info = {**self.INFO, "waveforms": ["sine", "square"]}
        ok = {"offset_v": 1.0, "amplitude_v": 0.5, "frequency_hz": 10.0, "phase_deg": 0.0}
        self.assertEqual(W.validate("sine", ok, info), [])
        self.assertIn("outside the board's", W.validate("sine", {**ok, "amplitude_v": 0.95}, info)[0])
        self.assertIn("Frequency (Hz)", W.validate("sine", {**ok, "frequency_hz": 20_000.0}, info)[0])
        self.assertIn("not a number", W.validate("sine", {**ok, "offset_v": math.nan}, info)[0])
        self.assertIn("does not offer", W.validate("chirp", ok, info)[0])

    def test_commanded_waveform(self):
        v = {"offset_v": 1.0, "amplitude_v": 0.5, "frequency_hz": 1.0, "phase_deg": 0.0, "duty_pct": 25.0}
        sine = W.commanded("sine", v, [0.0, 0.25, 0.5, 0.75])
        for got, want in zip(sine, (1.0, 1.5, 1.0, 0.5)):
            self.assertAlmostEqual(got, want, places=9)
        self.assertEqual(W.commanded("square", v, [0.1, 0.3]), [1.5, 0.5])
        self.assertEqual(W.commanded("triangle", v, [0.0, 0.25, 0.5]), [0.5, 1.0, 1.5])
        st = W.commanded("staircase", {"offset_v": 1.0, "amplitude_v": 0.5, "steps": 3, "dwell_ms": 100},
                         [0.05, 0.15, 0.25, 0.35])
        self.assertEqual(st, [0.5, 1.0, 1.5, 0.5])
        self.assertEqual(W.commanded("dc", {"offset_v": 1.2}, [0, 1]), [1.2, 1.2])
        noise = W.commanded("noise", v, [i / 10 for i in range(50)])
        self.assertTrue(all(0.5 <= x <= 1.5 for x in noise))

    def test_app_checks_and_stubs_waveform_requests(self):
        dc_only = P.current_info()
        dc_only.wave_mask = 0
        client, board, clock = sim(info=dc_only)
        app = bench_app.BenchApp(client, sim_board=board)
        client.hello()
        code, body = app.set_wave(0, "sine", {"offset_v": 1.0, "amplitude_v": 0.2, "frequency_hz": 5.0})
        self.assertEqual(code, 400)  # This board reports no waveform support.
        self.assertIn("not sent", body["error"])
        self.assertFalse(board.dac[0].active)
        code, body = app.set_wave(0, "dc", {"offset_v": 1.0})  # DC goes the usual way.
        self.assertEqual(code, 200, body)
        self.assertTrue(board.dac[0].active)
        client.close()


class VenvBootstrapTests(unittest.TestCase):
    """The repository venv bootstrap, with fake commands (nothing installed)."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.root = Path(self.dir.name)
        self.venv = self.root / ".venv"
        self.req = self.root / "requirements.txt"
        self.req.write_text("pyserial==3.5\n")
        self.env = {"DAQ_BENCH_VENV": str(self.venv)}
        self.calls = []
        self.fail_on = set()

    def tearDown(self):
        self.dir.cleanup()

    def plan(self, argv=(), uv="uv", prefix="/usr", env=None):
        return venv_bootstrap.plan(list(argv), env=self.env if env is None else env,
                                   which=lambda name: uv, requirements=self.req, prefix=prefix)

    def run_cmd(self, cmd, check):
        self.calls.append(cmd)
        key = " ".join(cmd[:3]) + (" --no-cache" if "--no-cache" in cmd else "")
        if any(f in key for f in self.fail_on):
            raise venv_bootstrap.subprocess.CalledProcessError(2, cmd)
        if "venv" in cmd[:3] or cmd[1:3] == ["-m", "venv"]:
            py = venv_bootstrap.venv_python(self.venv)
            py.parent.mkdir(parents=True, exist_ok=True)
            py.write_text("")
            (self.venv / "pyvenv.cfg").write_text("home = x\n")

    def execute(self, plan):
        execs = []
        with contextlib.redirect_stderr(io.StringIO()):
            venv_bootstrap.execute(plan, Path("daq_bench.py"), ["ui"], run=self.run_cmd,
                                   execv=lambda *a: execs.append(a), requirements=self.req)
        return execs

    def test_venv_is_the_repository_one_by_default(self):
        self.assertEqual(venv_bootstrap.venv_dir({}), ROOT / ".venv")
        self.assertEqual(venv_bootstrap.REQUIREMENTS, TOOL / "requirements.txt")

    def test_opt_outs_and_no_loop(self):
        self.assertEqual(self.plan(["--no-venv", "ui"]).actions, ())
        self.assertEqual(self.plan(env={**self.env, "DAQ_BENCH_NO_VENV": "1"}).actions, ())
        self.assertEqual(self.plan(env={**self.env, "DAQ_BENCH_IN_VENV": "1"}).actions, ())
        self.assertEqual(self.plan().actions, ("create", "install", "reexec"))

    def test_first_run_then_up_to_date_then_requirements_change(self):
        execs = self.execute(self.plan())
        self.assertEqual([c[:3] for c in self.calls], [["uv", "venv", "--quiet"], ["uv", "pip", "install"]])
        self.assertEqual(len(execs), 1)
        self.assertEqual(execs[0][2]["DAQ_BENCH_IN_VENV"], "1")
        self.assertEqual(self.plan().actions, ("reexec",))
        self.assertEqual(self.plan(prefix=str(self.venv)).actions, ())  # Inside, nothing to do.
        self.req.write_text("pyserial==3.5\nnumpy==2.5.5\n")
        self.assertEqual(self.plan(prefix=str(self.venv)).actions, ("install",))

    def test_uv_failures_fall_back(self):
        self.fail_on = {"uv venv", "uv pip install"}  # Both uv installs fail (cache unwritable).
        self.execute(self.plan())
        cmds = [" ".join(c[1:3]) if c[0] != "uv" else " ".join(c[:3]) for c in self.calls]
        self.assertEqual(cmds[0], "uv venv --quiet")
        self.assertEqual(cmds[1], "-m venv")
        self.assertEqual(cmds[2], "uv pip install")
        self.assertIn("--no-cache", self.calls[3])
        self.assertEqual(cmds[4:], ["-m ensurepip", "-m pip"])
        self.assertTrue((self.venv / venv_bootstrap.STAMP_NAME).exists())

    def test_without_uv_and_total_failure(self):
        self.execute(self.plan(uv=None))
        self.assertEqual([c[1:3] for c in self.calls], [["-m", "venv"], ["-m", "ensurepip"], ["-m", "pip"]])
        (self.venv / venv_bootstrap.STAMP_NAME).unlink()
        self.fail_on = {"-m pip"}
        with self.assertRaises(venv_bootstrap.BootstrapError) as cm:
            self.execute(self.plan(uv=None))
        self.assertIn("pip install -r", str(cm.exception))

    def test_refuses_to_replace_a_non_venv_directory(self):
        self.venv.mkdir()
        (self.venv / "precious.txt").write_text("keep")
        with self.assertRaises(venv_bootstrap.BootstrapError):
            self.execute(self.plan())
        self.assertTrue((self.venv / "precious.txt").exists())

    def test_requirements_are_pinned(self):
        names = set()
        for line in venv_bootstrap.REQUIREMENTS.read_text().splitlines():
            line = line.split("#")[0].strip()
            if not line:
                continue
            spec = line.split(";")[0].strip()
            self.assertIn("==", spec, f"unpinned requirement: {line}")
            names.add(spec.split("==")[0].lower())
        self.assertEqual(names, {"pyserial", "pyside6-essentials", "pyqtgraph", "numpy"})

    def test_cli_accepts_no_venv_and_ui_modes(self):
        a = daq_bench.parse_args(["--simulate", "--no-venv", "ui", "--web"])
        self.assertTrue(a.web)
        a = daq_bench.parse_args(["--simulate", "ui"])
        self.assertFalse(a.web)
        self.assertEqual(a.rate, P.STREAM_MAX_HZ)


class WebTests(unittest.TestCase):
    def setUp(self):
        self.board = SimBoard()
        self.client = BenchClient(SimulatorTransport(self.board), timeout=0.3, keepalive_thread=True)
        self.dir = tempfile.TemporaryDirectory()
        self.app = bench_web.BenchApp(self.client, rate_hz=20, record_dir=Path(self.dir.name),
                                      port_name="simulator", sim_board=self.board)
        self.app.start()
        self.server = bench_web.make_server(self.app, 0)
        self.thread = threading.Thread(target=self.server.serve_forever, kwargs={"poll_interval": 0.05},
                                       daemon=True)
        self.thread.start()
        self.base = f"http://127.0.0.1:{self.server.server_port}"

    def tearDown(self):
        self.server.shutdown()
        self.server.server_close()
        self.app.close()
        self.dir.cleanup()

    def get(self, path):
        with urllib.request.urlopen(self.base + path, timeout=5) as r:
            return r.status, r.read()

    def post(self, path, body, origin=None, raw=None):
        data = raw if raw is not None else json.dumps(body).encode()
        req = urllib.request.Request(self.base + path, data=data, method="POST",
                                     headers={"Content-Type": "application/json"})
        if origin:
            req.add_header("Origin", origin)
        try:
            with urllib.request.urlopen(req, timeout=5) as r:
                return r.status, json.loads(r.read())
        except urllib.error.HTTPError as e:
            with e:
                body = e.read()
            return e.code, (json.loads(body) if body.startswith(b"{") else {})

    def test_endpoints(self):
        self.assertEqual(self.server.server_address[0], "127.0.0.1")
        status, page = self.get("/")
        self.assertEqual(status, 200)
        self.assertIn(b"<canvas", page.replace(b'createElement("canvas")', b"<canvas"))
        self.assertNotIn(b"/*INITIAL*/null", page)
        self.assertNotIn(b"https://", page)  # No CDN.
        for _ in range(50):
            _, raw = self.get("/api/state")
            st = json.loads(raw)
            if st["sample"]:
                break
            threading.Event().wait(0.05)
        self.assertAlmostEqual(st["info"]["dac_min_v"], 0.1, places=6)
        self.assertEqual(len(st["sample"]["mcp"]), 9)
        self.assertEqual(len(st["sample"]["analog"]), 17)
        self.assertEqual(st["status"]["bench_gate"], 0)
        _, raw = self.get("/api/history?after=0")
        hist = json.loads(raw)
        self.assertTrue(hist["rows"])
        _, raw = self.get(f"/api/history?after={hist['n']}")
        self.assertTrue(all(r["n"] > hist["n"] for r in json.loads(raw)["rows"]))

        code, body = self.post("/api/dac", {"channel": 0, "volts": 1.25},
                               origin=self.base)
        self.assertEqual(code, 200, body)
        self.assertTrue(body["ok"])
        self.assertEqual(body["result"]["code"], 1551)  # 1.25 V connector = 1.25 V pin (gain 1).
        self.assertTrue(self.board.dac[0].active)

        sent_before = sum(1 for f in self.board.tx_log if f.type == P.DAC_RESULT)
        for bad in (2.5, 0.0999, 2.0000011, "1.0", True, None):
            code, body = self.post("/api/dac", {"channel": 1, "volts": bad})
            self.assertEqual(code, 400, bad)
            self.assertIn("not sent", body["error"])
        code, body = self.post("/api/dac", None, raw=b'{"channel": 1, "volts": NaN}')
        self.assertEqual(code, 400)
        self.assertEqual(sum(1 for f in self.board.tx_log if f.type == P.DAC_RESULT), sent_before)
        self.assertFalse(self.board.dac[1].active)
        st = json.loads(self.get("/api/state")[1])
        self.assertFalse(st["messages"]["1"]["ok"])
        self.assertTrue(any(e["kind"] == "refused" for e in st["events"]))

        code, _ = self.post("/api/dac", {"channel": 0, "volts": 1.0}, origin="http://evil.example")
        self.assertEqual(code, 403)
        code, _ = self.post("/api/dac", {"channel": 3, "volts": 1.0})
        self.assertEqual(code, 400)

        code, body = self.post("/api/sim", {"network_up": True})
        self.assertEqual(code, 200)
        code, body = self.post("/api/dac", {"channel": 1, "volts": 1.0})
        self.assertEqual(code, 200)
        self.assertFalse(body["ok"])
        self.assertEqual(body["result"]["result"], 8)
        self.assertEqual(self.board.dac[0].off_reason, 6)
        self.post("/api/sim", {"network_up": False})

        code, body = self.post("/api/dac_off", {"channel": 0})
        self.assertEqual(code, 200)

        code, body = self.post("/api/record", {"action": "start"})
        self.assertEqual(code, 200, body)
        path = Path(body["path"])
        self.assertEqual(path.parent, Path(self.dir.name))
        threading.Event().wait(0.2)
        code, body = self.post("/api/record", {"action": "stop"})
        self.assertEqual(code, 200)
        self.assertTrue(path.read_text().startswith("host_time,"))

    def test_rejects_foreign_host_header(self):
        req = urllib.request.Request(self.base + "/api/state", headers={"Host": "attacker.example"})
        with self.assertRaises(urllib.error.HTTPError) as cm:
            urllib.request.urlopen(req, timeout=5)
        cm.exception.close()
        self.assertEqual(cm.exception.code, 403)


if __name__ == "__main__":
    unittest.main()

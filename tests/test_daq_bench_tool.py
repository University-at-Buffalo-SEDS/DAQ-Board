"""Host tool for the ST-Link bench link (tools/daq_bench): codec, simulator,
client, CLI and web UI endpoints. No hardware and no pyserial needed."""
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
import bench_web  # noqa: E402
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
        self.assertEqual(len(P.encode_info(info)), P.INFO_BYTES)
        st = P.Status(99, True, False, 0xFF, 8, 3.3125, 63, 1240, 0, 10, 2, [
            P.DacStatus(True, 1, 0, 0, 77, 1.25, 0.625244140625, 0.62353515625, 776),
            P.DacStatus(False, 0, 6, 8, 78, None, None, None, 0)])
        raw = P.encode_status(st)
        self.assertEqual(len(raw), P.STATUS_BYTES)
        self.assertEqual(P.parse_status(raw), st)
        s = sample_fixture()
        raw = P.encode_sample(s)
        self.assertEqual(len(raw), P.SAMPLE_BYTES)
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
        for parse, n in ((P.parse_info, P.INFO_BYTES), (P.parse_status, P.STATUS_BYTES),
                         (P.parse_sample, P.SAMPLE_BYTES), (P.parse_dac_result, P.DAC_RESULT_BYTES),
                         (P.parse_error, P.ERROR_BYTES), (P.parse_set_dac, P.SET_DAC_BYTES),
                         (P.parse_stream, P.STREAM_BYTES)):
            for bad in (n - 1, n + 1):
                with self.assertRaises(P.ProtocolError, msg=parse.__name__):
                    parse(bytes(bad))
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
        self.assertEqual(st.code, 620)  # Pin 0.50 V at gain 2.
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
        # 1.5 V at the connector is 0.75 V at the pin: floor(0.75 * 4095 / 3.3 + 0.5).
        self.assertEqual(board.dac[0].code, 931)
        self.assertAlmostEqual(s.dac_output_v[0], 931 * 3.3 / 4095, places=5)
        self.assertAlmostEqual(s.dac_readback_v[0], 0.75, delta=0.01)  # Pin volts.
        self.assertAlmostEqual(s.analog_named["SAR_IN1"], 1.5, delta=0.02)  # Jumper from P10.
        self.assertIsNone(s.dac_output_v[1])
        kg = [client.read().mcp[0].calibrated for _ in range(20)]
        self.assertTrue(5 < min(kg) and max(kg) < 20 and len(set(kg)) > 1)  # Noisy load cell.


class ClientTests(unittest.TestCase):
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
        self.assertEqual(client.hello().dac_code_hi, 1240)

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

    def test_port_required_and_list_ports_message(self):
        old, sys.stderr = sys.stderr, io.StringIO()
        try:
            with self.assertRaises(SystemExit):
                daq_bench.parse_args(["info"])
            self.assertIn("--port is required", sys.stderr.getvalue())
        finally:
            sys.stderr = old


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
        self.assertEqual(body["result"]["code"], 776)  # 1.25 V connector = 0.625 V pin.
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

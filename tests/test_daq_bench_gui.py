"""Desktop UI of the bench tool (tools/daq_bench/bench_qt.py) and its numpy
plot code (bench_plot.py), in --simulate mode with no hardware.

The plot tests need numpy and the window tests PySide6 + pyqtgraph; both skip
when those are missing (the repository's host suite runs on a bare Python).
Run them in the tool's venv:

  .venv/bin/python -m unittest discover -s tests -p 'test_daq_bench_gui.py'

The window runs on Qt's offscreen platform (no display). Set
DAQ_BENCH_SCREENSHOT_DIR to save screenshots of the smoke test there.
"""
import math
import os
import sys
import tempfile
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
TOOL = ROOT / "tools/daq_bench"
if str(TOOL) not in sys.path:
    sys.path.insert(0, str(TOOL))

try:
    import numpy as np
    import bench_plot
except ImportError:  # pragma: no cover - bare Python
    np = None

os.environ.setdefault("QT_QPA_PLATFORM", "offscreen")
try:
    from PySide6 import QtCore, QtWidgets
    import bench_qt
except ImportError:  # pragma: no cover - bare Python
    bench_qt = None

import protocol as P  # noqa: E402
from bench_app import COLUMNS, BenchApp  # noqa: E402
from bench_client import BenchClient  # noqa: E402
from bench_sim import SimBoard, SimulatorTransport  # noqa: E402


def reference_minmax(t, v, t0, t1, buckets):
    """Plain-Python min and max of the finite values in each bucket."""
    width = (t1 - t0) / buckets
    out = {}
    for ti, vi in zip(t, v):
        if not math.isfinite(vi):
            continue
        b = min(buckets - 1, max(0, int((ti - t0) / width)))
        lo, hi = out.get(b, (math.inf, -math.inf))
        out[b] = (min(lo, vi), max(hi, vi))
    return out


@unittest.skipIf(np is None, "numpy not installed (use the repository .venv)")
class DecimationTests(unittest.TestCase):
    def test_small_inputs_pass_through(self):
        t = np.arange(10.0)
        v = np.sin(t)
        x, y = bench_plot.decimate_minmax(t, v, 0, 10, 100)
        np.testing.assert_array_equal(x, t)
        np.testing.assert_array_equal(y, v)

    def test_every_bucket_keeps_its_min_and_max(self):
        rng = np.random.default_rng(7)
        for n, buckets in ((12_000, 300), (5_001, 97), (2_000, 999), (700, 64)):
            t = np.sort(rng.uniform(0, 600_000, n))
            v = rng.normal(size=n).cumsum()
            v[rng.integers(0, n, n // 50)] = np.nan
            v[n // 3] = 1e6  # A one-sample spike must survive.
            x, y = bench_plot.decimate_minmax(t, v, 0.0, 600_000.0, buckets)
            self.assertLessEqual(len(x), 2 * buckets)
            self.assertTrue(np.all(np.diff(x) >= 0), "points stay in time order")
            ref = reference_minmax(t, v, 0.0, 600_000.0, buckets)
            got = reference_minmax(x, y, 0.0, 600_000.0, buckets)
            self.assertEqual(ref.keys(), got.keys())
            for b, (lo, hi) in ref.items():
                self.assertEqual(got[b], (lo, hi), f"bucket {b}")
            self.assertEqual(np.nanmax(y), 1e6)
            # Every output point is a real sample (or a NaN break).
            pairs = set(zip(t.tolist(), v.tolist()))
            for xi, yi in zip(x.tolist(), y.tolist()):
                if math.isfinite(yi):
                    self.assertIn((xi, yi), pairs)

    def test_empty_buckets_break_the_line(self):
        t = np.r_[np.arange(0, 1000.0), np.arange(5000, 6000.0)]  # A 4 s stall.
        v = np.ones_like(t)
        v[1500:1600] = np.nan
        x, y = bench_plot.decimate_minmax(t, v, 0, 6000, 60)
        self.assertTrue(np.isnan(y).any())
        self.assertLessEqual(len(x), 120)
        gx, gy = bench_plot.break_gaps(np.array([0.0, 1, 2, 10, 11]), np.ones(5), 3.0)
        self.assertEqual(len(gx), 6)
        self.assertTrue(math.isnan(gy[3]))

    def test_buffer_compaction_window_and_restart(self):
        keys = COLUMNS[2:]
        buf = bench_plot.SampleBuffer(keys, 100)
        rows = [{"n": i + 1, "uptime_ms": 1000 + 50 * i, "counter": i, "VIN_V": float(i),
                 "mcp0_cal": None} for i in range(450)]
        buf.append_rows(rows)
        self.assertGreaterEqual(len(buf), 100)
        self.assertLessEqual(len(buf), 200)
        self.assertEqual(buf.column("VIN_V")[-1], 449.0)
        self.assertTrue(np.all(np.diff(buf.t) == 50))
        self.assertTrue(np.isnan(buf.column("mcp0_cal")).all())
        sl = buf.window(buf.last_time(), 1.0)  # (end - 1 s, end] = 20 rows at 20 Hz.
        self.assertEqual(sl.stop - sl.start, 20)
        self.assertEqual(buf.column("VIN_V")[sl][0], 430.0)
        buf.append_rows([{"n": 451, "uptime_ms": 10, "VIN_V": 1.0}])  # Board restarted.
        self.assertEqual(len(buf), 1)
        self.assertEqual(buf.resets, 1)

    def test_stats_and_formatting(self):
        self.assertEqual(bench_plot.window_stats(np.array([1.0, np.nan, 3.0])), (1.0, 3.0, 2.0, 2))
        self.assertIsNone(bench_plot.window_stats(np.array([np.nan])))
        self.assertEqual(bench_plot.nice_range(math.nan, math.nan), (0.0, 1.0))
        lo, hi = bench_plot.nice_range(5.0, 5.0)
        self.assertLess(lo, 5.0)
        self.assertGreater(hi, 5.0)
        self.assertEqual(bench_plot.value_digits(0.5), 4)
        self.assertEqual(bench_plot.value_digits(100.0), 1)


@unittest.skipIf(bench_qt is None, "PySide6/pyqtgraph not installed (use the repository .venv)")
class DesktopUiTests(unittest.TestCase):
    """The real window against the simulator, on the offscreen platform."""

    @classmethod
    def setUpClass(cls):
        cls.qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["test"])
        cls.qapp.setStyleSheet(bench_qt.STYLE)

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        # The current firmware's INFO without SET_WAVE shapes: a DC-only board.
        dc_only = P.current_info()
        dc_only.wave_mask = 0
        self.board = SimBoard(info=dc_only)
        self.client = BenchClient(SimulatorTransport(self.board), timeout=0.3)
        self.app = BenchApp(self.client, rate_hz=P.STREAM_MAX_HZ, history_s=600,
                            record_dir=Path(self.dir.name), port_name="simulator",
                            sim_board=self.board)
        settings = QtCore.QSettings(str(Path(self.dir.name) / "settings.ini"),
                                    QtCore.QSettings.Format.IniFormat)
        self.session = bench_qt.BenchSession(None, settings, Path(self.dir.name), simulate=True)
        self.win = self.session.window
        self.win.resize(1500, 950)
        self.win.rescan(auto=False)
        self.session.connect_app(self.app, "simulator")
        self.win.show()

    def tearDown(self):
        self.session.close()
        self.win.close()
        self.win.deleteLater()
        self.dir.cleanup()

    def spin(self, seconds):
        loop = QtCore.QEventLoop()
        QtCore.QTimer.singleShot(int(seconds * 1000), loop.quit)
        loop.exec()

    def wait_for(self, cond, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if cond():
                return True
            self.spin(0.05)
        return cond()

    def shot(self, name):
        d = os.environ.get("DAQ_BENCH_SCREENSHOT_DIR")
        if d:
            self.win.grab().save(str(Path(d) / name))

    def test_live_charts_controls_and_safe_close(self):
        win = self.win
        self.assertTrue(self.wait_for(lambda: len(win.buffer) >= 30), "samples reach the window")
        self.assertEqual(set(win.cards), {s["key"] for s in win.series if s["show"]})
        for key in ("mcp0_cal", "mcp9_cal", "SAR_IN1", "VIN_V", "dac0_cmd_v", "dac1_rb_v", "vdda"):
            self.assertIn(key, win.cards)
        self.spin(0.3)
        card = win.cards["mcp0_cal"]
        x, y = card.curve.getData()
        self.assertGreater(len(x), 10, "the load-cell chart draws")
        self.assertAlmostEqual(float(x[-1]), 0.0, places=6)  # Newest sample at the right edge.
        self.assertTrue(card.value.text().replace(".", "").isdigit(), card.value.text())
        self.assertEqual(card.unit.text(), "kg")
        self.assertIn("mean", card.stats.text())
        self.assertGreater(win.frames, 3)

        # Time windows.
        for seconds in (10, 120, 600, 30):
            win.set_window(seconds)
            self.assertTrue(self.wait_for(
                lambda: abs(card.plot.getPlotItem().viewRange()[0][0] + seconds) < 1e-6))
            lo, hi = card.plot.getPlotItem().viewRange()[0]
            self.assertAlmostEqual(lo, -seconds, places=6)
            self.assertAlmostEqual(hi, 0.0, places=6)

        # Fixed range and back to auto.
        card.set_fixed(0.0, 50.0)
        self.assertTrue(self.wait_for(lambda: card.plot.getPlotItem().viewRange()[1][1] == 50.0))
        self.assertEqual(tuple(card.plot.getPlotItem().viewRange()[1]), (0.0, 50.0))
        card.set_auto()

        # DAC: set OUT1, the set point and commanded level reach its charts.
        win.request_set.emit(0, 1.25, 3000)
        self.assertTrue(self.wait_for(lambda: self.board.dac[0].active))
        self.assertTrue(self.wait_for(lambda: "accepted" in win.dac_boxes[0].msg.text()))
        dac_card = win.cards["dac0_cmd_v"]
        win.scroll.ensureWidgetVisible(dac_card)  # Off-screen cards are not drawn.

        def drawn_max(curve):
            y = curve.getData()[1]
            return -math.inf if y is None or not np.isfinite(y).any() else float(np.nanmax(y))
        self.assertTrue(self.wait_for(lambda: drawn_max(dac_card.curve) > 1.2))
        rb_card = win.cards["dac0_rb_v"]
        win.scroll.ensureWidgetVisible(rb_card)
        self.assertTrue(self.wait_for(lambda: drawn_max(rb_card.curve) > 1.0))
        self.assertTrue(self.wait_for(lambda: win.dac_boxes[0].set_btn.isEnabled()))
        self.assertEqual(win.dac_boxes[0].volts.maximum(), self.board.info.dac_max_v)
        self.shot("daq_bench_cards.png")

        # Refusal shown: simulated CAN traffic locks the bench DAC.
        win.simnet.setChecked(True)
        self.assertTrue(self.wait_for(lambda: not self.board.dac[0].active))
        win.request_set.emit(1, 1.0, 0)
        self.assertTrue(self.wait_for(lambda: "refused" in win.dac_boxes[1].msg.text()))
        self.assertEqual(win.dac_boxes[1].msg.property("tone"), "bad")
        self.assertTrue(self.wait_for(lambda: not win.dac_boxes[0].set_btn.isEnabled()))
        self.assertIn("network", win.gate.text())
        win.simnet.setChecked(False)

        # Pause freezes the view; data keeps arriving; Clear empties it.
        win.toggle_pause()
        frozen = win.paused_end
        n0 = len(win.buffer)
        self.spin(0.4)
        self.assertGreater(len(win.buffer), n0)
        self.assertEqual(win.paused_end, frozen)
        win.toggle_pause()
        self.assertIsNone(win.paused_end)
        win.clear()
        self.assertEqual(len(win.buffer), 0)
        self.assertTrue(self.wait_for(lambda: len(win.buffer) >= 5))
        path = Path(self.dir.name) / "window.csv"
        rows = win.export_csv(path)
        lines = path.read_text().splitlines()
        self.assertEqual(len(lines), rows + 1)
        self.assertTrue(lines[0].startswith("host_time,uptime_ms,counter,"))
        self.assertLessEqual(rows, len(win.buffer) + 2)  # Only rows after Clear.

        # Hide, reorder, overlay.
        win.hide_channel("vdda")
        self.assertNotIn("vdda", win.cards)
        order = list(win.order)
        order.remove("VIN_V")
        win.set_channels(["VIN_V"] + order, {"VIN_V", "mcp0_cal", "dac0_cmd_v"})
        self.assertEqual(win.flow.cards[0].key, "VIN_V")
        self.assertEqual(win.cards["VIN_V"].color, bench_qt.SERIES_COLORS[0])
        win.set_view("overlay")
        win.norm.setCurrentIndex(1)
        self.spin(0.3)
        self.assertEqual(set(win.overlay_curves), {"VIN_V", "mcp0_cal", "dac0_cmd_v"})
        ox, oy = win.overlay_curves["VIN_V"].getData()
        self.assertGreater(len(ox), 3)
        self.assertLessEqual(np.nanmax(oy), 100.0 + 1e-9)
        self.shot("daq_bench_overlay.png")

        # Close: every held output off.
        win.request_set.emit(1, 0.5, 0)
        self.assertTrue(self.wait_for(lambda: self.board.dac[1].active))
        self.session.close()
        self.assertFalse(self.board.dac[1].active)
        self.assertEqual(self.client.holds, {})


    def test_top_bar_never_wraps_and_record_keeps_its_place(self):
        win = self.win
        btn = win.rec_btn
        width = btn.width()
        offsets = {}
        for w in (bench_qt.MIN_WINDOW[0], 1024, 1440, 1920):
            win.resize(w, 900)
            self.spin(0.15)
            top = win.header.mapTo(win, QtCore.QPoint(0, 0)).y()
            pos = btn.mapTo(win, QtCore.QPoint(0, 0))
            # One row: the button sits in the header's row, and its distance
            # from the window's right edge is the same at every width.
            self.assertLess(abs(pos.y() - top), btn.height(), w)
            offsets[w] = win.width() - (pos.x() + btn.width())
            if w == bench_qt.MIN_WINDOW[0]:
                narrow_hidden = win.pills.hidden_pills()
                # Nothing is cut off at the minimum width.
                self.assertLessEqual(pos.x() + btn.width(), win.header.mapTo(win, QtCore.QPoint(
                    win.header.width(), 0)).x())
                self.assertLessEqual(win.header.minimumSizeHint().width(), win.header.width())
            for other in (win.port_box, win.rescan_btn, win.connect_btn):
                self.assertLess(abs(other.mapTo(win, QtCore.QPoint(0, 0)).y() - pos.y()), 4, w)
            # Visible pills stay left of the action group (no overlap).
            right = win.actions.mapTo(win, QtCore.QPoint(0, 0)).x()
            for pill in win.pills.pill_list:
                if pill.isVisible():
                    self.assertLessEqual(pill.mapTo(win, QtCore.QPoint(pill.width(), 0)).x(), right, w)
        self.assertEqual(len(set(offsets.values())), 1, offsets)
        self.assertTrue(narrow_hidden, "the narrowest window moves pills into the … menu")
        self.assertTrue(win.pills.more.isHidden() is False or not win.pills.hidden_pills())
        # Recording changes the text, never the width.
        win._show_recording({"path": "x.csv", "rows": 12})
        self.assertTrue(btn.text().startswith("■ Stop"))
        self.assertEqual(btn.width(), width)
        win._show_recording(None)
        self.assertEqual((btn.text(), btn.width()), ("Record CSV", width))

    def test_kg_and_psi_cards_show_raw_volts(self):
        win = self.win
        self.assertTrue(self.wait_for(lambda: len(win.buffer) >= 20))
        for ch in (0, 1, 6, 9):
            self.assertIn(f"mcp{ch}_v", win.cards, "raw volts charts are shown by default")
        order = win.order
        self.assertEqual(order.index("mcp0_v"), order.index("mcp0_cal") + 1)
        card = win.cards["mcp0_cal"]
        self.assertTrue(self.wait_for(lambda: card.sub.text().startswith("raw ") and card.sub.text().endswith(" V")))
        card.vbtn.setChecked(True)
        self.assertEqual((card.plot_key, card.unit.text()), ("mcp0_v", "V"))
        self.assertTrue(self.wait_for(lambda: card.sub.text().startswith("calibrated ")))
        card.vbtn.setChecked(False)
        self.assertEqual((card.plot_key, card.unit.text()), ("mcp0_cal", "kg"))
        # The tool's own CPU is labelled as such; the DAQ's needs 2.2 firmware.
        self.assertTrue(self.wait_for(lambda: "Tool CPU" in win.perf.text()))
        self.assertTrue(self.wait_for(lambda: win.p_cpu.text() == "DAQ CPU n/a"))
        self.assertFalse(win.kg50_btn.isEnabled())

    def test_every_card_draws_exactly_one_series(self):
        win = self.win
        self.assertTrue(self.wait_for(lambda: len(win.buffer) >= 20))
        win.request_set.emit(1, 1.0, 3000)
        self.assertTrue(self.wait_for(lambda: self.board.dac[1].active))
        self.spin(0.5)
        for key, card in win.cards.items():
            self.assertEqual(len(card.plot.getPlotItem().listDataItems()), 1, key)
        order = [k for k in win.order if k in win.cards]
        for c in (0, 1):
            cmd, rb = win.cards[f"dac{c}_cmd_v"], win.cards[f"dac{c}_rb_v"]
            # Adjacent, the commanded first, with linked time axes.
            self.assertEqual(order.index(f"dac{c}_rb_v"), order.index(f"dac{c}_cmd_v") + 1)
            self.assertIs(rb.plot.getPlotItem().getViewBox().linkedView(0), cmd.plot.getPlotItem().getViewBox())
        # "Match commanded": the readback takes the commanded chart's Y range.
        rb, cmd = win.cards["dac1_rb_v"], win.cards["dac1_cmd_v"]
        win.scroll.ensureWidgetVisible(rb)
        rb.set_match_pair(True)
        self.assertTrue(self.wait_for(lambda: rb.last_range == cmd.last_range))
        self.assertEqual(rb.ybtn.text(), "Y = cmd")
        rb.set_auto()
        self.assertFalse(rb.match_pair)
        # The explicit Overlay view still draws every shown channel together.
        win.set_view("overlay")
        self.spin(0.3)
        self.assertEqual(set(win.overlay_curves), {k for k in win.cards})
        win.set_view("cards")

    def test_new_series_appear_with_saved_settings(self):
        s = QtCore.QSettings(str(Path(self.dir.name) / "old.ini"), QtCore.QSettings.Format.IniFormat)
        old = [k for k in COLUMNS[4:] if not k.endswith("_v") or k.startswith("dac")]
        s.setValue("order", old)
        s.setValue("shown", ["mcp0_cal", "VIN_V"])
        s.sync()
        w = bench_qt.BenchWindow(None, s, Path(self.dir.name), simulate=True)
        try:
            self.assertIn("mcp0_v", w.shown)
            self.assertNotIn("SAR_IN1", w.shown)
            self.assertEqual(w.order.index("mcp6_v"), w.order.index("mcp6_cal") + 1)
        finally:
            w.close()
            w.deleteLater()

    def test_waveform_mode_appears_only_with_board_support(self):
        import bench_waveforms
        win = self.win
        box = win.dac_boxes[0]
        self.assertTrue(self.wait_for(lambda: box.info_seen))
        self.spin(0.3)
        self.assertFalse(box.mode_row.isVisibleTo(win), "DC-only board: no mode selector")

        # A board that reports waveforms (the field the firmware will send).
        orig = self.app.state

        def state_with_waves():
            st = orig()
            st["info"]["waveforms"] = ["sine", "square", "staircase"]
            return st
        self.app.state = state_with_waves
        self.assertTrue(self.wait_for(lambda: box.mode_row.isVisibleTo(win)))
        self.assertEqual([box.mode.itemData(i) for i in range(box.mode.count())],
                         ["dc", "sine", "square", "staircase"])
        box.mode.setCurrentIndex(2)  # Square.
        self.assertEqual(set(box.wave_inputs), {"offset_v", "amplitude_v", "frequency_hz", "phase_deg",
                                                "duty_pct"})
        self.assertFalse(box.dc_row.isVisibleTo(win))
        # This tool's client cannot send waveforms yet (INFO lacks them here, so
        # the host check refuses first): refused in red, nothing sent.
        self.assertTrue(self.wait_for(lambda: box.set_btn.isEnabled()))
        box.set_btn.click()
        self.assertTrue(self.wait_for(lambda: "not sent" in box.msg.text()))
        self.assertFalse(self.board.dac[0].active)

        # With a client that can, the commanded waveform is drawn on OUT1's charts.
        self.client.hold_wave = lambda ch, shape, values, lease: self.client.hold(ch, values["offset_v"])
        old_validate = bench_waveforms.validate
        bench_waveforms.validate = lambda shape, values, info: []
        try:
            box.mode.setCurrentIndex(1)  # Sine.
            box.wave_inputs["offset_v"].setValue(1.0)
            box.wave_inputs["amplitude_v"].setValue(0.2)
            box.wave_inputs["frequency_hz"].setValue(0.5)
            box.set_btn.click()
            self.assertTrue(self.wait_for(lambda: 0 in win.waves))
            self.assertTrue(self.wait_for(lambda: "accepted Sine" in box.msg.text()))
            card = win.cards["dac0_cmd_v"]
            win.scroll.ensureWidgetVisible(card)
            # The commanded chart draws the waveform as its only series; the
            # readback chart is untouched by it.
            def wave_drawn():
                y = card.curve.getData()[1]
                return y is not None and len(y) > 10 and np.nanmin(y) < 0.85
            self.assertTrue(self.wait_for(wave_drawn))
            y = card.curve.getData()[1]
            self.assertLessEqual(np.nanmax(y), 1.2 + 1e-6)
            self.assertGreaterEqual(np.nanmin(y), 0.8 - 1e-6)
            self.assertEqual(len(card.plot.getPlotItem().listDataItems()), 1)
            self.assertEqual(len(win.cards["dac0_rb_v"].plot.getPlotItem().listDataItems()), 1)
            self.shot("daq_bench_waveform.png")
        finally:
            bench_waveforms.validate = old_validate


@unittest.skipIf(bench_qt is None, "PySide6/pyqtgraph not installed (use the repository .venv)")
class PortPickerTests(unittest.TestCase):
    """Port list, auto-connect, switching and disconnecting, with fake
    serial ports whose sessions are simulators."""

    @classmethod
    def setUpClass(cls):
        cls.qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["test"])

    def setUp(self):
        from types import SimpleNamespace
        self.dir = tempfile.TemporaryDirectory()
        os.environ["DAQ_BENCH_CONFIG"] = str(Path(self.dir.name) / "config.json")
        self.boards = {}
        self.ports = [SimpleNamespace(device="/dev/ttyUSB0", description="USB-UART", vid=0x10C4,
                                      pid=0xEA60, serial_number="X", manufacturer="Silicon Labs",
                                      product="CP2102")]
        self.fail = set()

        def make_app(port):
            if port in self.fail:
                raise OSError("permission denied")
            board = self.boards[port] = SimBoard()
            client = BenchClient(SimulatorTransport(board), timeout=0.3)
            return BenchApp(client, rate_hz=20, port_name=port, sim_board=None)

        self.session = bench_qt.BenchSession(make_app, None, Path(self.dir.name))
        self.win = self.session.window
        self.comports = lambda: list(self.ports)

    def tearDown(self):
        self.session.close()
        self.win.close()
        self.win.deleteLater()
        os.environ.pop("DAQ_BENCH_CONFIG", None)
        self.dir.cleanup()

    def wait_for(self, cond, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end and not cond():
            loop = QtCore.QEventLoop()
            QtCore.QTimer.singleShot(50, loop.quit)
            loop.exec()
        return cond()

    def stlink(self, dev, sn):
        from types import SimpleNamespace
        return SimpleNamespace(device=dev, description="STLINK-V3", vid=0x0483, pid=0x374E,
                               serial_number=sn, manufacturer="STMicroelectronics", product="STLINK-V3")

    def test_auto_connect_switch_and_disconnect(self):
        self.win.rescan(auto=True, comports=self.comports)
        self.assertIsNone(self.session.app, "a non-ST port is listed but never auto-connected")
        self.assertIn("not an ST-Link", self.win.port_box.itemText(0))
        self.ports.append(self.stlink("/dev/ttyACM0", "AAA"))
        self.win.rescan(auto=True, comports=self.comports)
        self.assertEqual(self.win.port_box.itemData(0), "/dev/ttyACM0")  # ST-Links first.
        self.assertIsNotNone(self.session.app)
        self.assertEqual(self.win.connected_port, "/dev/ttyACM0")
        self.assertTrue(self.wait_for(lambda: len(self.win.buffer) > 3))
        self.assertTrue(self.wait_for(lambda: Path(os.environ["DAQ_BENCH_CONFIG"]).exists()))
        self.assertIn("AAA", Path(os.environ["DAQ_BENCH_CONFIG"]).read_text())
        self.win.request_set.emit(0, 1.0, 0)
        board = self.boards["/dev/ttyACM0"]
        self.assertTrue(self.wait_for(lambda: board.dac[0].active))

        # Switching ports turns the old session's outputs off first.
        self.win.request_connect.emit("/dev/ttyUSB0")
        self.assertFalse(board.dac[0].active)
        self.assertEqual(self.win.connected_port, "/dev/ttyUSB0")
        self.assertEqual(len(self.win.buffer), 0)
        self.win.connect_btn.click()  # Disconnect.
        self.assertIsNone(self.session.app)
        self.assertEqual(self.win.connect_btn.text(), "Connect")
        # A port that cannot be opened: message, still disconnected, no retry loop.
        self.fail.add("/dev/ttyACM0")
        self.win.rescan(auto=True, comports=self.comports)
        self.win.request_connect.emit("/dev/ttyACM0")
        self.assertIsNone(self.session.app)
        self.assertIn("permission denied", self.win.gate.text())


SCREEN_CHECK = r"""
import json, os, sys
sys.path.insert(0, sys.argv[1])
from pathlib import Path
from PySide6 import QtCore, QtWidgets
import bench_qt
from bench_app import BenchApp
from bench_client import BenchClient
from bench_sim import SimBoard, SimulatorTransport
qapp = QtWidgets.QApplication([])
qapp.setStyleSheet(bench_qt.STYLE)
settings = QtCore.QSettings(sys.argv[2], QtCore.QSettings.Format.IniFormat)
session = bench_qt.BenchSession(None, settings, Path(sys.argv[3]), simulate=True)
win = session.window
board = SimBoard()
session.connect_app(BenchApp(BenchClient(SimulatorTransport(board), timeout=0.3), sim_board=board),
                     "simulator")
win.fit_to_screen()
win.show()

def spin(ms):
    loop = QtCore.QEventLoop(); QtCore.QTimer.singleShot(ms, loop.quit); loop.exec()

def rect(r):
    return [r.x(), r.y(), r.width(), r.height()]

def overlaps(container):
    # Sibling widgets laid out by one layout must not overlap and must stay
    # inside their parent.
    bad = []
    lay = container.layout()
    kids = [lay.itemAt(i).widget() for i in range(lay.count())] if lay else []
    kids = [k for k in kids if k is not None and k.isVisible()]
    for i, a in enumerate(kids):
        ga = a.geometry()
        if ga.right() > container.width() + 1 or ga.bottom() > container.height() + 1:
            bad.append(f"{type(a).__name__} {a.objectName() or ''} outside {type(container).__name__}")
        for b in kids[i + 1:]:
            if ga.intersects(b.geometry()):
                bad.append(f"{type(a).__name__} overlaps {type(b).__name__}")
    return bad

spin(600)
out = {"avail": rect(win.screen().availableGeometry()), "frame": rect(win.frameGeometry()),
       "geometry": rect(win.geometry()), "hint": [win.minimumSizeHint().width(),
                                                    win.minimumSizeHint().height()],
       "minimum": [win.minimumSize().width(), win.minimumSize().height()]}
win.resize(win.minimumSize())
spin(400)
out["at_min"] = rect(win.geometry())
out["bad"] = overlaps(win.header) + overlaps(win.toolbar)
for box in win.dac_boxes:
    out["bad"] += [m for m in overlaps(box)]
out["dac_visible"] = win.dac_panel.isVisible()
out["cards_inside"] = all(c.geometry().right() <= win.flow.width() + 1 for c in win.flow.cards)
win.close()
session.close()
print("RESULT " + json.dumps(out))
"""


@unittest.skipIf(bench_qt is None, "PySide6/pyqtgraph not installed (use the repository .venv)")
class ScreenFitTests(unittest.TestCase):
    """The window fits small screens (a fresh process per simulated screen,
    via the offscreen platform's screen configuration)."""

    def run_on_screen(self, width, height, dpr=1, saved=None):
        import json
        import subprocess
        with tempfile.TemporaryDirectory() as d:
            cfg = Path(d) / "screens.json"
            cfg.write_text(json.dumps({"screens": [{"name": "s", "x": 0, "y": 0, "width": width,
                                                    "height": height, "logicalDpi": 96,
                                                    "logicalBaseDpi": 96, "dpr": dpr}]}))
            ini = Path(d) / "settings.ini"
            if saved:
                s = QtCore.QSettings(str(ini), QtCore.QSettings.Format.IniFormat)
                s.setValue("window_geometry", list(saved))
                s.sync()
            env = dict(os.environ, QT_QPA_PLATFORM=f"offscreen:configfile={cfg}")
            r = subprocess.run([sys.executable, "-c", SCREEN_CHECK, str(TOOL), str(ini), d],
                               capture_output=True, text=True, timeout=60, env=env)
            line = [x for x in r.stdout.splitlines() if x.startswith("RESULT ")]
            self.assertTrue(line, r.stdout + r.stderr)
            return json.loads(line[0][7:])

    def assert_inside(self, rect, area):
        self.assertGreaterEqual(rect[0], area[0])
        self.assertGreaterEqual(rect[1], area[1])
        self.assertLessEqual(rect[0] + rect[2], area[0] + area[2])
        self.assertLessEqual(rect[1] + rect[3], area[1] + area[3])

    def test_small_screens(self):
        for w, h, dpr in ((1280, 720, 1), (1440, 900, 2), (1024, 640, 1)):
            with self.subTest(screen=(w, h, dpr)):
                r = self.run_on_screen(w, h, dpr)
                self.assertEqual(r["avail"], [0, 0, w, h])
                self.assertLessEqual(r["hint"][0], w)
                self.assertLessEqual(r["hint"][1], h)
                self.assert_inside(r["frame"], r["avail"])
                self.assertLessEqual(r["minimum"][0], 800)
                self.assertLessEqual(r["minimum"][1], 500)
                self.assertEqual(r["at_min"][2:], r["minimum"])  # Resizes down to the minimum.
                self.assertEqual(r["bad"], [])
                self.assertTrue(r["cards_inside"])
                self.assertTrue(r["dac_visible"])

    def test_saved_geometry_off_screen_is_clamped(self):
        r = self.run_on_screen(1280, 720, saved=(2600, 1500, 1600, 1000))  # Unplugged monitor.
        self.assert_inside(r["frame"], r["avail"])
        r = self.run_on_screen(1440, 900, saved=(100, 80, 900, 600))  # Still fits: kept.
        self.assertEqual(r["frame"][:2], [100, 80])

    def test_fit_rect(self):
        fit = bench_qt.fit_rect
        self.assertEqual(fit(None, [(0, 25, 1440, 875)]), (24, 49, 1392, 827))  # Menu bar at top.
        self.assertEqual(fit(None, [(0, 0, 2560, 1440)]), (530, 245, 1500, 950))  # Default, centred.
        self.assertEqual(fit((2600, 1500, 1600, 1000), [(0, 0, 1280, 720)]), (24, 24, 1232, 672))
        # Mostly on the second monitor: stays there, size clamped to it.
        self.assertEqual(fit((1500, 100, 2000, 900), [(0, 0, 1280, 720), (1280, 0, 1920, 1080)]),
                         (1280, 100, 1920, 900))
        self.assertEqual(fit((100, 600, 800, 400), [(0, 0, 1280, 720)]), (100, 260, 800, 460))  # Pulled up, at least the minimum size.
        self.assertEqual(fit((1270, 710, 800, 400), [(0, 0, 1280, 720)]), (24, 24, 1232, 672))  # A sliver: default size, centred.


if __name__ == "__main__":
    unittest.main()

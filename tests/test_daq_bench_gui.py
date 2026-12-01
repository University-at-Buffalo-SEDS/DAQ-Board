"""Desktop UI of the bench tool (tools/daq_bench/bench_qt.py) and its numpy
plot code (bench_plot.py), in --simulate mode with no hardware.

The plot tests need numpy and the window tests PySide6 + pyqtgraph; both skip
when those are missing (the repository's host suite runs on a bare Python).
Run them in the tool's venv:

  tools/daq_bench/.venv/bin/python -m unittest discover -s tests -p 'test_daq_bench_gui.py'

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


@unittest.skipIf(np is None, "numpy not installed (use tools/daq_bench/.venv)")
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


@unittest.skipIf(bench_qt is None, "PySide6/pyqtgraph not installed (use tools/daq_bench/.venv)")
class DesktopUiTests(unittest.TestCase):
    """The real window against the simulator, on the offscreen platform."""

    @classmethod
    def setUpClass(cls):
        cls.qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["test"])
        cls.qapp.setStyleSheet(bench_qt.STYLE)

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.board = SimBoard()
        self.client = BenchClient(SimulatorTransport(self.board), timeout=0.3)
        self.app = BenchApp(self.client, rate_hz=P.STREAM_MAX_HZ, history_s=600,
                            record_dir=Path(self.dir.name), port_name="simulator",
                            sim_board=self.board)
        settings = QtCore.QSettings(str(Path(self.dir.name) / "settings.ini"),
                                    QtCore.QSettings.Format.IniFormat)
        self.session = bench_qt.BenchSession(self.app, settings, Path(self.dir.name))
        self.win = self.session.window
        self.win.resize(1500, 950)
        self.session.start()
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
        self.assertTrue(self.wait_for(lambda: drawn_max(dac_card.setpoint) > 1.24))
        self.assertTrue(self.wait_for(lambda: drawn_max(dac_card.curve) > 1.2))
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


if __name__ == "__main__":
    unittest.main()

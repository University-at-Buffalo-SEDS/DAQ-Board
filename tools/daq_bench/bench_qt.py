"""Desktop UI for the bench link (`daq_bench.py ui`): PySide6 + pyqtgraph.

Serial I/O runs in a worker QThread (BenchWorker drives BenchApp.step), so a
slow or dead link never blocks the window. Streamed rows go to a numpy column
buffer (bench_plot.SampleBuffer); a 30 Hz render timer redraws only the
charts on screen, each decimated to min/max per pixel column.

Safety behaviour is BenchApp's and BenchClient's, unchanged: levels are
checked against the board's INFO limits before sending (the spin box cannot
leave them either), held outputs are renewed by the client's keepalive,
refusals are shown in red under the channel, and closing the window (or
Ctrl-C / SIGTERM) turns every held output off; if the tool dies, the board's
lease turns it off.
"""
from __future__ import annotations

import math
import os
import signal
import time
from pathlib import Path

os.environ.setdefault("PYQTGRAPH_QT_LIB", "PySide6")

import numpy as np  # noqa: E402
import pyqtgraph as pg  # noqa: E402
from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

import protocol as P  # noqa: E402
import bench_discover  # noqa: E402
from bench_app import COLUMNS, GATE_HELP, BenchApp, csv_text, series_keys  # noqa: E402
from bench_client import BenchError  # noqa: E402
from bench_plot import (SampleBuffer, break_gaps, decimate_minmax, nice_range,  # noqa: E402
                        value_digits, window_stats)

# The ground station's default dark theme (Seds-Ground-Station-Frontend
# layout.rs / design_system.css) and its chart series colours (data_chart.rs).
BG = "#030712"
PANEL = "#0b1628"
PANEL2 = "#142033"
LINE = "#314156"
LINE_SOFT = "#1a2638"
TEXT = "#edf3ff"
MUTED = "#9fb0c7"
ACCENT = "#7cc6ff"
OK = "#6ee7b7"
WARN_FG, WARN_BG, WARN_LINE = "#fde7b0", "#3a2a0f", "#f4b860"
BAD_FG, BAD_BG, BAD_LINE = "#ffd1db", "#3a1620", "#f07c96"
PLOT_BG = "#030c18"
GRID = (100, 116, 139)
SERIES_COLORS = ["#f97316", "#22d3ee", "#a3e635", "#f43f5e", "#8b5cf6", "#e879f9", "#10b981",
                 "#fbbf24"]

WINDOWS = [(10, "10 s"), (30, "30 s"), (120, "2 min"), (600, "10 min")]
RENDER_MS = 33           # Render timer: at most ~30 frames/s, only when something changed.
MAX_FRAME_MS = 250       # Long windows redraw at least this often (newest value, scrolling).
LINE_WIDTH = 1.0         # Antialiased 1 px lines: wider ones cost ~10x in Qt's raster engine.
STATE_PERIOD_S = 0.25    # Worker -> window status updates.

STYLE = f"""
QWidget {{ background: {BG}; color: {TEXT}; font-size: 13px; }}
QFrame#card, QGroupBox, QFrame#panel {{ background: {PANEL}; border: 1px solid {LINE};
    border-radius: 12px; }}
QGroupBox {{ margin-top: 14px; padding: 10px 8px 8px 8px; font-weight: 700; }}
QGroupBox::title {{ subcontrol-origin: margin; left: 12px; padding: 0 4px; color: {TEXT}; }}
QFrame#card QLabel, QGroupBox QLabel, QFrame#panel QLabel {{ background: transparent; border: none; }}
QLabel[muted="true"] {{ color: {MUTED}; }}
QLabel#value {{ font-size: 20px; font-weight: 700; }}
QLabel#pill {{ background: {PANEL2}; border: 1px solid {LINE}; border-radius: 10px; padding: 2px 9px;
    color: {MUTED}; font-size: 11px; font-weight: 700; }}
QLabel#pill[tone="ok"] {{ color: {OK}; border-color: #2f6f5a; }}
QLabel#pill[tone="warn"] {{ color: {WARN_FG}; background: {WARN_BG}; border-color: {WARN_LINE}; }}
QLabel#pill[tone="bad"] {{ color: {BAD_FG}; background: {BAD_BG}; border-color: {BAD_LINE}; }}
QLabel#banner {{ border-radius: 10px; padding: 8px 12px; border: 1px solid {LINE}; background: {PANEL2}; }}
QLabel#banner[tone="ok"] {{ color: {OK}; border-color: #2f6f5a; }}
QLabel#banner[tone="bad"] {{ color: {BAD_FG}; background: {BAD_BG}; border-color: {BAD_LINE}; }}
QLabel#msg[tone="bad"] {{ color: {BAD_FG}; }}
QPushButton[tone="bad"] {{ color: {BAD_FG}; background: {BAD_BG}; border-color: {BAD_LINE}; }}
QLabel#msg[tone="ok"] {{ color: {OK}; }}
QPushButton, QToolButton {{ background: #162235; border: 1px solid #42536d; border-radius: 8px;
    padding: 5px 12px; color: #f3f7ff; font-weight: 600; }}
QPushButton:hover, QToolButton:hover {{ background: #1d2c44; }}
QPushButton:checked, QToolButton:checked {{ background: {ACCENT}; color: #04121f; border-color: {ACCENT}; }}
QPushButton:disabled, QToolButton:disabled {{ color: #5d6b80; border-color: {LINE_SOFT}; }}
QPushButton#primary {{ background: {ACCENT}; color: #04121f; border-color: {ACCENT}; }}
QPushButton#primary:disabled {{ background: #22384f; color: #5d6b80; }}
QPushButton#danger {{ background: {BAD_BG}; color: {BAD_FG}; border-color: {BAD_LINE}; }}
QToolButton#flat {{ background: transparent; border: none; padding: 0 4px; color: {MUTED}; }}
QDoubleSpinBox, QSpinBox, QComboBox, QLineEdit {{ background: {PANEL2}; border: 1px solid {LINE};
    border-radius: 6px; padding: 3px 6px; color: {TEXT}; }}
QTabWidget::pane {{ border: none; }}
QTabBar::tab {{ background: {PANEL}; color: {MUTED}; border: 1px solid {LINE}; padding: 6px 14px;
    border-top-left-radius: 8px; border-top-right-radius: 8px; margin-right: 2px; }}
QTabBar::tab:selected {{ color: {TEXT}; background: {PANEL2}; border-color: {ACCENT}; }}
QScrollArea {{ border: none; }}
QTableWidget, QListWidget {{ background: {PANEL}; border: 1px solid {LINE}; border-radius: 8px;
    gridline-color: {LINE_SOFT}; }}
QHeaderView::section {{ background: {PANEL2}; color: {MUTED}; border: none; padding: 4px; }}
QCheckBox {{ background: transparent; }}
QSlider::groove:horizontal {{ height: 4px; background: {LINE}; border-radius: 2px; }}
QSlider::handle:horizontal {{ background: {ACCENT}; width: 14px; margin: -6px 0; border-radius: 7px; }}
"""


def _restyle(w: QtWidgets.QWidget, **props) -> None:
    for k, v in props.items():
        w.setProperty(k, v)
    w.style().unpolish(w)
    w.style().polish(w)


def _label(text: str = "", muted: bool = False, name: str | None = None) -> QtWidgets.QLabel:
    lab = QtWidgets.QLabel(text)
    if muted:
        lab.setProperty("muted", True)
    if name:
        lab.setObjectName(name)
    return lab


def _value_text(v) -> str:
    if isinstance(v, float):
        return fmt(v, 4)
    if isinstance(v, (list, tuple)):
        return ", ".join(_value_text(x) for x in v) or "-"
    if isinstance(v, dict):
        return ", ".join(f"{k} {_value_text(x)}" for k, x in v.items()) or "-"
    return "-" if v is None else str(v)


def fmt(v, d: int = 4) -> str:
    return "-" if v is None or (isinstance(v, float) and not math.isfinite(v)) else f"{v:.{d}f}"


# ---- worker thread ----------------------------------------------------------------------

class BenchWorker(QtCore.QObject):
    """Owns all link I/O. Lives in its own QThread; the window talks to it
    only through queued signals."""

    rows = QtCore.Signal(list)
    state = QtCore.Signal(dict)
    failed = QtCore.Signal(str)
    dac_reply = QtCore.Signal(int, bool, str)
    record_reply = QtCore.Signal(int, dict)
    wave_started = QtCore.Signal(int, str, dict, int)
    kg50_reply = QtCore.Signal(bool, str)

    def __init__(self, app: BenchApp) -> None:
        super().__init__()
        self.app = app
        self.started = False
        self.stopping = False
        self.last_n = 0
        self.last_state = 0.0

    @QtCore.Slot()
    def run(self) -> None:
        QtCore.QTimer.singleShot(0, self._tick)

    def _tick(self) -> None:
        if self.stopping:
            return
        delay = 0
        try:
            if not self.started:
                self.app.start(poll_thread=False)
                self.started = True
            self.app.step(0.02)
        except P.VersionMismatch as e:
            self.app.error = f"protocol version mismatch, stopped: {e}"
            self.failed.emit(self.app.error)
            self.state.emit(self.app.state())
            return
        except (BenchError, OSError, P.ProtocolError) as e:
            self.app.error = str(e)
            self.app.client.event("error", str(e))
            self.failed.emit(str(e))
            delay = 500
        rows = self.app.history_after(self.last_n)
        if rows["n"] < self.last_n:
            self.last_n = 0
        if rows["rows"]:
            self.last_n = rows["rows"][-1]["n"]
            self.rows.emit(rows["rows"])
        now = time.monotonic()
        if now - self.last_state >= STATE_PERIOD_S or delay:
            self.last_state = now
            self.state.emit(self.app.state())
        QtCore.QTimer.singleShot(delay, self._tick)

    @QtCore.Slot(int, float, int)
    def set_dac(self, channel: int, volts: float, lease_ms: int) -> None:
        status, body = self.app.set_dac(channel, volts, lease_ms if lease_ms > 0 else None)
        self.dac_reply.emit(channel, status == 200 and bool(body.get("ok")),
                            body.get("message") or body.get("error") or f"error {status}")
        self.state.emit(self.app.state())

    @QtCore.Slot(int, str, dict, int)
    def set_wave(self, channel: int, shape: str, values: dict, lease_ms: int) -> None:
        status, body = self.app.set_wave(channel, shape, values, lease_ms if lease_ms > 0 else None)
        ok = status == 200 and bool(body.get("ok"))
        self.dac_reply.emit(channel, ok, body.get("message") or body.get("error") or f"error {status}")
        if ok:
            self.wave_started.emit(channel, shape, values, self.app.latest.uptime_ms
                                   if self.app.latest else 0)
        self.state.emit(self.app.state())

    @QtCore.Slot(int)
    def dac_off(self, channel: int) -> None:
        status, body = self.app.dac_off(channel)
        self.dac_reply.emit(channel, status == 200, body.get("message") or body.get("error") or "")
        self.state.emit(self.app.state())

    @QtCore.Slot(str)
    def record(self, action: str) -> None:
        status, body = self.app.record(action)
        self.record_reply.emit(status, body)
        self.state.emit(self.app.state())

    @QtCore.Slot(int)
    def set_kg50(self, input_: int) -> None:
        status, body = self.app.set_kg50(input_)
        self.kg50_reply.emit(status == 200 and bool(body.get("ok")),
                             body.get("message") or body.get("error") or f"error {status}")
        self.state.emit(self.app.state())

    @QtCore.Slot(bool)
    def sim_network(self, up: bool) -> None:
        self.app.sim_network(up)
        self.state.emit(self.app.state())

    @QtCore.Slot()
    def stop(self) -> None:
        self.stopping = True


# ---- charts -------------------------------------------------------------------------------

def _plot_widget(height: int) -> pg.PlotWidget:
    w = pg.PlotWidget(background=PLOT_BG)
    w.setMinimumHeight(height)
    p = w.getPlotItem()
    p.hideButtons()
    p.setMenuEnabled(False)
    p.setMouseEnabled(x=False, y=False)
    p.disableAutoRange()
    p.showGrid(x=True, y=True, alpha=0.28)
    for name in ("left", "bottom"):
        ax = p.getAxis(name)
        ax.setPen(pg.mkPen(GRID))
        ax.setTextPen(pg.mkPen(MUTED))
        ax.setStyle(tickFont=QtGui.QFont(QtWidgets.QApplication.font().family(), 8))
    p.getAxis("left").setWidth(56)
    p.getAxis("bottom").setHeight(20)
    w.setFrameShape(QtWidgets.QFrame.Shape.NoFrame)
    return w


class ChartCard(QtWidgets.QFrame):
    """One channel: name, current value + unit, live chart, window stats."""

    hide_requested = QtCore.Signal(str)
    range_changed = QtCore.Signal(str)

    def __init__(self, series: dict, color: str) -> None:
        super().__init__()
        self.setObjectName("card")
        self.key = series["key"]
        self.series = series
        self.fixed: tuple[float, float] | None = None
        self.last_range = (0.0, 1.0)
        lay = QtWidgets.QVBoxLayout(self)
        lay.setContentsMargins(10, 8, 10, 8)
        lay.setSpacing(4)
        head = QtWidgets.QHBoxLayout()
        self.dot = _label("●")
        self.name = _label(series["label"])
        self.name.setStyleSheet("font-weight:700;")
        self.name.setToolTip(f"{series['label']} · {series['group']}")
        self.name.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored,
                                QtWidgets.QSizePolicy.Policy.Preferred)
        self.ybtn = QtWidgets.QToolButton()
        self.ybtn.setObjectName("flat")
        self.ybtn.setText("Y auto")
        self.ybtn.setToolTip("Y axis: auto-scale or a fixed range")
        self.ybtn.setPopupMode(QtWidgets.QToolButton.ToolButtonPopupMode.InstantPopup)
        menu = QtWidgets.QMenu(self.ybtn)
        menu.addAction("Auto-scale", self.set_auto)
        menu.addAction("Lock current range", lambda: self.set_fixed(*self.last_range))
        menu.addAction("Fixed range…", self._ask_range)
        # A readback can share its commanded chart's Y range to compare them.
        self.pair_key = series.get("pair")
        self.match_pair = False
        if self.pair_key:
            act = menu.addAction("Match commanded")
            act.setCheckable(True)
            act.toggled.connect(self.set_match_pair)
            self.match_action = act
        self.ybtn.setMenu(menu)
        close = QtWidgets.QToolButton()
        close.setObjectName("flat")
        close.setText("✕")
        close.setToolTip("Hide this channel (Channels… shows it again)")
        close.clicked.connect(lambda: self.hide_requested.emit(self.key))
        head.addWidget(self.dot)
        head.addWidget(self.name, 1)
        # kg / psi channels: the raw volts behind the value, and a toggle to
        # chart those volts instead.
        self.volts_key = series.get("volts")
        self.chart_volts = False
        self.vbtn = None
        if self.volts_key:
            self.vbtn = QtWidgets.QToolButton()
            self.vbtn.setObjectName("flat")
            self.vbtn.setText("Chart V")
            self.vbtn.setCheckable(True)
            self.vbtn.setToolTip("Chart the raw volts instead of the calibrated value")
            self.vbtn.toggled.connect(self.set_chart_volts)
            head.addWidget(self.vbtn)
        head.addWidget(self.ybtn)
        head.addWidget(close)
        lay.addLayout(head)
        row = QtWidgets.QHBoxLayout()
        self.value = _label("-", name="value")
        self.unit = _label(series.get("unit", ""), muted=True)
        row.addWidget(self.value)
        row.addWidget(self.unit)
        row.addStretch(1)
        self.flag = _label("", muted=True)
        row.addWidget(self.flag)
        lay.addLayout(row)
        self.sub = _label("", muted=True)
        self.sub.setStyleSheet("font-size:11px;")
        self.sub.setVisible(bool(self.volts_key))
        lay.addWidget(self.sub)
        self.plot = _plot_widget(100)
        # One series per chart: nothing is drawn on top of it.
        self.curve = self.plot.getPlotItem().plot(connect="finite")
        lay.addWidget(self.plot)
        self.stats = _label("", muted=True)
        self.stats.setStyleSheet("font-size:11px;")
        lay.addWidget(self.stats)
        self.set_color(color)
        self.setMinimumWidth(240)

    def set_color(self, color: str) -> None:
        self.color = color
        self.dot.setStyleSheet(f"color:{color}; font-size:14px;")
        self.curve.setPen(pg.mkPen(color, width=LINE_WIDTH))

    def set_unit(self, unit: str) -> None:
        self.series["unit"] = unit
        shown = "V" if self.chart_volts else unit
        if self.unit.text() != shown:
            self.unit.setText(shown)

    @property
    def plot_key(self) -> str:
        return self.volts_key if self.chart_volts and self.volts_key else self.key

    def set_chart_volts(self, on: bool) -> None:
        self.chart_volts = bool(on and self.volts_key)
        if self.vbtn is not None and self.vbtn.isChecked() != self.chart_volts:
            self.vbtn.setChecked(self.chart_volts)
        self.unit.setText("V" if self.chart_volts else self.series.get("unit", ""))
        self.fixed = None
        self.ybtn.setText("Y auto")
        self.range_changed.emit(self.key)

    def set_match_pair(self, on: bool) -> None:
        self.match_pair = bool(on and self.pair_key)
        if self.match_pair:
            self.fixed = None
        self.ybtn.setText("Y = cmd" if self.match_pair else ("Y fixed" if self.fixed else "Y auto"))
        if self.pair_key and self.match_action.isChecked() != self.match_pair:
            self.match_action.setChecked(self.match_pair)
        self.range_changed.emit(self.key)

    def set_auto(self) -> None:
        if self.pair_key and self.match_pair:
            self.set_match_pair(False)
        self.fixed = None
        self.ybtn.setText("Y auto")
        self.range_changed.emit(self.key)

    def set_fixed(self, lo: float, hi: float) -> None:
        if not (math.isfinite(lo) and math.isfinite(hi)) or hi <= lo:
            return
        self.fixed = (lo, hi)
        self.ybtn.setText("Y fixed")
        self.range_changed.emit(self.key)

    def _ask_range(self) -> None:
        lo, hi = self.fixed or self.last_range
        dlg = RangeDialog(self.series["label"], lo, hi, self)
        if dlg.exec():
            self.set_fixed(*dlg.values())


class RangeDialog(QtWidgets.QDialog):
    def __init__(self, label: str, lo: float, hi: float, parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle(f"Y range: {label}")
        form = QtWidgets.QFormLayout(self)
        self.lo, self.hi = QtWidgets.QDoubleSpinBox(), QtWidgets.QDoubleSpinBox()
        for box, v in ((self.lo, lo), (self.hi, hi)):
            box.setRange(-1e9, 1e9)
            box.setDecimals(6)
            box.setValue(v)
        form.addRow("Minimum", self.lo)
        form.addRow("Maximum", self.hi)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Ok |
                                        QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        form.addRow(bb)

    def values(self) -> tuple[float, float]:
        return self.lo.value(), self.hi.value()


class ChannelsDialog(QtWidgets.QDialog):
    """Show/hide (check) and reorder (drag) the channels."""

    def __init__(self, series: list[dict], order: list[str], shown: set[str], parent=None) -> None:
        super().__init__(parent)
        self.setWindowTitle("Channels")
        self.resize(420, 620)
        lay = QtWidgets.QVBoxLayout(self)
        lay.addWidget(_label("Tick to show, drag to reorder. Colours follow the order of shown "
                             "channels.", muted=True))
        self.list = QtWidgets.QListWidget()
        self.list.setDragDropMode(QtWidgets.QAbstractItemView.DragDropMode.InternalMove)
        by_key = {s["key"]: s for s in series}
        for k in order:
            s = by_key[k]
            it = QtWidgets.QListWidgetItem(f"{s['label']}  ({s['unit']}) · {s['group']}")
            it.setData(QtCore.Qt.ItemDataRole.UserRole, k)
            it.setFlags(it.flags() | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            it.setCheckState(QtCore.Qt.CheckState.Checked if k in shown else QtCore.Qt.CheckState.Unchecked)
            self.list.addItem(it)
        lay.addWidget(self.list)
        row = QtWidgets.QHBoxLayout()
        for text, fn in (("Show all", lambda: self._check_all(True)),
                         ("Hide all", lambda: self._check_all(False)),
                         ("Defaults", lambda: self._defaults(series))):
            b = QtWidgets.QPushButton(text)
            b.clicked.connect(fn)
            row.addWidget(b)
        row.addStretch(1)
        bb = QtWidgets.QDialogButtonBox(QtWidgets.QDialogButtonBox.StandardButton.Ok |
                                        QtWidgets.QDialogButtonBox.StandardButton.Cancel)
        bb.accepted.connect(self.accept)
        bb.rejected.connect(self.reject)
        row.addWidget(bb)
        lay.addLayout(row)

    def _items(self):
        return [self.list.item(i) for i in range(self.list.count())]

    def _check_all(self, on: bool) -> None:
        for it in self._items():
            it.setCheckState(QtCore.Qt.CheckState.Checked if on else QtCore.Qt.CheckState.Unchecked)

    def _defaults(self, series: list[dict]) -> None:
        self.list.clear()
        for s in series:
            it = QtWidgets.QListWidgetItem(f"{s['label']}  ({s['unit']}) · {s['group']}")
            it.setData(QtCore.Qt.ItemDataRole.UserRole, s["key"])
            it.setFlags(it.flags() | QtCore.Qt.ItemFlag.ItemIsUserCheckable)
            it.setCheckState(QtCore.Qt.CheckState.Checked if s["show"] else QtCore.Qt.CheckState.Unchecked)
            self.list.addItem(it)

    def result_order(self) -> tuple[list[str], set[str]]:
        items = self._items()
        order = [it.data(QtCore.Qt.ItemDataRole.UserRole) for it in items]
        shown = {it.data(QtCore.Qt.ItemDataRole.UserRole) for it in items
                 if it.checkState() == QtCore.Qt.CheckState.Checked}
        return order, shown


class FlowGrid(QtWidgets.QWidget):
    """Cards in as many columns as fit (min card width 300 px)."""

    def __init__(self) -> None:
        super().__init__()
        self.grid = QtWidgets.QGridLayout(self)
        self.grid.setSpacing(10)
        self.grid.setContentsMargins(0, 0, 0, 0)
        self.cards: list[QtWidgets.QWidget] = []
        self.cols = 0

    def set_cards(self, cards: list[QtWidgets.QWidget]) -> None:
        for c in self.cards:
            if c not in cards:
                self.grid.removeWidget(c)
                c.hide()
        self.cards = cards
        self.cols = 0
        self.relayout()

    def relayout(self) -> None:
        cols = max(1, (self.width() + 10) // 330)
        if cols == self.cols:
            return
        self.cols = cols
        for c in self.cards:
            self.grid.removeWidget(c)
        for i, c in enumerate(self.cards):
            self.grid.addWidget(c, i // cols, i % cols)
            c.show()
        for col in range(cols):
            self.grid.setColumnStretch(col, 1)
        for col in range(cols, cols + 8):
            self.grid.setColumnStretch(col, 0)

    def resizeEvent(self, e) -> None:  # noqa: N802
        super().resizeEvent(e)
        self.relayout()


# ---- DAC panel ------------------------------------------------------------------------------

KNOWN_DAC_KEYS = {"active", "owner", "off_reason", "bench_result", "bench_request_id", "setpoint_v",
                  "output_v", "readback_v", "code", "owner_name", "off_reason_name"}


class DacBox(QtWidgets.QGroupBox):
    set_requested = QtCore.Signal(int, float, int)
    wave_requested = QtCore.Signal(int, str, dict, int)
    off_requested = QtCore.Signal(int)

    def __init__(self, channel: int) -> None:
        super().__init__(f"{P.dac_name(channel)}  (P10 pin {P.DAC_OUTPUTS[channel].p10_pin}, "
                         f"{P.DAC_OUTPUTS[channel].mcu_pin})")
        self.channel = channel
        lay = QtWidgets.QVBoxLayout(self)
        self.flag = _label("off", name="pill")
        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.flag)
        top.addStretch(1)
        lay.addLayout(top)
        self.kv = QtWidgets.QGridLayout()
        self.kv.setHorizontalSpacing(10)
        self.kv.setVerticalSpacing(1)
        self.values: dict[str, QtWidgets.QLabel] = {}
        for i, k in enumerate(("owner", "off reason", "setpoint (P10)", "data reg (pin)",
                               "readback (pin)", "code", "last bench", "keepalive")):
            self.kv.addWidget(_label(k, muted=True), i, 0)
            v = _label("-")
            v.setWordWrap(True)
            v.setTextInteractionFlags(QtCore.Qt.TextInteractionFlag.TextSelectableByMouse)
            self.kv.addWidget(v, i, 1)
            self.values[k] = v
        lay.addLayout(self.kv)
        self._extra_keys: tuple = ()
        # Waveform mode: shown only when the board's INFO offers waveforms.
        self.mode_row = QtWidgets.QWidget()
        mr = QtWidgets.QHBoxLayout(self.mode_row)
        mr.setContentsMargins(0, 4, 0, 0)
        mr.addWidget(_label("Waveform", muted=True))
        self.mode = QtWidgets.QComboBox()
        mr.addWidget(self.mode, 1)
        lay.addWidget(self.mode_row)
        self.wave_form = QtWidgets.QWidget()
        self.wave_layout = QtWidgets.QFormLayout(self.wave_form)
        self.wave_layout.setContentsMargins(0, 0, 0, 0)
        lay.addWidget(self.wave_form)
        self.mode_row.hide()
        self.wave_form.hide()
        self.wave_inputs: dict[str, QtWidgets.QWidget] = {}
        self.info: dict | None = None
        self._shapes: tuple = ()
        self.mode.currentIndexChanged.connect(self._mode_changed)
        self.dc_row = QtWidgets.QWidget()
        row = QtWidgets.QHBoxLayout(self.dc_row)
        row.setContentsMargins(0, 0, 0, 0)
        self.volts = QtWidgets.QDoubleSpinBox()
        self.volts.setDecimals(3)
        self.volts.setSingleStep(0.01)
        self.volts.setSuffix(" V")
        self.volts.setToolTip("Level at the P10 connector; the box only accepts the board's INFO limits")
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        row.addWidget(self.volts)
        row.addWidget(self.slider, 1)
        lay.addWidget(self.dc_row)
        row2 = QtWidgets.QHBoxLayout()
        row2.addWidget(_label("lease", muted=True))
        self.lease = QtWidgets.QDoubleSpinBox()
        self.lease.setDecimals(1)
        self.lease.setSingleStep(0.5)
        self.lease.setSuffix(" s")
        row2.addWidget(self.lease)
        row2.addStretch(1)
        self.set_btn = QtWidgets.QPushButton("Set")
        self.set_btn.setObjectName("primary")
        self.off_btn = QtWidgets.QPushButton("Off")
        row2.addWidget(self.set_btn)
        row2.addWidget(self.off_btn)
        lay.addLayout(row2)
        self.reason = _label("", muted=True)
        self.reason.setWordWrap(True)
        lay.addWidget(self.reason)
        self.limits = _label("", muted=True)
        self.limits.setWordWrap(True)
        self.limits.setStyleSheet("font-size:11px;")
        lay.addWidget(self.limits)
        self.msg = _label("", name="msg")
        self.msg.setWordWrap(True)
        lay.addWidget(self.msg)
        self.msg_time = None
        self.info_seen = False
        self.volts.valueChanged.connect(lambda v: self.slider.setValue(round(v * 1000)))
        self.slider.valueChanged.connect(lambda i: self.volts.setValue(i / 1000.0))
        self.set_btn.clicked.connect(self._set)
        self.off_btn.clicked.connect(lambda: self.off_requested.emit(self.channel))

    def wave_values(self) -> dict:
        out = {}
        for k, w in self.wave_inputs.items():
            out[k] = w.isChecked() if isinstance(w, QtWidgets.QCheckBox) else w.value()
        return out

    def _set(self) -> None:
        lease = int(round(self.lease.value() * 1000))
        shape = self.mode.currentData() or "dc"
        if shape == "dc":
            self.set_requested.emit(self.channel, float(self.volts.value()), lease)
        else:
            self.wave_requested.emit(self.channel, shape, self.wave_values(), lease)

    def set_waveforms(self, info: dict | None) -> None:
        """Show the mode selector with the shapes the board reports (hidden
        when it reports none: DC only)."""
        import bench_waveforms as W  # noqa: PLC0415
        shapes = tuple(W.supported_shapes(info))
        self.info = info
        if shapes == self._shapes:
            return
        self._shapes = shapes
        self.mode.blockSignals(True)
        self.mode.clear()
        for sh in shapes:
            self.mode.addItem(W.SHAPE_LABELS[sh], sh)
        self.mode.blockSignals(False)
        self.mode_row.setVisible(bool(shapes))
        self._mode_changed()

    def _mode_changed(self, *_):
        import bench_waveforms as W  # noqa: PLC0415
        shape = self.mode.currentData() or "dc"
        while self.wave_layout.rowCount():
            self.wave_layout.removeRow(0)
        self.wave_inputs = {}
        self.dc_row.setVisible(shape == "dc")
        self.wave_form.setVisible(shape != "dc")
        if shape == "dc":
            return
        for f in W.fields_for(shape, self.info):
            if f.kind == "bool":
                w = QtWidgets.QCheckBox(f.label)
                w.setChecked(bool(f.default))
                self.wave_layout.addRow("", w)
            else:
                w = QtWidgets.QDoubleSpinBox() if f.kind == "float" else QtWidgets.QSpinBox()
                if f.kind == "float":
                    w.setDecimals(f.decimals)
                w.setRange(f.lo, f.hi)
                w.setValue(f.default)
                w.setToolTip(f"Valid {f.lo:g} to {f.hi:g} {f.unit}".rstrip())
                self.wave_layout.addRow(_label(f.label, muted=True), w)
            self.wave_inputs[f.key] = w

    def apply_info(self, info: dict) -> None:
        if self.info_seen or not info:
            return
        self.info_seen = True
        lo, hi = info["dac_min_v"], info["dac_max_v"]
        self.volts.setRange(lo, hi)
        self.slider.setRange(math.ceil(lo * 1000 - 1e-6), math.floor(hi * 1000 + 1e-6))
        self.volts.setValue(round((lo + hi) / 2, 2))
        self.lease.setRange(info["lease_min_ms"] / 1000, info["lease_max_ms"] / 1000)
        self.lease.setValue(info["lease_default_ms"] / 1000)
        self.limits.setText(
            f"Board limits (INFO): {lo:.2f}–{hi:.2f} V DC at the P10 connector, output gain "
            f"×{info['dac_gain']:g} (pin {info['dac_pin_min_v']:.3f}–{info['dac_pin_max_v']:.3f} V), "
            f"lease {info['lease_min_ms'] / 1000:g}–{info['lease_max_ms'] / 1000:g} s "
            f"(default {info['lease_default_ms'] / 1000:g} s)")

    def _show_extra(self, extra: dict) -> None:
        """STATUS fields this UI does not know by name (newer firmware):
        shown as they come, so nothing the board reports is hidden."""
        keys = tuple(extra)
        if keys != self._extra_keys:
            self._extra_keys = keys
            for k in keys:
                if "x:" + k not in self.values:
                    row = self.kv.rowCount()
                    self.kv.addWidget(_label(k.replace("_", " "), muted=True), row, 0)
                    v = _label("-")
                    v.setWordWrap(True)
                    self.kv.addWidget(v, row, 1)
                    self.values["x:" + k] = v
        for k, v in extra.items():
            lab = self.values.get("x:" + k)
            if lab is not None:
                lab.setText(_value_text(v))

    def show_message(self, ok: bool, text: str) -> None:
        self.msg.setText(text)
        _restyle(self.msg, tone="ok" if ok else "bad")

    def update_state(self, s: dict, gate_ok: bool, gate_text: str) -> None:
        st = s.get("status")
        hold = s["holds"].get(str(self.channel))
        if st:
            d = st["dac"][self.channel]
            active, bench = d["active"], d["owner"] == 1
            self.flag.setText(("bench" if bench else "station") if active else "off")
            _restyle(self.flag, tone=("ok" if bench else "warn") if active else "")
            names = s["result_names"]
            vals = {
                "owner": d["owner_name"] if active else "-",
                "off reason": "-" if active else d["off_reason_name"],
                "setpoint (P10)": fmt(d["setpoint_v"]) + " V",
                "data reg (pin)": fmt(d["output_v"]) + " V",
                "readback (pin)": fmt(d["readback_v"]) + " V",
                "code": str(d["code"] or "-"),
                "last bench": names.get(str(d["bench_result"]), str(d["bench_result"])) +
                              (f" (#{d['bench_request_id']})" if d["bench_request_id"] else ""),
                "keepalive": (f"{hold['volts']:.3f} V, {hold['sent']} sent, lease {hold['lease_ms']} ms"
                              if hold else "none"),
            }
            for k, v in vals.items():
                if self.values[k].text() != v:
                    self.values[k].setText(v)
            self._show_extra({k: v for k, v in d.items() if k not in KNOWN_DAC_KEYS})
        self.set_btn.setEnabled(gate_ok)
        self.set_btn.setToolTip("" if gate_ok else gate_text)
        self.reason.setText("" if gate_ok else "Set is disabled: " + gate_text)
        m = s["messages"].get(str(self.channel))
        if m and m["time"] != self.msg_time:
            self.msg_time = m["time"]
            self.show_message(m["ok"], m["message"])


# ---- main window ---------------------------------------------------------------------------

class PillBar(QtWidgets.QWidget):
    """Status pills in one row. Pills that do not fit are hidden, in order
    from the last, and listed in a "…" button's menu; the bar never wraps and
    never pushes its neighbours."""

    def __init__(self, pills: list[QtWidgets.QLabel]) -> None:
        super().__init__()
        self.pill_list = pills
        lay = QtWidgets.QHBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(6)
        for pl in pills:
            lay.addWidget(pl)
        self.more = QtWidgets.QToolButton()
        self.more.setObjectName("flat")
        self.more.setText("…")
        self.more.setPopupMode(QtWidgets.QToolButton.ToolButtonPopupMode.InstantPopup)
        self.more.setMenu(QtWidgets.QMenu(self.more))
        self.more.menu().aboutToShow.connect(self._fill_menu)
        lay.addWidget(self.more)
        lay.addStretch(1)
        self.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Preferred)
        # Room for the "…" button at least, so hidden pills stay reachable.
        self.setMinimumWidth(self.more.sizeHint().width())
        # Owned by the bar: never fires after it is deleted.
        self._later = QtCore.QTimer(self)
        self._later.setSingleShot(True)
        self._later.setInterval(0)
        self._later.timeout.connect(self.relayout)

    def hidden_pills(self) -> list[QtWidgets.QLabel]:
        return [pl for pl in self.pill_list if pl.isHidden()]

    def _fill_menu(self) -> None:
        m = self.more.menu()
        m.clear()
        for pl in self.hidden_pills():
            m.addAction(pl.text()).setToolTip(pl.toolTip())

    def relayout(self) -> None:
        avail = self.width()
        gap = self.layout().spacing()
        more_w = self.more.sizeHint().width() + gap
        widths = [pl.sizeHint().width() + gap for pl in self.pill_list]
        n = len(widths)
        if sum(widths) > avail:
            n, used = 0, more_w
            for w in widths:
                if used + w > avail:
                    break
                used += w
                n += 1
        for i, pl in enumerate(self.pill_list):
            pl.setVisible(i < n)
        self.more.setVisible(n < len(widths))
        self.more.setToolTip(" · ".join(pl.text() for pl in self.pill_list[n:]))

    def resizeEvent(self, e) -> None:  # noqa: N802
        super().resizeEvent(e)
        self.relayout()

    def event(self, e) -> bool:
        if e.type() == QtCore.QEvent.Type.LayoutRequest:
            self._later.start()
        return super().event(e)


class FlowLayout(QtWidgets.QLayout):
    """Widgets left to right, wrapping onto new rows when the width runs
    out (Qt's flow-layout example), so the top rows never force a width."""

    def __init__(self, parent=None, spacing: int = 6) -> None:
        super().__init__(parent)
        self._items: list[QtWidgets.QLayoutItem] = []
        self.setSpacing(spacing)
        self.setContentsMargins(0, 0, 0, 0)

    def addItem(self, item) -> None:  # noqa: N802
        self._items.append(item)

    def count(self) -> int:
        return len(self._items)

    def itemAt(self, i):  # noqa: N802
        return self._items[i] if 0 <= i < len(self._items) else None

    def takeAt(self, i):  # noqa: N802
        return self._items.pop(i) if 0 <= i < len(self._items) else None

    def expandingDirections(self):  # noqa: N802
        return QtCore.Qt.Orientation(0)

    def hasHeightForWidth(self) -> bool:  # noqa: N802
        return True

    def heightForWidth(self, width: int) -> int:  # noqa: N802
        return self._place(QtCore.QRect(0, 0, width, 0), apply=False)

    def setGeometry(self, rect) -> None:  # noqa: N802
        super().setGeometry(rect)
        self._place(rect, apply=True)

    def sizeHint(self):  # noqa: N802
        return self.minimumSize()

    def minimumSize(self):  # noqa: N802
        size = QtCore.QSize()
        for it in self._items:
            size = size.expandedTo(it.minimumSize())
        m = self.contentsMargins()
        return size + QtCore.QSize(m.left() + m.right(), m.top() + m.bottom())

    def _place(self, rect, apply: bool) -> int:
        m = self.contentsMargins()
        r = rect.adjusted(m.left(), m.top(), -m.right(), -m.bottom())
        x, y, line = r.x(), r.y(), 0
        sp = self.spacing()
        for it in self._items:
            if it.widget() is not None and it.widget().isHidden():
                continue
            hint = it.sizeHint()
            if x + hint.width() > r.right() + 1 and line > 0:
                x, y, line = r.x(), y + line + sp, 0
            if apply:
                w = min(hint.width(), max(1, r.width()))
                it.setGeometry(QtCore.QRect(QtCore.QPoint(x, y), QtCore.QSize(w, hint.height())))
            x += hint.width() + sp
            line = max(line, hint.height())
        return y + line - rect.y() + m.bottom()


class FlowWidget(QtWidgets.QWidget):
    """Holds a FlowLayout and keeps its own minimum height equal to the
    wrapped rows' height at the current width, so the rows below move down
    instead of being overlapped."""

    def resizeEvent(self, e) -> None:  # noqa: N802
        super().resizeEvent(e)
        self._fit()

    def _fit(self) -> None:
        h = self.layout().heightForWidth(max(1, self.width()))
        if h != self.minimumHeight():
            self.setMinimumHeight(h)

    def event(self, e) -> bool:
        if e.type() == QtCore.QEvent.Type.LayoutRequest:
            self._fit()
        return super().event(e)


def _flow_widget() -> tuple[QtWidgets.QWidget, FlowLayout]:
    w = FlowWidget()
    lay = FlowLayout(w)
    w.setSizePolicy(QtWidgets.QSizePolicy.Policy.Ignored, QtWidgets.QSizePolicy.Policy.Minimum)
    return w, lay


MIN_WINDOW = (720, 460)
DEFAULT_WINDOW = (1500, 950)
SCREEN_MARGIN = 24
MIN_VISIBLE_AREA = 200 * 100
FRAME_TOP_GUESS = 28  # Title bar height before the window manager reports it.


def fit_rect(saved: tuple | None, screens: list[tuple], preferred: tuple | None = None,
             default: tuple = DEFAULT_WINDOW, margin: int = SCREEN_MARGIN,
             minimum: tuple = MIN_WINDOW) -> tuple[int, int, int, int]:
    """Window geometry (x, y, w, h) inside a screen's available area.

    `screens` are available rectangles (x, y, w, h), preferred first. A saved
    geometry is kept when most of it is on one screen (its size clamped to
    that screen); otherwise, e.g. its monitor was unplugged, the window is
    centred on the preferred screen at the default size, clamped likewise."""
    def inter(a, b):
        w = min(a[0] + a[2], b[0] + b[2]) - max(a[0], b[0])
        h = min(a[1] + a[3], b[1] + b[3]) - max(a[1], b[1])
        return max(0, w) * max(0, h)

    if not screens:
        screens = [(0, 0) + tuple(default)]
    target, keep = screens[0], False
    if saved and saved[2] > 0 and saved[3] > 0:
        best = max(screens, key=lambda sc: inter(saved, sc))
        # Kept (and pulled fully on screen) when a usable part of it is still
        # visible; a window on an unplugged monitor is re-centred instead.
        if inter(saved, best) >= min(MIN_VISIBLE_AREA, saved[2] * saved[3]):
            target, keep = best, True
    sx, sy, sw, sh = target
    room_w, room_h = max(1, sw - 2 * margin), max(1, sh - 2 * margin)
    if keep:
        w = min(max(saved[2], minimum[0]), sw)
        h = min(max(saved[3], minimum[1]), sh)
        x = min(max(saved[0], sx), sx + sw - w)
        y = min(max(saved[1], sy), sy + sh - h)
        return int(x), int(y), int(w), int(h)
    w, h = preferred or default
    w, h = min(w, room_w), min(h, room_h)
    return int(sx + (sw - w) // 2), int(sy + (sh - h) // 2), int(w), int(h)


class BenchWindow(QtWidgets.QMainWindow):
    request_set = QtCore.Signal(int, float, int)
    request_wave = QtCore.Signal(int, str, dict, int)
    request_off = QtCore.Signal(int)
    request_record = QtCore.Signal(str)
    request_sim = QtCore.Signal(bool)
    request_kg50 = QtCore.Signal(int)
    request_connect = QtCore.Signal(str)
    request_disconnect = QtCore.Signal()
    connected_ok = QtCore.Signal()

    def __init__(self, app: BenchApp | None = None, settings: QtCore.QSettings | None = None,
                 record_dir: Path | None = None, history_s: float = 600.0,
                 simulate: bool = False) -> None:
        super().__init__()
        self.app = app
        self.simulate = simulate
        self.settings = settings
        self.record_dir = Path(record_dir or Path.cwd())
        self.setWindowTitle("DAQ Bench")
        self.setMinimumSize(*MIN_WINDOW)
        self.series = [dict(x) for x in series_keys()]
        self.series_by_key = {s["key"]: s for s in self.series}
        self.order = [s["key"] for s in self.series]
        self.shown = {s["key"] for s in self.series if s["show"]}
        self.window_s = 30
        self.view = "cards"
        self.overlay_norm = False
        self.paused_end: float | None = None
        self.clear_after_n = 0
        self.last_n = 0
        self.dirty = True
        self.state: dict | None = None
        self.frames = 0
        self.render_s = 0.0
        self.fps = 0.0
        self.cpu = None
        self._fps_mark = (time.monotonic(), 0, time.process_time())
        self._last_frame = 0.0
        self._events_sig = None
        self._fixed: dict[str, list[float]] = {}
        self._load_settings()

        history_s = app.history_s if app else history_s
        self.buffer = SampleBuffer(COLUMNS[2:], int(history_s * P.STREAM_MAX_HZ * 1.05) + 64)
        self.rate_guess = max(1, min(app.rate_hz, P.STREAM_MAX_HZ)) if app else P.STREAM_MAX_HZ
        self.connected_port: str | None = None
        self.waves: dict[int, tuple] = {}  # Channel -> (shape, values, start uptime ms).
        self.ports: list[bench_discover.PortInfo] = []
        self._auto_seen: tuple = ()

        central = QtWidgets.QWidget()
        outer = QtWidgets.QVBoxLayout(central)
        outer.setContentsMargins(12, 10, 12, 10)
        outer.setSpacing(8)
        outer.addWidget(self._build_header())
        split = self.split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        split.setChildrenCollapsible(True)
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._build_charts(), "Charts")
        self.tabs.addTab(self._build_tables(), "Readings")
        self.events = QtWidgets.QListWidget()
        self.tabs.addTab(self.events, "Events")
        self.tabs.setMinimumWidth(320)
        split.addWidget(self.tabs)
        split.addWidget(self._build_dac_panel())
        split.setCollapsible(0, False)
        split.setStretchFactor(0, 1)
        split.setStretchFactor(1, 0)
        split.setSizes([1120, 360])
        outer.addWidget(split, 1)
        self.setCentralWidget(central)
        self._build_menu()

        self.cards: dict[str, ChartCard] = {}
        self._rebuild_cards()
        self.timer = QtCore.QTimer(self)
        self.timer.timeout.connect(self.render)
        self.timer.start(RENDER_MS)
        QtGui.QShortcut(QtGui.QKeySequence("Space"), self, activated=self.toggle_pause)

    # -- settings ---------------------------------------------------------------------------
    def _load_settings(self) -> None:
        s = self.settings
        if s is None:
            return
        order = s.value("order")
        new: set[str] = set()
        if isinstance(order, list):
            known = [k for k in order if k in self.series_by_key]
            new = {k for k in self.order if k not in known}
            # A series new to these settings goes next to the one it belongs
            # to (a channel's raw volts after its calibrated value).
            merged = list(known)
            for k in self.order:
                if k in new:
                    of = self.series_by_key[k].get("of")
                    merged.insert(merged.index(of) + 1 if of in merged else len(merged), k)
            self.order = merged
        shown = s.value("shown")
        if isinstance(shown, list):
            self.shown = {k for k in shown if k in self.series_by_key}
            # New series take their default visibility (raw volts: shown).
            self.shown |= {k for k in new if self.series_by_key[k]["show"]}
        try:
            self.window_s = int(s.value("window", self.window_s))
        except (TypeError, ValueError):
            pass
        if self.window_s not in [w for w, _ in WINDOWS]:
            self.window_s = 30
        self.view = s.value("view", self.view) if s.value("view") in ("cards", "overlay") else "cards"
        fixed = s.value("fixed")
        if isinstance(fixed, dict):
            self._fixed = fixed

    def _save_settings(self) -> None:
        s = self.settings
        if s is None:
            return
        s.setValue("order", self.order)
        s.setValue("shown", sorted(self.shown))
        s.setValue("window", self.window_s)
        s.setValue("view", self.view)
        s.setValue("fixed", {k: list(c.fixed) for k, c in self.cards.items() if c.fixed})
        s.sync()

    # -- window geometry -------------------------------------------------------------------
    def _build_menu(self) -> None:
        view = self.menuBar().addMenu("View")
        fit = view.addAction("Fit to screen")
        fit.setShortcut(QtGui.QKeySequence("Ctrl+0"))
        fit.triggered.connect(lambda: self.fit_to_screen(force=True))
        self.dac_action = view.addAction("Show DAC panel")
        self.dac_action.setCheckable(True)
        self.dac_action.setChecked(True)
        self.dac_action.toggled.connect(self.dac_panel.setVisible)

    def _screens(self) -> list:
        """Available areas, the screen the window is on (or the cursor's,
        else the primary) first."""
        app = QtGui.QGuiApplication
        first = self.screen() if self.isVisible() else (app.screenAt(QtGui.QCursor.pos())
                                                         or app.primaryScreen())
        screens = [first] + [sc for sc in app.screens() if sc is not first]
        out = []
        for sc in screens:
            if sc is not None:
                g = sc.availableGeometry()
                out.append((g.x(), g.y(), g.width(), g.height()))
        return out

    def saved_geometry(self) -> tuple | None:
        if self.settings is None:
            return None
        g = self.settings.value("window_geometry")
        try:
            g = tuple(int(v) for v in g)
            return g if len(g) == 4 else None
        except (TypeError, ValueError):
            return None

    def fit_to_screen(self, force: bool = False, screens: list | None = None) -> tuple:
        """Place the window inside the available area of its screen: the
        saved geometry when it is still on a screen (clamped), else centred
        at the default size. `force` ignores the saved geometry (View →
        Fit to screen fills most of the current screen)."""
        screens = screens or self._screens()
        if force and screens:
            sx, sy, sw, sh = screens[0]
            rect = fit_rect(None, screens, preferred=(sw, sh))
        else:
            rect = fit_rect(None if force else self.saved_geometry(), screens)
        if self.isMaximized() or self.isFullScreen():
            self.showNormal()
        # `rect` is the outer frame (title bar included); Qt places the client
        # area. Before the first show the frame is unknown: assume a title bar.
        fg, g = self.frameGeometry(), self.geometry()
        if self.isVisible() and fg.height() > g.height():
            extra_w, extra_h = fg.width() - g.width(), fg.height() - g.height()
        else:
            extra_w, extra_h = 0, FRAME_TOP_GUESS
            self._refit = rect  # Redone with the real frame once shown.
        x, y, w, h = rect
        self.resize(max(1, w - extra_w), max(1, h - extra_h))
        self.move(x, y)  # Top-level move() places the frame's corner.
        return rect

    def showEvent(self, e) -> None:  # noqa: N802
        super().showEvent(e)
        rect = getattr(self, "_refit", None)
        if rect is not None:
            self._refit = None
            QtCore.QTimer.singleShot(0, lambda: self._apply_frame(rect))

    def _apply_frame(self, rect) -> None:
        fg, g = self.frameGeometry(), self.geometry()
        x, y, w, h = rect
        self.resize(max(1, w - (fg.width() - g.width())), max(1, h - (fg.height() - g.height())))
        self.move(x, y)

    def _save_geometry(self) -> None:
        if self.settings is not None and not (self.isMaximized() or self.isFullScreen()):
            g = self.frameGeometry()
            self.settings.setValue("window_geometry", [g.x(), g.y(), g.width(), g.height()])

    # -- layout -------------------------------------------------------------------------------
    def _pill(self, text: str) -> QtWidgets.QLabel:
        return _label(text, name="pill")

    def _build_header(self) -> QtWidgets.QWidget:
        """One row that never wraps: the title, the status pills (they give
        way first: the ones that do not fit move into a "…" menu) and a fixed,
        right-aligned group of actions."""
        box = QtWidgets.QWidget()
        self.header = box
        h = QtWidgets.QHBoxLayout(box)
        h.setContentsMargins(0, 0, 0, 0)
        h.setSpacing(6)
        title = _label("DAQ Bench")
        title.setStyleSheet("font-size:18px; font-weight:700; margin-right:8px;")
        h.addWidget(title)
        self.p_link = self._pill("connecting")
        self.p_uptime = self._pill("uptime -")
        self.p_frames = self._pill("frames -")
        self.p_net = self._pill("network -")
        self.p_vdda = self._pill("VDDA -")
        self.p_temp = self._pill("MCP -")
        self.p_cpu = self._pill("DAQ CPU -")
        self.p_cpu.setToolTip("The DAQ's own thread CPU load over the last second (firmware 2.2+)")
        self.pills = PillBar([self.p_link, self.p_net, self.p_cpu, self.p_uptime, self.p_vdda,
                              self.p_temp, self.p_frames])
        h.addWidget(self.pills, 1)
        actions = QtWidgets.QWidget()
        self.actions = actions
        a = QtWidgets.QHBoxLayout(actions)
        a.setContentsMargins(0, 0, 0, 0)
        a.setSpacing(6)
        self.port_box = QtWidgets.QComboBox()
        self.port_box.setSizeAdjustPolicy(
            QtWidgets.QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.port_box.setMinimumContentsLength(8)
        self.port_box.setToolTip("ST-Link virtual COM ports (ST-Links first)")
        self.rescan_btn = QtWidgets.QPushButton("Rescan")
        self.rescan_btn.setToolTip("List the serial ports again")
        self.rescan_btn.clicked.connect(lambda: self.rescan(auto=False))
        self.connect_btn = QtWidgets.QPushButton("Disconnect")
        self.connect_btn.setFixedWidth(self.connect_btn.sizeHint().width())
        self.connect_btn.setText("Connect")
        self.connect_btn.clicked.connect(self._connect_clicked)
        self.simnet = QtWidgets.QCheckBox("sim CAN")
        self.simnet.setToolTip("Simulator only: pretend CAN traffic is present (the station owns the DAC)")
        self.simnet.setVisible(self.simulate)
        self.simnet.toggled.connect(lambda on: self.request_sim.emit(on))
        self.rec_btn = QtWidgets.QPushButton("■ Stop 00:00:00")
        # Fixed width: idle and recording (with its elapsed time) look the same size.
        self.rec_btn.setFixedWidth(self.rec_btn.sizeHint().width() + 8)
        self.rec_btn.setText("Record CSV")
        self.rec_btn.setToolTip("Record every sample from now on to a new CSV file in the record directory")
        self.rec_btn.clicked.connect(self._toggle_record)
        self.rec_started: float | None = None
        for wdg in (self.port_box, self.rescan_btn, self.connect_btn, self.simnet, self.rec_btn):
            a.addWidget(wdg)
        actions.setSizePolicy(QtWidgets.QSizePolicy.Policy.Fixed, QtWidgets.QSizePolicy.Policy.Preferred)
        h.addWidget(actions, 0)
        # Kept for callers; the recording file and row count are in the button's tooltip.
        self.rec_info = _label("", muted=True)
        self.rec_info.setVisible(False)
        return box

    def _build_charts(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 8, 0, 0)
        self.toolbar, bar = _flow_widget()
        bar.addWidget(_label("Window", muted=True))
        self.win_group = QtWidgets.QButtonGroup(self)
        for secs, text in WINDOWS:
            b = QtWidgets.QPushButton(text)
            b.setCheckable(True)
            b.setChecked(secs == self.window_s)
            b.setProperty("seconds", secs)
            self.win_group.addButton(b)
            bar.addWidget(b)
        self.win_group.buttonClicked.connect(lambda b: self.set_window(b.property("seconds")))
        self.view_group = QtWidgets.QButtonGroup(self)
        for key, text in (("cards", "Per channel"), ("overlay", "Overlay")):
            b = QtWidgets.QPushButton(text)
            b.setCheckable(True)
            b.setChecked(key == self.view)
            b.setProperty("view", key)
            self.view_group.addButton(b)
            bar.addWidget(b)
        self.view_group.buttonClicked.connect(lambda b: self.set_view(b.property("view")))
        self.norm = QtWidgets.QComboBox()
        self.norm.addItems(["Shared Y axis", "Normalised (each 0–100 %)"])
        self.norm.setToolTip("Overlay: one shared Y axis, or each channel scaled to its own window range")
        self.norm.currentIndexChanged.connect(self._set_norm)
        bar.addWidget(self.norm)
        self.pause_btn = QtWidgets.QPushButton("Pause")
        self.pause_btn.setCheckable(True)
        self.pause_btn.setToolTip("Freeze the charts (Space). Samples keep being buffered.")
        self.pause_btn.clicked.connect(self.toggle_pause)
        clear = QtWidgets.QPushButton("Clear")
        clear.setToolTip("Drop the buffered samples from the charts and the export")
        clear.clicked.connect(self.clear)
        export = QtWidgets.QPushButton("Export CSV…")
        export.setToolTip("Save the samples in the current window (as shown, honouring Pause/Clear)")
        export.clicked.connect(self._export_dialog)
        chans = QtWidgets.QPushButton("Channels…")
        chans.setToolTip("Show, hide and reorder channels")
        chans.clicked.connect(self.edit_channels)
        for b in (self.pause_btn, clear, export, chans):
            bar.addWidget(b)
        self.perf = _label("", muted=True)
        self.perf.setToolTip("This computer's bench-tool process: stream rate, buffered samples, redraws "
                             "and its CPU use (the DAQ's own load is the DAQ CPU pill)")
        bar.addWidget(self.perf)
        v.addWidget(self.toolbar)

        self.stack = QtWidgets.QStackedWidget()
        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.flow = FlowGrid()
        self.scroll.setWidget(self.flow)
        self.scroll.verticalScrollBar().valueChanged.connect(self._mark_dirty)
        self.stack.addWidget(self.scroll)

        ov = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        self.overlay = _plot_widget(160)
        ov.addWidget(self.overlay)
        self.legend = QtWidgets.QTableWidget(0, 6)
        self.legend.setHorizontalHeaderLabels(["", "Channel", "Now", "Min", "Max", "Unit"])
        self.legend.verticalHeader().setVisible(False)
        self.legend.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
        self.legend.setSelectionMode(QtWidgets.QAbstractItemView.SelectionMode.NoSelection)
        hh = self.legend.horizontalHeader()
        for col in range(6):
            hh.setSectionResizeMode(col, QtWidgets.QHeaderView.ResizeMode.Stretch if col == 1 else
                                    QtWidgets.QHeaderView.ResizeMode.ResizeToContents)
        self.legend.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        self.legend.setMinimumWidth(160)
        ov.addWidget(self.legend)
        ov.setStretchFactor(0, 1)
        ov.setCollapsible(0, False)
        ov.setSizes([700, 420])
        self.overlay_curves: dict[str, pg.PlotDataItem] = {}
        self.stack.addWidget(ov)
        self.stack.setCurrentIndex(0 if self.view == "cards" else 1)
        v.addWidget(self.stack, 1)
        return page

    def _build_tables(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 8, 0, 0)
        v.addWidget(_label("Board status (every STATUS field the board reports)", muted=True))
        self.status_table = QtWidgets.QTableWidget(0, 2)
        self.status_table.setHorizontalHeaderLabels(["Field", "Value"])
        self.status_table.setMaximumHeight(200)
        v.addWidget(self.status_table, 2)
        v.addWidget(_label("MCP3564R channels", muted=True))
        self.mcp_table = QtWidgets.QTableWidget(0, 9)
        self.mcp_table.setHorizontalHeaderLabels(["Ch", "Input", "State", "Age ms", "Code", "Pin V",
                                                  "Value", "Calibrated", "Unit"])
        v.addWidget(self.mcp_table, 3)
        v.addWidget(_label("STM32 analog", muted=True))
        self.an_table = QtWidgets.QTableWidget(0, 3)
        self.an_table.setHorizontalHeaderLabels(["Value", "Reading", "Unit"])
        v.addWidget(self.an_table, 4)
        for t in (self.mcp_table, self.an_table, self.status_table):
            t.verticalHeader().setVisible(False)
            t.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            t.horizontalHeader().setStretchLastSection(True)
        return page

    def _build_dac_panel(self) -> QtWidgets.QWidget:
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(260)
        scroll.setHorizontalScrollBarPolicy(QtCore.Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        w = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(w)
        v.setContentsMargins(4, 0, 4, 0)
        head = _label("DAC")
        head.setStyleSheet(f"font-weight:700; color:{MUTED}; letter-spacing:1px;")
        v.addWidget(head)
        self.gate = _label("-", name="banner")
        self.gate.setWordWrap(True)
        v.addWidget(self.gate)
        self.dac_boxes = []
        for c in range(P.DAC_CHANNELS):
            box = DacBox(c)
            box.set_requested.connect(self.request_set)
            box.set_requested.connect(lambda c, *_: self.waves.pop(c, None))
            box.wave_requested.connect(self.request_wave)
            box.off_requested.connect(self.request_off)
            self.dac_boxes.append(box)
            v.addWidget(box)
        kg = QtWidgets.QGroupBox("KG50 input")
        kl = QtWidgets.QVBoxLayout(kg)
        row = QtWidgets.QHBoxLayout()
        self.kg50_box = QtWidgets.QComboBox()
        self.kg50_box.addItem("P8 (CH1, AMP2)", 0)
        self.kg50_box.addItem("P6 differential (CH9, PGA ×16)", 1)
        self.kg50_btn = QtWidgets.QPushButton("Apply")
        self.kg50_btn.clicked.connect(lambda: self.request_kg50.emit(int(self.kg50_box.currentData())))
        row.addWidget(self.kg50_box, 1)
        row.addWidget(self.kg50_btn)
        kl.addLayout(row)
        self.kg50_now = _label("Now: -", muted=True)
        self.kg50_now.setWordWrap(True)
        kl.addWidget(self.kg50_now)
        self.kg50_msg = _label("", name="msg")
        self.kg50_msg.setWordWrap(True)
        kl.addWidget(self.kg50_msg)
        kg.setToolTip("Which physical input is the 50 kg load cell. Bench switching follows the DAC's "
                      "rule (network down only); the station's selection wins once it is connected. "
                      "Saved to flash like the station's.")
        v.addWidget(kg)
        v.addStretch(1)
        scroll.setWidget(w)
        self.dac_panel = scroll
        return scroll

    # -- card management ---------------------------------------------------------------------
    def _colors(self) -> dict[str, str]:
        vis = [k for k in self.order if k in self.shown]
        return {k: SERIES_COLORS[i % len(SERIES_COLORS)] for i, k in enumerate(vis)}

    def _rebuild_cards(self) -> None:
        colors = self._colors()
        vis = [k for k in self.order if k in self.shown]
        for k in vis:
            if k not in self.cards:
                card = ChartCard(self.series_by_key[k], colors[k])
                card.hide_requested.connect(self.hide_channel)
                card.range_changed.connect(self._range_changed)
                fx = self._fixed.get(k)
                if fx and len(fx) == 2:
                    card.fixed = (float(fx[0]), float(fx[1]))
                    card.ybtn.setText("Y fixed")
                self.cards[k] = card
            self.cards[k].set_color(colors[k])
        for k in list(self.cards):
            if k not in self.shown:
                card = self.cards.pop(k)
                self.flow.grid.removeWidget(card)
                card.deleteLater()
        for k in vis:
            # A readback shares its commanded chart's time axis.
            pk = self.cards[k].pair_key
            self.cards[k].plot.setXLink(self.cards[pk].plot if pk in self.cards else None)
        self.flow.set_cards([self.cards[k] for k in vis])
        ip = self.overlay.getPlotItem()
        for k in list(self.overlay_curves):
            if k not in self.shown:
                ip.removeItem(self.overlay_curves.pop(k))
        for k in vis:
            if k not in self.overlay_curves:
                self.overlay_curves[k] = ip.plot(connect="finite")
            self.overlay_curves[k].setPen(pg.mkPen(colors[k], width=LINE_WIDTH))
        self.legend.setRowCount(len(vis))
        for i, k in enumerate(vis):
            s = self.series_by_key[k]
            sw = QtWidgets.QTableWidgetItem("●")
            sw.setForeground(QtGui.QColor(colors[k]))
            self.legend.setItem(i, 0, sw)
            self.legend.setItem(i, 1, QtWidgets.QTableWidgetItem(s["label"]))
            for col in (2, 3, 4):
                self.legend.setItem(i, col, QtWidgets.QTableWidgetItem("-"))
            self.legend.setItem(i, 5, QtWidgets.QTableWidgetItem(s["unit"]))
        self._mark_dirty()

    def _range_changed(self, _key: str) -> None:
        self._save_settings()
        self._mark_dirty()

    def hide_channel(self, key: str) -> None:
        self.shown.discard(key)
        self._rebuild_cards()
        self._save_settings()

    def edit_channels(self) -> None:
        dlg = ChannelsDialog(self.series, self.order, self.shown, self)
        if dlg.exec():
            self.set_channels(*dlg.result_order())

    def set_channels(self, order: list[str], shown: set[str]) -> None:
        self.order = [k for k in order if k in self.series_by_key]
        self.order += [k for k in self.series_by_key if k not in self.order]
        self.shown = set(shown) & set(self.series_by_key)
        self._rebuild_cards()
        self._save_settings()

    # -- controls ------------------------------------------------------------------------------
    def _mark_dirty(self, *_):
        self.dirty = True

    def set_window(self, seconds: int) -> None:
        self.window_s = int(seconds)
        for b in self.win_group.buttons():
            b.setChecked(b.property("seconds") == self.window_s)
        self._save_settings()
        self._mark_dirty()

    def set_view(self, view: str) -> None:
        self.view = view
        for b in self.view_group.buttons():
            b.setChecked(b.property("view") == view)
        self.stack.setCurrentIndex(0 if view == "cards" else 1)
        self._save_settings()
        self._mark_dirty()

    def _set_norm(self, i: int) -> None:
        self.overlay_norm = i == 1
        self._mark_dirty()

    def toggle_pause(self) -> None:
        if self.paused_end is None:
            self.paused_end = self.buffer.last_time() or 0.0
        else:
            self.paused_end = None
        self.pause_btn.setChecked(self.paused_end is not None)
        self.pause_btn.setText("Resume" if self.paused_end is not None else "Pause")
        self._mark_dirty()

    def clear(self) -> None:
        self.buffer.clear()
        self.clear_after_n = self.last_n
        if self.paused_end is not None:
            self.toggle_pause()
        self._mark_dirty()

    def export_rows(self) -> list[dict]:
        """The rows the charts show now: the selected window ending at the
        newest sample (or at the paused moment), after the last Clear."""
        if self.app is None:
            return []
        end = None if self.paused_end is None else int(self.paused_end)
        return self.app.export_rows(self.window_s, end, self.clear_after_n)

    # -- port picker ---------------------------------------------------------------------------
    def rescan(self, auto: bool = True, comports=None) -> None:
        """Refill the port list. With `auto` and nothing connected, connect
        when exactly one ST-Link is present and the set of ST-Links changed
        since the last try (so a failing port is not retried in a loop)."""
        if self.simulate:
            self.port_box.clear()
            self.port_box.addItem("Simulator", "simulator")
            self.rescan_btn.setEnabled(False)
            return
        try:
            self.ports = bench_discover.list_all(comports)
        except RuntimeError as e:  # pyserial missing.
            self.ports = []
            self.p_link.setToolTip(str(e))
        current = self.connected_port or self.port_box.currentData()
        links = bench_discover.stlinks(self.ports)
        others = [p for p in self.ports if not p.is_stlink]
        self.port_box.blockSignals(True)
        self.port_box.clear()
        for p in links:
            self.port_box.addItem(p.label(), p.device)
        for p in others:
            self.port_box.addItem(f"{p.label()}  (not an ST-Link)", p.device)
        if not self.ports:
            self.port_box.addItem("no serial ports found", None)
        i = self.port_box.findData(current) if current else -1
        self.port_box.setCurrentIndex(i if i >= 0 else 0)
        self.port_box.blockSignals(False)
        seen = tuple(p.device for p in links)
        if auto and self.connected_port is None and len(links) == 1 and seen != self._auto_seen:
            self._auto_seen = seen
            self.request_connect.emit(links[0].device)
        elif auto and not links:
            self._auto_seen = ()

    def port_info(self, device: str) -> bench_discover.PortInfo:
        for p in self.ports:
            if p.device == device:
                return p
        return bench_discover.PortInfo(device)

    def _connect_clicked(self) -> None:
        if self.connected_port is not None:
            self.request_disconnect.emit()
            return
        dev = self.port_box.currentData()
        if dev:
            self.request_connect.emit(dev)

    def set_app(self, app: BenchApp | None, port: str | None, note: str = "") -> None:
        """Attach a new session (or none): the charts start empty."""
        self.app = app
        self.connected_port = port if app is not None else None
        self.buffer.clear()
        self.last_n = self.clear_after_n = 0
        self.paused_end = None
        self.waves.clear()
        self.pause_btn.setChecked(False)
        self.pause_btn.setText("Pause")
        self.state = None
        self.connect_btn.setText("Disconnect" if app is not None else "Connect")
        self.port_box.setEnabled(app is None and not self.simulate)
        if app is None:
            self.p_link.setText("disconnected")
            self.p_link.setToolTip(note)
            _restyle(self.p_link, tone="bad" if note else "")
            self.gate.setText(note or "Not connected. Pick the ST-Link port and press Connect.")
            _restyle(self.gate, tone="bad")
            for box in self.dac_boxes:
                box.set_btn.setEnabled(False)
                box.off_btn.setEnabled(False)
        else:
            for box in self.dac_boxes:
                box.off_btn.setEnabled(True)
            self.p_link.setText(port or "connecting")
            _restyle(self.p_link, tone="")
        self._mark_dirty()

    def export_csv(self, path: Path) -> int:
        rows = self.export_rows()
        Path(path).write_text(csv_text(rows), encoding="utf-8", newline="")
        return len(rows)

    def _export_dialog(self) -> None:
        name = time.strftime("daq_bench_window_%Y%m%d_%H%M%S.csv")
        path, _ = QtWidgets.QFileDialog.getSaveFileName(self, "Export the window as CSV",
                                                        str(self.record_dir / name), "CSV (*.csv)")
        if path:
            try:
                n = self.export_csv(Path(path))
                if self.app is not None:
                    self.app.client.event("export", f"{n} rows ({self.window_s} s window) to {path}")
            except OSError as e:
                QtWidgets.QMessageBox.warning(self, "Export failed", str(e))

    def _show_recording(self, rec: dict | None) -> None:
        """Recording state in place: text, colour and elapsed time change; the
        button's (fixed) width does not."""
        if rec:
            if self.rec_started is None:
                self.rec_started = time.monotonic()
            el = int(time.monotonic() - self.rec_started)
            self.rec_btn.setText(f"■ Stop {el // 3600:02d}:{el // 60 % 60:02d}:{el % 60:02d}")
            self.rec_btn.setToolTip(f"Recording to {rec['path']} ({rec['rows']} rows). Click to stop.")
            self.rec_info.setText(f"{rec['path']} ({rec['rows']} rows)")
            _restyle(self.rec_btn, tone="bad")
        else:
            self.rec_started = None
            self.rec_btn.setText("Record CSV")
            self.rec_btn.setToolTip("Record every sample from now on to a new CSV file in the record directory")
            self.rec_info.setText("")
            _restyle(self.rec_btn, tone="")

    def _toggle_record(self) -> None:
        self.request_record.emit("stop" if self.state and self.state.get("recording") else "start")

    @QtCore.Slot(int, dict)
    def on_record_reply(self, status: int, body: dict) -> None:
        if status != 200:
            QtWidgets.QMessageBox.warning(self, "Recording", body.get("error", "recording failed"))

    @QtCore.Slot(int, bool, str)
    def on_kg50_reply(self, ok: bool, text: str) -> None:
        self.kg50_msg.setText(text)
        _restyle(self.kg50_msg, tone="ok" if ok else "bad")

    def on_dac_reply(self, channel: int, ok: bool, text: str) -> None:
        self.dac_boxes[channel].show_message(ok, text)

    @QtCore.Slot(str)
    def on_failed(self, text: str) -> None:
        if self.app is None:
            return
        self.p_link.setText("link error")
        self.p_link.setToolTip(text)
        _restyle(self.p_link, tone="bad")

    # -- data ------------------------------------------------------------------------------------
    @QtCore.Slot(list)
    def on_rows(self, rows: list) -> None:
        if self.app is None:
            return  # Queued from a session that was just closed.
        if rows and rows[0]["n"] <= self.last_n and rows[0]["n"] == 1:
            self.buffer.clear()  # The tool's own history restarted.
        rows = [r for r in rows if r["n"] > self.clear_after_n]
        self.buffer.append_rows(rows)
        if rows:
            self.last_n = rows[-1]["n"]
        if self.paused_end is None:
            self.dirty = True

    @QtCore.Slot(int, str, dict, int)
    def on_wave_started(self, channel: int, shape: str, values: dict, uptime_ms: int) -> None:
        self.waves[channel] = (shape, dict(values), uptime_ms)
        self._mark_dirty()

    def _wave_xy(self, channel: int, t_end: float, buckets: int):
        """The commanded waveform over the visible window (x in s before
        t_end), or None. Faster than the chart can show: its envelope."""
        import bench_waveforms as W  # noqa: PLC0415
        shape, values, t0 = self.waves[channel]
        start = max(t0, t_end - self.window_s * 1000.0)
        if start >= t_end:
            return None
        n = max(2, 2 * buckets)
        ts = np.linspace(start, t_end, n)
        f = float(values.get("frequency_hz", 0.0)) if shape not in ("staircase", "dc") else 0.0
        if f * self.window_s > buckets / 2:
            off, amp = values.get("offset_v", 0.0), values.get("amplitude_v", 0.0)
            xs = np.array([start, t_end, np.nan, start, t_end])
            ys = np.array([off + amp, off + amp, np.nan, off - amp, off - amp])
            return (xs - t_end) / 1000.0, ys
        ys = np.array(W.commanded(shape, values, [(t - t0) / 1000.0 for t in ts]))
        return (ts - t_end) / 1000.0, ys

    @QtCore.Slot(dict)
    def on_state(self, s: dict) -> None:
        if self.app is None:
            return
        self.state = s
        self._render_state(s)

    def _render_state(self, s: dict) -> None:
        st, info, sm = s.get("status"), s.get("info"), s.get("sample")
        if info and not s.get("error"):
            self.connected_ok.emit()
        if s.get("error"):
            self.p_link.setText("link error")
            self.p_link.setToolTip(s["error"])
            _restyle(self.p_link, tone="bad")
        else:
            self.p_link.setText("simulator" if s["simulated"] else (s["port"] or "connected"))
            self.p_link.setToolTip("")
            _restyle(self.p_link, tone="ok")
        if s.get("rate_hz"):
            self.rate_guess = s["rate_hz"]
        gate_ok, gate_text = False, "No status from the board yet."
        if st:
            self.p_uptime.setText(f"uptime {st['uptime_ms'] / 1000:.1f} s")
            self.p_frames.setText(f"frames {st['frames_ok']} ok / {st['frames_bad']} bad")
            self.p_net.setText("network UP (station owns DAC)" if st["network_up"] else "network down")
            _restyle(self.p_net, tone="warn" if st["network_up"] else "ok")
            gate_text = st.get("bench_gate_help") or GATE_HELP.get(st["bench_gate"], "")
            gate_ok = st["bench_gate"] == 0
            for c, d in enumerate(st["dac"]):
                # Off in a STATUS taken after the waveform started: it ended.
                if not d["active"] and c in self.waves and st["uptime_ms"] > self.waves[c][2] + 100:
                    self.waves.pop(c, None)
            self._render_board_status(st)
            board = st.get("board")
            if board:
                cpu = board.get("cpu_load_pct")
                self.p_cpu.setText("DAQ CPU -" if cpu is None else f"DAQ CPU {cpu:.0f} %")
                self.p_cpu.setToolTip(
                    f"The DAQ's own thread CPU load over the last {board['cpu_window_ms'] / 1000:.1f} s. "
                    f"Acquisition cycle {board['acq_cycle_ms']} ms (worst {board['acq_cycle_max_ms']} ms, "
                    f"period 2 ms), {board['acq_overruns']} overruns.")
                _restyle(self.p_cpu, tone="warn" if cpu is not None and cpu >= 80 else "")
                self.kg50_now.setText(f"Now: {board['kg50_input_name']} ({board['kg50_source_name']})")
            else:
                self.p_cpu.setText("DAQ CPU n/a")
                self.p_cpu.setToolTip("This firmware does not report its CPU load (protocol before 2.2)")
                self.kg50_now.setText("Now: not reported by this firmware")
        if info and not info["dac_control"]:
            gate_ok, gate_text = False, ("This firmware build cannot drive the DAC from the bench "
                                         "(dac_control = 0).")
        gate_ok = bool(gate_ok and info and info["dac_control"])
        kg50_ok = bool(st and st.get("board") and not st["network_up"] and st["bench_gate"] in (0, 0xF0))
        self.kg50_btn.setEnabled(kg50_ok)
        self.kg50_btn.setToolTip("" if kg50_ok else ("Needs firmware 2.2+" if not (st and st.get("board"))
                                                    else gate_text))
        self.gate.setText(gate_text)
        _restyle(self.gate, tone="ok" if gate_ok else "bad")
        if sm:
            self.p_vdda.setText(f"VDDA {fmt(sm['vdda_v'], 3)} V")
            self.p_temp.setText(f"MCP {fmt(sm['mcp_temp_c'], 1)} °C")
            self._render_tables(sm)
        for box in self.dac_boxes:
            if info:
                box.apply_info(info)
                box.set_waveforms(info)
            box.update_state(s, gate_ok, gate_text)
        if self.simnet.isVisible() != bool(s["simulated"]) and self.isVisible():
            self.simnet.setVisible(bool(s["simulated"]))
        self.simnet.blockSignals(True)
        self.simnet.setChecked(bool(s.get("sim_network_up")))
        self.simnet.blockSignals(False)
        rec = s.get("recording")
        self._show_recording(rec)
        units = {x["key"]: x["unit"] for x in s.get("series", [])}
        for k, card in self.cards.items():
            if k in units:
                card.set_unit(units[k])
                self.series_by_key[k]["unit"] = units[k]
        ev = s.get("events", [])
        sig = (len(ev), ev[-1]["time"] if ev else None)
        if sig != self._events_sig:
            self._events_sig = sig
            self.events.clear()
            for e in reversed(ev):
                it = QtWidgets.QListWidgetItem(
                    f"{time.strftime('%H:%M:%S', time.localtime(e['time']))}  {e['kind']}: {e['message']}")
                if e["kind"] in ("refused", "error"):
                    it.setForeground(QtGui.QColor(BAD_FG))
                self.events.addItem(it)

    def _render_board_status(self, st: dict) -> None:
        if self.tabs.currentIndex() != 1:
            return
        rows = [(k, _value_text(v)) for k, v in st.items() if k != "dac"]
        t = self.status_table
        t.setRowCount(len(rows))
        for i, (k, v) in enumerate(rows):
            for j, c in enumerate((k.replace("_", " "), v)):
                it = t.item(i, j)
                if it is None:
                    t.setItem(i, j, QtWidgets.QTableWidgetItem(c))
                elif it.text() != c:
                    it.setText(c)

    def _render_tables(self, sm: dict) -> None:
        if self.tabs.currentIndex() != 1:
            return
        t = self.mcp_table
        t.setRowCount(len(sm["mcp"]))
        for i, m in enumerate(sm["mcp"]):
            state = "ok" if m["valid"] else "invalid"
            if m["over_high"]:
                state += ", over high"
            if m["over_low"]:
                state += ", over low"
            cells = [f"CH{m['channel']}", m.get("label", ""), state,
                     "old/never" if m["age_ms"] is None else str(m["age_ms"]), str(m["code"]),
                     fmt(m["pin_v"], 6), fmt(m["value"], 6), fmt(m["calibrated"], 3), m["unit_name"]]
            for j, c in enumerate(cells):
                it = t.item(i, j)
                if it is None:
                    t.setItem(i, j, QtWidgets.QTableWidgetItem(c))
                elif it.text() != c:
                    it.setText(c)
        a = self.an_table
        a.setRowCount(len(sm["analog"]))
        for i, x in enumerate(sm["analog"]):
            for j, c in enumerate((x["name"], fmt(x["value"], 4), x["unit"])):
                it = a.item(i, j)
                if it is None:
                    a.setItem(i, j, QtWidgets.QTableWidgetItem(c))
                elif it.text() != c:
                    it.setText(c)

    # -- rendering ---------------------------------------------------------------------------
    def _series_xy(self, key: str, sl: slice, t_end: float, buckets: int):
        t = self.buffer.t[sl]
        v = self.buffer.column(key)[sl]
        w = self.window_s * 1000.0
        x, y = decimate_minmax(t, v, t_end - w, t_end, buckets)
        x = (x - t_end) / 1000.0
        gap = max(1.0, 5.0 / max(1, self.rate_guess), 3.0 * self.window_s / max(1, buckets))
        x, y = break_gaps(x, y, gap)
        return x, y, v

    def render(self) -> None:
        now = time.monotonic()
        if now - self._fps_mark[0] >= 1.0:
            t0, f0, c0 = self._fps_mark
            cpu = time.process_time()
            self.fps = (self.frames - f0) / (now - t0)
            self.cpu = 100.0 * (cpu - c0) / (now - t0)
            self._fps_mark = (now, self.frames, cpu)
            self.perf.setText(f"{self.rate_guess} Hz stream · {len(self.buffer)} samples · "
                              f"{self.fps:.0f} fps · Tool CPU {self.cpu:.0f} %"
                              + (" · PAUSED" if self.paused_end is not None else ""))
        if not self.dirty:
            return
        # A long window moves less than a pixel per sample: redraw about
        # few times per pixel of scroll instead of at the stream rate.
        px = max(100, self.overlay.width() if self.view == "overlay" else
                 (next(iter(self.cards.values())).plot.width() if self.cards else 300) - 60)
        min_ms = min(MAX_FRAME_MS, max(RENDER_MS, self.window_s * 1000.0 / px / 4.0))
        if (now - self._last_frame) * 1000.0 < min_ms - 1.0:
            return
        self._last_frame = now
        self.dirty = False
        start = time.perf_counter()
        t_end = self.paused_end if self.paused_end is not None else (self.buffer.last_time() or 0.0)
        sl = self.buffer.window(t_end, self.window_s)
        if self.view == "cards":
            self._render_cards(sl, t_end)
        else:
            self._render_overlay(sl, t_end)
        self.frames += 1
        self.render_s += time.perf_counter() - start

    def _render_cards(self, sl: slice, t_end: float) -> None:
        for k, card in self.cards.items():
            if card.visibleRegion().isEmpty():
                continue  # Off screen: drawn when scrolled into view.
            buckets = max(50, card.plot.width() - 60)
            x, y, raw = self._series_xy(card.plot_key, sl, t_end, buckets)
            if card.volts_key:
                # The other quantity of the same channel, latest value.
                other = card.key if card.chart_volts else card.volts_key
                col = self.buffer.column(other)[sl]
                ov = float(col[-1]) if len(col) else math.nan
                unit = card.series.get("unit", "") if card.chart_volts else "V"
                card.sub.setText(("calibrated " if card.chart_volts else "raw ") +
                                 (f"{ov:.{3 if card.chart_volts else 6}f} {unit}" if math.isfinite(ov) else "-"))
            st = window_stats(raw)
            lo, hi = (st[0], st[1]) if st else (math.nan, math.nan)
            ch = card.series.get("dac")
            wxy = self._wave_xy(ch, t_end, buckets) if ch in self.waves else None
            if wxy is not None:
                # A running waveform: the commanded chart draws the waveform the
                # board plays (its envelope at this zoom), its only series.
                x, y = wxy
                fin = y[np.isfinite(y)]
                if len(fin):
                    lo, hi = float(fin.min()), float(fin.max())
            card.curve.setData(x, y, connect="finite")
            item = card.plot.getPlotItem()
            item.setXRange(-self.window_s, 0, padding=0)
            pair = self.cards.get(card.pair_key) if card.pair_key and card.match_pair else None
            yr = card.fixed or (pair.last_range if pair is not None else nice_range(lo, hi))
            card.last_range = yr
            item.setYRange(*yr, padding=0)
            last = raw[-1] if len(raw) else math.nan
            d = value_digits((hi - lo) if st else 0.0, last if math.isfinite(last) else 0.0)
            card.value.setText(f"{last:.{d}f}" if math.isfinite(last) else "-")
            if st:
                card.stats.setText(f"min {st[0]:.{d}f}   max {st[1]:.{d}f}   mean {st[2]:.{d}f}")
                card.stats.setToolTip(f"Over the last {self._win_label()}: {st[3]} samples")
            else:
                card.stats.setText(f"no valid samples in the {self._win_label()} window")
            if card.fixed and math.isfinite(last) and not (card.fixed[0] <= last <= card.fixed[1]):
                card.flag.setText("off scale")
            else:
                card.flag.setText("")

    def _win_label(self) -> str:
        return dict(WINDOWS).get(self.window_s, f"{self.window_s} s")

    def _render_overlay(self, sl: slice, t_end: float) -> None:
        item = self.overlay.getPlotItem()
        buckets = max(100, self.overlay.width() - 60)
        lo, hi = math.inf, -math.inf
        vis = [k for k in self.order if k in self.shown]
        for i, k in enumerate(vis):
            x, y, raw = self._series_xy(k, sl, t_end, buckets)
            st = window_stats(raw)
            if self.overlay_norm and st:
                span = st[1] - st[0] or 1.0
                y = (y - st[0]) / span * 100.0
            self.overlay_curves[k].setData(x, y, connect="finite")
            if st:
                if self.overlay_norm:
                    lo, hi = min(lo, 0.0), max(hi, 100.0)
                else:
                    lo, hi = min(lo, st[0]), max(hi, st[1])
            last = raw[-1] if len(raw) else math.nan
            d = value_digits((st[1] - st[0]) if st else 0.0, last if math.isfinite(last) else 0.0)
            cells = (f"{last:.{d}f}" if math.isfinite(last) else "-",
                     f"{st[0]:.{d}f}" if st else "-", f"{st[1]:.{d}f}" if st else "-")
            for col, text in zip((2, 3, 4), cells):
                it = self.legend.item(i, col)
                if it is not None and it.text() != text:
                    it.setText(text)
        item.setXRange(-self.window_s, 0, padding=0)
        item.setYRange(*nice_range(lo, hi), padding=0)
        item.getAxis("left").setLabel("%" if self.overlay_norm else "")

    # -- lifetime --------------------------------------------------------------------------------
    def closeEvent(self, e) -> None:  # noqa: N802
        self._save_geometry()
        self._save_settings()
        self.timer.stop()
        super().closeEvent(e)


class BenchSession:
    """The window plus, while connected, a BenchApp and its worker thread.
    Switching ports (or closing) stops the worker and turns every held
    output off (BenchApp.close) before anything else happens."""

    def __init__(self, make_app=None, settings: QtCore.QSettings | None = None,
                 record_dir: Path | None = None, history_s: float = 600.0,
                 simulate: bool = False) -> None:
        self.make_app = make_app
        self.app: BenchApp | None = None
        self.thread: QtCore.QThread | None = None
        self.worker: BenchWorker | None = None
        self.remembered = False
        self.window = BenchWindow(None, settings, record_dir, history_s, simulate)
        self.window.request_connect.connect(self.connect_port)
        self.window.request_disconnect.connect(lambda: self.disconnect("Disconnected."))
        self.window.connected_ok.connect(self._remember)
        self.closed = False
        self._links = []

    def connect_port(self, port: str) -> None:
        self.disconnect()
        try:
            app = self.make_app(port)
        except (OSError, RuntimeError) as e:
            self.window.set_app(None, None, f"Cannot open {port}: {e}")
            return
        self.connect_app(app, port)

    def connect_app(self, app: BenchApp, port: str | None = None) -> None:
        self.disconnect()
        self.app = app
        self.remembered = False
        self.thread = QtCore.QThread()
        self.thread.setObjectName("bench-io")
        self.worker = BenchWorker(app)
        self.worker.moveToThread(self.thread)
        w, k = self.window, self.worker
        self._links = [(k.rows, w.on_rows), (k.state, w.on_state), (k.failed, w.on_failed),
                       (k.dac_reply, w.on_dac_reply), (k.record_reply, w.on_record_reply),
                       (k.wave_started, w.on_wave_started), (w.request_wave, k.set_wave),
                       (w.request_set, k.set_dac), (w.request_off, k.dac_off),
                       (w.request_record, k.record), (w.request_sim, k.sim_network),
                       (w.request_kg50, k.set_kg50), (k.kg50_reply, w.on_kg50_reply)]
        for sig, slot in self._links:
            sig.connect(slot)
        self.thread.started.connect(k.run)
        w.set_app(app, port or app.port_name)
        self.thread.start()

    def _remember(self) -> None:
        w = self.window
        if not self.remembered and self.app is not None and self.app.sim_board is None \
                and w.connected_port:
            self.remembered = True
            bench_discover.remember(w.port_info(w.connected_port))

    def disconnect(self, note: str = "") -> None:
        if self.app is None:
            return
        for sig, slot in self._links:
            try:
                sig.disconnect(slot)
            except (RuntimeError, TypeError):
                pass
        self._links = []
        self.worker.stopping = True
        self.thread.quit()
        self.thread.wait(5000)
        app, self.app = self.app, None
        app.close()  # Outputs off; the I/O thread has stopped, so no race.
        try:
            app.client.t.close()
        except OSError:
            pass
        self.window.set_app(None, None, note)

    # Older name kept for callers that start a session on one app.
    def start(self) -> None:
        pass

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.disconnect()


def settings_store() -> QtCore.QSettings:
    path = os.environ.get("DAQ_BENCH_SETTINGS")
    if path:
        return QtCore.QSettings(path, QtCore.QSettings.Format.IniFormat)
    return QtCore.QSettings("UB-SEDS", "DAQ Bench")


def run_gui(make_app, port: str | None = None, note: str = "", simulate: bool = False,
            record_dir: Path | None = None, history_s: float = 600.0, out=None) -> int:
    """Open the window; connect to `port` ("simulator" for the model) when
    given, else wait for the user (or a single ST-Link appearing)."""
    qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["daq_bench"])
    qapp.setApplicationName("DAQ Bench")
    qapp.setStyleSheet(STYLE)
    pg.setConfigOptions(antialias=True, foreground=MUTED)
    session = BenchSession(make_app, settings_store(), record_dir, history_s, simulate)
    session.window.rescan(auto=False)
    if port:
        session.connect_port(port)
    else:
        session.window.set_app(None, None, note)
    scan = QtCore.QTimer()
    scan.timeout.connect(lambda: session.app is None and session.window.rescan(auto=True))
    if not simulate:
        scan.start(2000)  # Plug an ST-Link in and it connects.
    # Ctrl-C / SIGTERM close the window (outputs off). Python only runs signal
    # handlers between bytecodes, so a timer wakes the interpreter.
    prev = {}
    for sig in (signal.SIGINT, getattr(signal, "SIGTERM", None)):
        if sig is not None:
            prev[sig] = signal.signal(sig, lambda *_: session.window.close())
    wake = QtCore.QTimer()
    wake.timeout.connect(lambda: None)
    wake.start(200)
    qapp.aboutToQuit.connect(session.close)
    try:
        session.window.fit_to_screen()
        session.window.show()
        if out is not None:
            print("DAQ bench desktop UI running (close the window or Ctrl-C to stop; DAC outputs "
                  "are turned off on exit)", file=out, flush=True)
        return qapp.exec()
    finally:
        session.close()
        for sig, h in prev.items():
            signal.signal(sig, h)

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

import pyqtgraph as pg  # noqa: E402
from PySide6 import QtCore, QtGui, QtWidgets  # noqa: E402

import protocol as P  # noqa: E402
from bench_app import COLUMNS, GATE_HELP, BenchApp, csv_text  # noqa: E402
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
SETPOINT = "#e2e8f0"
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
        self.ybtn.setMenu(menu)
        close = QtWidgets.QToolButton()
        close.setObjectName("flat")
        close.setText("✕")
        close.setToolTip("Hide this channel (Channels… shows it again)")
        close.clicked.connect(lambda: self.hide_requested.emit(self.key))
        head.addWidget(self.dot)
        head.addWidget(self.name, 1)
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
        self.plot = _plot_widget(120)
        self.curve = self.plot.getPlotItem().plot(connect="finite")
        self.setpoint = None
        if series.get("setpoint"):
            self.setpoint = self.plot.getPlotItem().plot(
                pen=pg.mkPen(SETPOINT, width=1.2, style=QtCore.Qt.PenStyle.DashLine), connect="finite")
        lay.addWidget(self.plot)
        self.stats = _label("", muted=True)
        self.stats.setStyleSheet("font-size:11px;")
        lay.addWidget(self.stats)
        self.set_color(color)
        self.setMinimumWidth(300)

    def set_color(self, color: str) -> None:
        self.color = color
        self.dot.setStyleSheet(f"color:{color}; font-size:14px;")
        self.curve.setPen(pg.mkPen(color, width=LINE_WIDTH))

    def set_unit(self, unit: str) -> None:
        if self.unit.text() != unit:
            self.unit.setText(unit)

    def set_auto(self) -> None:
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

class DacBox(QtWidgets.QGroupBox):
    set_requested = QtCore.Signal(int, float, int)
    off_requested = QtCore.Signal(int)

    def __init__(self, channel: int) -> None:
        super().__init__(f"OUT{channel + 1}  ({'PA5' if channel else 'PA4'})")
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
        row = QtWidgets.QHBoxLayout()
        self.volts = QtWidgets.QDoubleSpinBox()
        self.volts.setDecimals(3)
        self.volts.setSingleStep(0.01)
        self.volts.setSuffix(" V")
        self.volts.setToolTip("Level at the P10 connector; the box only accepts the board's INFO limits")
        self.slider = QtWidgets.QSlider(QtCore.Qt.Orientation.Horizontal)
        row.addWidget(self.volts)
        row.addWidget(self.slider, 1)
        lay.addLayout(row)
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

    def _set(self) -> None:
        lease = self.lease.value()
        self.set_requested.emit(self.channel, float(self.volts.value()), int(round(lease * 1000)))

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
        self.set_btn.setEnabled(gate_ok)
        self.set_btn.setToolTip("" if gate_ok else gate_text)
        self.reason.setText("" if gate_ok else "Set is disabled: " + gate_text)
        m = s["messages"].get(str(self.channel))
        if m and m["time"] != self.msg_time:
            self.msg_time = m["time"]
            self.show_message(m["ok"], m["message"])


# ---- main window ---------------------------------------------------------------------------

class BenchWindow(QtWidgets.QMainWindow):
    request_set = QtCore.Signal(int, float, int)
    request_off = QtCore.Signal(int)
    request_record = QtCore.Signal(str)
    request_sim = QtCore.Signal(bool)
    request_stop = QtCore.Signal()

    def __init__(self, app: BenchApp, settings: QtCore.QSettings | None = None,
                 record_dir: Path | None = None) -> None:
        super().__init__()
        self.app = app
        self.settings = settings
        self.record_dir = Path(record_dir or Path.cwd())
        self.setWindowTitle("DAQ Bench")
        self.resize(1500, 950)
        self.series = app_series(app)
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

        rate = max(1, min(app.rate_hz, P.STREAM_MAX_HZ))
        self.buffer = SampleBuffer(COLUMNS[2:], int(app.history_s * P.STREAM_MAX_HZ * 1.05) + 64)
        self.rate_guess = rate

        central = QtWidgets.QWidget()
        outer = QtWidgets.QVBoxLayout(central)
        outer.setContentsMargins(12, 10, 12, 10)
        outer.setSpacing(8)
        outer.addLayout(self._build_header())
        split = QtWidgets.QSplitter(QtCore.Qt.Orientation.Horizontal)
        split.setChildrenCollapsible(False)
        self.tabs = QtWidgets.QTabWidget()
        self.tabs.addTab(self._build_charts(), "Charts")
        self.tabs.addTab(self._build_tables(), "Readings")
        self.events = QtWidgets.QListWidget()
        self.tabs.addTab(self.events, "Events")
        split.addWidget(self.tabs)
        split.addWidget(self._build_dac_panel())
        split.setStretchFactor(0, 1)
        split.setSizes([1120, 380])
        outer.addWidget(split, 1)
        self.setCentralWidget(central)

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
        if isinstance(order, list):
            known = [k for k in order if k in self.series_by_key]
            self.order = known + [k for k in self.order if k not in known]
        shown = s.value("shown")
        if isinstance(shown, list):
            self.shown = {k for k in shown if k in self.series_by_key}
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

    # -- layout -------------------------------------------------------------------------------
    def _pill(self, text: str) -> QtWidgets.QLabel:
        return _label(text, name="pill")

    def _build_header(self) -> QtWidgets.QHBoxLayout:
        h = QtWidgets.QHBoxLayout()
        title = _label("DAQ Bench")
        title.setStyleSheet("font-size:18px; font-weight:700; margin-right:8px;")
        h.addWidget(title)
        self.p_link = self._pill("connecting")
        self.p_uptime = self._pill("uptime -")
        self.p_frames = self._pill("frames -")
        self.p_net = self._pill("network -")
        self.p_vdda = self._pill("VDDA -")
        self.p_temp = self._pill("MCP -")
        for p in (self.p_link, self.p_uptime, self.p_frames, self.p_net, self.p_vdda, self.p_temp):
            h.addWidget(p)
        h.addStretch(1)
        self.simnet = QtWidgets.QCheckBox("simulate CAN traffic")
        self.simnet.setVisible(self.app.sim_board is not None)
        self.simnet.toggled.connect(lambda on: self.request_sim.emit(on))
        h.addWidget(self.simnet)
        self.rec_btn = QtWidgets.QPushButton("Record CSV")
        self.rec_btn.setToolTip("Record every sample from now on to a new CSV file in the record directory")
        self.rec_btn.clicked.connect(self._toggle_record)
        h.addWidget(self.rec_btn)
        self.rec_info = _label("", muted=True)
        h.addWidget(self.rec_info)
        return h

    def _build_charts(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 8, 0, 0)
        bar = QtWidgets.QHBoxLayout()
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
        bar.addSpacing(12)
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
        bar.addSpacing(12)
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
        bar.addStretch(1)
        self.perf = _label("", muted=True)
        bar.addWidget(self.perf)
        v.addLayout(bar)

        self.stack = QtWidgets.QStackedWidget()
        self.scroll = QtWidgets.QScrollArea()
        self.scroll.setWidgetResizable(True)
        self.flow = FlowGrid()
        self.scroll.setWidget(self.flow)
        self.scroll.verticalScrollBar().valueChanged.connect(self._mark_dirty)
        self.stack.addWidget(self.scroll)

        ov = QtWidgets.QWidget()
        ovl = QtWidgets.QHBoxLayout(ov)
        ovl.setContentsMargins(0, 0, 0, 0)
        self.overlay = _plot_widget(300)
        ovl.addWidget(self.overlay, 1)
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
        self.legend.setMinimumWidth(460)
        ovl.addWidget(self.legend)
        self.overlay_curves: dict[str, pg.PlotDataItem] = {}
        self.stack.addWidget(ov)
        self.stack.setCurrentIndex(0 if self.view == "cards" else 1)
        v.addWidget(self.stack, 1)
        return page

    def _build_tables(self) -> QtWidgets.QWidget:
        page = QtWidgets.QWidget()
        v = QtWidgets.QVBoxLayout(page)
        v.setContentsMargins(0, 8, 0, 0)
        v.addWidget(_label("MCP3564R channels", muted=True))
        self.mcp_table = QtWidgets.QTableWidget(0, 9)
        self.mcp_table.setHorizontalHeaderLabels(["Ch", "Input", "State", "Age ms", "Code", "Pin V",
                                                  "Value", "Calibrated", "Unit"])
        v.addWidget(self.mcp_table, 3)
        v.addWidget(_label("STM32 analog", muted=True))
        self.an_table = QtWidgets.QTableWidget(0, 3)
        self.an_table.setHorizontalHeaderLabels(["Value", "Reading", "Unit"])
        v.addWidget(self.an_table, 4)
        for t in (self.mcp_table, self.an_table):
            t.verticalHeader().setVisible(False)
            t.setEditTriggers(QtWidgets.QAbstractItemView.EditTrigger.NoEditTriggers)
            t.horizontalHeader().setStretchLastSection(True)
        return page

    def _build_dac_panel(self) -> QtWidgets.QWidget:
        scroll = QtWidgets.QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(340)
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
            box.off_requested.connect(self.request_off)
            self.dac_boxes.append(box)
            v.addWidget(box)
        v.addStretch(1)
        scroll.setWidget(w)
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
        end = None if self.paused_end is None else int(self.paused_end)
        return self.app.export_rows(self.window_s, end, self.clear_after_n)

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
                self.app.client.event("export", f"{n} rows ({self.window_s} s window) to {path}")
            except OSError as e:
                QtWidgets.QMessageBox.warning(self, "Export failed", str(e))

    def _toggle_record(self) -> None:
        self.request_record.emit("stop" if self.state and self.state.get("recording") else "start")

    @QtCore.Slot(int, dict)
    def on_record_reply(self, status: int, body: dict) -> None:
        if status != 200:
            QtWidgets.QMessageBox.warning(self, "Recording", body.get("error", "recording failed"))

    @QtCore.Slot(int, bool, str)
    def on_dac_reply(self, channel: int, ok: bool, text: str) -> None:
        self.dac_boxes[channel].show_message(ok, text)

    @QtCore.Slot(str)
    def on_failed(self, text: str) -> None:
        self.p_link.setText("link error")
        self.p_link.setToolTip(text)
        _restyle(self.p_link, tone="bad")

    # -- data ------------------------------------------------------------------------------------
    @QtCore.Slot(list)
    def on_rows(self, rows: list) -> None:
        if rows and rows[0]["n"] <= self.last_n and rows[0]["n"] == 1:
            self.buffer.clear()  # The tool's own history restarted.
        rows = [r for r in rows if r["n"] > self.clear_after_n]
        self.buffer.append_rows(rows)
        if rows:
            self.last_n = rows[-1]["n"]
        if self.paused_end is None:
            self.dirty = True

    @QtCore.Slot(dict)
    def on_state(self, s: dict) -> None:
        self.state = s
        self._render_state(s)

    def _render_state(self, s: dict) -> None:
        st, info, sm = s.get("status"), s.get("info"), s.get("sample")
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
        if info and not info["dac_control"]:
            gate_ok, gate_text = False, ("This firmware build cannot drive the DAC from the bench "
                                         "(dac_control = 0).")
        gate_ok = bool(gate_ok and info and info["dac_control"])
        self.gate.setText(gate_text)
        _restyle(self.gate, tone="ok" if gate_ok else "bad")
        if sm:
            self.p_vdda.setText(f"VDDA {fmt(sm['vdda_v'], 3)} V")
            self.p_temp.setText(f"MCP {fmt(sm['mcp_temp_c'], 1)} °C")
            self._render_tables(sm)
        for box in self.dac_boxes:
            if info:
                box.apply_info(info)
            box.update_state(s, gate_ok, gate_text)
        if self.simnet.isVisible() != bool(s["simulated"]):
            self.simnet.setVisible(bool(s["simulated"]))
        self.simnet.blockSignals(True)
        self.simnet.setChecked(bool(s.get("sim_network_up")))
        self.simnet.blockSignals(False)
        rec = s.get("recording")
        self.rec_btn.setText("Stop recording" if rec else "Record CSV")
        self.rec_info.setText(f"{rec['path']} ({rec['rows']} rows)" if rec else "")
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
                              f"{self.fps:.0f} fps · CPU {self.cpu:.0f} %"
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
            x, y, raw = self._series_xy(k, sl, t_end, buckets)
            card.curve.setData(x, y, connect="finite")
            st = window_stats(raw)
            lo, hi = (st[0], st[1]) if st else (math.nan, math.nan)
            sp_key = card.series.get("setpoint")
            if card.setpoint is not None and sp_key:
                sx, sy, sraw = self._series_xy(sp_key, sl, t_end, buckets)
                card.setpoint.setData(sx, sy, connect="finite")
                sst = window_stats(sraw)
                if sst:
                    lo = sst[0] if not math.isfinite(lo) else min(lo, sst[0])
                    hi = sst[1] if not math.isfinite(hi) else max(hi, sst[1])
            item = card.plot.getPlotItem()
            item.setXRange(-self.window_s, 0, padding=0)
            yr = card.fixed or nice_range(lo, hi)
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
        self._save_settings()
        self.timer.stop()
        super().closeEvent(e)


def app_series(app: BenchApp) -> list[dict]:
    return [dict(s) for s in app.state()["series"]]


class BenchSession:
    """The worker thread plus the window, wired together. `close()` stops
    the worker and turns every held output off (BenchApp.close)."""

    def __init__(self, app: BenchApp, settings: QtCore.QSettings | None = None,
                 record_dir: Path | None = None) -> None:
        self.app = app
        self.thread = QtCore.QThread()
        self.thread.setObjectName("bench-io")
        self.worker = BenchWorker(app)
        self.worker.moveToThread(self.thread)
        self.window = BenchWindow(app, settings, record_dir)
        w, k = self.window, self.worker
        k.rows.connect(w.on_rows)
        k.state.connect(w.on_state)
        k.failed.connect(w.on_failed)
        k.dac_reply.connect(w.on_dac_reply)
        k.record_reply.connect(w.on_record_reply)
        w.request_set.connect(k.set_dac)
        w.request_off.connect(k.dac_off)
        w.request_record.connect(k.record)
        w.request_sim.connect(k.sim_network)
        self.thread.started.connect(k.run)
        self.closed = False

    def start(self) -> None:
        self.thread.start()

    def close(self) -> None:
        if self.closed:
            return
        self.closed = True
        self.worker.stopping = True
        self.thread.quit()
        self.thread.wait(5000)
        self.app.close()  # Outputs off; the I/O thread has stopped, so no race.


def settings_store() -> QtCore.QSettings:
    path = os.environ.get("DAQ_BENCH_SETTINGS")
    if path:
        return QtCore.QSettings(path, QtCore.QSettings.Format.IniFormat)
    return QtCore.QSettings("UB-SEDS", "DAQ Bench")


def run_gui(app: BenchApp, record_dir: Path | None = None, out=None) -> int:
    qapp = QtWidgets.QApplication.instance() or QtWidgets.QApplication(["daq_bench"])
    qapp.setApplicationName("DAQ Bench")
    qapp.setStyleSheet(STYLE)
    pg.setConfigOptions(antialias=True, foreground=MUTED)
    session = BenchSession(app, settings_store(), record_dir)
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
        session.start()
        session.window.show()
        if out is not None:
            print("DAQ bench desktop UI running (close the window or Ctrl-C to stop; DAC outputs "
                  "are turned off on exit)", file=out, flush=True)
        return qapp.exec()
    finally:
        session.close()
        for sig, h in prev.items():
            signal.signal(sig, h)

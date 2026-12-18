"""The Shifts view: a table with one row per shift, and plots and numbers for
the shift you click.

Everything shown comes from oi_dash/shifts.py (which has no Qt in it); this
file only draws it. It never talks to the device.
"""
from __future__ import annotations

import threading
import time
from pathlib import Path
from typing import Dict, List, Optional

import numpy as np
import pyqtgraph as pg
from PySide6.QtCore import Qt, QTimer
from PySide6.QtGui import QBrush, QColor, QFont
from PySide6.QtWidgets import (QAbstractItemView, QCheckBox, QFileDialog, QGridLayout, QHBoxLayout,
                               QHeaderView, QLabel, QPushButton, QScrollArea, QSplitter,
                               QTableWidget, QTableWidgetItem, QVBoxLayout, QWidget)

from ..shifts import (METRIC_INFO, NA_SIGNAL, RES_TEXT, ShiftAnalyzer, ShiftRecord, record_to_row,
                      write_shift_rows)
from . import theme

# Colours of the vertical phase markers (flag, fill end, ratio start, sync, close).
MARKER_COLOURS = {"flag": "#e6eaf2", "fill_end": "#36c5f0", "ratio_start": "#ffb020",
                  "sync": "#3ddc84", "close": "#ff6b9a"}
MARKER_TEXT = {"flag": "flag", "fill_end": "fill end", "ratio_start": "ratio start",
               "sync": "sync", "close": "close"}
OFF_COLOUR, ON_COLOUR = "#ff6b9a", "#36c5f0"      # off-going (KAB) pink, on-coming (KZU) cyan
IN_COLOUR, OUT_COLOUR = "#36c5f0", "#ffb020"

#: (column heading, metric key or special name, decimals). Order = table order.
COLUMNS = [
    ("#", "number", 0), ("Time", "wall", 0), ("Gear", "gear", 0), ("Type", "type", 0),
    ("Result", "result", 0),
    ("Fill s", "fill_s", 2), ("Torque ph. s", "torque_phase_s", 2), ("Flag>ratio s", "flag_to_ratio_s", 2),
    ("Slip s", "slip_s", 2), ("Total s", "total_s", 2), ("Flare rpm", "flare_rpm", 0),
    ("Tie-up dip rpm", "tieup_dip_rpm", 1), ("Cut Nm", "cut_depth_nm", 0), ("Raise Nm", "raise_depth_nm", 0),
    ("Oil C", "atf_flag_c", 0), ("Hz", "rate_hz", 0),
]


def _plot(title: str, ylabel: str) -> pg.PlotWidget:
    w = pg.PlotWidget(title=None)
    w.setBackground(theme.PANEL)
    w.showGrid(x=True, y=True, alpha=0.15)
    w.setMenuEnabled(False)
    w.getPlotItem().hideButtons()
    w.setLabel("left", ylabel, color=theme.MUTED)
    w.setLabel("bottom", "seconds after the flag", color=theme.MUTED)
    for ax in ("left", "bottom"):
        w.getAxis(ax).setTextPen(theme.MUTED)
        w.getAxis(ax).setPen(theme.PANEL_EDGE)
    w.getAxis("left").setWidth(52)
    w.getAxis("left").enableAutoSIPrefix(False)      # show 0.84, not "840 m"
    w.addLegend(offset=(6, 4), labelTextSize="8pt", brush=pg.mkBrush(13, 16, 22, 170), pen=None)
    w._title = QLabel(title)
    return w


class ShiftsView(QWidget):
    def __init__(self, analyzer: ShiftAnalyzer, log_dir: Optional[Path] = None, parent=None):
        super().__init__(parent)
        self.analyzer = analyzer
        self.log_dir = Path(log_dir) if log_dir else Path.home() / "oi-dash-logs"
        self.rows: List[ShiftRecord] = []

        # ---- top line: info + buttons --------------------------------------
        self.info = QLabel("Waiting for the first shift ...")
        self.info.setTextFormat(Qt.RichText)
        self.info.setWordWrap(True)
        self.follow = QCheckBox("Show newest shift")
        self.follow.setChecked(True)
        # Export: "Export CSV" saves straight into the log folder with the
        # date and time in the name (no file dialog at all); "Save as ..."
        # asks where. Either way the file is written on a background thread
        # and the line above the table says when it is done.
        self.export_btn = QPushButton("Export CSV")
        self.export_btn.setToolTip(f"Save one row per shift (all the numbers) to {self.log_dir}")
        self.export_btn.clicked.connect(self.export_now)
        self.save_as_btn = QPushButton("Save as ...")
        self.save_as_btn.setToolTip("Choose where to save the shift CSV")
        self.save_as_btn.clicked.connect(self.export_dialog)
        clear = QPushButton("Clear")
        clear.clicked.connect(self.clear)
        top = QHBoxLayout()
        top.addWidget(self.info, 1)
        top.addWidget(self.follow)
        top.addWidget(self.export_btn)
        top.addWidget(self.save_as_btn)
        top.addWidget(clear)
        self._export_thread: Optional[threading.Thread] = None
        self._export_result: Optional[str] = None
        self.export_message = ""          # last "Saved ..." / "Export failed ..." text
        self._export_timer = QTimer(self)
        self._export_timer.setInterval(100)
        self._export_timer.timeout.connect(self._check_export)

        # ---- table -------------------------------------------------------------
        self.table = QTableWidget(0, len(COLUMNS))
        self.table.setHorizontalHeaderLabels([c[0] for c in COLUMNS])
        self.table.setSelectionBehavior(QAbstractItemView.SelectRows)
        self.table.setSelectionMode(QAbstractItemView.SingleSelection)
        self.table.setEditTriggers(QAbstractItemView.NoEditTriggers)
        self.table.verticalHeader().setVisible(False)
        self.table.horizontalHeader().setSectionResizeMode(QHeaderView.Stretch)
        self.table.setStyleSheet(
            f"QTableWidget {{ background: {theme.PANEL}; gridline-color: {theme.PANEL_EDGE}; }}"
            f"QHeaderView::section {{ background: #1c2330; color: {theme.MUTED}; border: 0; padding: 3px; }}"
            "QTableWidget::item:selected { background: #243046; }")
        self.table.itemSelectionChanged.connect(self._on_select)

        # ---- details: numbers on the left, six plots on the right ------------
        self.detail = QLabel("Click a shift in the table.")
        self.detail.setTextFormat(Qt.RichText)
        self.detail.setAlignment(Qt.AlignTop | Qt.AlignLeft)
        self.detail.setWordWrap(True)
        self.detail.setStyleSheet("background: transparent;")
        scroll = QScrollArea()
        scroll.setWidget(self.detail)
        scroll.setWidgetResizable(True)
        scroll.setMinimumWidth(330)
        scroll.setMaximumWidth(400)
        scroll.setStyleSheet(f"QScrollArea {{ background: {theme.PANEL}; border: 1px solid {theme.PANEL_EDGE}; }}")

        self.p_speed = _plot("Speeds", "rpm")
        self.p_ratio = _plot("Ratio", "nIn / nOut")
        self.p_grad = _plot("dnIn/dt", "rpm/s")
        self.p_press = _plot("Pressure", "bar")
        self.p_curr = _plot("Current", "mA")
        self.p_tq = _plot("Torque", "Nm")
        self.plots = [self.p_speed, self.p_ratio, self.p_grad, self.p_press, self.p_curr, self.p_tq]
        grid = QGridLayout()
        grid.setSpacing(6)
        for i, p in enumerate(self.plots):
            cell = QVBoxLayout()
            t = p._title
            t.setObjectName("cardTitle")
            cell.addWidget(t)
            cell.addWidget(p, 1)
            grid.addLayout(cell, i // 2, i % 2)
            if i > 0:
                p.setXLink(self.plots[0])
        plots_w = QWidget()
        plots_w.setLayout(grid)
        bottom = QHBoxLayout()
        bottom.setSpacing(8)
        bottom.addWidget(scroll)
        bottom.addWidget(plots_w, 1)
        bottom_w = QWidget()
        bottom_w.setLayout(bottom)

        split = QSplitter(Qt.Vertical)
        split.addWidget(self.table)
        split.addWidget(bottom_w)
        split.setStretchFactor(0, 2)
        split.setStretchFactor(1, 7)
        split.setSizes([210, 640])
        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.addLayout(top)
        lay.addWidget(split, 1)

    # ---- adding shifts ---------------------------------------------------------
    def add_record(self, rec: ShiftRecord) -> None:
        self.rows.append(rec)
        r = self.table.rowCount()
        self.table.insertRow(r)
        colour = QColor(theme.RESULT_COLOURS.get(rec.shift_res, theme.MUTED))
        for c, (_h, key, dec) in enumerate(COLUMNS):
            if key == "number":
                text = str(rec.number)
            elif key == "wall":
                text = rec.wall
            elif key == "gear":
                text = f"{rec.from_gear} \u2192 {rec.to_gear}"
            elif key == "type":
                text = rec.shift_type
            elif key == "result":
                text = "n/a" if rec.shift_res is None else RES_TEXT.get(rec.shift_res, "?")
            else:
                text = rec.text(key)
            if key in ("fill_s", "torque_phase_s", "flag_to_ratio_s", "slip_s", "total_s") and rec.coarse and text != "n/a":
                text = "\u2248" + text            # roughly: low sample rate
            item = QTableWidgetItem(text)
            item.setTextAlignment(Qt.AlignCenter)
            if key == "result":
                item.setForeground(QBrush(colour))
            elif text == "n/a":
                item.setForeground(QBrush(QColor(theme.MUTED)))
                f = QFont(item.font())
                f.setItalic(True)
                item.setFont(f)
                why = rec.reasons.get(key)
                if why:
                    item.setToolTip(why)
            self.table.setItem(r, c, item)
        if self.follow.isChecked() or len(self.rows) == 1:
            self.table.selectRow(r)
            self.table.scrollToBottom()

    def clear(self) -> None:
        self.analyzer.records.clear()
        self.rows.clear()
        self.table.setRowCount(0)
        self.detail.setText("Click a shift in the table.")
        for p in self.plots:
            p.clear()

    def select_type(self, text: str) -> bool:
        """Select the newest shift whose type contains 'text' (used for screenshots).

        A shift whose slip time was measured is preferred, because it makes
        the better picture; if there is none the newest match is used."""
        hits = [i for i, r in enumerate(self.rows) if text in r.shift_type]
        if not hits:
            return False
        measured = [i for i in hits if self.rows[i].metrics.get("slip_s") is not None]
        self.follow.setChecked(False)
        self.table.selectRow((measured or hits)[-1])
        return True

    def set_info(self, text: str) -> None:
        if self._export_thread is not None or self.export_message:
            # keep the export message on screen for a while
            if self._export_thread is not None or time.monotonic() - self._export_msg_t < 8:
                return
            self.export_message = ""
        self.info.setText(text)

    # ---- export ---------------------------------------------------------------------------
    _export_msg_t = 0.0

    def default_export_path(self) -> Path:
        return self.log_dir / f"shifts_{time.strftime('%Y%m%d_%H%M%S')}.csv"

    def export_now(self) -> None:
        """Save straight into the log folder, no questions asked."""
        self.start_export(self.default_export_path())

    def export_dialog(self) -> None:
        """Ask where to save. The log folder is made first: if it doesn't
        exist yet (nothing recorded so far) the dialog would otherwise open
        in whatever folder oi-dash was started from."""
        default = self.default_export_path()
        try:
            self.log_dir.mkdir(parents=True, exist_ok=True)
        except OSError:
            pass
        path, _ = QFileDialog.getSaveFileName(self, "Export shift summary", str(default), "CSV (*.csv)")
        if path:
            self.start_export(Path(path))

    def start_export(self, path: Path) -> bool:
        """Write the shift table to 'path' on a background thread. The rows
        are copied first (quick), so new shifts arriving meanwhile can't
        upset the file. Returns False if an export is already running."""
        if self._export_thread is not None:
            return False
        rows = [record_to_row(r) for r in list(self.analyzer.records)]
        self.export_btn.setEnabled(False)
        self.save_as_btn.setEnabled(False)
        self.info.setText(f"Saving {len(rows)} shift(s) to {path} ...")

        def work():
            try:
                n = write_shift_rows(rows, path)
                self._export_result = f"Saved {n} shift(s) to {path}"
            except Exception as err:          # full disk, no permission ...
                self._export_result = f"Export failed: {err}"

        self._export_result = None
        self._export_thread = threading.Thread(target=work, name="ShiftExport", daemon=True)
        self._export_thread.start()
        self._export_timer.start()
        return True

    def _check_export(self) -> None:
        """Runs every 100 ms while an export is on its way."""
        th = self._export_thread
        if th is None or th.is_alive():
            return
        self._export_timer.stop()
        self._export_thread = None
        self.export_message = self._export_result or "Export finished"
        self._export_msg_t = time.monotonic()
        colour = theme.DANGER if self.export_message.startswith("Export failed") else theme.OK
        self.info.setText(f"<span style='color:{colour}'>{self.export_message}</span>")
        self.export_btn.setEnabled(True)
        self.save_as_btn.setEnabled(True)

    def wait_for_export(self, timeout: float = 5.0) -> None:
        """Let a running export finish (used when the window closes)."""
        if self._export_thread is not None:
            self._export_thread.join(timeout)
            self._check_export()

    # ---- showing one shift --------------------------------------------------------------
    def _on_select(self) -> None:
        sel = self.table.selectionModel().selectedRows()
        if sel and 0 <= sel[0].row() < len(self.rows):
            self.show_record(self.rows[sel[0].row()])

    def show_record(self, rec: ShiftRecord) -> None:
        self.detail.setText(detail_html(rec))
        self._draw(rec)

    def _markers(self, plot: pg.PlotWidget, rec: ShiftRecord, label_top: bool) -> None:
        for key, colour in MARKER_COLOURS.items():
            t = rec.markers.get(key)
            if t is None:
                continue
            line = pg.InfiniteLine(pos=t, angle=90, movable=False,
                                   pen=pg.mkPen(colour, width=1.2, style=Qt.DashLine))
            plot.addItem(line)
            if label_top:
                lab = pg.InfLineLabel(line, text=MARKER_TEXT[key], position=0.96, anchors=[(1, 0), (1, 0)],
                                      color=colour, fill=(13, 16, 22, 200))
                lab.setFont(QFont("DejaVu Sans", 7))

    def _reference(self, plot: pg.PlotWidget, rec: ShiftRecord, label: bool) -> None:
        """F11 median timings as dotted grey lines (when the shift type has one)."""
        for key, text, height in (("flag_to_ratio_s", "F11 ratio start", 0.10), ("flag_to_sync_s", "F11 sync", 0.24)):
            v = rec.ref.get(key)
            if v is None:
                continue
            line = pg.InfiniteLine(pos=v, angle=90, movable=False,
                                   pen=pg.mkPen("#9aa5b8", width=1.4, style=Qt.DotLine))
            plot.addItem(line)
            if label:
                lab = pg.InfLineLabel(line, text=f"{text} {v:.2f} s", position=height, anchors=[(0, 1), (0, 1)],
                                      color="#9aa5b8", fill=(13, 16, 22, 200))
                lab.setFont(QFont("DejaVu Sans", 7))

    @staticmethod
    def _curve(plot, tr, name, colour, dash=False, width=1.8):
        if tr is None or len(tr[0]) == 0:
            return
        pen = pg.mkPen(colour, width=width, style=Qt.DashLine if dash else Qt.SolidLine)
        plot.plot(tr[0], tr[1], pen=pen, name=name)

    def _draw(self, rec: ShiftRecord) -> None:
        for p in self.plots:
            p.clear()
            p.setTitle(None)
        sig = self.analyzer.sig
        T = rec.traces
        D = rec.derived

        def get(name):
            return T.get(name) if name else None

        # 1 speeds, with the sync speed of both gears
        self._curve(self.p_speed, D.get("sync_old"), f"sync in {rec.from_gear}", "#6f7b92", dash=True, width=1.2)
        self._curve(self.p_speed, D.get("sync_new"), f"sync in {rec.to_gear}", "#4aa36c", dash=True, width=1.2)
        self._curve(self.p_speed, get(sig.n_out), "nOut", OUT_COLOUR)
        self._curve(self.p_speed, get(sig.n_in), "nIn", IN_COLOUR)
        self._markers(self.p_speed, rec, True)
        self._reference(self.p_speed, rec, True)
        # 2 ratio against the expected ratios
        r = D.get("ratio")
        if r is not None and len(r[0]):
            self._curve(self.p_ratio, r, "nIn / nOut", IN_COLOUR)
            for val, text, colour in ((rec.metrics.get("ratio_old"), f"gear {rec.from_gear}", "#6f7b92"),
                                      (rec.metrics.get("ratio_new"), f"gear {rec.to_gear}", "#4aa36c")):
                if val:
                    self.p_ratio.addItem(pg.InfiniteLine(pos=val, angle=0, movable=False,
                                                         pen=pg.mkPen(colour, width=1.2, style=Qt.DashLine)))
            lo, hi = sorted((rec.metrics.get("ratio_old") or 0, rec.metrics.get("ratio_new") or 0))
            if hi > 0:
                pad = 0.08 * (hi - lo) + 0.02
                self.p_ratio.setYRange(lo - pad, hi + pad)
        self._markers(self.p_ratio, rec, False)
        self._reference(self.p_ratio, rec, False)
        # 3 input speed gradient (+ the cal target if it is known)
        self._curve(self.p_grad, D.get("dnin"), "dnIn/dt", IN_COLOUR)
        tg = rec.metrics.get("target_dnin_rpm_s")
        if tg is not None:
            self.p_grad.addItem(pg.InfiniteLine(pos=tg, angle=0, movable=False,
                                                pen=pg.mkPen("#ffe066", width=1.4, style=Qt.DashLine)))
        else:
            self._note(self.p_grad, "cal target slip gradient: n/a (signal not available)")
        self._markers(self.p_grad, rec, False)
        # 4 off-going vs on-coming commanded pressure (bar)
        if rec.off_clutch and rec.on_clutch:
            for clutch, name, colour in ((rec.off_clutch, "off-going KAB", OFF_COLOUR),
                                         (rec.on_clutch, "on-coming KZU", ON_COLOUR)):
                tr = get(sig.pressure.get(clutch))
                if tr is not None:
                    self._curve(self.p_press, (tr[0], tr[1] / 1000.0), f"{name} ({clutch})", colour)
            # 5 commanded (solid) vs measured (dashed) current of those two valves
            for clutch, name, colour in ((rec.off_clutch, "off", OFF_COLOUR), (rec.on_clutch, "on", ON_COLOUR)):
                self._curve(self.p_curr, get(sig.current_cmd.get(clutch)), f"{name} {clutch} commanded", colour)
                self._curve(self.p_curr, get(sig.current_meas.get(clutch)), f"{name} {clutch} measured", colour, dash=True)
        else:
            self._note(self.p_press, "not a single-clutch swap: no off-going / on-coming pair")
            self._note(self.p_curr, "not a single-clutch swap: no off-going / on-coming pair")
        for p in (self.p_press, self.p_curr):
            self._markers(p, rec, False)
        # 6 torque: what the TCU asked for and what the motor did
        self._curve(self.p_tq, get(sig.tq_actual), "motor torque (mTq)", OUT_COLOUR)
        req = get(sig.tq_request)
        self._curve(self.p_tq, req, "TCU request (tqDelta)", IN_COLOUR)
        if req is None:
            self._note(self.p_tq, "torque request: n/a (signal not available)")
        self._markers(self.p_tq, rec, False)
        self.p_speed.setXRange(-0.5, max(rec.markers.get("close", 1.0) + 0.5, 1.0), padding=0)
        for p in self.plots:
            p.enableAutoRange(axis="y")
        if r is not None and len(r[0]) and rec.metrics.get("ratio_old"):
            lo, hi = sorted((rec.metrics["ratio_old"], rec.metrics["ratio_new"]))
            pad = 0.08 * (hi - lo) + 0.02
            self.p_ratio.setYRange(lo - pad, hi + pad)

    @staticmethod
    def _note(plot: pg.PlotWidget, text: str) -> None:
        plot.setTitle(text, color=theme.MUTED, size="8pt")


# ---------------------------------------------------------------------------
# The numbers panel
# ---------------------------------------------------------------------------
def _fmt(rec: ShiftRecord, key: str) -> str:
    v = rec.metrics.get(key)
    if v is None:
        return f"<span style='color:{theme.MUTED}'><i>n/a</i></span>"
    _h, unit, dec = METRIC_INFO[key]
    return f"{v:.{dec}f}&nbsp;{unit}".strip()


def _row(rec: ShiftRecord, key: str, label: Optional[str] = None, ref_key: Optional[str] = None,
         ref_dec: int = 2) -> str:
    head = label or METRIC_INFO[key][0]
    ref = rec.ref.get(ref_key) if ref_key else None
    reftxt = f"<span style='color:{theme.MUTED}'>F11 {ref:.{ref_dec}f}</span>" if ref is not None else ""
    return f"<tr><td>{head}</td><td align='right'><b>{_fmt(rec, key)}</b></td><td>&nbsp;{reftxt}</td></tr>"


def detail_html(rec: ShiftRecord) -> str:
    res = "n/a" if rec.shift_res is None else RES_TEXT.get(rec.shift_res, "?")
    colour = theme.RESULT_COLOURS.get(rec.shift_res, theme.MUTED)
    h = [f"<div style='font-size:15px'><b>#{rec.number} &nbsp; {rec.from_gear} \u2192 {rec.to_gear}</b> &nbsp; "
         f"{rec.shift_type} &nbsp; <span style='color:{colour}'>{res}</span></div>"]
    rate = rec.metrics.get("rate_hz")
    if rate is None:
        h.append(f"<div style='color:{theme.WARN}'>nIn not received: timings n/a</div>")
    elif rec.coarse:
        h.append(f"<div style='color:{theme.WARN}'>nIn sample rate only {rate:.0f} Hz: timings are coarse "
                 f"(about \u00b1{500 / max(rate, 1):.0f} ms). Use the fast CAN map for fine timing.</div>")
    else:
        h.append(f"<div style='color:{theme.MUTED}'>nIn sample rate {rate:.0f} Hz</div>")
    sections = [
        ("Timings", [("fill_s", None, None), ("torque_phase_s", None, None),
                     ("flag_to_ratio_s", None, "flag_to_ratio_s"), ("slip_s", None, "slip_s"),
                     ("ratio_change_s", None, None), ("flag_to_sync_s", None, "flag_to_sync_s"),
                     ("total_s", None, None), ("fw_shift_ms", None, None), ("fw_slip_ms", None, None)]),
        ("Clutches (commanded, there is no pressure sensor per clutch)",
         [("p_off_at_flag_bar", None, None), ("p_on_peak_bar", None, None),
          ("i_off_cmd_peak_ma", None, None), ("i_off_meas_peak_ma", None, None),
          ("i_on_cmd_peak_ma", None, None), ("i_on_meas_peak_ma", None, None)]),
        ("Input speed", [("peak_dnin_rpm_s", None, None), ("mean_dnin_rpm_s", None, None),
                         ("target_dnin_rpm_s", None, None), ("flare_rpm", None, None),
                         ("fw_flare_rpm", None, None), ("tieup_dip_rpm", None, None),
                         ("tieup_jerk_rpm_s", None, None)]),
        ("Torque", [("request_nm", None, "request_nm"), ("cut_depth_nm", None, None), ("raise_depth_nm", None, None),
                    ("request_s", None, "request_s"), ("request_vs_ratio_ms", None, "request_vs_ratio_ms"),
                    ("actual_change_nm", None, None), ("response_lag_ms", None, None),
                    ("fw_tq_lat_ms", None, None)]),
        ("Context", [("atf_flag_c", None, None), ("atf_fill_c", None, None), ("atf_ratio_c", None, None),
                     ("atf_sync_c", None, None), ("atf_close_c", None, None), ("pedal_est_pct", None, None),
                     ("input_torque_nm", None, None), ("fw_mt_hyd_nm", None, None)]),
    ]
    for title, rows in sections:
        h.append(f"<div style='color:{theme.ACCENT}; margin-top:8px'><b>{title}</b></div><table cellspacing='2'>")
        if title == "Clutches (commanded, there is no pressure sensor per clutch)":
            h[-1] = (f"<div style='color:{theme.ACCENT}; margin-top:8px'><b>Clutches</b> "
                     f"<span style='color:{theme.MUTED}'>off-going {rec.off_clutch or 'n/a'}, "
                     f"on-coming {rec.on_clutch or 'n/a'}; pressures are commanded</span></div><table cellspacing='2'>")
        if title == "Torque":
            h[-1] = (f"<div style='color:{theme.ACCENT}; margin-top:8px'><b>Torque</b> "
                     f"<span style='color:{theme.MUTED}'>request: {rec.qualifier}</span></div><table cellspacing='2'>")
        for key, label, ref_key in rows:
            dec = 0 if key in ("request_nm", "request_vs_ratio_ms") else 2
            h.append(_row(rec, key, label, ref_key, dec))
        h.append("</table>")
    # why numbers are missing, each reason once
    reasons: Dict[str, List[str]] = {}
    for k, why in rec.reasons.items():
        if rec.metrics.get(k) is None:
            reasons.setdefault(why, []).append(METRIC_INFO.get(k, (k,))[0])
    if reasons:
        h.append(f"<div style='color:{theme.MUTED}; margin-top:8px'><b>Not available</b></div>")
        for why, names in reasons.items():
            h.append(f"<div style='color:{theme.MUTED}'>{', '.join(names)}: {why}</div>")
    return "".join(h)

"""The main window: puts the dials, gear read-out, bars, tiles and graphs
together and refreshes them about 25 times a second.

Data arrives from the source thread into a queue; a Qt timer empties the
queue into the SignalStore, feeds the shift detector, writes the CSV row
(if recording) and repaints. Nothing here talks to the device directly; the
gear lever panel (widgets/lever.py) does its own CAN work on its own thread.
"""
from __future__ import annotations

import queue
import time
from pathlib import Path
from typing import Dict, List, Optional

from PySide6.QtCore import Qt, QTimer
from PySide6.QtWidgets import (QButtonGroup, QComboBox, QFileDialog, QFrame, QGridLayout,
                               QHBoxLayout, QLabel, QMainWindow, QPushButton, QStackedWidget,
                               QStatusBar, QVBoxLayout, QWidget)

from . import __version__
from .profile import Profile
from .recorder import CsvRecorder
from .shifts import ShiftAnalyzer, ShiftRecord, ShiftSignals, write_shift_csv
from .sources.base import DataSource
from .store import ShiftDetector, SignalStore
from .widgets import theme
from .widgets.bars import BarMeters
from .widgets.gauge import DialGauge
from .widgets.gear import GearDisplay, short
from .widgets.graphs import GraphPanel
from .widgets.lever import GearLeverPanel
from .widgets.shifts_view import ShiftsView
from .widgets.tiles import TileGrid

REFRESH_MS = 40          # screen update period (25 per second)
# Longest time one screen update may spend taking in new values. Anything
# left over waits for the next update, so a burst of data (or a slow
# moment) can never keep the screen thread busy for good.
DRAIN_BUDGET_S = 0.03
STALE_S = 3.0            # a value older than this is drawn grey


def card(title: str, inner: QWidget) -> QFrame:
    """Wrap a widget in a rounded dark panel with a small title."""
    frame = QFrame()
    frame.setObjectName("card")
    lay = QVBoxLayout(frame)
    lay.setContentsMargins(10, 8, 10, 8)
    lay.setSpacing(4)
    if title:
        lab = QLabel(title)
        lab.setObjectName("cardTitle")
        lay.addWidget(lab)
    lay.addWidget(inner, 1)
    return frame


class MainWindow(QMainWindow):
    def __init__(self, profile: Profile, source: DataSource,
                 record_path: Optional[Path] = None, log_dir: Optional[Path] = None,
                 record_hz: float = 25.0, export_shifts: Optional[Path] = None,
                 start_view: str = "dashboard", lever=None, lever_off_reason: str = "",
                 show_lever: bool = True):
        super().__init__()
        self.profile = profile
        self.source = source
        self.log_dir = log_dir or Path.home() / "oi-dash-logs"
        self.queue: "queue.Queue" = queue.Queue()
        self.store = SignalStore(profile.signals.keys())
        self.recorder: Optional[CsvRecorder] = None
        self.paused = False
        self.record_hz = max(1.0, record_hz)       # rows per second written to the CSV
        self._rec_last_t = -1e12
        self.export_shifts = Path(export_shifts) if export_shifts else None
        self.window_s = 30.0
        self.setWindowTitle(f"oi-dash {__version__}  -  {profile.name}  -  {source.description}")
        self.setStyleSheet(theme.STYLE)
        self.resize(1500, 920)

        L = profile.layout
        sm = L.get("shift_markers") or {}
        self.detector: Optional[ShiftDetector] = None
        if sm.get("trigger"):
            self.detector = ShiftDetector(sm["trigger"], sm.get("gear"), sm.get("label", ""),
                                          result=sm.get("result"), graph_label=sm.get("graph_label"),
                                          text_of=self._text_of, quiet_s=float(sm.get("quiet", 0.0)))

        # The Shifts view needs a "shifts:" section in the profile.
        self.analyzer: Optional[ShiftAnalyzer] = None
        self.shifts_view: Optional[ShiftsView] = None
        if L.get("shifts"):
            self.analyzer = ShiftAnalyzer(ShiftSignals.from_dict(L["shifts"]),
                                          on_shift=self._on_shift,
                                          time_scale=getattr(source, "time_scale", 1.0))
        self._last_data_wall = time.time()
        self._info_tick = 0

        # ---- top bar -------------------------------------------------------
        top = QHBoxLayout()
        title = QLabel(f"<b style='font-size:16px'>{profile.name}</b> &nbsp; "
                       f"<span style='color:{theme.MUTED}'>{source.description}</span>")
        top.addWidget(title)
        top.addSpacing(16)
        self.view_group = QButtonGroup(self)
        self.view_btns: Dict[str, QPushButton] = {}
        if self.analyzer is not None:
            for key, text in (("dashboard", "Dashboard"), ("shifts", "Shifts")):
                b = QPushButton(text)
                b.setObjectName("viewBtn")
                b.setCheckable(True)
                self.view_group.addButton(b)
                self.view_btns[key] = b
                top.addWidget(b)
                b.clicked.connect(lambda _c=False, k=key: self.set_view(k))
        top.addStretch(1)
        if lever is not None:
            ro = QLabel("\u25cf WRITES ManualGear ONLY")
            ro.setObjectName("writeBadge")
            ro.setToolTip("The gear lever writes the TCU's ManualGear parameter (and nothing else) "
                          "over SDO: " + lever.describe() + ". It never saves. Everything else "
                          "on screen is read-only. Start with --no-lever for a read-only dashboard.")
        else:
            ro = QLabel("\u25cf READ-ONLY")
            ro.setObjectName("readonly")
            ro.setToolTip("oi-dash only reads from the device. It never writes parameters, "
                          "never sends start/stop/save and never changes the CAN map.")
        top.addWidget(ro)
        top.addSpacing(12)
        top.addWidget(QLabel("Window"))
        self.window_box = QComboBox()
        for s in (10, 30, 60, 120, 300):
            self.window_box.addItem(f"{s} s", s)
        self.window_box.setCurrentIndex(1)
        self.window_box.currentIndexChanged.connect(
            lambda _i: setattr(self, "window_s", float(self.window_box.currentData())))
        top.addWidget(self.window_box)
        self.pause_btn = QPushButton("Pause")
        self.pause_btn.setCheckable(True)
        self.pause_btn.toggled.connect(self._on_pause)
        top.addWidget(self.pause_btn)
        self.rec_btn = QPushButton("\u25cf Record")
        self.rec_btn.setCheckable(True)
        self.rec_btn.toggled.connect(self._on_record)
        top.addWidget(self.rec_btn)

        # ---- gauges row ----------------------------------------------------
        self.gauges: List[tuple] = []
        gauge_row = QHBoxLayout()
        gauge_row.setSpacing(8)
        for g in L.get("gauges", []):
            s = profile.signals[g["signal"]]
            zones = [(z[0], z[1], z[2]) for z in g.get("zones", [])]
            # "marker": a second signal shown as a triangle on the ring
            # (e.g. the torque request next to the measured torque).
            ms = profile.signals[g["marker"]] if g.get("marker") else None
            dial = DialGauge(g.get("label", s.label.upper()), s.shown_unit,
                             g.get("min", 0), g.get("max", 100), zones,
                             g.get("decimals", s.decimals), g.get("major", 10),
                             marker_label=g.get("marker_label", "") if ms else "")
            dial.marker_signal = ms
            self.gauges.append((s, dial))
            gauge_row.addWidget(card("", dial), 1)

        # ---- left column: gear + tiles ------------------------------------
        gd = L.get("gear_display") or {}
        self.gear_cfg = gd
        gear_enum = profile.signals[gd["gear"]].enum if gd.get("gear") else None
        sel_enum = profile.signals[gd["selector"]].enum if gd.get("selector") else None
        self.gear_view = GearDisplay(gear_enum, sel_enum)
        self.tiles = TileGrid(profile, L.get("tiles", []), columns=2)
        left = QVBoxLayout()
        left.setSpacing(8)
        left.addWidget(card(gd.get("title", "GEAR"), self.gear_view), 3)
        # The virtual gear lever (only for profiles with a gear_lever section).
        self.lever_panel: Optional[GearLeverPanel] = None
        if show_lever and L.get("gear_lever") is not None:
            from .gearlever import LeverConfig
            self.lever_panel = GearLeverPanel(LeverConfig.from_dict(L["gear_lever"]), lever,
                                              lever_off_reason, text_of=self._text_of)
            left.addWidget(card("GEAR LEVER", self.lever_panel), 0)
        left.addWidget(card("STATUS", self.tiles), 4)

        # ---- bars -------------------------------------------------------------
        bars = L.get("bars") or {}
        self.bar_items = bars.get("items", [])
        self.bars = BarMeters(self.bar_items)

        # ---- graphs ---------------------------------------------------------
        self.graphs = GraphPanel(profile, L.get("graphs", []))

        # ---- put it together ---------------------------------------------
        right = QGridLayout()
        right.setSpacing(8)
        right.addLayout(gauge_row, 0, 0, 1, 2)
        right.addWidget(card("", self.graphs), 1, 0, 2, 1)
        right.addWidget(card(bars.get("title", ""), self.bars), 1, 1)
        right.setColumnStretch(0, 4)
        right.setColumnStretch(1, 1)
        right.setRowStretch(0, 3)
        right.setRowStretch(1, 4)
        right.setRowStretch(2, 2)
        body = QHBoxLayout()
        body.setSpacing(8)
        body.setContentsMargins(0, 0, 0, 0)
        body.addLayout(left, 1)
        body.addLayout(right, 5)
        dash_page = QWidget()
        dash_page.setLayout(body)
        self.pages = QStackedWidget()
        self.pages.addWidget(dash_page)
        if self.analyzer is not None:
            self.shifts_view = ShiftsView(self.analyzer, self.log_dir)
            self.pages.addWidget(self.shifts_view)
        root = QWidget()
        outer = QVBoxLayout(root)
        outer.setContentsMargins(10, 8, 10, 6)
        outer.setSpacing(8)
        outer.addLayout(top)
        outer.addWidget(self.pages, 1)
        self.setCentralWidget(root)
        self.status = QStatusBar()
        self.setStatusBar(self.status)

        # ---- start ------------------------------------------------------------
        self.set_view(start_view if self.analyzer is not None else "dashboard")
        if record_path:
            self._start_recording(Path(record_path))
        self.source.start(self._sink)
        self.timer = QTimer(self)
        self.timer.timeout.connect(self.refresh)
        self.timer.start(REFRESH_MS)

    # ---- the two views ------------------------------------------------------
    def set_view(self, name: str) -> None:
        """Show the dashboard or the Shifts view."""
        shifts = name == "shifts" and self.shifts_view is not None
        self.pages.setCurrentIndex(1 if shifts else 0)
        for key, btn in self.view_btns.items():
            btn.setChecked(key == ("shifts" if shifts else "dashboard"))

    def _on_shift(self, rec: ShiftRecord) -> None:
        """The analyser has measured a shift."""
        if self.shifts_view is not None:
            self.shifts_view.add_record(rec)

    def _update_shift_info(self) -> None:
        if self.analyzer is None or self.shifts_view is None:
            return
        n = len(self.analyzer.records)
        parts = [f"<b>{n}</b> shift{'s' if n != 1 else ''} measured" if n else
                 "Waiting for the first shift ..."]
        rates = [r.metrics["rate_hz"] for r in self.analyzer.records[-5:] if r.metrics.get("rate_hz")]
        if rates:
            hz = sorted(rates)[len(rates) // 2]
            parts.append(f"nIn about {hz:.0f} Hz" + ("" if hz >= self.analyzer.cfg.coarse_hz else
                         f" <span style='color:{theme.WARN}'>(coarse: SDO or a slow source; "
                         f"use --listen with the fast and shift maps for 10 ms timing)</span>"))
        missing = self.analyzer.missing_signals() if self.analyzer.seen else []
        if missing:
            parts.append(f"<span style='color:{theme.MUTED}'>not received (so some numbers are n/a): "
                         f"{', '.join(missing[:8])}{' ...' if len(missing) > 8 else ''}</span>")
        self.shifts_view.set_info(" &nbsp;|&nbsp; ".join(parts))

    # Called from the source thread: just queue it, the GUI thread does the rest.
    def _sink(self, t: float, values: Dict[str, float]) -> None:
        self.queue.put((t, values))

    def _text_of(self, name: Optional[str], value) -> str:
        if name is None or value is None:
            return "?"
        sig = self.profile.signals.get(name)
        if sig is None:
            return f"{value:g}"
        if name == (self.profile.layout.get("shift_markers") or {}).get("gear"):
            return short(sig.text(value))     # "3rd" -> "3" in shift labels
        return sig.text(value)

    # ---- buttons ----------------------------------------------------------
    def _on_pause(self, on: bool) -> None:
        self.paused = on
        self.pause_btn.setText("Resume" if on else "Pause")

    def _on_record(self, on: bool) -> None:
        if on and self.recorder is None:
            stamp = time.strftime("%Y%m%d_%H%M%S")
            name = self.profile.source_path.stem if self.profile.source_path else "device"
            self._start_recording(self.log_dir / f"{name}_{stamp}.csv")
        elif not on and self.recorder is not None:
            path, rows = self.recorder.path, self.recorder.rows
            self.recorder.close()
            self.recorder = None
            self.status.showMessage(f"Saved {rows} rows to {path}", 8000)
            self.rec_btn.setText("\u25cf Record")

    def _start_recording(self, path: Path) -> None:
        units = {n: s.unit for n, s in self.profile.signals.items()}
        self.recorder = CsvRecorder(path, list(self.profile.signals.keys()), units)
        self.rec_btn.blockSignals(True)
        self.rec_btn.setChecked(True)
        self.rec_btn.blockSignals(False)
        self.rec_btn.setText("\u25a0 Stop")
        self.status.showMessage(f"Recording to {path}", 5000)

    # ---- the regular update ----------------------------------------------
    def refresh(self) -> None:
        got = 0
        newest = None
        drain_end = time.perf_counter() + DRAIN_BUDGET_S
        while True:
            # Stop after the time budget even if more is waiting; the rest is
            # taken in on the next update (25 times a second).
            if got and got % 64 == 0 and time.perf_counter() > drain_end:
                break
            try:
                t, values = self.queue.get_nowait()
            except queue.Empty:
                break
            self.store.add(t, values)
            if self.detector:
                self.detector.feed(t, values)
            if self.analyzer:
                self.analyzer.feed(t, values)
            if self.recorder is not None and t - self._rec_last_t >= 1.0 / self.record_hz:
                self._rec_last_t = t
                self.recorder.write(t, self.store.latest)
            newest = t if newest is None or t > newest else newest
            got += 1
        now = time.time()
        if self.detector:
            m = self.detector.poll(now)
            if m is not None:
                self.gear_view.set_last_shift(m.label, theme.RESULT_COLOURS.get(m.result, theme.MUTED))
        if got:
            self._last_data_wall = now
        elif self.analyzer and now - self._last_data_wall > 1.0:
            self.analyzer.flush()        # the data has stopped: measure a shift still waiting
        self._info_tick += 1
        if self._info_tick % 25 == 0:
            self._update_shift_info()
        if self.lever_panel is not None:     # keeps working while paused
            self.lever_panel.refresh(self.store.latest, self.store.latest_t, now)
        if self.paused:
            self._update_status()
            return
        latest = self.store.latest
        for sig, dial in self.gauges:
            raw = latest.get(sig.name)
            age = now - self.store.latest_t.get(sig.name, 0)
            dial.set_value(sig.shown(raw), stale=(raw is not None and age > STALE_S))
            ms = dial.marker_signal
            if ms is not None:
                mraw = latest.get(ms.name)
                mage = now - self.store.latest_t.get(ms.name, 0)
                dial.set_marker(ms.shown(mraw), stale=(mraw is not None and mage > STALE_S))
        gd = self.gear_cfg
        self.gear_view.set_state(latest.get(gd.get("gear")) if gd.get("gear") else None,
                                 latest.get(gd.get("target")) if gd.get("target") else None,
                                 latest.get(gd.get("selector")) if gd.get("selector") else None)
        self.bars.set_values([latest.get(i["signal"]) for i in self.bar_items],
                             [latest.get(i["measured"]) if i.get("measured") else None
                              for i in self.bar_items])
        self.tiles.refresh(latest)
        markers = self.detector.markers if self.detector else []
        if self.pages.currentIndex() == 0:   # the graphs are hidden on the Shifts view
            self.graphs.refresh(self.store, now, self.window_s, markers)
        self._update_status()

    def _update_status(self) -> None:
        src = self.source
        rec = f"   |   REC {self.recorder.rows} rows" if self.recorder else ""
        missing = getattr(src, "missing", None)
        miss = f"   |   not on device: {', '.join(missing[:6])}" if missing else ""
        self.status.showMessage(
            f"{src.status}   |   {src.rate:.0f} values/s   |   errors {src.errors}{rec}{miss}")

    def closeEvent(self, event) -> None:
        self.timer.stop()
        if self.lever_panel is not None:
            self.lever_panel.shutdown()
        self.source.stop()
        if self.shifts_view is not None:
            self.shifts_view.wait_for_export()
        if self.analyzer is not None:
            self.analyzer.flush()
            if self.export_shifts is not None:
                write_shift_csv(self.analyzer.records, self.export_shifts)
        if self.recorder is not None:
            self.recorder.close()
        super().closeEvent(event)

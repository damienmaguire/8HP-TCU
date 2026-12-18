"""Scrolling time graphs (pyqtgraph) with shift markers.

Each row is one plot. The x axis is "seconds ago" (0 = now). The button at
the top right of each row opens a menu to tick which signals it shows.
"""
from __future__ import annotations

from typing import Callable, Dict, List, Optional

import pyqtgraph as pg
from PySide6.QtCore import Qt
from PySide6.QtGui import QAction
from PySide6.QtWidgets import QHBoxLayout, QLabel, QMenu, QToolButton, QVBoxLayout, QWidget

from . import theme
from ..profile import Profile
from ..store import ShiftMarker, SignalStore

pg.setConfigOptions(antialias=True, background=theme.PANEL, foreground=theme.MUTED)


def _drop_label(line) -> None:
    """Remove the text label from a marker line (if it has one)."""
    lab = getattr(line, "label", None)
    if lab is not None:
        if lab.scene() is not None:
            lab.scene().removeItem(lab)
        line.label = None
    line._oi_label = None


class GraphRow(QWidget):
    def __init__(self, title: str, signals: List[str], profile: Profile,
                 colour_of: Callable[[str], str], parent=None):
        super().__init__(parent)
        self.profile = profile
        self.colour_of = colour_of
        self.selected: List[str] = list(signals)
        self.curves: Dict[str, pg.PlotDataItem] = {}
        self.markers: List[pg.InfiniteLine] = []

        head = QHBoxLayout()
        head.setContentsMargins(6, 2, 6, 0)
        lab = QLabel(title.upper())
        lab.setObjectName("cardTitle")
        head.addWidget(lab)
        self.legend = QLabel("")
        self.legend.setObjectName("tileName")
        self.legend.setTextFormat(Qt.RichText)
        head.addWidget(self.legend, 1)
        btn = QToolButton()
        btn.setText("Signals \u25be")
        btn.setPopupMode(QToolButton.InstantPopup)
        menu = QMenu(btn)
        numeric = [s for s in profile.signals.values()]
        for s in numeric:
            act = QAction(f"{s.name}  -  {s.label}", menu, checkable=True)
            act.setChecked(s.name in self.selected)
            act.toggled.connect(lambda on, n=s.name: self._toggle(n, on))
            menu.addAction(act)
        btn.setMenu(menu)
        head.addWidget(btn)

        self.plot = pg.PlotWidget()
        self.plot.showGrid(x=True, y=True, alpha=0.15)
        self.plot.setMenuEnabled(False)
        self.plot.getPlotItem().hideButtons()
        self.plot.setMouseEnabled(x=False, y=True)
        for ax in ("left", "bottom"):
            self.plot.getAxis(ax).setTextPen(theme.MUTED)
            self.plot.getAxis(ax).setPen(theme.PANEL_EDGE)
        self.plot.getAxis("left").setWidth(48)

        lay = QVBoxLayout(self)
        lay.setContentsMargins(0, 0, 0, 0)
        lay.setSpacing(0)
        lay.addLayout(head)
        lay.addWidget(self.plot, 1)
        for n in self.selected:
            self._add_curve(n)
        self._update_legend()

    def _add_curve(self, name: str) -> None:
        if name in self.curves:
            return
        pen = pg.mkPen(self.colour_of(name), width=1.8)
        self.curves[name] = self.plot.plot([], [], pen=pen, name=name)

    def _toggle(self, name: str, on: bool) -> None:
        if on and name not in self.selected:
            self.selected.append(name)
            self._add_curve(name)
        elif not on and name in self.selected:
            self.selected.remove(name)
            curve = self.curves.pop(name, None)
            if curve is not None:
                self.plot.removeItem(curve)
        self._update_legend()

    def _update_legend(self) -> None:
        parts = []
        for n in self.selected:
            s = self.profile.signals[n]
            unit = f" [{s.shown_unit}]" if s.shown_unit else ""
            parts.append(f"<span style='color:{self.colour_of(n)}'>\u25a0 {n}{unit}</span>")
        self.legend.setText("&nbsp;&nbsp;".join(parts))

    def refresh(self, store: SignalStore, now: float, window_s: float,
                markers: List[ShiftMarker], show_labels: bool) -> None:
        since = now - window_s
        for name, curve in self.curves.items():
            t, v = store.series(name, since)
            sig = self.profile.signals[name]
            if sig.scale != 1.0 and len(v):
                v = v * sig.scale
            curve.setData(t - now, v)
        self.plot.setXRange(-window_s, 0, padding=0)
        # shift markers: reuse line objects to keep it fast
        visible = [m for m in markers if m.t >= since]
        while len(self.markers) < len(visible):
            line = pg.InfiniteLine(angle=90, movable=False)
            self.plot.addItem(line)
            self.markers.append(line)
        for i, line in enumerate(self.markers):
            if i < len(visible):
                m = visible[i]
                colour = theme.RESULT_COLOURS.get(m.result, theme.MUTED)
                line.setPen(pg.mkPen(colour, width=1.6, style=Qt.DashLine))
                line.setPos(m.t - now)
                line.setVisible(True)
                if show_labels:
                    text = m.short_label or m.label
                    if getattr(line, "_oi_label", None) != text:
                        _drop_label(line)
                        # every other label sits lower so close shifts don't overlap
                        height = 0.97 if (markers.index(m) % 2 == 0) else 0.62
                        line.label = pg.InfLineLabel(line, text=text, position=height,
                                                     anchors=[(0, 0), (0, 0)],
                                                     color=colour, fill=(13, 16, 22, 210))
                        line._oi_label = text
            else:
                line.setVisible(False)
                _drop_label(line)


class GraphPanel(QWidget):
    def __init__(self, profile: Profile, rows: List[dict], parent=None):
        super().__init__(parent)
        self.profile = profile
        self._colours: Dict[str, str] = {}
        lay = QVBoxLayout(self)
        lay.setContentsMargins(4, 4, 4, 4)
        lay.setSpacing(6)
        self.rows: List[GraphRow] = []
        for row in rows:
            g = GraphRow(row.get("title", ""), row.get("signals", []), profile, self.colour_of)
            lay.addWidget(g, 1)
            self.rows.append(g)
        # line the x axes up so markers stack vertically
        for g in self.rows[1:]:
            g.plot.setXLink(self.rows[0].plot)

    def colour_of(self, name: str) -> str:
        if name not in self._colours:
            self._colours[name] = theme.TRACE_COLOURS[len(self._colours) % len(theme.TRACE_COLOURS)]
        return self._colours[name]

    def refresh(self, store: SignalStore, now: float, window_s: float,
                markers: List[ShiftMarker]) -> None:
        for i, g in enumerate(self.rows):
            g.refresh(store, now, window_s, markers, show_labels=(i == 0))

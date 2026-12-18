"""A round dial drawn with plain Qt painting (no images needed).

The dial sweeps 240 degrees. Coloured zones (warning / danger) sit on the
outer ring, the value arc glows in the colour of the zone it is in, and the
number is printed large in the middle.

On a scale that goes below zero (for example torque, -100 to 300 Nm) the
value arc starts at zero, so a negative value grows to the left.

A gauge can also show a second value as a small amber triangle on the
outside of the ring (the "marker"), with its number under the unit. The
torque gauge uses it for the torque request (tqDelta) next to the torque
needle (mTq).
"""
from __future__ import annotations

import math
from typing import List, Optional, Sequence, Tuple

from PySide6.QtCore import QPointF, QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen, QRadialGradient
from PySide6.QtWidgets import QSizePolicy, QWidget

from . import theme

START_DEG = 225.0   # where the scale starts (7:30 o'clock)
SWEEP_DEG = 240.0   # how far it goes round


class DialGauge(QWidget):
    def __init__(self, label: str, unit: str, vmin: float, vmax: float,
                 zones: Sequence[Tuple[float, float, str]] = (), decimals: int = 0,
                 major: int = 10, marker_label: str = "", parent=None):
        super().__init__(parent)
        self.label, self.unit = label, unit
        self.vmin, self.vmax = float(vmin), float(vmax)
        self.zones: List[Tuple[float, float, str]] = [tuple(z) for z in zones]
        self.decimals = decimals
        self.major = max(1, int(major))
        self.value: Optional[float] = None
        self.stale = False
        # second value (optional): shown as a triangle on the outer ring
        self.marker_label = marker_label
        self.marker: Optional[float] = None
        self.marker_stale = False
        # Small enough that six dials fit side by side on a 1024-wide screen;
        # all the drawing scales with the size anyway.
        self.setMinimumSize(110, 130)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_value(self, value: Optional[float], stale: bool = False) -> None:
        if value != self.value or stale != self.stale:
            self.value, self.stale = value, stale
            self.update()

    def set_marker(self, value: Optional[float], stale: bool = False) -> None:
        if value != self.marker or stale != self.marker_stale:
            self.marker, self.marker_stale = value, stale
            self.update()

    # -- helpers ------------------------------------------------------------
    @property
    def origin(self) -> float:
        """Where the value arc starts: zero if the scale goes below zero,
        otherwise the bottom of the scale."""
        return 0.0 if self.vmin < 0 < self.vmax else self.vmin

    def _frac(self, v: float) -> float:
        span = self.vmax - self.vmin or 1.0
        return min(1.0, max(0.0, (v - self.vmin) / span))

    @staticmethod
    def _angle(frac: float) -> float:
        return START_DEG - SWEEP_DEG * frac

    @staticmethod
    def _point(radius: float, deg: float) -> QPointF:
        rad = math.radians(deg)
        return QPointF(radius * math.cos(rad), -radius * math.sin(rad))

    def _zone_colour(self, v: Optional[float]) -> QColor:
        if v is not None:
            for lo, hi, kind in self.zones:
                if lo <= v <= hi:
                    return QColor(theme.ZONE_COLOURS.get(kind, kind))
        return QColor(theme.ACCENT)

    def _arc(self, p: QPainter, rect: QRectF, f0: float, f1: float) -> None:
        a0 = self._angle(f0)
        p.drawArc(rect, int(a0 * 16), int(-SWEEP_DEG * (f1 - f0) * 16))

    # -- drawing ------------------------------------------------------------
    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        side = min(w, h * 1.08)
        p.translate(w / 2, h / 2 + side * 0.04)
        p.scale(side / 200.0, side / 200.0)

        # face
        grad = QRadialGradient(QPointF(0, 0), 98)
        grad.setColorAt(0.0, QColor("#1b2230"))
        grad.setColorAt(1.0, QColor("#11151d"))
        p.setPen(QPen(QColor(theme.PANEL_EDGE), 1.5))
        p.setBrush(grad)
        p.drawEllipse(QPointF(0, 0), 96, 96)

        ring = QRectF(-82, -82, 164, 164)
        # background track
        p.setPen(QPen(QColor("#252c3a"), 9, Qt.SolidLine, Qt.FlatCap))
        self._arc(p, ring, 0.0, 1.0)
        # zones (thin outer band)
        outer = QRectF(-90, -90, 180, 180)
        for lo, hi, kind in self.zones:
            col = QColor(theme.ZONE_COLOURS.get(kind, kind))
            col.setAlpha(200)
            p.setPen(QPen(col, 3, Qt.SolidLine, Qt.FlatCap))
            self._arc(p, outer, self._frac(lo), self._frac(hi))

        # value arc with a soft glow
        colour = self._zone_colour(self.value)
        if self.stale:
            colour = QColor(theme.MUTED)
        if self.value is not None:
            f = self._frac(self.value)
            f0 = self._frac(self.origin)
            lo_f, hi_f = min(f0, f), max(f0, f)
            glow = QColor(colour)
            glow.setAlpha(60)
            p.setPen(QPen(glow, 17, Qt.SolidLine, Qt.FlatCap))
            self._arc(p, ring, lo_f, hi_f)
            p.setPen(QPen(colour, 9, Qt.SolidLine, Qt.FlatCap))
            self._arc(p, ring, lo_f, hi_f)

        # tick marks and scale numbers
        tick_font = QFont()
        tick_font.setPixelSize(9)
        p.setFont(tick_font)
        for i in range(self.major + 1):
            frac = i / self.major
            deg = self._angle(frac)
            p.setPen(QPen(QColor("#5c6678"), 1.4))
            p.drawLine(self._point(70, deg), self._point(76, deg))
            val = self.vmin + (self.vmax - self.vmin) * frac
            txt = self._scale_text(val)
            pt = self._point(60, deg)
            p.setPen(QColor(theme.MUTED))
            p.drawText(QRectF(pt.x() - 16, pt.y() - 6, 32, 12), Qt.AlignCenter, txt)
        p.setPen(QPen(QColor("#394254"), 1))
        for i in range(self.major * 5 + 1):
            deg = self._angle(i / (self.major * 5))
            p.drawLine(self._point(73, deg), self._point(76, deg))

        # second value: an amber triangle just outside the ring, pointing in
        if self.marker is not None:
            deg = self._angle(self._frac(self.marker))
            mcol = QColor(theme.MUTED if self.marker_stale else theme.WARN)
            p.setPen(Qt.NoPen)
            p.setBrush(mcol)
            p.drawPolygon([self._point(86, deg), self._point(96, deg + 4.5), self._point(96, deg - 4.5)])
            p.setBrush(Qt.NoBrush)

        # needle
        if self.value is not None:
            deg = self._angle(self._frac(self.value))
            p.setPen(QPen(QColor(theme.TEXT), 2.2, Qt.SolidLine, Qt.RoundCap))
            p.drawLine(self._point(34, deg), self._point(80, deg))

        # centre text
        big = QFont()
        big.setPixelSize(28)
        big.setWeight(QFont.DemiBold)
        p.setFont(big)
        p.setPen(QColor(theme.TEXT) if not self.stale else QColor(theme.MUTED))
        text = "--" if self.value is None else f"{self.value:.{self.decimals}f}"
        p.drawText(QRectF(-70, -18, 140, 34), Qt.AlignCenter, text)
        small = QFont()
        small.setPixelSize(10)
        p.setFont(small)
        p.setPen(QColor(theme.MUTED))
        p.drawText(QRectF(-50, 14, 100, 14), Qt.AlignCenter, self.unit)
        if self.marker_label:
            mtxt = "--" if self.marker is None else f"{self.marker:.{self.decimals}f}"
            p.setPen(QColor(theme.MUTED if self.marker_stale or self.marker is None else theme.WARN))
            p.drawText(QRectF(-50, 28, 100, 14), Qt.AlignCenter, f"{self.marker_label} {mtxt}")
        lab = QFont()
        lab.setPixelSize(10)
        lab.setWeight(QFont.DemiBold)
        lab.setLetterSpacing(QFont.AbsoluteSpacing, 1.2)
        p.setFont(lab)
        p.setPen(QColor(colour if self.value is not None else theme.MUTED))
        p.drawText(QRectF(-70, 52, 140, 16), Qt.AlignCenter, self.label)
        p.end()

    def _scale_text(self, val: float) -> str:
        span = self.vmax - self.vmin
        if span >= 2000:
            return f"{val / 1000:g}k" if val else "0"
        if abs(val - round(val)) < 1e-6:
            return f"{int(round(val))}"
        return f"{val:.1f}"

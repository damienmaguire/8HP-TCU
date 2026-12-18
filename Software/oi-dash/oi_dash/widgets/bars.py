"""Vertical bar meters, used for the solenoid valve currents."""
from __future__ import annotations

from typing import Dict, List, Optional

from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QFont, QLinearGradient, QPainter, QPen
from PySide6.QtWidgets import QSizePolicy, QWidget

from . import theme


class BarMeters(QWidget):
    """items: list of dicts with label, max, and optional measured value."""

    def __init__(self, items: List[dict], parent=None):
        super().__init__(parent)
        self.items = items
        self.values: Dict[int, Optional[float]] = {}
        self.measured: Dict[int, Optional[float]] = {}
        self.setMinimumSize(260, 150)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_values(self, values: List[Optional[float]], measured: List[Optional[float]]) -> None:
        self.values = dict(enumerate(values))
        self.measured = dict(enumerate(measured))
        self.update()

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        n = max(1, len(self.items))
        slot = w / n
        bw = min(30.0, slot * 0.55)
        top, bottom = 20.0, h - 22.0
        small = QFont()
        small.setPixelSize(10)
        lab = QFont()
        lab.setPixelSize(11)
        lab.setWeight(QFont.DemiBold)
        for i, item in enumerate(self.items):
            cx = slot * (i + 0.5)
            r = QRectF(cx - bw / 2, top, bw, bottom - top)
            p.setPen(Qt.NoPen)
            p.setBrush(QColor("#1f2633"))
            p.drawRoundedRect(r, 4, 4)
            vmax = float(item.get("max", 1000)) or 1.0
            v = self.values.get(i)
            if v is not None and v > 0:
                frac = min(1.0, v / vmax)
                fill = QRectF(r.left(), bottom - (bottom - top) * frac, bw, (bottom - top) * frac)
                g = QLinearGradient(0, bottom, 0, top)
                g.setColorAt(0.0, QColor("#1b6f8f"))
                g.setColorAt(1.0, QColor(theme.ACCENT if frac < 0.9 else theme.WARN))
                p.setBrush(g)
                p.drawRoundedRect(fill, 4, 4)
            m = self.measured.get(i)
            if m is not None and m > 0:
                y = bottom - (bottom - top) * min(1.0, m / vmax)
                p.setPen(QPen(QColor("white"), 2))
                p.drawLine(int(r.left() - 3), int(y), int(r.right() + 3), int(y))
            p.setFont(small)
            p.setPen(QColor(theme.TEXT))
            txt = "--" if v is None else f"{v:.0f}"
            p.drawText(QRectF(cx - slot / 2, 2, slot, 16), Qt.AlignCenter, txt)
            p.setFont(lab)
            p.setPen(QColor(theme.MUTED))
            p.drawText(QRectF(cx - slot / 2, bottom + 4, slot, 16), Qt.AlignCenter,
                       item.get("label", ""))
        p.end()

"""Big current-gear read-out with the selector position underneath."""
from __future__ import annotations

from typing import Dict, Optional

from PySide6.QtCore import QRectF, Qt
from PySide6.QtGui import QColor, QFont, QPainter, QPen
from PySide6.QtWidgets import QSizePolicy, QWidget

from . import theme


def short(text: str) -> str:
    """'3rd' -> '3', 'Reverse' -> 'R', 'N' -> 'N'."""
    if not text:
        return "-"
    if text[0].isdigit():
        digits = "".join(ch for ch in text if ch.isdigit())
        return digits
    return text if len(text) <= 2 else text[0].upper()


class GearDisplay(QWidget):
    def __init__(self, gear_enum: Optional[Dict[int, str]],
                 selector_enum: Optional[Dict[int, str]], parent=None):
        super().__init__(parent)
        self.gear_enum = gear_enum or {}
        self.selector_enum = selector_enum or {}
        self.gear: Optional[float] = None
        self.target: Optional[float] = None
        self.selector: Optional[float] = None
        self.last_shift = ""
        self.last_colour = theme.MUTED
        self.setMinimumSize(190, 210)
        self.setSizePolicy(QSizePolicy.Expanding, QSizePolicy.Expanding)

    def set_state(self, gear, target, selector) -> None:
        if (gear, target, selector) != (self.gear, self.target, self.selector):
            self.gear, self.target, self.selector = gear, target, selector
            self.update()

    def set_last_shift(self, text: str, colour: str) -> None:
        self.last_shift, self.last_colour = text, colour
        self.update()

    def _gear_text(self, v) -> str:
        if v is None:
            return "-"
        return short(self.gear_enum.get(int(round(v)), str(int(round(v)))))

    def paintEvent(self, _event) -> None:
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        has_gear = bool(self.gear_enum)
        shifting = (has_gear and self.target is not None and self.gear is not None
                    and int(self.target) != int(self.gear))

        if has_gear:
            # the big gear number
            f = QFont()
            f.setPixelSize(int(min(w * 0.55, h * 0.48)))
            f.setWeight(QFont.Bold)
            p.setFont(f)
            p.setPen(QColor(theme.WARN if shifting else theme.TEXT))
            p.drawText(QRectF(0, 0, w, h * 0.58), Qt.AlignCenter, self._gear_text(self.gear))
            # target gear while a shift is in progress
            f2 = QFont()
            f2.setPixelSize(int(h * 0.075))
            f2.setWeight(QFont.DemiBold)
            p.setFont(f2)
            if shifting:
                p.setPen(QColor(theme.WARN))
                p.drawText(QRectF(0, h * 0.53, w, h * 0.1), Qt.AlignCenter,
                           f"SHIFTING  >  {self._gear_text(self.target)}")

        # selector row: P R N D (whatever the profile's enum lists)
        if self.selector_enum:
            keys = sorted(self.selector_enum)
            n = len(keys)
            cell = min(42.0, (w - 20) / n)
            y = h * 0.66 if has_gear else h * 0.35
            x0 = (w - cell * n) / 2
            f3 = QFont()
            f3.setPixelSize(int(cell * 0.5))
            f3.setWeight(QFont.Bold)
            p.setFont(f3)
            active = None if self.selector is None else int(round(self.selector))
            for i, k in enumerate(keys):
                r = QRectF(x0 + i * cell + 3, y, cell - 6, cell - 6)
                if k == active:
                    p.setPen(Qt.NoPen)
                    p.setBrush(QColor(theme.ACCENT))
                    p.drawRoundedRect(r, 6, 6)
                    p.setPen(QColor("#06121a"))
                else:
                    p.setPen(QPen(QColor(theme.PANEL_EDGE), 1.2))
                    p.setBrush(Qt.NoBrush)
                    p.drawRoundedRect(r, 6, 6)
                    p.setPen(QColor(theme.MUTED))
                p.drawText(r, Qt.AlignCenter, short(self.selector_enum[k]))

        # last shift summary
        if self.last_shift:
            f4 = QFont()
            f4.setPixelSize(11)
            p.setFont(f4)
            p.setPen(QColor(theme.MUTED))
            p.drawText(QRectF(0, h * 0.86, w, 14), Qt.AlignCenter, "LAST SHIFT")
            p.setPen(QColor(self.last_colour))
            p.drawText(QRectF(0, h * 0.86 + 14, w, 16), Qt.AlignCenter, self.last_shift)
        p.end()

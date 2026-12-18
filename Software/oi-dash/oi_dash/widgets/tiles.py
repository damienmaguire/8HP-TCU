"""Small name / value tiles for state and last-shift numbers."""
from __future__ import annotations

from typing import Dict, List

from PySide6.QtWidgets import QGridLayout, QLabel, QVBoxLayout, QWidget

from ..profile import Profile


class Tile(QWidget):
    def __init__(self, title: str, parent=None):
        super().__init__(parent)
        lay = QVBoxLayout(self)
        lay.setContentsMargins(8, 4, 8, 4)
        lay.setSpacing(0)
        self.name = QLabel(title)
        self.name.setObjectName("tileName")
        self.value = QLabel("--")
        self.value.setObjectName("tileValue")
        lay.addWidget(self.name)
        lay.addWidget(self.value)


class TileGrid(QWidget):
    def __init__(self, profile: Profile, names: List[str], columns: int = 2, parent=None):
        super().__init__(parent)
        self.profile = profile
        self.tiles: Dict[str, Tile] = {}
        grid = QGridLayout(self)
        grid.setContentsMargins(0, 0, 0, 0)
        grid.setSpacing(2)
        for i, n in enumerate(names):
            s = profile.signals[n]
            unit = f" ({s.shown_unit})" if s.shown_unit and not s.enum else ""
            t = Tile(f"{s.label}{unit}")
            grid.addWidget(t, i // columns, i % columns)
            self.tiles[n] = t

    def refresh(self, latest: Dict[str, float]) -> None:
        for n, t in self.tiles.items():
            t.value.setText(self.profile.signals[n].text(latest.get(n)))

"""Playing back a CSV recording as if it were live."""
from __future__ import annotations

import time
from pathlib import Path

from ..recorder import read_csv
from .base import DataSource


class ReplaySource(DataSource):
    def __init__(self, path: Path, speed: float = 1.0, loop: bool = False):
        super().__init__()
        self.path = Path(path)
        self.speed = max(0.01, speed)
        self.time_scale = self.speed
        self.loop = loop
        self.names, self.rows = read_csv(self.path)
        self.description = f"Replay {self.path.name} x{self.speed:g}"

    def run(self) -> None:
        if not self.rows:
            self.status = "finished"
            return
        while not self.stopping():
            self.status = "replaying"
            t_file0 = self.rows[0][0]
            t_wall0 = time.time()
            for t_file, values in self.rows:
                due = t_wall0 + (t_file - t_file0) / self.speed
                while not self.stopping():
                    wait = due - time.time()
                    if wait <= 0:
                        break
                    time.sleep(min(wait, 0.05))
                if self.stopping():
                    return
                # Shown on the time scale "now", so graphs scroll naturally.
                self.emit(due, values)
            if not self.loop:
                self.status = "finished"
                return

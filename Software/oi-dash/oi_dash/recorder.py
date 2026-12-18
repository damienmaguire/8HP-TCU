"""Writing what we see to a CSV file.

The file has one header row ("time_s" then every signal name) followed by
one row per screen update. Each row holds the latest known value of every
signal at that moment ("sample and hold"), so it opens neatly in a
spreadsheet and can be played back with --replay.

A second header-like row starting with "#units" lists the units. The
replay reader skips it; spreadsheets just show it as a row.
"""
from __future__ import annotations

import csv
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional


class CsvRecorder:
    def __init__(self, path: Path, names: Iterable[str],
                 units: Optional[Dict[str, str]] = None):
        self.path = Path(path)
        self.names: List[str] = list(names)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        self._fh = open(self.path, "w", newline="", encoding="utf-8")
        self._w = csv.writer(self._fh)
        self._w.writerow(["time_s", "wallclock"] + self.names)
        units = units or {}
        self._w.writerow(["#units", "iso8601"] + [units.get(n, "") for n in self.names])
        self.rows = 0
        self._last_t: Optional[float] = None

    def write(self, t: float, latest: Dict[str, float]) -> None:
        """Add a row if time has moved on since the last one."""
        if self._last_t is not None and t <= self._last_t:
            return
        self._last_t = t
        wall = time.strftime("%Y-%m-%dT%H:%M:%S", time.localtime(t)) + f".{int((t % 1) * 1000):03d}"
        row = [f"{t:.4f}", wall]
        for n in self.names:
            v = latest.get(n)
            row.append("" if v is None else f"{v:g}")
        self._w.writerow(row)
        self.rows += 1
        if self.rows % 50 == 0:
            self._fh.flush()

    def close(self) -> None:
        if not self._fh.closed:
            self._fh.flush()
            self._fh.close()


def read_csv(path: Path):
    """Read a file written by CsvRecorder.

    Returns (names, rows) where rows is a list of (time_s, {name: value}).
    Empty cells are left out, so they never overwrite a real value.
    """
    names: List[str] = []
    rows = []
    with open(path, newline="", encoding="utf-8") as fh:
        reader = csv.reader(fh)
        for rec in reader:
            if not rec:
                continue
            if not names:
                if rec[0] != "time_s":
                    raise ValueError(f"{path}: first column must be 'time_s'")
                start = 2 if len(rec) > 1 and rec[1] == "wallclock" else 1
                names = rec[start:]
                continue
            if rec[0].startswith("#"):
                continue
            values = {}
            for n, cell in zip(names, rec[start:]):
                if cell != "":
                    try:
                        values[n] = float(cell)
                    except ValueError:
                        pass
            rows.append((float(rec[0]), values))
    return names, rows

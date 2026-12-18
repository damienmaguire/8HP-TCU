"""Keeping the incoming values in memory.

Every data source hands us (time, {name: value}) samples. The SignalStore
remembers the latest value of each signal plus a rolling history (default
10 minutes) for the graphs. The ShiftDetector watches the shift readouts
and creates one "marker" per completed shift for the graphs.
"""
from __future__ import annotations

import threading
from array import array
from bisect import bisect_left
from dataclasses import dataclass
from typing import Callable, Dict, Iterable, List, Optional, Tuple

import numpy as np


class _History:
    """The rolling history of one signal: times and values kept in two
    plain number arrays, oldest first.

    Why not a list of (time, value) pairs? With the fast CAN maps the TCU
    sends about 4,600 values a second, so 10 minutes is close to 3 million
    points. Picking out "the last 30 seconds" for a graph used to walk the
    whole list and convert it point by point, 25 times a second, which kept
    the screen thread 100 % busy after a few minutes (and made the Shifts
    export look hung). Here the time column is sorted, so the start of the
    window is found by halving the search (bisect), and the slice goes to
    numpy in one block copy.
    """

    __slots__ = ("t", "v", "start")

    def __init__(self) -> None:
        self.t = array("d")
        self.v = array("d")
        self.start = 0          # index of the oldest point still kept

    def __len__(self) -> int:
        return len(self.t) - self.start

    def add(self, t: float, v: float, cutoff: float) -> None:
        if len(self) and t < self.t[-1]:
            if self.t[-1] - t > 1.0:
                self.clear()    # time jumped back (new recording, looped replay): start again
            else:
                t = self.t[-1]  # a tiny wobble between frames: keep the order
        self.t.append(t)
        self.v.append(v)
        # forget anything older than the history window
        if self.t[self.start] < cutoff:
            self.start = bisect_left(self.t, cutoff, self.start)
            # tidy up now and then rather than on every point
            if self.start > 4096 and self.start * 2 > len(self.t):
                del self.t[:self.start]
                del self.v[:self.start]
                self.start = 0

    def since(self, since: float) -> Tuple[np.ndarray, np.ndarray]:
        i = bisect_left(self.t, since, self.start)
        if i >= len(self.t):
            return np.empty(0), np.empty(0)
        return (np.frombuffer(self.t[i:], dtype=float), np.frombuffer(self.v[i:], dtype=float))

    def clear(self) -> None:
        del self.t[:]
        del self.v[:]
        self.start = 0


class SignalStore:
    def __init__(self, names: Iterable[str], history_s: float = 600.0):
        self.history_s = history_s
        self.latest: Dict[str, float] = {}
        self.latest_t: Dict[str, float] = {}
        self._hist: Dict[str, _History] = {n: _History() for n in names}
        self._lock = threading.Lock()
        self.newest_t: Optional[float] = None

    def add(self, t: float, values: Dict[str, float]) -> None:
        cutoff = t - self.history_s
        with self._lock:
            for name, v in values.items():
                if v is None:
                    continue
                self.latest[name] = v
                self.latest_t[name] = t
                h = self._hist.get(name)
                if h is None:
                    h = self._hist[name] = _History()
                h.add(t, float(v), cutoff)
            if self.newest_t is None or t > self.newest_t:
                self.newest_t = t

    def series(self, name: str, since: float) -> Tuple[np.ndarray, np.ndarray]:
        """Return (times, values) for one signal newer than 'since'."""
        with self._lock:
            h = self._hist.get(name)
            if h is None or not len(h):
                return np.empty(0), np.empty(0)
            return h.since(since)

    def points(self) -> int:
        """How many points are held in total (for tests and the curious)."""
        with self._lock:
            return sum(len(h) for h in self._hist.values())

    def clear(self) -> None:
        with self._lock:
            self.latest.clear()
            self.latest_t.clear()
            for h in self._hist.values():
                h.clear()
            self.newest_t = None


@dataclass
class ShiftMarker:
    t: float               # when the shift finished (seconds)
    label: str             # full text (shown under the gear read-out)
    values: Dict[str, float]
    result: Optional[int] = None   # shiftRes number, used for the colour
    short_label: str = ""  # compact text drawn next to the graph marker line


class ShiftDetector:
    """Spot a completed shift.

    The TCU updates its "last shift" readouts (shiftMs, shiftRes, slipMs...)
    once, at the end of each shift. When any of the trigger values (or the
    gear) changes we start an event, wait a short "settle" time so that all
    the readouts have arrived (with SDO polling they come in one at a time),
    then build the label from the latest values.
    """

    def __init__(self, trigger: List[str], gear: Optional[str],
                 label: str, result: Optional[str] = None,
                 graph_label: Optional[str] = None,
                 settle_s: float = 0.6,
                 text_of: Optional[Callable[[str, float], str]] = None,
                 quiet_s: float = 0.0):
        self.trigger = list(trigger)
        self.gear = gear
        self.template = label
        self.graph_template = graph_label or label
        self.result = result
        self.settle_s = settle_s
        # The TCU keeps updating shiftMs / slipMs / flareRpm all through a
        # shift. With quiet_s > 0 we also wait until the values have stopped
        # changing for that long, so the label shows the final numbers.
        self.quiet_s = quiet_s
        self._last_change_t = 0.0
        self.text_of = text_of or (lambda n, v: f"{v:g}")
        self._last: Dict[str, float] = {}
        self._pending_t: Optional[float] = None
        self._from_gear: Optional[float] = None
        self._stable_gear: Optional[float] = None
        self.markers: List[ShiftMarker] = []
        self._ready: List[ShiftMarker] = []
        self._gear_moved = False     # has the gear changed in the open event?

    def feed(self, t: float, values: Dict[str, float]) -> None:
        watch = self.trigger + ([self.gear] if self.gear else [])
        for name in watch:
            if name not in values:
                continue
            v = values[name]
            old = self._last.get(name)
            self._last[name] = v
            if old is None:
                if name == self.gear:
                    self._stable_gear = v
                continue      # first reading: nothing has changed yet
            if v == old:
                continue
            self._last_change_t = t
            if self._pending_t is not None and name == self.gear and self._gear_moved:
                # The gear changed again before the last shift had settled
                # (two quick shifts): close the first one now.
                self._last[name] = old
                self._ready.append(self._finalize())
                self._last[name] = v
            if self._pending_t is None:
                self._pending_t = t
                self._from_gear = self._stable_gear
                self._gear_moved = False
            if name == self.gear:
                self._gear_moved = True

    def poll(self, now: float) -> Optional[ShiftMarker]:
        """Call regularly. Returns a new marker once an event has settled."""
        if self._ready:
            return self._ready.pop(0)
        if self._pending_t is None or now - self._pending_t < self.settle_s:
            return None
        if self.quiet_s and now - self._last_change_t < self.quiet_s:
            return None
        return self._finalize()

    def _finalize(self) -> ShiftMarker:
        t0 = self._pending_t
        self._pending_t = None
        vals = dict(self._last)
        to_gear = vals.get(self.gear) if self.gear else None
        fields = {}
        for name, v in vals.items():
            fields[name] = self.text_of(name, v)
        fields["from"] = self.text_of(self.gear, self._from_gear) if (self.gear and self._from_gear is not None) else "?"
        fields["to"] = self.text_of(self.gear, to_gear) if (self.gear and to_gear is not None) else "?"
        label = self._fill(self.template, fields)
        short_label = self._fill(self.graph_template, fields)
        self._stable_gear = to_gear
        res = vals.get(self.result) if self.result else None
        marker = ShiftMarker(t0, label, vals, None if res is None else int(res), short_label)
        self.markers.append(marker)
        if len(self.markers) > 500:
            self.markers = self.markers[-500:]
        return marker

    @staticmethod
    def _fill(template: str, fields: Dict[str, str]) -> str:
        try:
            return template.format(**fields)
        except (KeyError, IndexError, ValueError):
            return " ".join(f"{k}={v}" for k, v in fields.items())

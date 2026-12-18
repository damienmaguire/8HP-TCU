"""The common shape of every data source.

A data source runs in its own background thread and hands each batch of
new values to a "sink" function as  sink(time_seconds, {name: value}).
The values are always in the device's own units (the same numbers the
openinverter web interface shows), so recordings can be compared directly.
"""
from __future__ import annotations

import threading
import time
from typing import Callable, Dict, Optional

Sink = Callable[[float, Dict[str, float]], None]


class DataSource:
    #: Short text shown in the window title bar, e.g. "SDO node 22 (can0)".
    description = "source"
    #: True for real hardware sources; False for demo / replay.
    live = False
    #: How much faster than real time the timestamps run (replay speed, demo
    #: speed-up). The shift analysis multiplies times by this so a recording
    #: replayed at 2x still gives true shift times.
    time_scale = 1.0

    def __init__(self) -> None:
        self._thread: Optional[threading.Thread] = None
        self._stop = threading.Event()
        self._sink: Optional[Sink] = None
        # Simple health figures shown in the status bar.
        self.status = "starting"
        self.values_received = 0
        self.errors = 0
        self._rate_t0 = time.monotonic()
        self._rate_n0 = 0
        self.rate = 0.0   # values per second, updated about once a second

    # -- used by the window ---------------------------------------------
    def start(self, sink: Sink) -> None:
        self._sink = sink
        self._stop.clear()
        self._thread = threading.Thread(target=self._safe_run, name=type(self).__name__,
                                        daemon=True)
        self._thread.start()

    def stop(self, timeout: float = 2.0) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout)
        self._thread = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    # -- used by the subclasses -----------------------------------------
    def emit(self, t: float, values: Dict[str, float]) -> None:
        if not values or self._sink is None:
            return
        self.values_received += len(values)
        now = time.monotonic()
        if now - self._rate_t0 >= 1.0:
            self.rate = (self.values_received - self._rate_n0) / (now - self._rate_t0)
            self._rate_t0, self._rate_n0 = now, self.values_received
        self._sink(t, values)

    def stopping(self) -> bool:
        return self._stop.is_set()

    def run(self) -> None:  # pragma: no cover - replaced by subclasses
        raise NotImplementedError

    def _safe_run(self) -> None:
        try:
            self.run()
            if self.status not in ("finished",) and not self.status.startswith("error"):
                self.status = "stopped"
        except Exception as err:  # keep the GUI alive whatever happens
            self.status = f"error: {err}"

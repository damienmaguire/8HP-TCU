"""The Shifts view export and the screen-update speed with a long, fast
history (the "export hung" report from the bench, 17 Dec 2026).

The dashboard had been running about 9 minutes in --listen mode with the
three CAN maps (about 4,600 values a second) and shifts in several gears
and R. Each screen update was walking the whole 10-minute history for
every graph line, so the screen thread never got a rest. These tests build
that situation without hardware and check it now stays light, and that
the export writes its file on a background thread with a clear message.
"""
import csv
import json
import time
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("PySide6")

from PySide6.QtWidgets import QApplication, QFileDialog  # noqa: E402

from oi_dash.main_window import MainWindow  # noqa: E402
from oi_dash.profile import load_profile  # noqa: E402
from oi_dash.sources.base import DataSource  # noqa: E402
from oi_dash.store import SignalStore  # noqa: E402

PROFILE = load_profile("tcu_8hp")
FRAMES = []
for _f in ("maps/tcu_8hp_fast.json", "maps/tcu_8hp_shift.json", "maps/tcu_8hp_extra.json"):
    for _m in json.load(open(_f))["tx"]:
        FRAMES.append([p["param"] for p in _m["params"]])


def bench_values(sec: float) -> dict:
    """A made-up but realistic bench run: a shift every 20 s through
    1st, 2nd, 3rd, 4th and then R (gear 9), with negative torque."""
    seq = [1, 2, 3, 4, 9]
    cyc, phase = int(sec // 20) % 5, sec % 20
    gear = target = seq[cyc]
    shifting = phase < 0.5 and cyc not in (0, 4)
    if shifting:
        gear = seq[cyc - 1]
    return dict(nIn=800.0 + 40 * (phase % 1), nOut=300.0, gear=float(gear), target=float(target),
                opmode=5.0 if shifting else 4.0, shiftMs=300.0 + int(sec // 20), shiftRes=0.0,
                mTq=-20.0, selector=1.0 if gear == 9 else 3.0)


class Quiet(DataSource):
    """A live-looking source that sends nothing (the test feeds the window)."""
    live = True
    description = "test"

    def run(self):
        self.status = "listening"
        while not self.stopping():
            time.sleep(0.05)


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def fill(win, minutes: float, t_end: float) -> None:
    """Feed the window 'minutes' of data at 100 frames a second per CAN id
    (9 ids, 47 values per round: about 4,700 values a second)."""
    n = int(minutes * 60 * 100)
    t0 = t_end - minutes * 60
    for i in range(n):
        base = bench_values(i / 100)
        t = t0 + i / 100
        for fr in FRAMES:
            win._sink(t, {name: base.get(name, 0.0) for name in fr})
        if i % 200 == 0:
            win.refresh()
    while not win.queue.empty():
        win.refresh()


# ---- the history store on its own -------------------------------------------
def test_store_series_matches_a_plain_filter():
    st = SignalStore(["a"], history_s=10.0)
    ts = np.arange(0, 30, 0.01)
    for t in ts:
        st.add(float(t), {"a": float(t) * 2})
    t, v = st.series("a", 25.0)
    assert t[0] >= 25.0 - 1e-9 and t[-1] == pytest.approx(29.99)
    assert len(t) == pytest.approx(500, abs=1) and np.allclose(v, t * 2)
    # older than 10 s is forgotten
    t_all, _ = st.series("a", -1)
    assert t_all[0] >= 29.99 - 10.0 - 1e-9
    assert st.series("missing", 0)[0].size == 0


def test_store_time_going_back_starts_again():
    st = SignalStore(["a"])
    for k in range(100):
        st.add(1000.0 + k * 0.01, {"a": 1.0})
    st.add(1000.5, {"a": 2.0})            # a small wobble: kept in order
    t, _ = st.series("a", 0)
    assert np.all(np.diff(t) >= 0)
    st.add(10.0, {"a": 3.0})              # a big jump back (new replay loop)
    t, v = st.series("a", 0)
    assert list(t) == [10.0] and list(v) == [3.0]


def test_store_window_is_fast_with_10_minutes_of_history():
    st = SignalStore(["nIn"])
    t0 = 1.7e9
    for i in range(60_000):               # 10 minutes at 100 Hz
        st.add(t0 + i / 100, {"nIn": 800.0})
    now = t0 + 600
    a = time.perf_counter()
    for _ in range(100):
        st.series("nIn", now - 30)
    per_call = (time.perf_counter() - a) / 100
    assert per_call < 0.002, per_call    # was about 10 ms per line before the fix


# ---- the whole window with a long, fast history ------------------------------
def test_screen_update_stays_light_after_10_minutes(app):
    win = MainWindow(PROFILE, Quiet(), log_dir=Path("/nonexistent-oi-dash-test"))
    win.resize(1500, 920)
    win.show()
    fill(win, 10.0, time.time())
    assert win.store.points() > 2_500_000          # about 10 minutes at 4,700 values/s
    assert len(win.analyzer.records) >= 10          # shifts measured, R ones skipped
    times = []
    for _ in range(15):
        a = time.perf_counter()
        win.refresh()
        app.processEvents()
        times.append(time.perf_counter() - a)
    median = sorted(times)[len(times) // 2]
    assert median < 0.06, median                    # about 0.1 s before the fix (budget 0.04 s)
    win.set_view("shifts")
    a = time.perf_counter()
    win.refresh()
    assert time.perf_counter() - a < 0.03            # hidden graphs are not redrawn
    win.close()


def test_backlog_is_taken_in_bit_by_bit(app):
    win = MainWindow(PROFILE, Quiet())
    t0 = time.time() - 60
    for i in range(6000):                            # 60 s of frames waiting at once
        base = bench_values(i / 100)
        for fr in FRAMES:
            win._sink(t0 + i / 100, {n: base.get(n, 0.0) for n in fr})
    a = time.perf_counter()
    win.refresh()
    assert time.perf_counter() - a < 0.25            # one update never takes long ...
    assert not win.queue.empty()
    for _ in range(400):                             # ... and the rest follows
        if win.queue.empty():
            break
        win.refresh()
    assert win.queue.empty()
    win.close()


# ---- the export ---------------------------------------------------------------
def _pump(app, cond, timeout=5.0):
    end = time.time() + timeout
    while not cond() and time.time() < end:
        app.processEvents()
        time.sleep(0.01)


def test_export_button_saves_into_new_log_folder_without_a_dialog(app, tmp_path, monkeypatch):
    def no_dialog(*a, **k):
        raise AssertionError("Export CSV must not open a file dialog")
    monkeypatch.setattr(QFileDialog, "getSaveFileName", staticmethod(no_dialog))
    logs = tmp_path / "oi-dash-logs"                 # doesn't exist: nothing recorded yet
    win = MainWindow(PROFILE, Quiet(), log_dir=logs, start_view="shifts")
    win.show()
    fill(win, 3.0, time.time())
    n = len(win.analyzer.records)
    assert n >= 3
    view = win.shifts_view
    a = time.perf_counter()
    view.export_btn.click()
    assert time.perf_counter() - a < 0.2             # the click returns straight away
    assert not view.export_btn.isEnabled()           # one export at a time
    _pump(app, lambda: view.export_btn.isEnabled())
    assert view.export_message.startswith(f"Saved {n} shift(s) to {logs}")
    files = list(logs.glob("shifts_*.csv"))
    assert len(files) == 1 and not list(logs.glob("*.part"))
    rows = list(csv.DictReader(open(files[0])))
    assert len(rows) == n
    assert all(1 <= int(r["from_gear"]) <= 8 and 1 <= int(r["to_gear"]) <= 8 for r in rows)
    # the message stays up even though the info line is refreshed every second
    view.set_info("Waiting ...")
    assert "Saved" in view.info.text()
    win.close()


def test_save_as_opens_in_the_log_folder(app, tmp_path, monkeypatch):
    logs = tmp_path / "logs"
    seen = {}

    def fake_dialog(parent, title, default, filt):
        seen["default"] = default
        seen["exists"] = logs.is_dir()             # made before the dialog opens
        return str(tmp_path / "picked.csv"), filt
    monkeypatch.setattr(QFileDialog, "getSaveFileName", staticmethod(fake_dialog))
    win = MainWindow(PROFILE, Quiet(), log_dir=logs, start_view="shifts")
    fill(win, 1.0, time.time())
    win.shifts_view.save_as_btn.click()
    _pump(app, lambda: win.shifts_view.export_btn.isEnabled() and win.shifts_view.export_message)
    assert seen["exists"] and seen["default"].startswith(str(logs))
    assert (tmp_path / "picked.csv").exists()
    assert "Saved" in win.shifts_view.export_message
    win.close()


def test_export_failure_is_shown_not_raised(app, tmp_path):
    blocker = tmp_path / "afile"
    blocker.write_text("x")                          # a file where a folder should be
    win = MainWindow(PROFILE, Quiet(), log_dir=tmp_path, start_view="shifts")
    fill(win, 1.0, time.time())
    assert win.shifts_view.start_export(blocker / "sub" / "out.csv")
    _pump(app, lambda: bool(win.shifts_view.export_message))
    assert win.shifts_view.export_message.startswith("Export failed")
    assert win.shifts_view.export_btn.isEnabled()
    win.close()


def test_big_export_runs_in_the_background(app, tmp_path):
    win = MainWindow(PROFILE, Quiet(), log_dir=tmp_path, start_view="shifts")
    fill(win, 1.0, time.time())
    recs = win.analyzer.records
    win.analyzer.records = recs * (3000 // max(len(recs), 1) + 1)   # thousands of shifts
    a = time.perf_counter()
    win.shifts_view.export_now()
    started = time.perf_counter() - a
    win.close()                                      # waits for the file to finish
    assert started < 1.0
    files = list(tmp_path.glob("shifts_*.csv"))
    assert len(files) == 1 and len(files[0].read_text().splitlines()) > 3000

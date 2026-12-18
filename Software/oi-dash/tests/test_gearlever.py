"""Tests for the virtual gear lever (oi_dash/gearlever.py and the panel).

Nothing here touches real hardware: the "TCU" is either a pretend SDO
client in memory or the pretend device in fake_oi_node.py on a python-can
*virtual* bus that only exists inside this test run.
"""
import struct
import threading
import time

import can
import pytest

from fake_oi_node import FakeOiNode
from oi_dash import gearlever as gl
from oi_dash.gearlever import (CanLink, GearLever, LeverConfig, code_for, expected_tcu_gear,
                               minimal_database, stepped)
from oi_dash.profile import load_profile

PROFILE = load_profile("tcu_8hp")
CFG = LeverConfig.from_dict(PROFILE.layout["gear_lever"])
MG, SHIFTMODE, CMDSRC = 171, 127, 3       # ids from the TCU's param_prj.h


# ---- the simple rules -------------------------------------------------------
def test_codes_match_the_tcu():
    assert [code_for(x) for x in ("P", "r", "N", "1", "4th", "8")] == [1, 2, 3, 4, 7, 11]
    for bad in ("0", "9", "D", "", "up"):
        with pytest.raises(ValueError):
            code_for(bad)
    assert gl.ALLOWED == tuple(range(1, 12))          # never 0 (Selector)


def test_step_stays_in_1st_to_8th():
    assert stepped(4, +1) == 5 and stepped(6, -1) == 5
    assert stepped(11, +1) == 11 and stepped(4, -1) == 4      # stops at the ends
    assert stepped(3, +1) is None and stepped(1, -1) is None and stepped(None, 1) is None


def test_expected_gear():
    assert [expected_tcu_gear(c) for c in (1, 2, 3, 4, 11)] == [0, 9, 0, 1, 8]


def test_profile_ids_match_param_prj():
    assert CFG.param_id == MG
    assert CFG.checks["ShiftMode"]["id"] == SHIFTMODE and CFG.checks["CmdSource"]["id"] == CMDSRC
    with pytest.raises(ValueError):
        LeverConfig.from_dict({"param": {"name": "ShiftMode"}})


# ---- a pretend SDO client in memory ----------------------------------------
class FakeSdo:
    """Behaves like canopen's SdoClient for what ParamWriter and the lever use."""

    def __init__(self, db, values, take=True):
        self.db, self.values, self.take = db, values, take
        self.writes = []          # (name, value)

    def upload(self, index, sub):
        pid = ((index & ~0x2100) << 8) | sub
        return struct.pack("<i", int(self.values[pid] * 32))

    def __getitem__(self, name):
        sdo, var = self, self.db.names[name]

        class Item:
            @property
            def raw(self):
                return int(sdo.values[var.id] * 32)

            @raw.setter
            def raw(self, fixed):
                sdo.writes.append((name, fixed / 32))
                if sdo.take:
                    sdo.values[var.id] = fixed / 32
        return Item()


class FakeLink:
    def __init__(self, values, take=True):
        self.cfg = CFG
        self.lock = threading.Lock()
        self.db = minimal_database(CFG)
        self.node = type("Node", (), {})()
        self.node.sdo = FakeSdo(self.db, values, take)
        self.closed = False

    def connect(self):
        return self.node

    def close(self):
        self.closed = True

    def describe(self):
        return "fake"


def bench_values(**kw):
    v = {MG: 3.0, SHIFTMODE: 1.0, CMDSRC: 1.0}
    v.update({{"mg": MG, "shiftmode": SHIFTMODE, "cmdsrc": CMDSRC}[k]: float(x) for k, x in kw.items()})
    return v


def test_select_writes_only_manualgear_and_reads_back():
    link = FakeLink(bench_values())
    lever = GearLever(link)
    res = lever.select(code_for("3"))
    assert res.ok and res.readback == 6 and res.warnings == []
    assert link.node.sdo.writes == [("ManualGear", 6.0)]
    assert "3rd" in res.message


def test_not_taken_is_reported():
    link = FakeLink(bench_values(), take=False)
    res = GearLever(link).select(code_for("R"))
    assert not res.ok and res.readback == 3 and res.message.startswith("NOT TAKEN")


def test_refuses_bad_values_without_writing():
    link = FakeLink(bench_values())
    lever = GearLever(link)
    for bad in (0, 12, -1):
        assert not lever.select(bad).ok
    assert link.node.sdo.writes == []


def test_step_reads_fresh_and_stops_at_ends():
    link = FakeLink(bench_values(mg=10))          # 7th
    lever = GearLever(link)
    assert lever.step(+1).readback == 11
    res = lever.step(+1)                          # already 8th: nothing sent
    assert res.ok and "already" in res.message
    assert link.node.sdo.writes == [("ManualGear", 11.0)]
    link.node.sdo.values[MG] = 3.0                # someone picked N on the web page
    res = lever.step(-1)
    assert not res.ok and "pick a gear first" in res.message
    assert len(link.node.sdo.writes) == 1


def test_warns_when_tcu_not_in_manual():
    link = FakeLink(bench_values(shiftmode=0, cmdsrc=0))
    res = GearLever(link).select(code_for("N"))
    assert res.ok and len(res.warnings) == 2 and "ShiftMode" in res.warnings[0]
    assert link.node.sdo.writes == [("ManualGear", 3.0)]    # the checks are only read


def test_busy_lock_is_reported():
    link = FakeLink(bench_values())
    GearLever.LOCK_WAIT_S, old = 0.1, GearLever.LOCK_WAIT_S
    try:
        link.lock.acquire()
        res = GearLever(link).select(4)
        assert not res.ok and "busy" in res.message
    finally:
        link.lock.release()
        GearLever.LOCK_WAIT_S = old
    assert link.node.sdo.writes == []


def test_cli_needs_confirm_for_p_and_r(capsys):
    link = FakeLink(bench_values())
    assert gl.main(["R"], lever=GearLever(link)) == 2
    assert gl.main(["P"], lever=GearLever(link)) == 2
    assert link.node.sdo.writes == []
    assert gl.main(["R", "--confirm"], lever=GearLever(link)) == 0
    assert gl.main(["N"], lever=GearLever(link)) == 0
    assert gl.main([], lever=GearLever(link)) == 0             # read only
    assert "ManualGear is N" in capsys.readouterr().out
    assert link.node.sdo.writes == [("ManualGear", 2.0), ("ManualGear", 3.0)]
    assert link.closed


def test_no_save_in_lever_code():
    import pathlib
    for f in ("oi_dash/gearlever.py", "oi_dash/widgets/lever.py"):
        text = pathlib.Path(f).read_text()
        for banned in (".save(", "save()", ".download(", "bus.send(", "send_message", ".start(oi",
                       "node.stop(", ".reset(", "load_defaults", "can_map"):
            assert banned not in text, f"{banned} in {f}"


# ---- over a virtual CAN bus with the pretend device ------------------------
def _device(channel, **kw):
    values = {s.id: 0.0 for s in PROFILE.signals.values()}
    values.update(bench_values())
    node = FakeOiNode(channel, 22, values, writable={MG}, **kw)
    node.start()
    return node


def test_own_connection_on_virtual_bus():
    """The listen-mode path: the lever opens its own SDO connection."""
    channel = f"gl{time.time_ns()}"
    dev = _device(channel)
    lever = GearLever(CanLink(22, CFG, interface="virtual", channel=channel,
                              use_device_db=False, timeout=0.5))
    try:
        assert lever.read().readback == 3
        res = lever.select(code_for("2"))
        assert res.ok and res.readback == 5, res.message
        assert lever.step(-1).readback == 4
        assert lever.step(-1).message.startswith("already")
    finally:
        lever.close()
        dev.stop()
    assert dev.written == [(MG, 5.0), (MG, 4.0)]               # only ManualGear, ever


def test_own_connection_reports_quiet_refusal():
    channel = f"gq{time.time_ns()}"
    dev = _device(channel, ignore_writes=True)
    lever = GearLever(CanLink(22, CFG, interface="virtual", channel=channel,
                              use_device_db=False, timeout=0.5))
    try:
        res = lever.select(code_for("1"))
    finally:
        lever.close()
        dev.stop()
    assert not res.ok and "NOT TAKEN" in res.message


def test_no_reply_is_an_error_not_a_hang():
    channel = f"gn{time.time_ns()}"          # nobody on this bus
    lever = GearLever(CanLink(22, CFG, interface="virtual", channel=channel,
                              use_device_db=False, timeout=0.2))
    t0 = time.monotonic()
    try:
        res = lever.select(code_for("N"))
    finally:
        lever.close()
    assert not res.ok and res.message.startswith("failed")
    assert time.monotonic() - t0 < 3


def test_shared_with_sdo_poller_on_virtual_bus():
    """The --sdo path: the lever borrows the poller's connection and they
    take turns; polling carries on and only ManualGear is written."""
    from oi_dash.sources.sdo import SdoPollSource
    channel = f"gs{time.time_ns()}"
    dev = _device(channel)
    profile = load_profile("tcu_8hp")
    src = SdoPollSource(profile, use_device_db=False, interface="virtual", channel=channel,
                        timeout=0.2)
    got = {}
    src.start(lambda t, v: got.update(v))
    lever = GearLever(CanLink(22, CFG, source=src, timeout=0.3))
    try:
        deadline = time.time() + 2
        while src.network is None and time.time() < deadline:
            time.sleep(0.05)
        results = [lever.select(c) for c in (4, 5, 6, 7, 3)]
        reads_before = dev.reads_seen
        time.sleep(0.5)
    finally:
        lever.close()
        src.stop()
        dev.stop()
    assert all(r.ok for r in results), [r.message for r in results]
    assert dev.reads_seen > reads_before           # the poller kept going
    assert [pid for pid, _ in dev.written] == [MG] * 5
    assert [v for _, v in dev.written] == [4.0, 5.0, 6.0, 7.0, 3.0]


# ---- the panel in the real window, off-screen ------------------------------
class FakeLiveSource:
    """Stands in for a live TCU source: sends 'gear' following ManualGear."""

    def __new__(cls, values):
        from oi_dash.sources.base import DataSource

        class _Src(DataSource):
            live = True
            description = "fake live TCU"

            def run(self):
                self.status = "polling"
                while not self.stopping():
                    mg = int(values[MG])
                    gear = expected_tcu_gear(mg) if mg else 0
                    self.emit(time.time(), {"gear": float(gear), "target": float(gear),
                                            "selector": 0.0 if mg == 1 else 2.0,
                                            "shiftMs": 880.0, "shiftRes": 0.0})
                    time.sleep(0.02)
        return _Src()


def _pump(app, seconds):
    end = time.time() + seconds
    while time.time() < end:
        app.processEvents()
        time.sleep(0.01)


@pytest.fixture(scope="module")
def app():
    pytest.importorskip("PySide6")
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def test_panel_clicks_confirm_and_readback(app, tmp_path):
    from oi_dash.main_window import MainWindow
    values = bench_values()
    link = FakeLink(values)
    profile = load_profile("tcu_8hp")
    win = MainWindow(profile, FakeLiveSource(values), lever=GearLever(link))
    win.show()
    panel = win.lever_panel
    _pump(app, 0.6)
    assert panel.enabled_now and panel.selected == 3             # read once at start
    from PySide6.QtWidgets import QLabel
    badge = win.findChild(QLabel, "writeBadge")
    assert badge is not None and "ManualGear ONLY" in badge.text()
    panel.buttons[code_for("3")].click()
    _pump(app, 0.4)
    assert link.node.sdo.writes == [("ManualGear", 6.0)]
    assert panel.selected == 6 and "read back OK" in panel.last_message
    assert "\u2713" in panel.tcu_label.text() and "880 ms" in panel.shift_label.text()
    # up / down step from the selection
    panel.up_btn.click()
    _pump(app, 0.4)
    assert panel.selected == 7
    # R: first click only arms it
    panel.buttons[code_for("R")].click()
    _pump(app, 0.3)
    assert panel.armed == 2 and len(link.node.sdo.writes) == 2
    assert panel.buttons[2].text() == "R?"
    panel.buttons[code_for("R")].click()                       # confirm
    _pump(app, 0.4)
    assert link.node.sdo.writes[-1] == ("ManualGear", 2.0) and panel.selected == 2
    # P armed but not confirmed in time: nothing sent
    panel.buttons[code_for("P")].click()
    _pump(app, 3.4)
    assert panel.armed is None and "nothing sent" in panel.last_message
    assert len(link.node.sdo.writes) == 3
    win.grab().save(str(tmp_path / "lever.png"))
    win.close()
    assert link.closed


def test_panel_shows_not_taken(app):
    from oi_dash.main_window import MainWindow
    values = bench_values()
    link = FakeLink(values, take=False)
    win = MainWindow(load_profile("tcu_8hp"), FakeLiveSource(values), lever=GearLever(link))
    win.show()
    _pump(app, 0.5)
    win.lever_panel.buttons[code_for("5")].click()
    _pump(app, 0.4)
    assert win.lever_panel.last_message.startswith("NOT TAKEN")
    win.close()


def test_panel_off_in_demo(app):
    from oi_dash.app import build_parser, make_lever
    from oi_dash.main_window import MainWindow
    from oi_dash.sources.demo import DemoSource
    profile = load_profile("tcu_8hp")
    src = DemoSource(profile, speedup=4.0)
    lever, why = make_lever(build_parser().parse_args(["--demo"]), profile, src)
    assert lever is None and "Demo" in why
    win = MainWindow(profile, src, lever=lever, lever_off_reason=why)
    win.show()
    _pump(app, 0.5)
    panel = win.lever_panel
    assert not panel.enabled_now and not any(b.isEnabled() for b in panel.buttons.values())
    assert "Demo" in panel.last_message
    win.close()
    # --no-lever: no panel at all, and the read-only badge is back
    win2 = MainWindow(profile, DemoSource(profile), show_lever=False)
    from PySide6.QtWidgets import QLabel
    assert win2.lever_panel is None and win2.findChild(QLabel, "readonly") is not None
    win2.close()


def test_panel_off_when_tcu_goes_quiet(app):
    from oi_dash.main_window import MainWindow
    values = bench_values()
    link = FakeLink(values)
    src = FakeLiveSource(values)
    win = MainWindow(load_profile("tcu_8hp"), src, lever=GearLever(link))
    win.show()
    _pump(app, 0.4)
    assert win.lever_panel.enabled_now
    src.stop()                                  # data stops arriving
    _pump(app, 2.5)
    assert not win.lever_panel.enabled_now
    win.lever_panel.buttons[code_for("4")].click()
    _pump(app, 0.2)
    assert link.node.sdo.writes == []
    win.close()



# ---- the real start-up code (app.py) with the pretend device ---------------
@pytest.mark.parametrize("mode", ["sdo", "listen"])
def test_app_lever_on_virtual_bus(app, mode):
    """Builds the source and lever exactly as 'oi-dash --sdo' / '--listen'
    do, on a virtual bus, and clicks 4 in the window."""
    from oi_dash.app import build_parser, make_lever, make_source
    from oi_dash.main_window import MainWindow
    channel = f"ga{mode}{time.time_ns()}"
    dev = _device(channel)
    dev.values[2003] = 0.0                            # gear N
    src_args = ["--sdo"] if mode == "sdo" else ["--listen", "maps/tcu_8hp_fast.json"]
    args = build_parser().parse_args(src_args + ["--interface", "virtual", "--channel", channel,
                                                 "--no-device-db", "-t", "0.3"])
    profile = load_profile("tcu_8hp")
    src = make_source(args, profile)
    lever, why = make_lever(args, profile, src)
    assert lever is not None and why == ""
    assert lever.link.shared == (mode == "sdo")
    win = MainWindow(profile, src, lever=lever)
    win.show()
    try:
        end = time.time() + 6
        while not win.lever_panel.enabled_now or win.lever_panel.selected is None:
            if mode == "listen":                      # no broadcaster here: feed the gear by hand
                win._sink(time.time(), {"gear": 0.0})
            _pump(app, 0.1)
            assert time.time() < end, win.lever_panel.last_message
        win.lever_panel.buttons[code_for("4")].click()
        end = time.time() + 4
        while win.lever_panel.busy or win.lever_panel.selected != 7:
            if mode == "listen":
                win._sink(time.time(), {"gear": 0.0})
            _pump(app, 0.1)
            assert time.time() < end, win.lever_panel.last_message
        assert "read back OK" in win.lever_panel.last_message
    finally:
        win.close()
        dev.stop()
    assert dev.written == [(MG, 7.0)]



def test_own_connection_only_receives_sdo_replies(monkeypatch):
    """The lever's own connection asks python-can (the kernel, on socketcan)
    to pass only 0x596, the TCU's SDO replies, and still works with it."""
    import canopen
    seen = {}
    real_connect = canopen.Network.connect

    def spy(self, *a, **kw):
        seen.update(kw)
        return real_connect(self, *a, **kw)
    monkeypatch.setattr(canopen.Network, "connect", spy)
    channel = f"gf{time.time_ns()}"
    dev = _device(channel)
    link = CanLink(22, CFG, interface="virtual", channel=channel, use_device_db=False, timeout=0.5)
    lever = GearLever(link)
    noise = can.Bus(interface="virtual", channel=channel)
    try:
        assert lever.read().readback == 3
        assert seen["can_filters"] == [{"can_id": 0x596, "can_mask": 0x7FF, "extended": False}]
        got = []
        link._network.subscribe(0x3E0, lambda *a: got.append(a))   # a frame the dash listens to
        for _ in range(20):
            noise.send(can.Message(arbitration_id=0x3E0, data=bytes(8), is_extended_id=False))
        time.sleep(0.3)
        assert got == []                                   # filtered out before Python
        assert lever.select(code_for("N")).ok              # SDO still works
    finally:
        noise.shutdown()
        lever.close()
        dev.stop()

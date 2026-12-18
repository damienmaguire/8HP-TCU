"""The torque gauge on the TCU dashboard: needle mTq, amber triangle tqDelta."""
import json
import time

import pytest

pytest.importorskip("PySide6")

from PySide6.QtGui import QColor  # noqa: E402
from PySide6.QtWidgets import QApplication  # noqa: E402

from oi_dash.main_window import MainWindow  # noqa: E402
from oi_dash.profile import load_profile, profile_from_dict  # noqa: E402
from oi_dash.sources.base import DataSource  # noqa: E402
from oi_dash.sources.canmap import OiMapDecoder  # noqa: E402
from oi_dash.widgets import theme  # noqa: E402
from oi_dash.widgets.gauge import DialGauge  # noqa: E402
from test_sources import oi_encode  # noqa: E402

PROFILE = load_profile("tcu_8hp")


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


def _torque_cfg():
    return next(g for g in PROFILE.layout["gauges"] if g["signal"] == "mTq")


def test_profile_has_the_torque_gauge():
    g = _torque_cfg()
    assert (g["min"], g["max"], g["marker"], g["label"]) == (-100, 300, "tqDelta", "TORQUE")
    assert [249, 300, "danger"] in g["zones"]
    assert PROFILE.signals["mTq"].id == 2016 and PROFILE.signals["tqDelta"].id == 2017
    # both can be negative, so both stay signed in listen mode
    assert "mTq" not in PROFILE.unsigned_names and "tqDelta" not in PROFILE.unsigned_names
    assert len(PROFILE.layout["gauges"]) == 6


def test_marker_name_is_checked():
    doc = {"signals": {"a": {"id": 1}},
           "layout": {"gauges": [{"signal": "a", "marker": "nope"}]}}
    with pytest.raises(ValueError, match="nope"):
        profile_from_dict(doc)


def test_torque_comes_from_the_shift_map_only():
    fast = json.load(open("maps/tcu_8hp_fast.json"))
    shift = json.load(open("maps/tcu_8hp_shift.json"))
    names_fast = {p["param"] for m in fast["tx"] for p in m["params"]}
    assert "mTq" not in names_fast and "tqDelta" not in names_fast
    msg = next(m for m in shift["tx"] if m["can_id"] == 0x3E7)
    vals = {p["param"]: 0 for p in msg["params"]}
    vals.update(mTq=-85, tqDelta=240)
    out = OiMapDecoder(shift, unsigned=PROFILE.unsigned_names).decode(0x3E7, oi_encode(msg["params"], vals))
    assert out["mTq"] == -85 and out["tqDelta"] == 240


def test_dial_negative_range_and_marker(app):
    d = DialGauge("TORQUE", "Nm", -100, 300, [(249, 300, "danger")], major=8, marker_label="REQ")
    assert d.origin == 0.0                              # arc starts at zero
    assert DialGauge("X", "", 0, 10).origin == 0.0 and DialGauge("X", "", 8, 16).origin == 8.0
    assert d._zone_colour(260).name() == QColor(theme.DANGER).name()
    assert d._zone_colour(-50).name() == QColor(theme.ACCENT).name()
    d.resize(160, 170)
    for value, marker in ((-60, 120), (280, -100), (None, None), (25, 25)):
        d.set_value(value)
        d.set_marker(marker)
        assert d.grab().width() == 160                   # draws without trouble
    assert d._frac(-150) == 0.0 and d._frac(400) == 1.0  # off-scale stays on the dial


class Quiet(DataSource):
    live = True
    description = "test"

    def run(self):
        self.status = "listening"
        while not self.stopping():
            time.sleep(0.05)


def test_window_shows_torque_and_request(app):
    win = MainWindow(PROFILE, Quiet())
    win.resize(1500, 920)
    win.show()
    now = time.time()
    win._sink(now, {"mTq": -40.0, "tqDelta": 120.0, "nIn": 800.0})
    win.refresh()
    dial = next(d for s, d in win.gauges if s.name == "mTq")
    assert dial.value == -40.0 and dial.marker == 120.0 and not dial.marker_stale
    # a request that stopped updating turns grey, like a stale needle
    win.store.latest_t["tqDelta"] = now - 10
    win._sink(time.time(), {"mTq": 30.0})
    win.refresh()
    assert dial.value == 30.0 and dial.marker_stale
    # the other dials have no marker
    assert all(d.marker_signal is None for s, d in win.gauges if s.name != "mTq")
    # six dials still fit: the row of six needs no more room than the five
    # dials did before (5 x (150 + 20 card edge) + 4 x 8 spacing = 882 px)
    cards = [d.parentWidget() for _s, d in win.gauges]
    assert sum(c.minimumSizeHint().width() for c in cards) + 5 * 8 <= 882
    win.close()

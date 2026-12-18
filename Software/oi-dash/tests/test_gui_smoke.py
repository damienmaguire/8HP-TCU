"""Opens the real window off-screen with the demo source for a couple of
seconds, then with each profile, to catch crashes in the drawing code."""
import time

import pytest

pytest.importorskip("PySide6")

from PySide6.QtWidgets import QApplication  # noqa: E402

from oi_dash.main_window import MainWindow  # noqa: E402
from oi_dash.profile import list_profiles, load_profile  # noqa: E402
from oi_dash.sources.demo import DemoSource  # noqa: E402


@pytest.fixture(scope="module")
def app():
    return QApplication.instance() or QApplication([])


@pytest.mark.parametrize("name", list_profiles())
def test_window_runs(app, name, tmp_path):
    profile = load_profile(name)
    src = DemoSource(profile, speedup=8.0)
    win = MainWindow(profile, src, record_path=tmp_path / "rec.csv")
    win.show()
    end = time.time() + 2.5
    while time.time() < end:
        app.processEvents()
        time.sleep(0.01)
    img = win.grab()
    assert img.width() > 100
    assert src.values_received > 100
    assert win.recorder is not None and win.recorder.rows > 10
    win.close()
    assert not src.running


def test_shifts_view_shows_demo_shifts_and_exports(app, tmp_path):
    """The Shifts page fills up in the demo, a click draws the plots, and the
    per-shift CSV is written when the window closes."""
    profile = load_profile("tcu_8hp")
    src = DemoSource(profile, period_s=0.002, speedup=8.0)
    out = tmp_path / "shifts.csv"
    win = MainWindow(profile, src, record_path=tmp_path / "rec.csv", record_hz=50.0,
                     export_shifts=out, start_view="shifts")
    win.resize(1500, 900)
    win.show()
    end = time.time() + 4.0
    while time.time() < end:
        app.processEvents()
        time.sleep(0.01)
    view = win.shifts_view
    assert view is not None and view.isVisible()
    rows = view.table.rowCount()
    assert rows >= 1
    view.table.selectRow(0)
    app.processEvents()
    assert "Flag" in view.detail.text() or "flag" in view.detail.text()
    assert view.grab().width() > 500
    # 50 rows per second were asked for; at 8x demo speed that is about 8 s of data per second
    assert win.recorder.rows > 100
    win.close()
    assert out.exists() and len(out.read_text().splitlines()) >= 2

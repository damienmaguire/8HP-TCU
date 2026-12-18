"""Tests for the per-shift analysis (oi_dash/shifts.py) and the things around it.

Most tests build a perfect, made-up shift on a computer (a "synthetic trace")
whose timings are known exactly, then check that the analysis finds them.
"""
import csv
import json
import math
import re
from pathlib import Path

import numpy as np
import pytest

from oi_dash.profile import load_profile
from oi_dash.recorder import CsvRecorder
from oi_dash.shifts import (CLUTCHES_IN_GEAR, GEAR_RATIO, F11_REFERENCE, NA_SIGNAL, ShiftAnalyzer,
                            ShiftSettings, ShiftSignals, analyze_recording, analyze_shift,
                            csv_columns, single_swap, write_shift_csv)
from oi_dash.sources.canmap import CombinedDecoder, OiMapDecoder
from oi_dash.sources.demo import DemoSource
from test_sources import oi_encode

GEARS_CPP = Path("/workspace/tcu8hp/8HP-TCU/Software/firmware/src/gears.cpp")
SIG = ShiftSignals()          # the default roles are the TCU's own names


# ---------------------------------------------------------------------------
# A perfect made-up shift
# ---------------------------------------------------------------------------
def synthetic(frm=2, to=3, rate=100.0, t_flag=1.0, fill=0.40, torque_phase=0.30, ramp=0.40,
              close_after=0.12, flare=0.0, dip=0.0, cut=0.0, cut_lead=0.03, cut_len=0.5,
              coast=False, n_out=1000.0, with_zkzu=True, with_pressure=True, atf=55.0):
    """Return (samples, t_close). samples = list of (t, {name: value}) at 'rate' Hz.

    Timeline after the flag: fill ends at 'fill', the ratio starts to move
    'torque_phase' later and glides (linear) to the new ratio in 'ramp'
    seconds, then the clutch closes 'close_after' after that.
    """
    t_ratio = t_flag + fill + torque_phase
    t_sync = t_ratio + ramp
    t_close = t_sync + close_after
    r_old, r_new = GEAR_RATIO[frm], GEAR_RATIO[to]
    off, on = single_swap(frm, to)
    out = []
    n = int((t_close + 1.0) * rate)
    for i in range(n):
        t = i / rate
        x = min(1.0, max(0.0, (t - t_ratio) / ramp))
        ratio = r_old + (r_new - r_old) * x
        nin = ratio * n_out
        if flare and t_ratio - 0.12 <= t < t_ratio:          # input speed runs up before the swap
            nin += flare * math.sin(math.pi * (t - t_ratio + 0.12) / 0.12)
        nout = n_out
        if dip and t_flag + fill <= t < t_ratio:
            nout -= dip * math.sin(math.pi * (t - t_flag - fill) / torque_phase)
        shifting = t_flag <= t < t_close
        v = {"nIn": nin, "nOut": nout, "gear": to if t >= t_close else frm, "target": to if shifting else (to if t >= t_close else frm),
             "opmode": 5 if shifting else 4, "atfTemp": atf + 0.5 * (t - t_flag), "mTq": 100.0}
        if with_zkzu:
            v["zkzu"] = 0 if not shifting else (4 if t < t_flag + fill else 9)
        if with_pressure:
            v["p" + on] = 0 if not shifting else (3000 + 8000 * x)
            v["p" + off] = 10000 if not shifting else 10000 * (1 - x)
            v["i" + on], v["im" + on] = 400 + 0.1 * v["p" + on], 400 + 0.1 * v["p" + on]
            v["i" + off], v["im" + off] = 400 + 0.1 * v["p" + off], 400 + 0.1 * v["p" + off]
        if cut:
            t0 = t_ratio - cut_lead
            v["tqDelta"] = -cut if t0 <= t < t0 + cut_len else 0
            v["mTq"] = 100.0 + v["tqDelta"]
        v["coast"] = 1 if (coast and shifting) else 0
        v["tqClass"] = 700
        out.append((t, v))
    return out, t_close


def run(samples, **kw):
    an = ShiftAnalyzer(SIG, **kw)
    for t, v in samples:
        an.feed(t, v)
    an.flush()
    return an


# ---------------------------------------------------------------------------
# Gearbox facts
# ---------------------------------------------------------------------------
def test_single_swap_pairs():
    assert single_swap(1, 2) == ("C", "E")      # ABC -> ABE
    assert single_swap(2, 3) == ("A", "C")      # ABE -> BCE
    assert single_swap(7, 8) == ("C", "E")      # ACD -> ADE
    assert single_swap(6, 5) == ("E", "B")      # CDE -> BCD
    assert single_swap(1, 4) is None            # two elements change
    assert single_swap(3, 3) is None and single_swap(0, 1) is None


@pytest.mark.skipif(not GEARS_CPP.exists(), reason="TCU source not on this machine")
def test_gear_table_matches_firmware():
    src = GEARS_CPP.read_text()
    ratios = [int(x) for x in re.search(r"gearRatio\[GEAR_COUNT\] = \{([^}]*)\}", src).group(1).replace("\n", " ").split(",") if x.strip()]
    for g in range(1, 9):
        assert GEAR_RATIO[g] == pytest.approx(ratios[g] / 1000.0)
    block = re.search(r"gearMask\[GEAR_COUNT\] = \{(.*?)\n\};", src, re.S).group(1)
    masks = re.findall(r"^\s*((?:CLUTCH_BIT\(CL_\w\)(?:\s*\|\s*)?)+),", block, re.M)
    for g in range(1, 9):
        letters = "".join(sorted(re.findall(r"CL_(\w)", masks[g - 1])))
        assert letters == "".join(sorted(CLUTCHES_IN_GEAR[g]))


# ---------------------------------------------------------------------------
# Measuring one shift
# ---------------------------------------------------------------------------
def test_phase_times_of_a_clean_upshift():
    samples, t_close = synthetic()
    an = run(samples)
    assert len(an.records) == 1
    r = an.records[0]
    assert (r.from_gear, r.to_gear) == (2, 3)
    assert (r.off_clutch, r.on_clutch) == ("A", "C")
    m = r.metrics
    assert m["fill_s"] == pytest.approx(0.40, abs=0.02)
    # ratio "leaves" the old gear at 3 % of 2->3 step (about 0.03*3.143/1.037 = 9 % of the ramp)
    assert m["flag_to_ratio_s"] == pytest.approx(0.70 + 0.4 * 0.091, abs=0.03)
    assert m["torque_phase_s"] == pytest.approx(m["flag_to_ratio_s"] - m["fill_s"], abs=0.001)
    assert m["slip_s"] == pytest.approx(0.8 * 0.40, abs=0.02)        # 10 to 90 % of a linear ramp
    assert m["total_s"] == pytest.approx(0.40 + 0.30 + 0.40 + 0.12, abs=0.02)
    assert m["flag_to_sync_s"] == pytest.approx(0.40 + 0.30 + 0.40 * 0.985, abs=0.03)
    assert r.markers["close"] == pytest.approx(t_close - 1.0, abs=0.02)
    assert not r.coarse and m["rate_hz"] == pytest.approx(100, abs=3)
    # reference lines for the type exist
    assert r.shift_type == "power-on up" and r.ref["flag_to_ratio_s"] == F11_REFERENCE["power-on up"]["flag_to_ratio_s"]


def test_flare_and_tieup_numbers():
    samples, _ = synthetic(flare=60.0)
    r = run(samples).records[0]
    assert r.metrics["flare_rpm"] == pytest.approx(60.0, abs=5)
    assert r.metrics["tieup_dip_rpm"] < 1
    # an output-speed dip of 20 rpm: counted as tie-up, and (like the firmware's
    # own flare number) it also lifts the input above the old sync speed by 20 x ratio
    samples, _ = synthetic(dip=20.0)
    r = run(samples).records[0]
    assert r.metrics["tieup_dip_rpm"] == pytest.approx(20.0, abs=3)
    assert r.metrics["flare_rpm"] == pytest.approx(20.0 * GEAR_RATIO[2], rel=0.1)
    quiet, _ = synthetic()
    q = run(quiet).records[0]
    assert q.metrics["flare_rpm"] < 5 and q.metrics["tieup_dip_rpm"] < 1


def test_torque_cut_numbers_and_qualifier():
    samples, _ = synthetic(cut=34.0, cut_lead=0.03, cut_len=0.5)
    r = run(samples).records[0]
    m = r.metrics
    assert r.qualifier == "reduce"
    assert m["cut_depth_nm"] == pytest.approx(34.0) and m["raise_depth_nm"] == 0
    assert m["request_nm"] == pytest.approx(-34.0)
    assert m["request_s"] == pytest.approx(0.5, abs=0.02)
    # the request starts 30 ms before the TRUE ratio start, which the 3 % test sees ~36 ms late
    assert m["request_vs_ratio_ms"] == pytest.approx(-30 - 36, abs=20)
    assert m["actual_change_nm"] == pytest.approx(-34.0)
    assert m["response_lag_ms"] is not None and m["response_lag_ms"] < 30


def test_no_request_is_zero_not_na():
    samples, _ = synthetic()
    samples = [(t, dict(v, tqDelta=0)) for t, v in samples]
    r = run(samples).records[0]
    assert r.qualifier == "none" and r.metrics["cut_depth_nm"] == 0.0


def test_clutch_pressure_and_current_numbers():
    samples, _ = synthetic()
    r = run(samples).records[0]
    assert r.metrics["p_on_peak_bar"] == pytest.approx(11.0, abs=0.3)
    assert r.metrics["p_off_at_flag_bar"] == pytest.approx(10.0, abs=0.1)
    assert r.metrics["i_on_cmd_peak_ma"] == pytest.approx(400 + 0.1 * 11000, abs=40)


def test_oil_temperature_at_the_markers():
    samples, _ = synthetic(atf=55.0)
    r = run(samples).records[0]
    assert r.metrics["atf_flag_c"] == pytest.approx(55.0, abs=0.1)
    assert r.metrics["atf_close_c"] > r.metrics["atf_sync_c"] > r.metrics["atf_ratio_c"] > r.metrics["atf_fill_c"] > r.metrics["atf_flag_c"]


def test_missing_signals_are_na_with_a_reason():
    """No clutch states, no pressures, no torque request, no oil temp."""
    samples, _ = synthetic(with_zkzu=False, with_pressure=False)
    samples = [(t, {k: x for k, x in v.items() if k not in ("atfTemp", "tqClass")}) for t, v in samples]
    an = run(samples)
    r = an.records[0]
    assert r.metrics["fill_s"] is None and r.reasons["fill_s"].startswith(NA_SIGNAL)
    assert "zkzu" in r.reasons["fill_s"]
    # the torque phase falls back to "from the flag", and says so
    assert r.metrics["torque_phase_s"] == pytest.approx(r.metrics["flag_to_ratio_s"])
    assert "flag" in r.reasons["torque_phase_s"]
    for k in ("p_on_peak_bar", "i_on_cmd_peak_ma", "atf_flag_c", "cut_depth_nm", "pedal_est_pct"):
        assert r.metrics[k] is None and r.reasons[k].startswith("n/a"), k
    assert r.text("cut_depth_nm") == "n/a"
    # the things that only need nIn / nOut still work
    assert r.metrics["slip_s"] is not None and r.metrics["flare_rpm"] is not None
    assert any("zkzu" in m for m in an.missing_signals())


def test_not_a_single_swap_has_no_clutch_pair():
    samples, _ = synthetic(frm=1, to=2)
    rec = run(samples).records[0]
    assert rec.off_clutch == "C"
    # 1 -> 4 is never commanded by the TCU, but the analysis must not crash on it
    t = np.linspace(0, 3, 301)
    traces = {"nIn": (t, np.full_like(t, 3000.0)), "nOut": (t, np.full_like(t, 1000.0))}
    r = analyze_shift(1, 1, 4, 1.0, 2.0, traces, SIG)
    assert r.off_clutch is None
    assert r.reasons["p_on_peak_bar"].startswith("n/a")


def test_shift_type_from_coast_signal_and_from_torque():
    samples, _ = synthetic(frm=4, to=3, coast=True)
    assert run(samples).records[0].shift_type == "coast down"
    # no coast signal: the latched torque decides
    samples, _ = synthetic(frm=4, to=3)
    samples = [(t, dict({k: x for k, x in v.items() if k != "coast"}, mtHyd=-40)) for t, v in samples]
    assert run(samples).records[0].shift_type == "coast down"
    samples = [(t, {k: x for k, x in v.items() if k not in ("coast", "mTq", "mtHyd")}) for t, v in samples]
    assert run(samples).records[0].shift_type == "down"        # no torque information at all


def test_pedal_is_an_estimate_from_torque_class():
    samples, _ = synthetic()
    r = run(samples).records[0]
    assert r.metrics["input_torque_nm"] == pytest.approx(100.0)
    assert r.metrics["pedal_est_pct"] == pytest.approx(100 * 100 / 700, abs=0.5)


def test_input_speed_gradient_is_negative_in_an_upshift():
    samples, _ = synthetic()
    r = run(samples).records[0]
    # 2 -> 3 on 1000 rpm output: the input falls 1037 rpm in 0.4 s = about -2590 rpm/s
    assert r.metrics["peak_dnin_rpm_s"] == pytest.approx(-2590, rel=0.2)
    assert r.metrics["target_dnin_rpm_s"] is None            # the firmware does not publish it
    assert "cal target" in r.reasons["target_dnin_rpm_s"]
    t, g = r.derived["dnin"]
    assert len(t) > 50


# ---------------------------------------------------------------------------
# Spotting the shifts in a stream
# ---------------------------------------------------------------------------
def test_two_shifts_back_to_back_are_both_found():
    a, close_a = synthetic(frm=2, to=3)
    b, _ = synthetic(frm=3, to=4, t_flag=close_a + 0.05)
    # the first shift's samples up to just after its close, then the second shift's
    an = run([(t, v) for t, v in a if t < close_a + 0.02] + [(t, v) for t, v in b if t >= close_a + 0.02])
    assert [(r.from_gear, r.to_gear) for r in an.records] == [(2, 3), (3, 4)]


def test_slow_sdo_style_stream_is_found_but_marked_coarse():
    """Every signal arrives alone, a few times a second, each with its own time."""
    samples, _ = synthetic()
    an = ShiftAnalyzer(SIG)
    names = ["nIn", "nOut", "gear", "target", "opmode", "zkzu", "mTq", "atfTemp"]
    t_slot, k = 0.0, 0
    by_name = {n: [(t, v[n]) for t, v in samples if n in v] for n in names}
    # read one value every 8 ms in turn: each signal about every 64 ms (15 Hz)
    idx = {n: 0 for n in names}
    while t_slot < 4.0:
        n = names[k % len(names)]
        k += 1
        t_slot += 0.008
        seq = by_name[n]
        while idx[n] + 1 < len(seq) and seq[idx[n] + 1][0] <= t_slot:
            idx[n] += 1
        an.feed(t_slot, {n: seq[idx[n]][1]})
    an.flush()
    assert len(an.records) == 1
    r = an.records[0]
    assert r.coarse and r.metrics["rate_hz"] < 25
    assert r.metrics["flag_to_ratio_s"] == pytest.approx(0.73, abs=0.15)      # coarse, but close
    assert r.text("flag_to_ratio_s") != "n/a"


def test_no_shift_when_nothing_changes():
    an = ShiftAnalyzer(SIG)
    for i in range(500):
        an.feed(i * 0.01, {"gear": 3, "target": 3, "opmode": 4, "nIn": 2000, "nOut": 950})
    an.flush()
    assert an.records == []


def test_engage_from_neutral_is_not_a_shift():
    an = ShiftAnalyzer(SIG)
    for i in range(300):
        t = i * 0.01
        an.feed(t, {"gear": 0 if t < 2 else 1, "target": 1, "opmode": 3 if t < 2 else 4, "nIn": 800, "nOut": 100})
    an.flush()
    assert an.records == []


def test_replay_speed_does_not_change_the_numbers():
    samples, _ = synthetic()
    twice = [(t / 2.0, v) for t, v in samples]               # a recording played at 2x
    an = ShiftAnalyzer(SIG, time_scale=2.0)
    for t, v in twice:
        an.feed(t, v)
    an.flush()
    assert an.records[0].metrics["total_s"] == pytest.approx(run(samples).records[0].metrics["total_s"], abs=0.01)


# ---------------------------------------------------------------------------
# The demo, the CSV export and the recording replay
# ---------------------------------------------------------------------------
@pytest.fixture(scope="module")
def demo_run():
    prof = load_profile("tcu_8hp")
    src = DemoSource(prof, seed=3)
    src._init_state()
    an = ShiftAnalyzer(ShiftSignals.from_dict(prof.layout["shifts"]))
    rows = []
    t = 5000.0
    for i in range(20000):
        t += 0.01
        v = {k: x for k, x in src._tcu_step(t, 0.01).items() if k in prof.signals}
        an.feed(t, v)
        if i % 4 == 0:
            rows.append((t, dict(v)))
    an.flush()
    return prof, an, rows


def test_demo_shifts_are_plausible(demo_run):
    prof, an, _rows = demo_run
    assert len(an.records) >= 8
    assert {"power-on up", "coast down"} <= {r.shift_type for r in an.records}
    for r in an.records:
        assert 0.3 < r.metrics["flag_to_ratio_s"] < 1.6, r.number
        assert 0.1 < r.metrics["slip_s"] < 1.0 or r.metrics["slip_s"] is None
        assert 0.6 < r.metrics["total_s"] < 3.0
        assert r.metrics["fill_s"] < r.metrics["flag_to_ratio_s"]
        assert r.off_clutch and r.on_clutch
        assert r.metrics["rate_hz"] > 80
    assert an.missing_signals() == []


def test_csv_export_has_one_row_per_shift_and_n_a_text(demo_run, tmp_path):
    _prof, an, _rows = demo_run
    path = tmp_path / "shifts.csv"
    n = write_shift_csv(an.records, path)
    assert n == len(an.records) > 0
    with open(path, newline="") as fh:
        rows = list(csv.DictReader(fh))
    assert len(rows) == n
    assert list(rows[0].keys()) == csv_columns()
    first = rows[0]
    for col in ("from_gear", "to_gear", "shift_type", "shift_res", "t_fill_end_s", "t_ratio_start_s",
                "t_sync_s", "t_close_s", "fill_s", "torque_phase_s", "slip_s", "total_s", "flare_rpm",
                "tieup_dip_rpm", "cut_depth_nm", "atf_flag_c", "pedal_est_pct"):
        assert col in first
    assert float(first["flag_to_ratio_s"]) > 0
    assert first["target_dnin_rpm_s"] == "n/a"
    assert "cal target" in first["notes"]


def test_recording_replays_into_the_same_shifts(demo_run, tmp_path):
    prof, an, rows = demo_run
    rec_path = tmp_path / "rec.csv"
    rec = CsvRecorder(rec_path, list(prof.signals), {})
    latest = {}
    for t, v in rows:
        latest.update(v)
        rec.write(t, latest)
    rec.close()
    again = analyze_recording(rec_path, ShiftSignals.from_dict(prof.layout["shifts"]))
    assert abs(len(again.records) - len(an.records)) <= 1
    a, b = an.records[2], next(r for r in again.records if (r.from_gear, r.to_gear) == (an.records[2].from_gear, an.records[2].to_gear))
    assert b.metrics["flag_to_ratio_s"] == pytest.approx(a.metrics["flag_to_ratio_s"], abs=0.08)   # 40 ms rows
    # a 25 Hz recording is below the 30 Hz line, so it is honestly marked coarse
    assert b.coarse and b.metrics["rate_hz"] == pytest.approx(25, abs=3)


def test_oi_shifts_command_line(demo_run, tmp_path, capsys):
    from oi_dash.shifts import main
    prof, _an, rows = demo_run
    rec_path = tmp_path / "rec.csv"
    rec = CsvRecorder(rec_path, list(prof.signals), {})
    latest = {}
    for t, v in rows:
        latest.update(v)
        rec.write(t, latest)
    rec.close()
    assert main([str(rec_path)]) == 0
    assert (tmp_path / "rec_shifts.csv").exists()
    assert "shift(s) found" in capsys.readouterr().out


# ---------------------------------------------------------------------------
# The extra CAN map
# ---------------------------------------------------------------------------
def test_shift_map_names_exist_and_decode():
    doc = json.load(open("maps/tcu_8hp_shift.json"))
    prof = load_profile("tcu_8hp")
    dec = OiMapDecoder(doc)
    assert set(dec.names) <= set(prof.signals)
    vals = {"pA": 9000, "pB": 0, "pC": 2500, "pD": 10000, "pE": 12750,
            "imA": 850, "imB": 0, "imC": 400, "inertia": 1, "zkzu": 18,
            "imD": 1200, "imE": 33, "mTq": -120, "tqDelta": 25, "zkab": 16, "coast": 1, "tqClass": 700}
    for msg in doc["tx"]:
        got = dec.decode(msg["can_id"], oi_encode(msg["params"], {p["param"]: vals[p["param"]] for p in msg["params"]}))
        for k, v in got.items():
            assert v == pytest.approx(vals[k], abs=0.6), k


def test_shift_map_does_not_clash_with_the_fast_map():
    fast = json.load(open("maps/tcu_8hp_fast.json"))
    shift = json.load(open("maps/tcu_8hp_shift.json"))
    ids_fast = {m["can_id"] for m in fast["tx"]}
    ids_shift = {m["can_id"] for m in shift["tx"]}
    assert not ids_fast & ids_shift and ids_shift <= set(range(0x3E0, 0x3EA))
    both = CombinedDecoder([OiMapDecoder(fast), OiMapDecoder(shift)])
    assert len(both.ids) == 8
    with pytest.raises(ValueError):
        CombinedDecoder([OiMapDecoder(fast), OiMapDecoder(fast)])
    # the shift map must not repeat a value the fast map already sends
    assert not (set(OiMapDecoder(fast).names) & set(OiMapDecoder(shift).names))


def test_map_checker_reports_bus_load_and_limits(capsys):
    import sys
    sys.path.insert(0, "tools")
    import check_can_map
    ids, items = check_can_map.totals([json.load(open("maps/tcu_8hp_fast.json")), json.load(open("maps/tcu_8hp_shift.json"))])
    nominal, worst = check_can_map.bus_load(len(ids))
    assert len(ids) == 8 and items == 43
    assert nominal < 20.0 and worst < 22.0
    assert items <= check_can_map.TCU_MAX_ITEMS and len(ids) <= check_can_map.TCU_MAX_TX_FRAMES


# ---------------------------------------------------------------------------
# The SDO schedule: "shift" signals speed up only while shifting
# ---------------------------------------------------------------------------
def test_sdo_schedule_polls_shift_signals_every_round_during_a_shift():
    from oi_dash.sources.sdo import SdoPollSource
    prof = load_profile("tcu_8hp")
    src = SdoPollSource(prof)
    quiet = src.build_schedule(shifting=False)
    busy = src.build_schedule(shifting=True)
    assert all("zkzu" not in rnd for rnd in quiet) or sum("zkzu" in rnd for rnd in quiet) == 1
    assert sum("zkzu" in rnd for rnd in quiet) == 1                  # once per cycle
    assert all("zkzu" in rnd and "pC" in rnd and "tqDelta" in rnd for rnd in busy)
    assert len(busy[0]) > len(quiet[0])


def test_sdo_sees_a_running_shift_from_values_it_has_read():
    from oi_dash.sources.sdo import SdoPollSource
    src = SdoPollSource(load_profile("tcu_8hp"))
    assert not src._shift_running()
    src._last.update({"gear": 3, "target": 3, "opmode": 4})
    assert not src._shift_running()
    src._last["opmode"] = 5
    assert src._shift_running()
    src._last.update({"opmode": 4, "target": 4})
    assert src._shift_running()

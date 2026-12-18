"""Per-shift analysis for the 8HP TCU (no Qt in here, so it is easy to test).

What it does, in plain words
----------------------------
The TCU keeps telling us its gear, target gear, mode, speeds, clutch
pressures, valve currents and so on. This module watches that stream and, every
time the TCU runs a gear shift, it cuts out the few seconds around it and
measures it:

  * when the shift was commanded (the "flag"),
  * when the on-coming clutch finished filling (the "touch point"),
  * when the input speed starts to move towards the new gear's speed
    (the "ratio change"), when it arrives (the "sync"), and when the TCU
    calls the shift finished ("close complete"),
  * the times between those points, flare, tie-up, torque cut, and so on.

Every number is worked out from signals that really exist in the firmware
(names and ids from param_prj.h). If a signal was not sent by the device, the
numbers that need it are shown as "n/a (signal not available)" and are never
guessed.

Two parts:
  * analyze_shift(...)   does the measuring for one shift (pure function)
  * ShiftAnalyzer        watches a live or replayed stream, spots the shifts
                         and calls analyze_shift for each one

Times: everything here uses seconds. Timings are only as good as the sample
rate of the data: fast CAN-map listening gives about 10 ms, a CSV recording
about 40 ms, SDO polling often 50 to 300 ms. Each shift records its own
sample rate so you can see how much to trust it.

This module only ever reads numbers it is given. It sends nothing.
"""
from __future__ import annotations

import csv
import math
import time
from collections import deque
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Deque, Dict, Iterable, List, Optional, Sequence, Tuple

import numpy as np

# ---------------------------------------------------------------------------
# Facts about the ZF 8HP gearbox (copied from the TCU firmware, gears.cpp).
# A test compares these with gears.cpp whenever the firmware source is on the
# machine, so they cannot drift apart unnoticed.
# ---------------------------------------------------------------------------

#: Gear ratio (input speed / output speed) of 1st to 8th gear.
GEAR_RATIO: Dict[int, float] = {1: 4.714, 2: 3.143, 3: 2.106, 4: 1.667,
                                5: 1.285, 6: 1.000, 7: 0.839, 8: 0.667}

#: Which three shift elements (A, B = brakes; C, D, E = clutches) are closed
#: in each gear.
CLUTCHES_IN_GEAR: Dict[int, str] = {1: "ABC", 2: "ABE", 3: "BCE", 4: "BDE",
                                    5: "BCD", 6: "CDE", 7: "ACD", 8: "ADE"}


def single_swap(from_gear: int, to_gear: int) -> Optional[Tuple[str, str]]:
    """Return (off-going clutch "KAB", on-coming clutch "KZU") for a shift
    that releases exactly one element and applies exactly one. Returns None
    for anything else (same as the firmware's Gears::SingleSwap)."""
    a, b = CLUTCHES_IN_GEAR.get(from_gear), CLUTCHES_IN_GEAR.get(to_gear)
    if a is None or b is None or from_gear == to_gear:
        return None
    off = [c for c in a if c not in b]
    on = [c for c in b if c not in a]
    if len(off) == 1 and len(on) == 1:
        return off[0], on[0]
    return None


# TCU clutch-state numbers (sas.h, "OEM numbering"), spot values zkzu / zkab.
KZU_FILL_STATES = (0, 1, 2, 4, 5)   # idle, wait, quick fill, fill-equalise
KZU_RAMP1 = 9                       # first state AFTER the fill: touch point
TCU_MODE_SHIFT = 5                  # opmode value "Shift"

# ---------------------------------------------------------------------------
# Reference numbers from the F11 (520d, ZF 8HP) road logs.
# Source: Ian's /workspace/egs_shift_validation/FINDINGS.md, section 4
# (written 13 Dec 2026). Medians. The F11's "flag" is the EGS shift-active
# bit on the bus, not the TCU's own flag, and slip time is the 10 to 90 %
# time of the ratio change. Use these as a yardstick, not as a target.
# ---------------------------------------------------------------------------
F11_REFERENCE: Dict[str, Dict[str, float]] = {
    "power-on up": {"flag_to_ratio_s": 0.730, "slip_s": 0.280, "flag_to_sync_s": 1.090,
                    "request_nm": -34.0, "request_s": 0.509, "request_vs_ratio_ms": -31.0},
    "power-on down": {"flag_to_ratio_s": 0.616, "slip_s": 0.480, "flag_to_sync_s": 1.121,
                      "request_nm": -26.0, "request_s": 0.290, "request_vs_ratio_ms": 489.0},
    "coast down": {"flag_to_ratio_s": 0.835, "slip_s": 0.570, "flag_to_sync_s": 1.541,
                   "request_nm": 13.0, "request_s": 1.049, "request_vs_ratio_ms": -416.0},
}

NA_SIGNAL = "n/a (signal not available)"
NA_NOT_SEEN = "n/a (not detected in this shift)"


# ---------------------------------------------------------------------------
# Which profile signal plays which role
# ---------------------------------------------------------------------------
@dataclass
class ShiftSignals:
    """Names of the profile signals used for shift analysis.

    A role may be left out (None): the numbers that need it then become n/a.
    The TCU profile fills this from its "shifts:" section.
    """
    gear: Optional[str] = "gear"
    target: Optional[str] = "target"
    opmode: Optional[str] = "opmode"
    n_in: Optional[str] = "nIn"             # input (turbine) speed
    n_out: Optional[str] = "nOut"           # output shaft speed
    zkzu: Optional[str] = "zkzu"            # on-coming clutch state number
    zkab: Optional[str] = "zkab"            # off-going clutch state number
    inertia: Optional[str] = "inertia"      # TCU says: speed change running
    coast: Optional[str] = "coast"          # TCU says: coast (negative torque) shift
    tq_request: Optional[str] = "tqDelta"   # torque request to the inverter (Nm)
    tq_actual: Optional[str] = "mTq"        # motor torque reported by the inverter
    tq_class: Optional[str] = "tqClass"     # gearbox torque class (for the pedal estimate)
    tq_latched: Optional[str] = "mtHyd"     # input torque latched at shift start
    atf: Optional[str] = "atfTemp"
    result: Optional[str] = "shiftRes"
    fw_shift_ms: Optional[str] = "shiftMs"
    fw_slip_ms: Optional[str] = "slipMs"
    fw_flare_rpm: Optional[str] = "flareRpm"
    fw_tq_lat_ms: Optional[str] = "tqLatMs"
    pressure: Dict[str, str] = field(default_factory=lambda: {c: "p" + c for c in "ABCDE"})
    current_cmd: Dict[str, str] = field(default_factory=lambda: {c: "i" + c for c in "ABCDE"})
    current_meas: Dict[str, str] = field(default_factory=lambda: {c: "im" + c for c in "ABCDE"})
    shift_mode_value: int = TCU_MODE_SHIFT

    @classmethod
    def from_dict(cls, d: Optional[dict]) -> "ShiftSignals":
        d = dict(d or {})
        known = {k for k in cls.__dataclass_fields__}
        bad = sorted(set(d) - known)
        if bad:
            raise ValueError("Unknown key(s) in the profile 'shifts:' section: " + ", ".join(bad))
        return cls(**d)

    def role_names(self) -> Dict[str, str]:
        """role -> signal name for every role that is set."""
        out: Dict[str, str] = {}
        for k, v in self.__dict__.items():
            if isinstance(v, str):
                out[k] = v
            elif isinstance(v, dict):
                for c, n in v.items():
                    out[f"{k}_{c}"] = n
        return out

    def all_names(self) -> List[str]:
        return sorted(set(self.role_names().values()))


@dataclass
class ShiftSettings:
    """Thresholds. The defaults follow Ian's F11 method (FINDINGS.md section 3)."""
    pre_s: float = 0.6              # keep this much data from before the flag
    post_s: float = 0.5             # ...and this much after the shift ends
    history_s: float = 20.0         # how much past data the analyser remembers
    ratio_start_pct: float = 3.0    # ratio has "left" the old gear by more than this
    sync_pct: float = 1.5           # "in sync" = within this of the new ratio...
    sync_hold_s: float = 0.10       # ...for at least this long
    min_out_rpm: float = 60.0       # below this output speed the ratio is not valid
    tq_threshold_nm: float = 4.0    # smaller torque requests count as "none"
    dnin_tau_s: float = 0.070       # smoothing of dnIn/dt (same as the TCU, DntTau)
    coarse_hz: float = 30.0         # below this sample rate timings are "coarse"


# ---------------------------------------------------------------------------
# The result of analysing one shift
# ---------------------------------------------------------------------------
#: key, short heading, unit, decimals - the order is also the CSV order.
METRICS: List[Tuple[str, str, str, int]] = [
    ("fill_s", "Fill time", "s", 3),
    ("torque_phase_s", "Torque phase", "s", 3),
    ("flag_to_ratio_s", "Flag to ratio start", "s", 3),
    ("slip_s", "Slip time (10-90 %)", "s", 3),
    ("ratio_change_s", "Ratio start to sync", "s", 3),
    ("flag_to_sync_s", "Flag to sync", "s", 3),
    ("total_s", "Total shift time", "s", 3),
    ("fw_shift_ms", "TCU shiftMs", "ms", 0),
    ("fw_slip_ms", "TCU slipMs", "ms", 0),
    ("p_off_at_flag_bar", "Off-going pressure at flag", "bar", 2),
    ("p_on_peak_bar", "On-coming pressure peak", "bar", 2),
    ("i_off_cmd_peak_ma", "Off-going current, commanded peak", "mA", 0),
    ("i_off_meas_peak_ma", "Off-going current, measured peak", "mA", 0),
    ("i_on_cmd_peak_ma", "On-coming current, commanded peak", "mA", 0),
    ("i_on_meas_peak_ma", "On-coming current, measured peak", "mA", 0),
    ("peak_dnin_rpm_s", "Peak dnIn/dt", "rpm/s", 0),
    ("mean_dnin_rpm_s", "Mean dnIn/dt (10-90 %)", "rpm/s", 0),
    ("target_dnin_rpm_s", "Target slip gradient (cal)", "rpm/s", 0),
    ("ratio_old", "Ratio before", "", 3),
    ("ratio_new", "Ratio after", "", 3),
    ("request_nm", "Torque request, peak (signed)", "Nm", 1),
    ("cut_depth_nm", "Cut depth", "Nm", 1),
    ("raise_depth_nm", "Raise depth", "Nm", 1),
    ("request_s", "Request duration", "s", 3),
    ("request_vs_ratio_ms", "Request start vs ratio start", "ms", 0),
    ("actual_change_nm", "Actual torque change (motor)", "Nm", 1),
    ("response_lag_ms", "Motor response lag", "ms", 0),
    ("fw_tq_lat_ms", "TCU tqLatMs", "ms", 0),
    ("flare_rpm", "Flare", "rpm", 0),
    ("fw_flare_rpm", "TCU flareRpm", "rpm", 0),
    ("tieup_dip_rpm", "Tie-up: output dip", "rpm", 1),
    ("tieup_jerk_rpm_s", "Tie-up: output jerk", "rpm/s", 0),
    ("atf_flag_c", "Oil temp at flag", "C", 1),
    ("atf_fill_c", "Oil temp at fill end", "C", 1),
    ("atf_ratio_c", "Oil temp at ratio start", "C", 1),
    ("atf_sync_c", "Oil temp at sync", "C", 1),
    ("atf_close_c", "Oil temp at close", "C", 1),
    ("pedal_est_pct", "Pedal (estimated)", "%", 0),
    ("input_torque_nm", "Input torque at flag", "Nm", 1),
    ("fw_mt_hyd_nm", "TCU mtHyd (latched torque)", "Nm", 1),
    ("rate_hz", "nIn sample rate", "Hz", 0),
]
METRIC_INFO = {k: (h, u, d) for k, h, u, d in METRICS}


@dataclass
class ShiftRecord:
    number: int
    from_gear: int
    to_gear: int
    t_flag: float                  # analysis time of the flag (seconds)
    wall: str                      # clock time of the flag, for humans
    shift_type: str                # "power-on up", "power-on down", "coast down", ...
    shift_res: Optional[int]       # TCU shiftRes (0 OK, 1 timeout, 2/3 abort, 4 safe)
    off_clutch: Optional[str]
    on_clutch: Optional[str]
    #: marker times in seconds RELATIVE to the flag (flag itself = 0.0)
    markers: Dict[str, Optional[float]] = field(default_factory=dict)
    metrics: Dict[str, Optional[float]] = field(default_factory=dict)
    #: why a number is missing: key -> text starting with "n/a"
    reasons: Dict[str, str] = field(default_factory=dict)
    qualifier: str = "n/a"         # reduce / raise / none (from the sign of the request)
    coarse: bool = False           # sample rate too low for fine timings
    #: traces for plotting, times relative to the flag: name -> (t, v)
    traces: Dict[str, Tuple[np.ndarray, np.ndarray]] = field(default_factory=dict)
    derived: Dict[str, Tuple[np.ndarray, np.ndarray]] = field(default_factory=dict)
    ref: Dict[str, float] = field(default_factory=dict)

    def value(self, key: str) -> Optional[float]:
        return self.metrics.get(key)

    def text(self, key: str) -> str:
        """The number as text, or the n/a text."""
        v = self.metrics.get(key)
        if v is None:
            return "n/a"
        _h, _u, dec = METRIC_INFO.get(key, ("", "", 2))
        return f"{v:.{dec}f}"


# ---------------------------------------------------------------------------
# Small numeric helpers
# ---------------------------------------------------------------------------
Trace = Tuple[np.ndarray, np.ndarray]
_EMPTY: Trace = (np.empty(0), np.empty(0))


def _hold(t: np.ndarray, v: np.ndarray, grid: np.ndarray) -> np.ndarray:
    """Value of a step-like signal at each grid time (last value received at
    or before that time; NaN before the first sample)."""
    if len(t) == 0:
        return np.full(len(grid), np.nan)
    idx = np.searchsorted(t, grid, side="right") - 1
    out = v[np.clip(idx, 0, None)].astype(float)
    out[idx < 0] = np.nan
    return out


def _value_at(tr: Trace, when: Optional[float]) -> Optional[float]:
    """Last value at or before 'when' (or the first value if none yet)."""
    t, v = tr
    if when is None or len(t) == 0:
        return None
    i = int(np.searchsorted(t, when, side="right")) - 1
    return float(v[max(i, 0)])


def _first_crossing(t: np.ndarray, y: np.ndarray, level: float, start_index: int = 0) -> Optional[float]:
    """Time (linearly interpolated) at which y first reaches 'level' going
    in the direction it needs to, searching from start_index."""
    for i in range(max(start_index, 1), len(y)):
        a, b = y[i - 1], y[i]
        if not (math.isfinite(a) and math.isfinite(b)):
            continue
        if (a < level <= b) or (a > level >= b):
            if b == a:
                return float(t[i])
            return float(t[i - 1] + (level - a) / (b - a) * (t[i] - t[i - 1]))
    return None


def _smoothed_gradient(t: np.ndarray, v: np.ndarray, tau: float, span: float = 0.04) -> Trace:
    """Gradient dv/dt (per second). Each slope is taken over at least 'span'
    seconds so that noise on a fast signal and coarse sampling both behave,
    then smoothed with a first-order filter of time constant tau (the TCU
    does the same to its own dnIn/dt with DntTau)."""
    n = len(t)
    if n < 3:
        return _EMPTY
    tt, gg = [], []
    j = 0
    for i in range(n):
        while j < n - 1 and t[j] - t[i] < span:
            j += 1
        if j == i:
            break
        dt = t[j] - t[i]
        if dt <= 0:
            continue
        tt.append(0.5 * (t[i] + t[j]))
        gg.append((v[j] - v[i]) / dt)
    if len(tt) < 2:
        return _EMPTY
    tt_a, gg_a = np.asarray(tt), np.asarray(gg)
    out = np.empty_like(gg_a)
    out[0] = gg_a[0]
    for k in range(1, len(gg_a)):
        a = 1.0 - math.exp(-max(tt_a[k] - tt_a[k - 1], 1e-6) / max(tau, 1e-6))
        out[k] = out[k - 1] + a * (gg_a[k] - out[k - 1])
    return tt_a, out


def shift_type_of(from_gear: int, to_gear: int, coast: Optional[bool]) -> str:
    direction = "up" if to_gear > from_gear else "down"
    if coast is None:
        return direction              # no torque information at all
    return f"{'coast' if coast else 'power-on'} {direction}"


# ---------------------------------------------------------------------------
# Analysing one shift
# ---------------------------------------------------------------------------
def analyze_shift(number: int, from_gear: int, to_gear: int, t_flag: float, t_close: float,
                  traces: Dict[str, Trace], sig: ShiftSignals,
                  settings: Optional[ShiftSettings] = None, wall: str = "",
                  shift_res: Optional[int] = None,
                  target_gradient: Optional[Callable[[ShiftRecord], Optional[float]]] = None
                  ) -> ShiftRecord:
    """Measure one shift.

    traces      raw samples per signal NAME: name -> (times, values), covering
                a little before the flag to a little after the close
    t_flag      when the TCU started the shift (seconds, same clock as traces)
    t_close     when the TCU said the shift was finished
    target_gradient  optional function giving the cal's target slip gradient
                     in rpm/s; the firmware does not publish it, so by default
                     that number is n/a
    """
    cfg = settings or ShiftSettings()
    sw = sig.role_names()

    def tr(role: Optional[str]) -> Trace:
        name = getattr(sig, role) if isinstance(role, str) and hasattr(sig, role) else role
        if not name:
            return _EMPTY
        t, v = traces.get(name, _EMPTY)
        return (np.asarray(t, dtype=float), np.asarray(v, dtype=float))

    def have(role: str) -> bool:
        return len(tr(role)[0]) > 0

    swap = single_swap(from_gear, to_gear)
    off_c, on_c = swap if swap else (None, None)
    rec = ShiftRecord(number=number, from_gear=from_gear, to_gear=to_gear, t_flag=t_flag,
                      wall=wall, shift_type="", shift_res=shift_res,
                      off_clutch=off_c, on_clutch=on_c)
    m: Dict[str, Optional[float]] = {k: None for k, *_ in METRICS}
    why: Dict[str, str] = {}

    def na(key: str, needs: Sequence[str], when_present: str = NA_NOT_SEEN) -> None:
        """Mark a metric n/a, saying whether it is because of a missing signal."""
        miss = [sw.get(r, r) for r in needs if not have(r)]
        why[key] = f"{NA_SIGNAL}: {', '.join(miss)}" if miss else when_present

    t_end_win = t_close + cfg.post_s

    # ---- context: type, torque, pedal ----------------------------------
    coast: Optional[bool] = None
    if have("coast"):
        ct, cv = tr("coast")
        sel = cv[(ct >= t_flag) & (ct <= t_close)]
        coast = bool(len(sel) and sel.max() >= 0.5)
    elif have("tq_latched"):
        coast = (_value_at(tr("tq_latched"), t_close) or 0.0) < 0
    elif have("tq_actual"):
        coast = (_value_at(tr("tq_actual"), t_flag) or 0.0) <= 0
    rec.shift_type = shift_type_of(from_gear, to_gear, coast)
    rec.ref = dict(F11_REFERENCE.get(rec.shift_type, {}))

    m["fw_mt_hyd_nm"] = _value_at(tr("tq_latched"), t_close)
    m["input_torque_nm"] = _value_at(tr("tq_actual"), t_flag)
    if m["input_torque_nm"] is None:
        na("input_torque_nm", ["tq_actual"])
    cls = _value_at(tr("tq_class"), t_flag)
    if m["input_torque_nm"] is not None and cls and cls > 0:
        # The TCU itself has no pedal signal: it estimates the pedal as the
        # input torque as a share of the gearbox torque class. Same here.
        m["pedal_est_pct"] = float(min(100.0, max(0.0, 100.0 * m["input_torque_nm"] / cls)))
    else:
        na("pedal_est_pct", ["tq_actual", "tq_class"])
    if m["fw_mt_hyd_nm"] is None:
        na("fw_mt_hyd_nm", ["tq_latched"])

    # ---- speeds and ratio ----------------------------------------------
    tin, vin = tr("n_in")
    tout, vout = tr("n_out")
    r_tab_old, r_tab_new = GEAR_RATIO.get(from_gear), GEAR_RATIO.get(to_gear)
    have_speeds = len(tin) > 1 and len(tout) > 1 and r_tab_old and r_tab_new
    t_fill = t_ratio = t_sync = None
    ratio_t = ratio_v = nin_g = nout_g = np.empty(0)
    r_old = r_new = None
    if len(tin):
        dur = max(t_close - t_flag, 1e-3)
        n_in_shift = int(((tin >= t_flag) & (tin <= t_close)).sum())
        m["rate_hz"] = n_in_shift / dur if n_in_shift else None
    rec.coarse = bool(m["rate_hz"] is not None and m["rate_hz"] < cfg.coarse_hz)

    if have_speeds:
        lo, hi = t_flag - cfg.pre_s, t_end_win
        grid = np.unique(np.concatenate([tin[(tin >= lo) & (tin <= hi)], tout[(tout >= lo) & (tout <= hi)]]))
        nin_g, nout_g = _hold(tin, vin, grid), _hold(tout, vout, grid)
        ok = np.isfinite(nin_g) & np.isfinite(nout_g) & (nout_g >= cfg.min_out_rpm)
        ratio_v = np.where(ok, nin_g / np.where(nout_g == 0, 1, nout_g), np.nan)
        ratio_t = grid
        # Levels before and after: measured where sensible, else the table.
        pre = ratio_v[(grid >= t_flag - 0.4) & (grid < t_flag)]
        pre = pre[np.isfinite(pre)]
        r_old = float(np.median(pre)) if len(pre) >= 2 and abs(np.median(pre) / r_tab_old - 1) < 0.06 else r_tab_old
        post = ratio_v[(grid >= t_close - 0.1) & (grid <= t_end_win)]
        post = post[np.isfinite(post)]
        r_new = float(np.median(post)) if len(post) >= 2 and abs(np.median(post) / r_tab_new - 1) < 0.06 else r_tab_new
        m["ratio_old"], m["ratio_new"] = r_old, r_new

        # Ratio change START: leaves the old ratio by more than 3 % (2 samples in a row).
        dev = np.abs(ratio_v / r_old - 1.0) * 100.0
        after = np.where((grid >= t_flag) & np.isfinite(dev))[0]
        for k, i in enumerate(after):
            if dev[i] > cfg.ratio_start_pct and (k + 1 >= len(after) or dev[after[k + 1]] > cfg.ratio_start_pct):
                t_ratio = float(grid[i])
                break
        # SYNC: within 1.5 % of the new ratio for at least 0.1 s (or to the end of the data).
        if t_ratio is not None:
            near = np.abs(ratio_v / r_new - 1.0) * 100.0 <= cfg.sync_pct
            idx = np.where((grid >= t_ratio) & np.isfinite(ratio_v))[0]
            for i in idx:
                if not near[i]:
                    continue
                run = idx[(grid[idx] >= grid[i]) & (grid[idx] <= grid[i] + cfg.sync_hold_s)]
                reaches_end = grid[i] + cfg.sync_hold_s > grid[idx[-1]]
                if near[run].all() and (len(run) >= 2 or reaches_end):
                    t_sync = float(grid[i])
                    break
        # Slip time: 10 to 90 % of the (log) ratio step, the F11 method.
        if t_ratio is not None and t_sync is not None and abs(math.log(r_new / r_old)) > 1e-3:
            with np.errstate(invalid="ignore", divide="ignore"):
                frac = (np.log(ratio_v) - math.log(r_old)) / (math.log(r_new) - math.log(r_old))
            # t90: first time the step reaches 90 % after the speed change began.
            # t10: the last time before that when it crossed 10 % going up
            # (the 3 % "ratio has left" test above fires a little after 10 %).
            sel = (grid >= t_ratio) & (grid <= t_sync + 0.2) & np.isfinite(frac)
            t90 = _first_crossing(grid[sel], frac[sel], 0.9)
            t10 = None
            if t90 is not None:
                pre_sel = (grid >= t_flag) & (grid <= t90) & np.isfinite(frac)
                gt_, ft_ = grid[pre_sel], frac[pre_sel]
                for k in range(len(ft_) - 1, 0, -1):
                    if ft_[k - 1] < 0.1 <= ft_[k]:
                        t10 = float(gt_[k - 1] + (0.1 - ft_[k - 1]) / (ft_[k] - ft_[k - 1]) * (gt_[k] - gt_[k - 1]))
                        break
            if t10 is not None and t90 is not None and t90 > t10:
                m["slip_s"] = t90 - t10
                # mean input-speed gradient across the 10-90 % window
                a, b = _value_at((tin, vin), t10), _value_at((tin, vin), t90)
                if a is not None and b is not None:
                    m["mean_dnin_rpm_s"] = (b - a) / (t90 - t10)
    else:
        for k in ("ratio_old", "ratio_new"):
            na(k, ["n_in", "n_out"])

    # ---- the phase markers -----------------------------------------------
    zt, zv = tr("zkzu")
    if len(zt):
        hit = np.where((zt >= t_flag) & (zv >= KZU_RAMP1))[0]
        t_fill = float(zt[hit[0]]) if len(hit) else None
    marks = {"flag": 0.0,
             "fill_end": None if t_fill is None else t_fill - t_flag,
             "ratio_start": None if t_ratio is None else t_ratio - t_flag,
             "sync": None if t_sync is None else t_sync - t_flag,
             "close": t_close - t_flag}
    # the TCU's own idea of the speed change (inertia flag), kept as extra markers
    it, iv = tr("inertia")
    if len(it):
        on = np.where((it >= t_flag) & (iv >= 0.5))[0]
        if len(on):
            marks["fw_inertia_start"] = float(it[on[0]]) - t_flag
            off = np.where((it > it[on[0]]) & (iv < 0.5) & (it <= t_end_win))[0]
            if len(off):
                marks["fw_inertia_end"] = float(it[off[0]]) - t_flag
    rec.markers = marks

    # ---- timings ---------------------------------------------------------
    m["total_s"] = t_close - t_flag
    if t_fill is not None:
        m["fill_s"] = t_fill - t_flag
    else:
        na("fill_s", ["zkzu"], "n/a (fill end not seen: shift aborted or too fast to sample)")
    if t_ratio is not None:
        m["flag_to_ratio_s"] = t_ratio - t_flag
        if t_fill is not None:
            m["torque_phase_s"] = t_ratio - t_fill
        else:
            # Ian: "flag or fill end to ratio start" - fall back to the flag
            m["torque_phase_s"] = t_ratio - t_flag
            why["torque_phase_s"] = "measured from the flag (fill end not available)"
    else:
        for k in ("flag_to_ratio_s", "torque_phase_s"):
            if have_speeds:
                why[k] = "n/a (ratio change not detected: shift aborted or output speed too low)"
            else:
                na(k, ["n_in", "n_out"])
    if t_sync is not None and t_ratio is not None:
        m["ratio_change_s"] = t_sync - t_ratio
        m["flag_to_sync_s"] = t_sync - t_flag
    else:
        for k in ("ratio_change_s", "flag_to_sync_s"):
            if have_speeds:
                why[k] = "n/a (sync not reached in this shift)"
            else:
                na(k, ["n_in", "n_out"])
    if m["slip_s"] is None and "slip_s" not in why:
        if not have_speeds:
            why["slip_s"] = f"{NA_SIGNAL}: nIn, nOut"
        elif t_sync is None:
            why["slip_s"] = "n/a (sync not reached in this shift)"
        else:
            why["slip_s"] = "n/a (10 % and 90 % points not found: too few samples)"
    for key, role in (("fw_shift_ms", "fw_shift_ms"), ("fw_slip_ms", "fw_slip_ms"),
                      ("fw_flare_rpm", "fw_flare_rpm"), ("fw_tq_lat_ms", "fw_tq_lat_ms")):
        v = _value_at(tr(role), t_end_win)
        m[key] = v
        if v is None:
            na(key, [role])

    # ---- oil temperature at each marker ----------------------------------
    a_tr = tr("atf")
    for key, mk in (("atf_flag_c", "flag"), ("atf_fill_c", "fill_end"), ("atf_ratio_c", "ratio_start"),
                    ("atf_sync_c", "sync"), ("atf_close_c", "close")):
        when = marks.get(mk)
        if not len(a_tr[0]):
            na(key, ["atf"])
        elif when is None:
            why[key] = "n/a (that marker was not detected)"
        else:
            m[key] = _value_at(a_tr, t_flag + when)

    # ---- clutch pressures and currents (off-going vs on-coming) ----------
    def clutch_trace(group: Dict[str, str], clutch: Optional[str]) -> Trace:
        name = group.get(clutch) if clutch else None
        return traces.get(name, _EMPTY) if name else _EMPTY

    p_off = clutch_trace(sig.pressure, off_c)
    p_on = clutch_trace(sig.pressure, on_c)
    i_off, i_on = clutch_trace(sig.current_cmd, off_c), clutch_trace(sig.current_cmd, on_c)
    im_off, im_on = clutch_trace(sig.current_meas, off_c), clutch_trace(sig.current_meas, on_c)
    if swap is None:
        for k in ("p_off_at_flag_bar", "p_on_peak_bar", "i_off_cmd_peak_ma", "i_off_meas_peak_ma",
                  "i_on_cmd_peak_ma", "i_on_meas_peak_ma"):
            why[k] = "n/a (not a single-clutch swap, so no off-going / on-coming pair)"
    else:
        def peak(tr_: Trace) -> Optional[float]:
            t_, v_ = tr_
            sel = v_[(t_ >= t_flag) & (t_ <= t_close)] if len(t_) else v_
            return float(sel.max()) if len(sel) else None
        v = _value_at(p_off, t_flag)
        m["p_off_at_flag_bar"] = None if v is None else v / 1000.0
        v = peak(p_on)
        m["p_on_peak_bar"] = None if v is None else v / 1000.0
        m["i_off_cmd_peak_ma"], m["i_off_meas_peak_ma"] = peak(i_off), peak(im_off)
        m["i_on_cmd_peak_ma"], m["i_on_meas_peak_ma"] = peak(i_on), peak(im_on)
        for k, trc, nm in (("p_off_at_flag_bar", p_off, "p" + off_c), ("p_on_peak_bar", p_on, "p" + on_c),
                           ("i_off_cmd_peak_ma", i_off, "i" + off_c), ("i_off_meas_peak_ma", im_off, "im" + off_c),
                           ("i_on_cmd_peak_ma", i_on, "i" + on_c), ("i_on_meas_peak_ma", im_on, "im" + on_c)):
            if m[k] is None:
                why[k] = f"{NA_SIGNAL}: {nm}"

    # ---- input speed gradient --------------------------------------------
    if len(tin) > 3:
        sel = (tin >= t_flag - cfg.pre_s) & (tin <= t_end_win)
        gt, gv = _smoothed_gradient(tin[sel], vin[sel], cfg.dnin_tau_s)
        rec.derived["dnin"] = (gt - t_flag, gv)
        if len(gt) and t_ratio is not None:
            end = t_sync if t_sync is not None else t_close
            seg = gv[(gt >= t_ratio) & (gt <= end)]
            if len(seg):
                m["peak_dnin_rpm_s"] = float(seg[np.argmax(np.abs(seg))])
    if m["peak_dnin_rpm_s"] is None:
        why["peak_dnin_rpm_s"] = (f"{NA_SIGNAL}: nIn" if len(tin) <= 3 else "n/a (ratio change not detected)")
    if m["mean_dnin_rpm_s"] is None:
        why["mean_dnin_rpm_s"] = (f"{NA_SIGNAL}: nIn, nOut" if not have_speeds else "n/a (sync not reached in this shift)")
    tg = target_gradient(rec) if target_gradient else None
    m["target_dnin_rpm_s"] = tg
    if tg is None:
        # The calibration holds a target slip TIME map (KF_WTSGLS) but the
        # firmware does not publish a target gradient as a spot value.
        why["target_dnin_rpm_s"] = NA_SIGNAL + ": no spot value for the cal target slip gradient"

    # ---- flare and tie-up -------------------------------------------------
    if have_speeds:
        sel = (grid >= t_flag) & (grid <= t_close) & np.isfinite(nin_g) & np.isfinite(nout_g)
        if sel.any():
            # Same definition as the firmware: upshift = input above the OLD
            # gear's sync speed, downshift = input above the NEW gear's.
            ref_ratio = r_tab_old if to_gear > from_gear else r_tab_new
            m["flare_rpm"] = float(max(0.0, np.max(nin_g[sel] - ref_ratio * nout_g[sel])))
        rec.derived["sync_old"] = (grid - t_flag, nout_g * r_tab_old)
        rec.derived["sync_new"] = (grid - t_flag, nout_g * r_tab_new)
        rec.derived["ratio"] = (ratio_t - t_flag, ratio_v)
        # Tie-up: output speed dips (or jerks) while the clutches swap torque,
        # before the input speed starts to move.
        t0 = t_fill if t_fill is not None else t_flag
        t1 = t_ratio
        if t1 is not None and t1 > t0 and len(tout) >= 3:
            w = (tout >= t0) & (tout <= t1)
            pre_sel = (tout >= t_flag - 0.4) & (tout < t_flag)
            if w.sum() >= 2:
                tw_, vw_ = tout[w], vout[w]
                if pre_sel.sum() >= 3 and (tout[pre_sel][-1] - tout[pre_sel][0]) >= 0.15:
                    slope, icpt = np.polyfit(tout[pre_sel], vout[pre_sel], 1)
                else:       # no usable history: straight line across the window
                    slope = (vw_[-1] - vw_[0]) / max(tw_[-1] - tw_[0], 1e-6)
                    icpt = vw_[0] - slope * tw_[0]
                base = slope * tw_ + icpt
                m["tieup_dip_rpm"] = float(max(0.0, np.max(base - vw_)))
                gt2, gv2 = _smoothed_gradient(tw_, vw_, 1e-3)
                m["tieup_jerk_rpm_s"] = float(np.max(np.abs(gv2 - slope))) if len(gv2) else None
    if m["flare_rpm"] is None:
        na("flare_rpm", ["n_in", "n_out"])
    for k in ("tieup_dip_rpm", "tieup_jerk_rpm_s"):
        if m[k] is None:
            if not have_speeds:
                na(k, ["n_in", "n_out"])
            else:
                why[k] = "n/a (torque phase not measurable: ratio start not detected or too few samples)"

    # ---- torque request vs actual ------------------------------------------
    rq_t, rq_v = tr("tq_request")
    if len(rq_t):
        w = (rq_t >= t_flag) & (rq_t <= t_end_win)
        t_w, v_w = rq_t[w], rq_v[w]
        act = np.abs(v_w) >= cfg.tq_threshold_nm
        if act.any():
            first, last = int(np.argmax(act)), int(len(act) - 1 - np.argmax(act[::-1]))
            t_start = float(t_w[first])
            t_stop = float(t_w[last + 1]) if last + 1 < len(t_w) else float(t_w[last])
            seg = v_w[act]
            peak_signed = float(seg[np.argmax(np.abs(seg))])
            m["cut_depth_nm"] = float(max(0.0, -v_w.min()))
            m["raise_depth_nm"] = float(max(0.0, v_w.max()))
            m["request_nm"] = peak_signed
            m["request_s"] = t_stop - t_start
            rec.qualifier = "reduce" if peak_signed < 0 else "raise"
            if t_ratio is not None:
                m["request_vs_ratio_ms"] = (t_start - t_ratio) * 1000.0
            else:
                why["request_vs_ratio_ms"] = "n/a (ratio change not detected)"
            rec.markers["request_start"] = t_start - t_flag
            rec.markers["request_end"] = t_stop - t_flag
            # What the motor actually did: compare its torque with the level just before
            a_t, a_v = tr("tq_actual")
            if len(a_t):
                base = _value_at((a_t, a_v), t_start - 1e-6)    # level just before the request
                win = (a_t >= t_start) & (a_t <= t_stop + 0.15)
                if base is not None and win.any():
                    dev = a_v[win] - base
                    m["actual_change_nm"] = float(dev[np.argmax(np.abs(dev))])
                    hit = np.where(np.abs(dev) >= cfg.tq_threshold_nm)[0]
                    if len(hit):
                        m["response_lag_ms"] = float((a_t[win][hit[0]] - t_start) * 1000.0)
                    else:
                        why["response_lag_ms"] = "n/a (motor torque did not follow the request)"
            else:
                for k in ("actual_change_nm", "response_lag_ms"):
                    na(k, ["tq_actual"])
        else:
            rec.qualifier = "none"
            m["cut_depth_nm"] = m["raise_depth_nm"] = 0.0
            m["request_nm"], m["request_s"] = 0.0, 0.0
            for k in ("request_vs_ratio_ms", "actual_change_nm", "response_lag_ms"):
                why[k] = "n/a (no torque request in this shift)"
    else:
        for k in ("cut_depth_nm", "raise_depth_nm", "request_nm", "request_s",
                  "request_vs_ratio_ms", "actual_change_nm", "response_lag_ms"):
            na(k, ["tq_request"])

    # ---- result code --------------------------------------------------------
    if rec.shift_res is None and have("result"):
        v = _value_at(tr("result"), t_end_win)
        rec.shift_res = None if v is None else int(round(v))

    rec.metrics = m
    rec.reasons = {k: why[k] for k in why if m.get(k) is None or k == "torque_phase_s"}
    # keep the traces needed for plotting, with times relative to the flag
    keep = {}
    for name, (t_, v_) in traces.items():
        sel = (t_ >= t_flag - cfg.pre_s - 0.2) & (t_ <= t_end_win)
        # include the sample just before the window so step signals start right
        k0 = max(int(np.searchsorted(t_, t_flag - cfg.pre_s - 0.2, side="right")) - 1, 0)
        idx = np.where(sel)[0]
        if len(idx) == 0 and len(t_):
            idx = np.array([k0])
        elif len(idx) and idx[0] > k0:
            idx = np.concatenate([[k0], idx])
        keep[name] = (np.asarray(t_)[idx] - t_flag, np.asarray(v_)[idx])
    rec.traces = keep
    return rec


# ---------------------------------------------------------------------------
# Watching a stream of samples
# ---------------------------------------------------------------------------
class _Open:
    """A shift that has started and is being collected."""
    def __init__(self, t_flag: float, raw_t: float, from_gear: int, to_gear: Optional[int]):
        self.t_flag = t_flag
        self.raw_t = raw_t
        self.from_gear = from_gear
        self.to_gear = to_gear
        self.t_inactive: Optional[float] = None   # when the shift flag went away


class ShiftAnalyzer:
    """Feed it (time, {name: value}) samples; it finds the shifts.

    A shift is "running" while the TCU mode is Shift or the target gear
    differs from the gear. It starts at the flag and ends when both clear.
    A little later (post_s, so the speeds can settle) the shift is measured
    with analyze_shift and the record is stored in .records.
    """

    def __init__(self, signals: ShiftSignals, settings: Optional[ShiftSettings] = None,
                 on_shift: Optional[Callable[[ShiftRecord], None]] = None,
                 time_scale: float = 1.0,
                 target_gradient: Optional[Callable[[ShiftRecord], Optional[float]]] = None):
        self.sig = signals
        self.cfg = settings or ShiftSettings()
        self.on_shift = on_shift
        self.time_scale = time_scale           # 2.0 when a recording is replayed 2x
        self.target_gradient = target_gradient
        self.records: List[ShiftRecord] = []
        self._hist: Dict[str, Deque[Tuple[float, float]]] = {n: deque() for n in signals.all_names()}
        self._latest: Dict[str, float] = {}
        self._cur: Optional[_Open] = None
        self._count = 0
        self.seen: set = set()                 # signal names that ever arrived

    # -- input ------------------------------------------------------------
    def feed(self, t: float, values: Dict[str, float]) -> None:
        raw_t = t
        t = t * self.time_scale
        for name, v in values.items():
            h = self._hist.get(name)
            if h is None or v is None:
                continue
            self.seen.add(name)
            self._latest[name] = v
            if h and t < h[-1][0]:            # time went backwards (loop replay): start over
                h.clear()
            h.append((t, float(v)))
            cutoff = t - self.cfg.history_s
            while h and h[0][0] < cutoff:
                h.popleft()
        self._step(t, raw_t)

    def flush(self) -> None:
        """Measure a shift that has ended but is still waiting for its
        post-roll (call when the data stops, e.g. end of a recording)."""
        if self._cur is not None and self._cur.t_inactive is not None:
            self._finish(self._cur.t_inactive)

    def missing_signals(self) -> List[str]:
        """Roles whose signal never arrived (so their numbers are n/a)."""
        return sorted(f"{role} ({name})" for role, name in self.sig.role_names().items()
                      if name not in self.seen)

    # -- the shift state machine -------------------------------------------
    def _gear_ok(self, v: Optional[float]) -> bool:
        return v is not None and 1 <= int(round(v)) <= 8

    def _is_running(self) -> bool:
        s, lat = self.sig, self._latest
        gear = lat.get(s.gear) if s.gear else None
        target = lat.get(s.target) if s.target else None
        mode_shift = bool(s.opmode and lat.get(s.opmode) is not None
                          and int(round(lat[s.opmode])) == s.shift_mode_value)
        differs = self._gear_ok(gear) and self._gear_ok(target) and int(round(gear)) != int(round(target))
        return mode_shift or differs

    def _step(self, t: float, raw_t: float) -> None:
        s, lat = self.sig, self._latest
        running = self._is_running()
        gear = lat.get(s.gear) if s.gear else None
        target = lat.get(s.target) if s.target else None
        cur = self._cur
        if cur is not None and cur.t_inactive is not None:
            if running:
                same = (self._gear_ok(gear) and int(round(gear)) == cur.from_gear
                        and self._gear_ok(target) and int(round(target)) == cur.to_gear)
                if same:
                    cur.t_inactive = None          # a flicker: still the same shift
                else:
                    # a new shift follows straight away: the old one is measured
                    # only up to the moment the new one started
                    self._finish(cur.t_inactive, limit=t)
                    cur = self._cur
            elif t - cur.t_inactive >= self.cfg.post_s:
                self._finish(cur.t_inactive)
                cur = self._cur
        if cur is None:
            if running and self._gear_ok(gear):
                to = int(round(target)) if self._gear_ok(target) and int(round(target)) != int(round(gear)) else None
                self._cur = _Open(t, raw_t, int(round(gear)), to)
            return
        if running:
            if self._gear_ok(target) and int(round(target)) != cur.from_gear:
                cur.to_gear = int(round(target))
        elif cur.t_inactive is None:
            cur.t_inactive = t

    def _finish(self, t_close: float, limit: Optional[float] = None) -> None:
        cur, self._cur = self._cur, None
        if cur is None:
            return
        s = self.sig
        to = cur.to_gear
        if to is None and s.gear and self._gear_ok(self._latest.get(s.gear)):
            to = int(round(self._latest[s.gear]))
        if to is None or to == cur.from_gear:
            return
        lo = cur.t_flag - self.cfg.pre_s - 0.3
        hi = t_close + self.cfg.post_s
        if limit is not None:
            hi = min(hi, limit - 1e-6)
        traces: Dict[str, Trace] = {}
        for name, h in self._hist.items():
            if not h:
                continue
            arr = np.asarray(h, dtype=float)
            sel = (arr[:, 0] >= lo) & (arr[:, 0] <= hi)
            k0 = max(int(np.searchsorted(arr[:, 0], lo, side="right")) - 1, 0)
            idx = np.where(sel)[0]
            if len(idx) == 0:
                idx = np.array([k0])
            elif idx[0] > k0:
                idx = np.concatenate([[k0], idx])
            traces[name] = (arr[idx, 0], arr[idx, 1])
        self._count += 1
        wall = (time.strftime("%H:%M:%S", time.localtime(cur.raw_t))
                + f".{int((cur.raw_t % 1) * 1000):03d}") if cur.raw_t > 1e9 else f"{cur.raw_t:.2f} s"
        rec = analyze_shift(self._count, cur.from_gear, to, cur.t_flag, t_close, traces, s,
                            self.cfg, wall=wall, target_gradient=self.target_gradient)
        self.records.append(rec)
        if self.on_shift:
            self.on_shift(rec)


# ---------------------------------------------------------------------------
# CSV export
# ---------------------------------------------------------------------------
RES_TEXT = {0: "OK", 1: "Timeout", 2: "AbortBack", 3: "AbortFwd", 4: "Safe"}
MARKER_COLUMNS = [("t_fill_end_s", "fill_end"), ("t_ratio_start_s", "ratio_start"),
                  ("t_sync_s", "sync"), ("t_close_s", "close")]


def csv_columns() -> List[str]:
    cols = ["shift_no", "time_flag", "from_gear", "to_gear", "shift_type", "shift_res", "shift_res_text",
            "offgoing_clutch_KAB", "oncoming_clutch_KZU", "torque_qualifier",
            "t_flag_s", "t_fill_end_s", "t_ratio_start_s", "t_sync_s", "t_close_s"]
    cols += [k for k, *_ in METRICS]
    cols += ["ref_flag_to_ratio_s", "ref_slip_s", "ref_flag_to_sync_s",
             "ref_request_nm", "ref_request_s", "ref_request_vs_ratio_ms",
             "timing_quality", "notes"]
    return cols


def record_to_row(rec: ShiftRecord) -> Dict[str, str]:
    """One CSV row. Missing numbers are written as n/a (a spreadsheet or
    pandas treats that as empty); the notes column says why."""
    def num(v: Optional[float], dec: int) -> str:
        return "n/a" if v is None else f"{v:.{dec}f}"
    row: Dict[str, str] = {
        "shift_no": str(rec.number), "time_flag": rec.wall,
        "from_gear": str(rec.from_gear), "to_gear": str(rec.to_gear),
        "shift_type": rec.shift_type,
        "shift_res": "n/a" if rec.shift_res is None else str(rec.shift_res),
        "shift_res_text": "n/a" if rec.shift_res is None else RES_TEXT.get(rec.shift_res, "?"),
        "offgoing_clutch_KAB": rec.off_clutch or "n/a", "oncoming_clutch_KZU": rec.on_clutch or "n/a",
        "torque_qualifier": rec.qualifier,
        "t_flag_s": "0.000",
    }
    for col, mk in MARKER_COLUMNS:
        row[col] = num(rec.markers.get(mk), 3)
    for key, _h, _u, dec in METRICS:
        row[key] = num(rec.metrics.get(key), dec)
    ref = rec.ref
    for col, key, dec in (("ref_flag_to_ratio_s", "flag_to_ratio_s", 3), ("ref_slip_s", "slip_s", 3),
                          ("ref_flag_to_sync_s", "flag_to_sync_s", 3), ("ref_request_nm", "request_nm", 0),
                          ("ref_request_s", "request_s", 3), ("ref_request_vs_ratio_ms", "request_vs_ratio_ms", 0)):
        row[col] = num(ref.get(key), dec)
    row["timing_quality"] = "coarse (low sample rate)" if rec.coarse else "ok"
    row["notes"] = "; ".join(f"{k}: {v}" for k, v in rec.reasons.items())
    return row


def write_shift_csv(records: Iterable[ShiftRecord], path: Path) -> int:
    """Write one row per shift. Returns the number of rows."""
    return write_shift_rows([record_to_row(rec) for rec in records], path)


def write_shift_rows(rows: List[Dict[str, str]], path: Path) -> int:
    """Write rows already made by record_to_row. Touches no shared data, so
    the Shifts view can run it on a background thread."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_name(path.name + ".part")
    with open(tmp, "w", newline="", encoding="utf-8") as fh:
        w = csv.DictWriter(fh, fieldnames=csv_columns())
        w.writeheader()
        w.writerows(rows)
    tmp.replace(path)        # the finished file appears in one go
    return len(rows)


# ---------------------------------------------------------------------------
# Analysing a recorded CSV without any window:  oi-shifts recording.csv
# ---------------------------------------------------------------------------
def analyze_recording(path: Path, signals: ShiftSignals,
                      settings: Optional[ShiftSettings] = None) -> ShiftAnalyzer:
    from .recorder import read_csv
    _names, rows = read_csv(Path(path))
    an = ShiftAnalyzer(signals, settings)
    for t, values in rows:
        an.feed(t, values)
    an.flush()
    return an


def main(argv: Optional[List[str]] = None) -> int:
    import argparse
    from .profile import load_profile
    ap = argparse.ArgumentParser(
        prog="oi-shifts",
        description="Measure every gear shift in an oi-dash CSV recording and write a "
                    "one-row-per-shift CSV. Needs no screen and no hardware.")
    ap.add_argument("recording", type=Path, help="CSV written by oi-dash (Record button or --record)")
    ap.add_argument("-o", "--output", type=Path, help="shift summary CSV (default: <recording>_shifts.csv)")
    ap.add_argument("-p", "--profile", default="tcu_8hp", help="profile that names the signals (default tcu_8hp)")
    args = ap.parse_args(argv)
    prof = load_profile(args.profile)
    sig = ShiftSignals.from_dict(prof.layout.get("shifts"))
    an = analyze_recording(args.recording, sig)
    out = args.output or args.recording.with_name(args.recording.stem + "_shifts.csv")
    n = write_shift_csv(an.records, out)
    print(f"{n} shift(s) found in {args.recording}; wrote {out}")
    for r in an.records:
        print(f"  #{r.number} {r.from_gear}->{r.to_gear} {r.shift_type:14s} total {r.text('total_s')} s  "
              f"flag->ratio {r.text('flag_to_ratio_s')} s  slip {r.text('slip_s')} s  flare {r.text('flare_rpm')} rpm")
    if an.missing_signals():
        print("n/a because these signals are not in the recording: " + ", ".join(an.missing_signals()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

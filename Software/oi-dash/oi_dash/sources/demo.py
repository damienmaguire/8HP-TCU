"""Built-in simulator so the dashboard can be tried without any hardware.

"tcu_8hp" demo: an 8HP on the bench/road. The input speed rises, the TCU
upshifts 1 to 8, then the "car" slows and it downshifts back to 1, forever.
A shift takes about a second, like the real one: the on-coming clutch fills,
torque moves across, the input speed glides to the new gear's speed in an
S-curve, then the clutch closes. The pressures, valve currents, clutch
state numbers, torque request and "last shift" readouts (shiftMs, slipMs,
flareRpm ...) are made up to follow that, so the Shifts view has something
realistic to measure.

"generic" demo: smooth made-up waves for every signal in the profile.
All numbers are invented; they are only meant to look plausible.
"""
from __future__ import annotations

import math
import random
import time
from typing import Dict

from ..profile import Profile
from ..shifts import CLUTCHES_IN_GEAR, GEAR_RATIO, single_swap
from .base import DataSource

# ZF 8HP gear ratios (1st..8th) and which shift elements are applied
# (one table for the whole program: oi_dash/shifts.py).
RATIOS = [GEAR_RATIO[g] for g in range(1, 9)]
APPLIED = [CLUTCHES_IN_GEAR[g] for g in range(1, 9)]


class DemoSource(DataSource):
    def __init__(self, profile: Profile, period_s: float = 0.01, seed: int = 1,
                 speedup: float = 1.0):
        super().__init__()
        self.profile = profile
        self.period_s = period_s
        self.speedup = speedup
        self.rng = random.Random(seed)
        self.description = f"Demo ({profile.demo})"
        self.kind = profile.demo

    def run(self) -> None:
        self.status = "demo running"
        step = self._tcu_step if self.kind == "tcu_8hp" else self._generic_step
        if self.kind == "zombieverter":
            step = self._zv_step
        self._init_state()
        t_sim = 0.0
        t_start = time.time()
        while not self.stopping():
            t_sim += self.period_s * self.speedup
            values = step(t_sim, self.period_s * self.speedup)
            # Only pass on values the profile actually lists.
            values = {k: v for k, v in values.items() if k in self.profile.signals}
            # Real time normally. When sped up, stamp the simulated time so
            # that shift timings in the analysis stay true seconds.
            self.emit(time.time() if self.speedup == 1.0 else t_start + t_sim, values)
            time.sleep(self.period_s)

    # ------------------------------------------------------------------
    def _init_state(self) -> None:
        self.gear = 1          # 1..8
        self.target = 1
        self.n_out = 150.0     # output shaft rpm
        self.accel = +1        # +1 speeding up, -1 slowing down
        self.plan = None       # the shift that is running (a _ShiftPlan) or None
        self.elapsed = 0.0     # seconds since the flag of the running shift
        self.cooldown = 0.0    # no new shift for a moment after one finishes
        self.lat_measured = True    # tqLatMs is measured once per shift
        self.n_in = RATIOS[0] * self.n_out
        self.atf = 38.0
        self.readouts = {"shiftMs": 0, "shiftRes": 0, "slipMs": 0,
                         "flareRpm": 0, "tqLatMs": 0, "mtHyd": 0}
        self.tq_act = 140.0    # motor torque the "inverter" reports, Nm
        self.drive_tq = 140.0  # torque the driver is asking for between shifts, Nm
        self.im_hold: Dict[str, float] = {}   # measured valve currents (updated every 100 ms)
        self.im_clock = 0.0

    def _start_shift(self, new_gear: int) -> None:
        up = new_gear > self.gear
        # Upshifts happen under power. Downshifts are mostly the car
        # coasting down, now and then a kick-down under power.
        power_on = up or self.rng.random() < 0.3
        self.target = new_gear
        if power_on and self.drive_tq <= 0:
            base = self.rng.uniform(30, 90)                # a kick-down: back on the power
            self.drive_tq = base
        elif power_on:
            base = self.drive_tq * self.rng.uniform(0.6, 1.1)
        else:
            base = self.drive_tq
        if power_on:
            self.drive_tq = base                       # the driver holds that torque afterwards
        self.plan = _ShiftPlan(self.rng, self.gear, new_gear, power_on, base)
        self.elapsed = 0.0
        # The TCU restarts these at the start of every shift (tqLatMs is a
        # separate measurement that keeps its last value).
        self.readouts.update({"shiftMs": 0, "slipMs": 0, "flareRpm": 0, "shiftRes": 0,
                              "mtHyd": round(self.plan.base_torque)})
        self.lat_measured = False

    def _finish_shift(self) -> None:
        plan = self.plan
        self.gear = self.target
        res = 0
        if not plan.up and self.gear in (2, 5) and self.rng.random() < 0.5:
            res = 1        # the known coast-downshift timeout, now and then
        self.readouts["shiftRes"] = res
        self.readouts["shiftMs"] = int(self.elapsed * 1000)
        self.cooldown = 1.5
        self.plan = None

    def _tcu_step(self, t: float, dt: float) -> Dict[str, float]:
        r = self.rng
        # "Car" speeds up then slows down.
        if self.accel > 0:
            self.n_out += 210 * dt / max(1.0, self.gear * 0.55)
        else:
            self.n_out -= 160 * dt
        if self.n_out < 120 and self.accel < 0 and self.plan is None:
            self.accel = +1
            self.drive_tq = self.rng.uniform(70, 230)    # driver gets back on the power
        # Shift decisions (only when not already shifting).
        self.cooldown = max(0.0, self.cooldown - dt)
        if self.plan is None and self.cooldown <= 0:
            n_in_now = RATIOS[self.gear - 1] * self.n_out
            if self.accel > 0 and n_in_now > 2600:
                if self.gear < 8:
                    self._start_shift(self.gear + 1)
                else:
                    self.accel = -1
                    self.drive_tq = -40.0                # lifts off: engine braking
            elif self.accel < 0 and n_in_now < 1150 and self.gear > 1:
                self._start_shift(self.gear - 1)
        plan = self.plan
        shifting = plan is not None
        out: Dict[str, float] = {}
        n_out_shown = self.n_out
        if plan is not None:
            self.elapsed += dt
            e = self.elapsed
            ratio = plan.ratio(e)
            n_in = ratio * self.n_out + plan.flare_bump(e)
            n_out_shown = self.n_out - plan.tieup_dip(e, self.n_out)
            if e >= plan.t_end:
                self._finish_shift()
                shifting = False
        else:
            e = 0.0
            n_in = RATIOS[self.gear - 1] * self.n_out
        self.n_in = n_in
        # ----- torque: the TCU's request and what the motor then does ----
        if plan is not None and shifting:
            base, request = plan.base_torque, plan.torque_request(e)
        else:
            base = self.drive_tq + 4 * math.sin(t * 0.3)
            request = 0.0
        self.tq_act += (base + request - self.tq_act) * min(1.0, dt / 0.03)
        self.atf = min(95.0, self.atf + 0.02 * dt * 60)
        # ----- pressures (mbar), clutch states and valve currents (mA) ---
        p_sys = 6000 + 1500 * shifting + r.uniform(-80, 80)
        zkzu = zkab = 0
        inertia = 0
        if plan is not None and shifting:
            zkzu, zkab = plan.states(e)
            inertia = int(plan.inertia(e))
        self.im_clock += dt
        refresh_im = self.im_clock >= 0.1       # the driver chip reports every 100 ms
        if refresh_im:
            self.im_clock = 0.0
        applied = APPLIED[self.gear - 1]
        for el in "ABCDE":
            if plan is not None and shifting and el == plan.off:
                p = plan.p_off(e)
            elif plan is not None and shifting and el == plan.on:
                p = plan.p_on(e)
            elif el in applied:
                p = 10000
            else:
                p = 0
            p += r.uniform(-60, 60) if p else 0
            p = max(0, p)
            i_set = 0 if p <= 0 else 250 + p * 0.11
            out["p" + el] = round(p)
            out["i" + el] = round(i_set)
            if refresh_im or ("im" + el) not in self.im_hold:
                self.im_hold["im" + el] = round(i_set * r.uniform(0.97, 1.03)) if i_set else 0
            out["im" + el] = self.im_hold["im" + el]
        # The TCU updates these readouts all the way through a shift.
        if plan is not None and shifting:
            self.readouts["shiftMs"] = int(e * 1000)
            self.readouts["slipMs"] = int(plan.slip_ms(e))
            self.readouts["flareRpm"] = max(self.readouts["flareRpm"], int(plan.flare_now(e, n_in, self.n_out)))
            if abs(request) >= 10 and not self.lat_measured and abs(self.tq_act - base) >= 4:
                self.readouts["tqLatMs"] = int(r.uniform(32, 52))
                self.lat_measured = True
        out.update({
            "nIn": round(n_in + r.uniform(-4, 4)),
            "nOut": round(n_out_shown + r.uniform(-1.5, 1.5)),
            "nMot": round(n_in + r.uniform(-3, 3)),
            "gear": self.gear,
            "target": self.target,
            "selector": 3,
            "opmode": 5 if shifting else 4,
            "tcufault": 0,
            "shiftMd": 1,
            "engphase": plan.engphase(e) if (plan is not None and shifting) else 4,
            "zkzu": zkzu, "zkab": zkab, "inertia": inertia,
            "coast": int(bool(plan is not None and shifting and plan.coast)),
            "tqDelta": round(request),
            "tqClass": 700,
            "mTq": round(self.tq_act, 1),
            "pSys": round(p_sys),
            "iSYS": round(380 + p_sys * 0.06 + r.uniform(-5, 5)),
            "imSYS": round(380 + p_sys * 0.06 + r.uniform(-12, 12)),
            "iK0": 0, "imK0": 0, "imCh7": 0,
            "iPOS": 0, "imPOS": 0,
            "atfTemp": round(self.atf, 1),
            "vbat": round(13800 + r.uniform(-60, 60) - 200 * shifting),
            "tBoard": round(31 + self.atf * 0.1, 1),
            "slip": round(abs(n_in - RATIOS[self.gear - 1] * self.n_out)),
            "cpuload": round(38 + r.uniform(-3, 3)),
            "canAct": 0,
        })
        out.update(self.readouts)
        return out

    def _zv_step(self, t: float, dt: float) -> Dict[str, float]:
        r = self.rng
        pot = max(0.0, 50 + 50 * math.sin(t * 0.25))
        speed = 3000 + 2500 * math.sin(t * 0.2)
        return {
            "opmode": 1, "dir": 1, "speed": round(speed), "potnom": round(pot),
            "torque": round(pot * 30), "udc": round(360 - pot * 0.3 + r.uniform(-1, 1), 1),
            "idc": round(pot * 1.8 + r.uniform(-2, 2), 1), "power": round(pot * 0.6, 1),
            "tmphs": round(35 + 10 * math.sin(t * 0.02), 1), "tmpm": round(45 + 15 * math.sin(t * 0.015), 1),
            "uaux": round(13.6 + r.uniform(-0.1, 0.1), 2), "SOC": round(80 - t * 0.01, 1),
            "Veh_Speed": round(speed / 40), "BMS_Vmin": 3.82, "BMS_Vmax": 3.86,
        }

    def _generic_step(self, t: float, dt: float) -> Dict[str, float]:
        out = {}
        for i, s in enumerate(self.profile.signals.values()):
            if s.enum:
                out[s.name] = min(s.enum) if s.enum else 0
            else:
                out[s.name] = round(50 + 40 * math.sin(t * (0.2 + 0.05 * i) + i), 2)
        return out


class _ShiftPlan:
    """The timeline of one made-up shift.

    All times are seconds after the flag (the moment the TCU starts the
    shift). The shape follows what the real TCU does and what Ian measured
    on the F11: fill the on-coming clutch, move torque across, then the
    input speed glides to the new gear's speed in an S-curve, then the
    clutch closes. Everything is invented but plausible.
    """

    def __init__(self, rng: random.Random, frm: int, to: int, power_on: bool, base_torque: float):
        self.rng = rng
        self.frm, self.to = frm, to
        self.up = to > frm
        self.coast = not power_on
        sw = single_swap(frm, to)
        self.off, self.on = sw if sw else (None, None)
        low = max(frm, to) <= 3
        # Fill, then torque phase, then the speed change (S-curve), then close.
        self.t_vkzu = 0.06
        self.t_fill = rng.uniform(0.34, 0.52) if low else rng.uniform(0.26, 0.42)
        self.t_ratio = self.t_fill + rng.uniform(0.12, 0.20)
        d_slip = (rng.uniform(0.42, 0.58) if low else rng.uniform(0.16, 0.28)) if self.up \
            else rng.uniform(0.40, 0.60)
        self.len_ratio = d_slip / 0.59         # a cosine S-curve is 10-90 % in 0.59 of its length
        self.t_sync = self.t_ratio + self.len_ratio
        self.t_end = self.t_sync + rng.uniform(0.10, 0.16)
        self.flare = rng.choice([0, 0, 0, 40, 90]) if self.up else 0
        self.dip_frac = rng.choice([0, 0, 0.004, 0.008, 0.016])   # output-speed dip in the torque phase
        self.base_torque = base_torque
        self.depth = rng.uniform(0.18, 0.28) * base_torque if power_on else rng.uniform(12, 24)
        self.cut = self.up and power_on and self.base_torque > 55 and rng.random() < 0.7
        self.r_old, self.r_new = RATIOS[frm - 1], RATIOS[to - 1]

    # --- speeds ---
    def _x(self, e: float) -> float:
        return min(1.0, max(0.0, (e - self.t_ratio) / self.len_ratio))

    def ratio(self, e: float) -> float:
        s = 0.5 - 0.5 * math.cos(math.pi * self._x(e))
        return self.r_old + (self.r_new - self.r_old) * s

    def flare_bump(self, e: float) -> float:
        x = self._x(e)
        return self.flare * math.sin(math.pi * min(1.0, x * 3)) if 0 < x < 0.34 else 0.0

    def tieup_dip(self, e: float, n_out: float) -> float:
        """How far the output speed sags (rpm) while the clutches swap torque."""
        if self.t_fill < e < self.t_ratio:
            return self.dip_frac * n_out * math.sin(math.pi * (e - self.t_fill) / (self.t_ratio - self.t_fill))
        return 0.0

    def flare_now(self, e: float, n_in: float, n_out: float) -> float:
        ref = self.r_old if self.up else self.r_new
        return max(0.0, n_in - ref * n_out)

    def inertia(self, e: float) -> bool:
        return self.t_ratio - 0.04 <= e < self.t_ratio + 0.9 * self.len_ratio

    def slip_ms(self, e: float) -> float:
        """Firmware slipMs: inertia start to sync (0 until sync is reached)."""
        return 1000.0 * (self.t_ratio + 0.9 * self.len_ratio - (self.t_ratio - 0.04)) \
            if e >= self.t_ratio + 0.9 * self.len_ratio else 0.0

    # --- torque ---
    def torque_request(self, e: float) -> float:
        """The TCU's request to the inverter (Nm, negative = less torque)."""
        if self.up and self.cut:
            t0 = self.t_ratio + 0.1 * self.len_ratio    # starts about when the speed visibly moves
            t1 = self.t_sync + 0.02
            return -self.depth * self._trapezoid(e, t0, t1, 0.04, 0.10)
        if not self.up and not self.coast and self.base_torque < 200:
            t_mid = self.t_sync                # a short cut around sync
            return -min(30.0, 0.15 * self.base_torque + 8) * self._trapezoid(e, t_mid - 0.15, t_mid + 0.14, 0.04, 0.06)
        if not self.up and self.coast:
            t0 = self.t_ratio - 0.4            # a gentle raise, long
            return self.depth * self._trapezoid(e, t0, t0 + 1.05, 0.15, 0.2)
        return 0.0

    @staticmethod
    def _trapezoid(e: float, t0: float, t1: float, ramp_in: float, ramp_out: float) -> float:
        if e < t0 or e > t1 + ramp_out:
            return 0.0
        if e < t0 + ramp_in:
            return (e - t0) / ramp_in
        if e <= t1:
            return 1.0
        return 1.0 - (e - t1) / ramp_out

    # --- clutch pressures (mbar) ---
    def p_on(self, e: float) -> float:
        qf_end = self.t_vkzu + 0.05
        if e < self.t_vkzu:
            return 0.0
        if e < qf_end:
            return 6000.0                                   # quick-fill pulse
        if e < self.t_fill:
            return 1800.0 + 700.0 * (e - qf_end) / max(self.t_fill - qf_end, 1e-3)   # fill-equalise
        if self.up:
            if e < self.t_ratio:                            # ramp 1: take up the torque
                return 2500.0 + 1500.0 * (e - self.t_fill) / (self.t_ratio - self.t_fill)
            if e < self.t_sync:                             # ramp 2: through the speed change
                return 4000.0 + 5000.0 * (e - self.t_ratio) / self.len_ratio
            return min(12750.0, 9000.0 + 37500.0 * (e - self.t_sync))     # ramp 3: close
        if e < self.t_sync - 0.05:                          # downshift: wait at standby pressure
            return 2500.0 + 300.0 * (e - self.t_fill)
        return min(12750.0, 3000.0 + 80000.0 * (e - (self.t_sync - 0.05)))   # close at sync

    def p_off(self, e: float) -> float:
        full = 10000.0
        if self.up:
            t_dn = self.t_fill - 0.08                       # starts to let go before the fill ends
            if e < t_dn:
                return full
            if e < self.t_ratio:
                return full + (3500.0 - full) * (e - t_dn) / (self.t_ratio - t_dn)
            if e < self.t_sync:
                return 3500.0 * (1 - (e - self.t_ratio) / self.len_ratio)
            return 0.0
        if e < 0.10:
            return full
        if e < self.t_fill:
            return max(2500.0, full - (full - 2500.0) * (e - 0.10) / max(self.t_fill - 0.10, 1e-3))
        if e < self.t_sync:
            return 2500.0 * (1 - 0.5 * self._x(e))          # held in slip while the speed rises
        return max(0.0, 1250.0 * (1 - (e - self.t_sync) / 0.1))

    # --- clutch state numbers (sas.h) and the shift phase ---
    def states(self, e: float):
        qf_end = self.t_vkzu + 0.05
        if self.up:
            zkzu = (1 if e < self.t_vkzu else 2 if e < qf_end else 4 if e < self.t_fill else
                    9 if e < self.t_ratio else 10 if e < self.t_sync else 13)
            zkab = (1 if e < 0.05 else 2 if e < self.t_fill - 0.08 else 3 if e < self.t_fill else
                    4 if e < self.t_ratio else 9 if e < self.t_sync else 16)
        else:
            zkzu = (1 if e < self.t_vkzu else 2 if e < qf_end else 5 if e < self.t_fill else
                    9 if e < self.t_ratio else 12 if e < self.t_sync - 0.05 else 18)
            zkab = (1 if e < 0.05 else 10 if e < 0.10 else 11 if e < self.t_fill else
                    12 if e < self.t_sync else 16)
        return zkzu, zkab

    def engphase(self, e: float) -> int:
        return 1 if e < self.t_fill else 2 if e < self.t_sync else 3

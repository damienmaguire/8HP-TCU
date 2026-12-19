/*
 * This file is part of the 8HP-TCU project.
 *
 * Copyright (C) 2026 Damien Maguire <info@evbmw.com>
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 */
#include "tcu.h"
#include "calset.h"
#include "caltypes.h"
#include "eds.h"

#define TCU_TICK_MS 10 // ms, Tick10ms period

// Absolute value.
static int32_t Abs(int32_t v) { return v < 0 ? -v : v; }

/* First-order low pass, k = tau / tick + 1. Steps smaller than one count
 * jump straight to the input so the output settles exactly. */
static int32_t Pt1(int32_t filt, int32_t in, int32_t k) {
  int32_t diff = in - filt;
  int32_t step = diff / k;
  return filt + (step != 0 ? step : diff);
}
// Larger of two values.
static int32_t Max(int32_t a, int32_t b) { return a > b ? a : b; }

// Power-up: INIT mode, neutral, outputs off until Ready().
Tcu::Tcu()
    : cfg(), out(), dntFilt(0), lastNt(0), ndSynFilt(0), lastNdSyn(0),
      tqRamp(0), tqRampStep(0), gearErrMs(0), firstTick(true),
      fromPark(false), pnMs(0), npMs(0), relMs(-1), engMs(-1), prevMode(TCU_INIT),
      relWaitMs(0), tipLeft(0),
      fromDrive(false), revRoll(false), tccLocked(false),
      hotMode(HOTMODE_OFF), hotTqCap(0) {
  out.mode = TCU_INIT;
  out.gear = GEAR_N;
  out.target = GEAR_N;
  out.safeOutputs = true;
  out.tSyn = SAS_TSYN_NONE;
  out.parkState = PARK_UNHELD;
  for (int c = 0; c < CL_COUNT; c++)
    drainLeft[c] = 0;
  heldTarget = 0;
  heldLeft = 0;
}

// Current the driver will get for a clutch pressure (for the interlock).
int32_t Tcu::CommandCurrent(int cl, int32_t p, int32_t temp) const {
  // Clutch A..E map straight onto EDS_A..EDS_E.
  return Eds::CommandCurrent((EdsValve)cl, p, temp, cfg.tempCorrection, cfg.iMax);
}

// Go to the safe state: all coils off. The hydraulics then hold the limp gear
// (6th with full line pressure when moving). Only the first fault is kept.
void Tcu::ForceSafe(TcuFault f) {
  if (out.mode == TCU_SHIFT)
    out.shiftRes = SHIFTRES_SAFE;
  sas.Abort();
  out.fastMask = 0;
  engage.Abort();
  out.mode = TCU_SAFE;
  if (out.fault == TF_NONE)
    out.fault = (uint8_t)f;
  out.safeOutputs = true;
  for (int c = 0; c < CL_COUNT; c++)
    out.p[c] = 0;
  out.pSys = 0;
  out.tqDelta = 0;
  out.tqHold = false;
  out.canLossHold = false;
  out.pCh7 = 0;
  out.nMotReq = 0;
  out.pzylI = 0;
  out.parkMagnet = false;
  out.parkWait = false;
  out.parkRelTmo = false;
  relWaitMs = 0;
  out.parkState = PARK_UNHELD;
  out.inertia = false;
  out.gearInWait = false;
  out.giGear = GEAR_N;
  out.tipAuto = false;
  tipLeft = 0;
  tccLocked = false;
  hotMode = HOTMODE_OFF;
  hotTqCap = 0;
  out.hotMode = HOTMODE_OFF;
  out.hotTqCap = 0;
  out.tccLocked = false;
  tccCtl.Reset();
  tqRamp = 0;
  out.gear = GEAR_LIMP; // what the hydraulics fall into with no current
  out.target = GEAR_LIMP;
}

// Neutral: every clutch open except B kept filled, ready for 1st or R.
void Tcu::SetNeutral(const TcuInputs &in) {
  for (int c = 0; c < CL_COUNT; c++)
    out.p[c] = 0;
  // OEM neutral keeps B at fill pressure, ready for 1st or R [C].
  out.p[CL_B] = Cal::Curve(Cal::Clutch()[CL_B].pfcg, in.temp);
}

// Full apply pressure on the gear's clutches, the others open.
void Tcu::HoldGear(int gear) {
  uint8_t m = Gears::ClutchMask(gear);
  for (int c = 0; c < CL_COUNT; c++)
    out.p[c] = (m & CLUTCH_BIT(c)) ? cfg.applyP : 0;
}

// Line pressure from the gear's map (torque and motor speed), with limits.
int32_t Tcu::LinePressure(const TcuInputs &in, int32_t minP) const {
  int32_t p;
  int g = out.gear;
  if ((out.mode == TCU_DRIVE || out.mode == TCU_SHIFT) && Gears::IsDriveGear(g)) {
    const CalMap &m = Cal::Active().psys[g == GEAR_R ? 0 : g];
    p = Cal::Map(m, in.m_t, in.n_mot);
  } else {
    p = Cal::Map(Cal::Active().global->psysn, in.n_mot, in.n_ab);
  }
  p = Max(p, minP) + cfg.lineOffset;
  if (p > cfg.lineMax)
    p = cfg.lineMax;
  return p;
}

// Does the measured speed ratio match the gear? (wrong ratio = slipping or bad sensor)
bool Tcu::GearPlausible(const TcuInputs &in, int gear) const {
  if (!Gears::IsDriveGear(gear) || in.n_ab < cfg.gearCheckMinNab)
    return true;
  int32_t ratio = (int32_t)(((int64_t)in.n_t * 1000) / in.n_ab);
  int32_t want = Gears::RatioX1000(gear);
  return Abs(ratio - want) * 100 <= want * cfg.gearCheckPct;
}

// Gear to aim for: Auto, Manual or VCU request, CAN-loss and over-rev rules.
int Tcu::ChooseTarget(const TcuInputs &in, bool manual) const {
  int g = out.gear;
  int top = cfg.topGear < 1 ? 1 : (cfg.topGear > 8 ? 8 : cfg.topGear);
  if (g == GEAR_R || !Gears::IsDriveGear(g))
    return g;
  if (!in.canOk && cfg.canLossMode == CANLOSS_HOLD) {
    // CAN lost, hold mode: no upshifts. Still step down as the car slows
    // so it does not lug in a tall gear (same rule as SHIFT_AUTO).
    if (g > 1 && in.n_t < cfg.autoDownRpm &&
        Gears::SyncSpeed(g - 1, in.n_ab) < cfg.autoUpRpm - 200)
      return g - 1;
    return g;
  }
  // Lugging protection (Auto and Manual): step down when the input speed
  // is low and the lower gear will not immediately want to go up again.
  bool lug = g > 1 && in.n_t < cfg.autoDownRpm &&
             Gears::SyncSpeed(g - 1, in.n_ab) < cfg.autoUpRpm - 200;
  if (cfg.shiftMode == SHIFT_VCU) {
    int r = in.gearReq;
    if (r < 1)
      return g; // 0 = hold
    return r > top ? top : r;
  }
  if (manual) {
    // Driver tips, one gear per tip, inside the rpm limits. The interlock
    // and the shift sequences are the same as in Auto. A tip that would
    // over-rev (down) or lug (up) the input is ignored, not queued.
    if (lug)
      return g - 1;
    if (in.manualGear >= 1 && in.manualGear <= 8) {
      // ManualGear picked a gear: step towards it one gear at a time, each
      // step only inside the same rpm limits as a tip. A gear the limits
      // do not allow yet is waited for, not forced.
      int want = in.manualGear > top ? top : in.manualGear;
      if (want > g && Gears::SyncSpeed(g + 1, in.n_ab) >= cfg.manMinRpm)
        return g + 1;
      if (want < g && Gears::SyncSpeed(g - 1, in.n_ab) <= cfg.manMaxRpm)
        return g - 1;
      return g;
    }
    if (in.tipUp && g < top &&
        Gears::SyncSpeed(g + 1, in.n_ab) >= cfg.manMinRpm)
      return g + 1;
    if (in.tipDown && g > 1 &&
        Gears::SyncSpeed(g - 1, in.n_ab) <= cfg.manMaxRpm)
      return g - 1;
    return g;
  }
  // SHIFT_AUTO: upshift on input speed, downshift when lugging. Track
  // (noLiftUpshift): no upshift with the driver off the throttle, except
  // at the over-rev limit.
  bool lift = cfg.noLiftUpshift && in.m_t <= cfg.liftTqNm;
  if (g < top && in.n_t > cfg.autoUpRpm && (!lift || in.n_t >= cfg.manMaxRpm))
    return g + 1;
  if (lug)
    return g - 1;
  return g;
}

// Inputs for the shift code: slip to the target gear and time to sync.
SasInputs Tcu::MakeSasInputs(const TcuInputs &in) {
  SasInputs s;
  s.m_t = in.m_t;
  s.n_t = in.n_t;
  s.n_mot = in.n_mot;
  s.temp = in.temp;
  s.dnt = dntFilt;
  int tgt = sas.Active() ? sas.To() : out.target;
  int cur = sas.Active() ? sas.From() : out.gear;
  s.ndSyn = in.n_t - Gears::SyncSpeed(tgt, in.n_ab);
  s.ndSynIst = in.n_t - Gears::SyncSpeed(cur, in.n_ab);
  // Filtered rate of change of the slip to the target gear.
  int32_t d = (s.ndSyn - lastNdSyn) * (1000 / TCU_TICK_MS);
  lastNdSyn = s.ndSyn;
  ndSynFilt = Pt1(ndSynFilt, d, cfg.dntTauMs / TCU_TICK_MS + 1);
  // Time to sync: slip / closing rate, only if the slip is shrinking.
  if ((s.ndSyn > 0 && ndSynFilt < 0) || (s.ndSyn < 0 && ndSynFilt > 0)) {
    int64_t t = ((int64_t)s.ndSyn * 1000) / -ndSynFilt;
    s.tSyn = t > 60000 ? 60000 : (int32_t)t;
  } else {
    s.tSyn = SAS_TSYN_NONE;
  }
  out.tSyn = s.tSyn;
  return s;
}

/* Which gear to engage from N for the lever position; GEAR_N means none
 * (yet).
 *
 * R: only with the car stopped, that is the output shaft below ParkEngNab
 * (the same standstill limit as for going into P; if ParkEngNab is 0,
 * EngageMaxRpm). The speed sensors cannot tell which way the car rolls,
 * and the OEM only engages from N at standstill, so R waits in N until
 * the car has stopped.
 *
 * D: at or below EngageMaxRpm, 1st, as before. Above it the car is
 * rolling, so pick the gear the Auto rule would be in at this output
 * speed: the lowest gear whose input speed is at or below AutoUpRpm (Auto
 * would not shift straight up out of it, and as it is the lowest such gear
 * the lug rule would not shift down either). Only gears up to TopGear that
 * the gear-in data covers are used (Engage::Available; 8th never is on
 * the 330e). If no gear is at or below AutoUpRpm, the highest usable gear
 * is taken, as long as it keeps the input at or below ManMaxRpm;
 * otherwise wait in N. After R the car may still be rolling backwards,
 * which the sensors cannot see, so no gear-in above EngageMaxRpm until the
 * car has stopped once. */
int Tcu::GearInGear(const TcuInputs &in, int wantDir) const {
  int32_t nab = Abs(in.n_ab);
  if (wantDir == GEAR_R) {
    bool stopped = cfg.parkEngNab > 0 ? nab < cfg.parkEngNab : true;
    return stopped && nab <= cfg.engageMaxNab ? GEAR_R : GEAR_N;
  }
  if (wantDir != GEAR_1)
    return GEAR_N;
  if (nab <= cfg.engageMaxNab)
    return GEAR_1;
  if (revRoll || !in.speedsValid)
    return GEAR_N;
  int top = cfg.topGear < 1 ? 1 : (cfg.topGear > 8 ? 8 : cfg.topGear);
  int best = GEAR_N;
  for (int g = GEAR_1; g <= top; g++) {
    if (!Engage::Available(g, cfg.engage.variant))
      continue;
    int32_t nIn = Gears::SyncSpeed(g, nab);
    if (nIn > cfg.manMaxRpm)
      continue; // would over-rev the input
    best = g;
    if (nIn <= cfg.autoUpRpm)
      break; // the gear Auto would stay in
  }
  return best;
}

/// Leaving P: true when the motor turns fast enough (ParkRelRpm less a
/// small band, see PARK_REL_BAND_RPM) or the measured line pressure has
/// reached the calibration's park release pressure (P_SYSMINPSAUS).
static bool ParkReleaseOk(const TcuConfig &cfg, const TcuInputs &in) {
  if (cfg.parkRelRpm <= 0)
    return true;
  int32_t gate = cfg.parkRelRpm - PARK_REL_BAND_RPM;
  if (gate < 1)
    gate = 1;
  int32_t pRel = Cal::Active().global->p_sysminpsaus;
  return in.n_mot >= gate || (in.pMeas >= 0 && in.pMeas >= pRel);
}

/* N -> P delay KL_TVPARKSPCGNP [C]: 1000 / 500 / 300 / 150 ms at -30 / -15 /
 * 0 / 40 degC. From a drive range the OEM uses KL_TVPSEIN instead. */
static const int32_t npT[4] = {-30, -15, 0, 40};
static const int32_t npMsTab[4] = {1000, 500, 300, 150};

// Gear-in only once something makes oil pressure (pump running or motor turning).
bool Tcu::PressureSource(const TcuInputs &in) const {
  if (cfg.gearInPumpMs <= 0 && cfg.gearInMotRpm <= 0)
    return true;
  if (cfg.gearInPumpMs > 0 && in.pumpDeliverMs >= cfg.gearInPumpMs)
    return true;
  return cfg.gearInMotRpm > 0 && in.n_mot >= cfg.gearInMotRpm;
}

/* Park lock outputs: motor speed request, POS and the park magnet.
 *
 * The 330e (Q030) has a BISTABLE park lock and only 9 valves: there is no
 * separate park cylinder valve (PZYL). Ian's Q030 dump (18 Dec 2026):
 *  - the single pink side valve POS (IC11 CH2) pushes the park piston OUT
 *    of Park. The OEM drives it at 550 mA whenever Park is NOT the target
 *    and keeps it on while out of Park; it goes to 0 mA for Park.
 *  - the park magnet PHOLD (IC10 CH4, OUT11 on the OEM) is pulsed only to
 *    ENGAGE Park: with POS off, the pulse kicks the mechanical detent
 *    loose and the spring pulls the pawl into Park. The detent then holds
 *    the lock in or out with no current at all.
 *  - releasing Park never uses the magnet: line pressure through POS
 *    pushes the piston out and the detent latches it out.
 * So out.pzylI stays 0: nothing is wired to the PZYL channel (ChanPZYL)
 * on this gearbox, and driving it would only raise an "open" report. */
void Tcu::ParkOutputs(const TcuInputs &in) {
  if (relMs >= 0 && relMs < 0x7FFFFFF)
    relMs += TCU_TICK_MS;
  bool leavingP = out.mode == TCU_PARK && in.selector != SEL_P;
  int32_t req = 0;
  // After a release timeout the motor is no longer asked to spin, neither
  // while leaving P nor for the hold time after the release.
  if (leavingP && cfg.parkRelRpm > 0 && !out.parkRelTmo)
    req = cfg.parkRelRpm; // spin the motor (clutches open) for the release
  if (relMs >= 0 && relMs < cfg.parkRelHoldMs && cfg.parkRelRpm > 0 &&
      !out.parkRelTmo)
    req = Max(req, cfg.parkRelRpm); // and hold it for T_NMINEMPAUS
  if (in.pumpFault && cfg.pumpFaultAct == PUMPFAULT_MOTOR &&
      (out.mode == TCU_PARK || out.mode == TCU_NEUTRAL))
    req = Max(req, cfg.pumpFaultRpm);
  out.nMotReq = req;

  // No PZYL coil on the 330e (see above).
  out.pzylI = 0;

  // Engage Park: start the magnet pulse on the tick the TCU goes into P
  // (from N after the N -> P delay, or from the safe state / INIT once P
  // is selected and the car is stopped).
  bool inP = out.mode == TCU_PARK && in.selector == SEL_P;
  if (out.mode == TCU_PARK && prevMode != TCU_PARK)
    engMs = 0;
  else if (engMs >= 0 && engMs < 0x7FFFFFF)
    engMs += TCU_TICK_MS;
  // The magnet is on for ParkMagMax (at most 1 s) after engaging, and only
  // while P is still selected: as soon as the driver asks to leave P the
  // pulse stops, because a release must never energise the magnet.
  // ParkMagMin (100 ms) is the shortest useful pulse; ParkMagMax is never
  // set below it in practice, and the output limiter in stm32_tcu.cpp
  // enforces the hard 1 s cap.
  int32_t magMax = cfg.parkMagMaxMs < PARK_MAG_LIMIT_MS ? cfg.parkMagMaxMs : PARK_MAG_LIMIT_MS;
  out.parkMagnet = cfg.parkCtrl && inP && engMs >= 0 && engMs < magMax;
}

// Bench test pulse of the park magnet (see tcu.h, ParkTestPulse).
bool ParkTestPulse::Tick(bool req) {
  // A fresh request (off -> on) always starts a new pulse, whatever an
  // earlier pulse or the park sequence did.
  if (req && !lastReq)
    limit.Tick(false, PARK_MAG_LIMIT_MS, 10); // reset the 1 s count
  lastReq = req;
  return limit.Tick(req, PARK_MAG_LIMIT_MS, 10);
}

// Park lock state for display from the mode and selector.
static uint8_t ParkStateOf(uint8_t mode, uint8_t selector) {
  switch (mode) {
  case TCU_PARK:
    return selector == SEL_P ? PARK_ENGAGED : PARK_RELEASING;
  case TCU_NEUTRAL:
    return selector == SEL_P ? PARK_ENGAGING : PARK_RELEASED;
  case TCU_ENGAGE:
  case TCU_DRIVE:
  case TCU_SHIFT:
    return PARK_RELEASED;
  default:
    return PARK_UNHELD;
  }
}

// Channel 7: K0 pressure, or the torque converter lock-up clutch (TCC).
void Tcu::Ch7(const TcuInputs &in) {
  int32_t p = 0;
  if (cfg.ch7Mode == CH7_K0) {
    p = cfg.k0P;
  } else if (cfg.ch7Mode == CH7_TCC) {
    // Lock-up only in a steady drive gear, never during a shift, gear-in
    // or in N/P, and never with a lock-up slip fault. Opens at once.
    bool can = out.mode == TCU_DRIVE && Gears::IsDriveGear(out.gear) &&
               out.gear != GEAR_R && out.gear >= cfg.tccMinGear && !in.tccFault;
    if (cfg.tccMode == TCCMODE_SCHEDULE) {
      // Schedule + PI on slip (tcc.h). Without an engine / motor speed
      // the slip is unknown: run on the start pressure and integrator only.
      TccConfig tc = cfg.tcc;
      tc.maxP = cfg.tccP;
      int32_t nMot = in.n_mot > 0 ? in.n_mot : in.n_t;
      p = tccCtl.Tick10ms(tc, can, out.gear, in.pedal, in.n_t, nMot);
      tccLocked = tccCtl.Closed();
    } else {
      // Simple: on / off input speeds, apply along tccRamp [I: TBD values].
      tccCtl.Reset();
      if (!can)
        tccLocked = false;
      else if (tccLocked ? in.n_t < cfg.tccOffRpm : in.n_t >= cfg.tccOnRpm)
        tccLocked = !tccLocked;
      if (tccLocked) {
        p = cfg.tccRamp > 0 ? out.pCh7 + cfg.tccRamp : cfg.tccP;
        if (p > cfg.tccP)
          p = cfg.tccP;
      }
    }
  } else {
    tccLocked = false;
  }
  out.pCh7 = p;
  out.tccLocked = tccLocked;
}

// Start a shift to the next gear, or hold if the pair has no calibration.
// Returns 0, or the ms still to wait when the shift had to wait for a
// clutch to drain.
int32_t Tcu::StartShift(const TcuInputs &in, int next) {
  int off, on;
  if (!Gears::SingleSwap(out.gear, next, off, on))
    return 0;
  // The on-coming clutch was released moments ago and is still draining
  // (KF_TENTLEER): wait for it rather than fill it on top of that.
  if (drainLeft[on] > 0)
    return drainLeft[on];
  SasInputs s = MakeSasInputs(in);
  int from = out.gear;
  out.target = (uint8_t)next;
  s.ndSyn = in.n_t - Gears::SyncSpeed(next, in.n_ab);
  if (sas.Start(from, next, off, on, cfg.sas, s))
    out.mode = TCU_SHIFT;
  return 0;
}

// The TCU mode machine, every 10 ms (safety checks first, outputs last).
void Tcu::Tick10ms(const TcuInputs &in) {
  // Input speed gradient, PT1 filtered (OEM T_FNGTGLS = 70 ms).
  if (firstTick) {
    lastNt = in.n_t;
    firstTick = false;
  }
  dntFilt = Pt1(dntFilt, (in.n_t - lastNt) * (1000 / TCU_TICK_MS),
                cfg.dntTauMs / TCU_TICK_MS + 1);
  lastNt = in.n_t;
  for (int c = 0; c < CL_COUNT; c++)
    if (drainLeft[c] > 0)
      drainLeft[c] -= TCU_TICK_MS;

  // ---- Faults -------------------------------------------------------
  // In plain words: a bad configuration, a valve driver fault, low battery
  // voltage or a gear ratio that does not match the selected gear (clutch
  // slipping or a speed sensor lying) all switch every valve off. With no
  // current the hydraulics fall back to their built-in limp gear, so the car
  // still has drive and cannot be put into two gears at once by software.
  if (out.mode != TCU_SAFE && out.mode != TCU_INIT) {
    if (in.configError)
      ForceSafe(TF_CONFIG);
    else if (in.driverFault)
      ForceSafe(TF_DRIVER);
    else if (cfg.uvLimit > 0 && in.vbat < cfg.uvLimit)
      ForceSafe(TF_UNDERVOLT);
  }
  if (out.mode == TCU_DRIVE && in.speedsValid) {
    gearErrMs = GearPlausible(in, out.gear) ? 0 : gearErrMs + TCU_TICK_MS;
    if (cfg.gearCheckMs > 0 && gearErrMs >= cfg.gearCheckMs)
      ForceSafe(TF_SPEED);
  } else {
    gearErrMs = 0;
  }

  // Safe state is only left on request (fault clear), with the causes gone,
  // the car (almost) stopped and the lever in N or P: never while driving.
  if (out.mode == TCU_SAFE) {
    ForceSafe((TcuFault)out.fault);
    out.parkState = PARK_UNHELD;
    bool causesGone = !in.configError && !in.driverFault &&
                      !(cfg.uvLimit > 0 && in.vbat < cfg.uvLimit);
    if (in.faultClear && causesGone && in.n_ab < 50 &&
        (in.selector == SEL_N || in.selector == SEL_P)) {
      out.fault = TF_NONE;
      out.mode = TCU_NEUTRAL;
      out.gear = out.target = GEAR_N;
    }
    PosOutput(in);
    prevMode = out.mode;
    return;
  }

  if (out.mode == TCU_INIT) {
    for (int c = 0; c < CL_COUNT; c++)
      out.p[c] = 0;
    out.pSys = 0;
    out.pCh7 = 0;
    out.nMotReq = 0;
    out.pzylI = 0;
    out.parkMagnet = false;
    out.parkState = PARK_UNHELD;
    out.safeOutputs = true;
    prevMode = out.mode;
    return;
  }
  out.safeOutputs = false;
  out.tqHold = false;
  int32_t shiftTq = 0;
  // CAN loss: without the VCU frames we do not know the torque or the
  // driver's intent, so no gear-in and no upshifts. With COMM_CANLOSS_MODE = hold
  // (default) the gear is kept and only steps down as the car slows, so it
  // can pull away again; with a neutral CAN loss mode stm32_tcu.cpp turns the
  // selector to N and the clutches open.
  bool canHold = !in.canOk && cfg.canLossMode == CANLOSS_HOLD;

  // Manual shifting: always in Manual; in Auto for tipOverrideMs after a
  // tip (the 12 V up/down inputs or the shifter tips). Never in VCU mode.
  bool tip = in.tipUp || in.tipDown;
  if (cfg.shiftMode == SHIFT_AUTO && cfg.tipOverrideMs > 0 && tip &&
      out.mode == TCU_DRIVE)
    tipLeft = cfg.tipOverrideMs;
  else if (tipLeft > 0 && (out.mode == TCU_DRIVE || out.mode == TCU_SHIFT))
    tipLeft -= TCU_TICK_MS;
  else if (out.mode != TCU_DRIVE && out.mode != TCU_SHIFT)
    tipLeft = 0;
  if (cfg.shiftMode != SHIFT_AUTO)
    tipLeft = 0;
  out.tipAuto = tipLeft > 0;
  bool manual = cfg.shiftMode == SHIFT_MANUAL || out.tipAuto;

  // ---- Mode logic ---------------------------------------------------
  bool wantN = in.selector == SEL_N || in.selector == SEL_P;
  int wantDir = in.selector == SEL_D ? GEAR_1 : (in.selector == SEL_R ? GEAR_R : GEAR_N);
  int32_t minLine = 0;
  uint8_t allowed = 0;
  out.parkInhibit = false;
  out.giGear = GEAR_N;
  // After R the car may roll backwards for a while. Remember that until it
  // has stopped or a forward gear is in. (Since 17 Dec 2026 the speed
  // sensors also report a direction, dirOut, from their pulse width; it is
  // not used here yet until it has been proven on the car.)
  if (out.gear == GEAR_R)
    revRoll = true;
  else if ((out.gear >= GEAR_1 && out.gear <= GEAR_8) ||
           Abs(in.n_ab) < (cfg.parkEngNab > 0 ? cfg.parkEngNab : 1))
    revRoll = false;

  switch (out.mode) {
  case TCU_PARK:
    out.gear = out.target = GEAR_N;
    fromPark = true;
    SetNeutral(in);
    allowed = CLUTCH_BIT(CL_B);
    out.parkWait = false;
    out.parkBrakeWait = false;
    if (in.selector == SEL_P) {
      pnMs = 0;
      relWaitMs = 0;
      out.parkRelTmo = false; // back in P: the next release starts afresh
      break;
    }
    // In plain words: the park pawl is pushed out by oil pressure, so the
    // TCU asks for line pressure and waits until the motor turns (pump
    // running) or the pressure is measured before it counts as released.
    // Until then the driver sees "waiting" and the car stays in P.
    // Leaving P: the lock comes out only with the motor turning or enough
    // measured pressure (11 Q9d), then T_VPARKSPPN to N.
    // The driver must also hold the footbrake (TIS release conditions:
    // brake pressed and R, D or N selected). Both have to stay true for the
    // whole P -> N delay, so 17 bar must be stable for that long.
    out.parkBrakeWait = cfg.parkNeedBrake && !in.brake;
    // Release only with the car stopped: the output shaft below ParkEngNab
    // (the same limit as for going into P).
    out.parkInhibit = cfg.parkEngNab > 0 && Abs(in.n_ab) >= cfg.parkEngNab;
    if (out.parkBrakeWait || out.parkInhibit) {
      // Entry checks not met: stay in P, nothing is timed, and the release
      // timeout starts afresh once they are.
      minLine = Cal::Active().global->p_sysminpsaus; // P_SYSMINPSAUS 17 bar
      out.parkWait = !ParkReleaseOk(cfg, in);
      pnMs = 0;
      relWaitMs = 0;
      out.parkRelTmo = false;
      break;
    }
    // In plain words: if the motor does not get up to speed (so there is
    // no oil pressure) within ParkRelTmo, stop asking for the speed and
    // the 17 bar and let the release go ahead anyway. This is what the OEM
    // does: KL_TPSYSCGPSAUS (2 s) runs only while leaving P with no
    // working park sensor (we have none), and when it runs out the EGS
    // stops voting for P_SYSMINPSAUS and accepts the release without
    // confirmation [C]. Only this speed / pressure wait is timed; the
    // brake and standstill checks above always apply.
    if (!out.parkRelTmo && !ParkReleaseOk(cfg, in)) {
      relWaitMs += TCU_TICK_MS;
      if (cfg.parkRelTmoMs > 0 && relWaitMs >= cfg.parkRelTmoMs)
        out.parkRelTmo = true; // goes ahead on timeout (ERR_PARKREL)
      else
        out.parkWait = true;
    }
    if (!out.parkRelTmo)
      minLine = Cal::Active().global->p_sysminpsaus; // P_SYSMINPSAUS 17 bar
    if (out.parkWait) {
      pnMs = 0;
      break;
    }
    pnMs += TCU_TICK_MS;
    if (pnMs >= cfg.pnDelayMs) {
      pnMs = 0;
      relMs = 0;
      npMs = 0;
      relWaitMs = 0;
      out.mode = TCU_NEUTRAL;
    }
    break;
  case TCU_NEUTRAL:
    out.gear = out.target = GEAR_N;
    SetNeutral(in);
    allowed = CLUTCH_BIT(CL_B);
    out.gearInWait = false;
    if (in.selector == SEL_P) {
      // In plain words: P is only engaged once the car has (almost) stopped.
      // Dropping the pawl into a turning output would be refused by the
      // pawl or break it, so above ParkEngKmh, or while the output shaft
      // still turns at ParkEngNab or more, the TCU stays in N: clutches
      // open, PZYL still holding the lock out. Once stopped, the OEM delay
      // runs and then PZYL and the magnet are switched off so the spring
      // pushes the pawl in.
      int32_t nab = Abs(in.n_ab);
      bool moving = (cfg.parkEngNab > 0 && nab >= cfg.parkEngNab) ||
                    (cfg.parkEngKmh > 0 && cfg.nabPerKmh > 0 &&
                     nab > cfg.parkEngKmh * cfg.nabPerKmh);
      if (moving) {
        npMs = 0;
        out.parkInhibit = true;
        break;
      }
      // N -> P after the OEM delay (from a drive range KL_TVPSEIN).
      npMs += TCU_TICK_MS;
      int32_t d = fromDrive ? Cal::Curve(Cal::Active().global->tvpsein, in.temp)
                            : Cal::Interp(npT, npMsTab, 4, in.temp);
      if (npMs >= d) {
        npMs = 0;
        fromDrive = false;
        out.mode = TCU_PARK;
        fromPark = true;
      }
      break;
    }
    npMs = 0;
    fromDrive = false;
    // No gear-in without the VCU frames, without a pressure source, or
    // (PumpFaultAct = Stop) with a pump fault.
    out.gearInWait = !wantN && (!PressureSource(in) ||
                                (in.pumpFault && cfg.pumpFaultAct == PUMPFAULT_STOP));
    // Pick the gear: 1st or R at standstill, a gear to suit the output
    // speed when rolling in D (GearInGear).
    {
      int gi = wantN ? GEAR_N : GearInGear(in, wantDir);
      out.giGear = (uint8_t)gi;
      if (gi != GEAR_N && in.canOk && !out.gearInWait &&
          engage.Start(gi, cfg.engage)) {
        out.mode = TCU_ENGAGE;
        out.target = (uint8_t)gi;
        out.tqHold = engage.TorqueHold(); // ask for 0 Nm from the first tick
      }
    }
    break;
  case TCU_ENGAGE:
    // N, P or a change of direction stops the gear-in. A rolling gear-in
    // into 2nd..7th keeps its gear even though the lever says "D" (GEAR_1).
    if (wantN || (out.target == GEAR_R) != (wantDir == GEAR_R)) {
      engage.Abort();
      fromDrive = in.selector == SEL_P;
      out.mode = TCU_NEUTRAL;
      SetNeutral(in);
      allowed = CLUTCH_BIT(CL_B);
      break;
    }
    minLine = out.target == GEAR_R ? Cal::Active().global->p_sysmin_r : Cal::Active().global->p_sysmin_d;
    minLine = Max(minLine, cfg.gearInMinP); // P_SYSMINIEP 8 bar
    // Park release needs 17 bar, unless it went ahead on timeout (the OEM
    // stops voting for it then, see TCU_PARK).
    if (fromPark && !out.parkRelTmo)
      minLine = Max(minLine, Cal::Active().global->p_sysminpsaus);
    {
      // Line pressure is adequate if the command can reach the OEM minimum
      // for gear-in (it cannot if LineMax is set below it).
      EngageInputs ei = {in.m_t, in.n_t, in.n_ab, in.temp, in.speedsValid,
                         LinePressure(in, minLine) >= minLine};
      engage.Tick(ei);
    }
    for (int c = 0; c < CL_COUNT; c++)
      out.p[c] = engage.Pressure(c);
    out.tqHold = engage.TorqueHold();
    out.giGear = out.target;
    allowed = Gears::ClutchMask(out.target) | CLUTCH_BIT(CL_B);
    if (engage.Done()) {
      out.gear = out.target;
      out.mode = TCU_DRIVE;
      fromPark = false;
      HoldGear(out.gear);
    }
    break;
  case TCU_DRIVE: {
    if (wantN || (out.gear == GEAR_R) != (wantDir == GEAR_R)) {
      // N, P or a change of direction: release everything and go via N.
      fromDrive = in.selector == SEL_P;
      out.mode = TCU_NEUTRAL;
      out.gear = out.target = GEAR_N;
      SetNeutral(in);
      allowed = CLUTCH_BIT(CL_B);
      break;
    }
    HoldGear(out.gear);
    allowed = Gears::ClutchMask(out.gear);
    int tgt = ChooseTarget(in, manual);
    // A tip that had to wait for a clutch to drain is carried out now.
    if (heldLeft > 0) {
      heldLeft -= TCU_TICK_MS;
      if (tgt == out.gear && manual)
        tgt = heldTarget;
    }
    out.target = (uint8_t)tgt;
    // Shifts need the VCU frames, except the downshifts COMM_CANLOSS_MODE = hold
    // makes as the car slows.
    if (tgt != out.gear && (in.canOk || (canHold && tgt < out.gear)) &&
        in.speedsValid) {
      int next = Gears::NextStep(out.gear, tgt);
      int32_t wait = StartShift(in, next);
      if (out.mode == TCU_SHIFT) {
        allowed = Gears::ClutchMask(sas.From()) | Gears::ClutchMask(sas.To());
        heldLeft = 0;
      } else if (wait > 0 && manual && heldLeft <= 0) {
        heldTarget = tgt;
        heldLeft = wait < TIP_HOLD_MAX_MS ? wait + TCU_TICK_MS : TIP_HOLD_MAX_MS;
      }
    }
    break;
  }
  case TCU_SHIFT:
    break;
  default:
    break;
  }

  if (out.mode == TCU_SHIFT) {
    if (in.selector == SEL_N || in.selector == SEL_P) {
      // Leaving the shift for neutral is always safe: open everything.
      sas.Abort();
      fromDrive = in.selector == SEL_P;
      out.mode = TCU_NEUTRAL;
      out.gear = out.target = GEAR_N;
      SetNeutral(in);
      allowed = CLUTCH_BIT(CL_B);
    } else {
      SasInputs s = MakeSasInputs(in);
      /* Soft aborts (proposal section 8). The speed sensors stopped
       * working, or the input speed flared well past its sync speed:
       *  - torque has not started to move yet: go BACK to the old gear
       *    (off-going clutch to full, on-coming drained), which is still
       *    holding the drive;
       *  - torque is already moving: go FORWARD into the new gear, as the
       *    OEM timeout does, because going back would drop the drive.
       * Hard faults (driver, interlock, battery, config) still go to the
       * safe state as before. */
      bool implausible = !in.speedsValid || sas.Out().flareRpm > SHIFT_ABORT_FLARE_RPM;
      if (implausible && !sas.TransferStarted()) {
        EndShiftAbortBack(in);
        allowed = Gears::ClutchMask(out.gear);
      } else {
        if (implausible && !sas.Out().timedOut) {
          sas.AbortForward();
          out.shiftRes = SHIFTRES_FORWARD;
        }
        sas.Tick(s);
        const SasOutputs &so = sas.Out();
        HoldGear(sas.From());
        out.p[sas.OffClutch()] = so.pKab;
        out.p[sas.OnClutch()] = so.pKzu;
        allowed = Gears::ClutchMask(sas.From()) | Gears::ClutchMask(sas.To());
        minLine = so.pSysMin;
        out.zKzu = so.zKzu;
        out.zKab = so.zKab;
        out.inertia = so.inertia;
        out.gls = so.gls;
        int32_t tq = so.tqDelta;
        if (cfg.tqInterv == 0 || (cfg.tqInterv == 1 && !sas.IsUpshift()))
          tq = 0;
        // VCU frames (0x300) lost mid-shift: finish the shift, ask for nothing.
        if (!in.canOk)
          tq = 0;
        out.fastMask = so.fastFill ? CLUTCH_BIT(sas.OnClutch()) : 0;
        out.shiftMs = so.shiftMs;
        out.slipMs = so.slipMs;
        out.flareRpm = so.flareRpm;
        out.mtHyd = so.mtHyd;
        shiftTq = tq;
        tqRamp = tq; // ramped out from here if the shift ends now
        tqRampStep = 0;
        if (so.done) {
          if (out.shiftRes != SHIFTRES_FORWARD)
            out.shiftRes = so.timedOut ? SHIFTRES_TIMEOUT : SHIFTRES_OK;
          // The off-going clutch now drains (KF_TENTLEER lockout).
          drainLeft[sas.OffClutch()] = DrainMs(sas.OffClutch(), in);
          out.fastMask = 0;
          out.gear = (uint8_t)sas.To();
          out.mode = TCU_DRIVE;
          HoldGear(out.gear);
          allowed = Gears::ClutchMask(out.gear);
          int steps = cfg.tqRampMs / TCU_TICK_MS;
          tqRampStep = steps > 0 ? (tqRamp + (tqRamp > 0 ? steps - 1 : -(steps - 1))) / steps : tqRamp;
        }
      }
    }
  }
  if (out.mode != TCU_SHIFT) {
    out.fastMask = 0;
    out.inertia = false;
    out.zKzu = 0;
    out.zKab = 0;
    out.gls = 0;
    out.coast = false;
  } else {
    out.coast = sas.IsCoast();
  }

  // ---- Torque intervention, ramped out after the shift (T_RAMEE) ------
  if (out.mode == TCU_SHIFT) {
    out.tqDelta = shiftTq;
  } else if (tqRamp != 0) {
    int32_t next = tqRamp - (tqRampStep != 0 ? tqRampStep : tqRamp);
    if ((tqRamp > 0 && next < 0) || (tqRamp < 0 && next > 0))
      next = 0;
    tqRamp = next;
    out.tqDelta = tqRamp;
  } else {
    out.tqDelta = 0;
  }

  // ---- Q030 Hotmode thermal protection (127-137 degC) -----------------
  UpdateHotmode(in);

  // ---- Line pressure --------------------------------------------------
  out.pSys = LinePressure(in, minLine);
  // COMM_CANLOSS_MODE = hold: hold the gear at high line pressure so nothing slips.
  out.canLossHold = canHold && (out.mode == TCU_DRIVE || out.mode == TCU_SHIFT);
  if (out.canLossHold)
    out.pSys = cfg.lineMax;
  out.engPhase = engage.Phase();
  out.parkRequest = out.mode == TCU_PARK && in.n_ab < 5;
  ParkOutputs(in);
  out.parkState = ParkStateOf(out.mode, in.selector);
  Ch7(in);

  // ---- Interlock: last check before anything reaches the valves ------
  InterlockInput il;
  // Checked on the coil currents the EDS layer will be given for these
  // pressures (targets, before slew and dither).
  for (int c = 0; c < CL_COUNT; c++)
    il.current[c] = CommandCurrent(c, out.p[c], in.temp);
  il.openLow = cfg.ilOpenLow;
  il.openHigh = cfg.ilOpenHigh;
  il.allowedMask = allowed;
  il.shifting = out.mode == TCU_SHIFT;
  InterlockResult r = Interlock::Check(il);
  out.interlock = (uint8_t)r;
  out.applied = Interlock::AppliedMask(il);
  if (r != IL_OK)
    ForceSafe(TF_INTERLOCK);
  PosOutput(in);
  prevMode = out.mode;
  tqLat.Tick(out.tqDelta, in.m_t, TCU_TICK_MS);
  out.tqLatMs = tqLat.Result();
}

/* Abort back: the shift stops, the old gear's clutches go back to full
 * (HoldGear), the on-coming clutch is drained and may not be re-filled
 * until KF_TENTLEER has passed. Torque request ramps out as usual. */
void Tcu::EndShiftAbortBack(const TcuInputs &in) {
  int on = sas.OnClutch();
  int from = sas.From();
  sas.Abort();
  out.shiftRes = SHIFTRES_BACK;
  out.fastMask = 0;
  drainLeft[on] = DrainMs(on, in);
  out.mode = TCU_DRIVE;
  out.gear = out.target = (uint8_t)from;
  HoldGear(from);
  int steps = cfg.tqRampMs / TCU_TICK_MS;
  tqRampStep = steps > 0 ? (tqRamp + (tqRamp > 0 ? steps - 1 : -(steps - 1))) / steps : tqRamp;
}

/* Drain time of a clutch, ms (KF_TENTLEER_A..E over ATF temperature x
 * input speed). Stationary brakes A/B are flat over RPM, while rotating
 * clutches C/D/E retain oil longer at higher RPM due to centrifugal force
 * (e.g. clutch E reaches 10 s at -40 degC / 9000 rpm vs 520 ms warm). */
int32_t Tcu::DrainMs(int clutch, const TcuInputs &in) const {
  if (clutch < 0 || clutch >= CL_COUNT)
    return 0;
  int32_t nt = in.n_t > 0 ? in.n_t : 0;
  return Cal::Map(Cal::Clutch()[clutch].tentleer, in.temp, nt);
}

/* Q030 ATF over-temperature hotmode (D_c_TOilCCHot1_Th = 130 C,
 * CGT_HOTMODE = 133 C, CGT_HMME = 137 C, KL_MHOTMODEMAX_R, 1..8).
 * Gears 5-7 are the most thermally sensitive and begin derating at 127 C
 * (down to 200 Nm by 130 C). A 3 degC exit hysteresis prevents chatter,
 * and M_HOTMODEMAXDEC/INC (5 Nm per 10 ms tick) ramp the cap smoothly.
 * If the ATF sensor is faulted or out of physical range, hotmode stays
 * off so a broken sensor cannot cause a spurious torque cut. */
void Tcu::UpdateHotmode(const TcuInputs &in) {
  static const int32_t HOTMODE_HYST_C = 3;
  static const int32_t HOTMODE_G567_TH_C = 127;
  if (in.tempFault || in.temp < -60 || in.temp > 200) {
    hotMode = HOTMODE_OFF;
    hotTqCap = 0;
    out.hotMode = HOTMODE_OFF;
    out.hotTqCap = 0;
    return;
  }
  const GlobalCal &g = *Cal::Active().global;
  int gearIdx = -1;
  if (out.gear == GEAR_R)
    gearIdx = 0;
  else if (out.gear >= GEAR_1 && out.gear <= GEAR_8)
    gearIdx = (int)out.gear;
  bool g567 = (gearIdx >= 5 && gearIdx <= 7);
  int32_t warnTh = g567 ? HOTMODE_G567_TH_C : g.c_toil_hot1;

  // Escalate immediately above each threshold; clear only after 3 degC drop.
  if (in.temp >= g.cgt_hmme)
    hotMode = HOTMODE_TORQUE_CUT;
  else if (in.temp >= g.cgt_hotmode) {
    if (hotMode < HOTMODE_ACTIVE || in.temp <= g.cgt_hmme - HOTMODE_HYST_C)
      hotMode = HOTMODE_ACTIVE;
  } else if (in.temp >= warnTh) {
    if (hotMode < HOTMODE_WARN || in.temp <= g.cgt_hotmode - HOTMODE_HYST_C)
      hotMode = HOTMODE_WARN;
  } else if (in.temp <= warnTh - HOTMODE_HYST_C) {
    hotMode = HOTMODE_OFF;
  }

  bool driving = (out.mode == TCU_DRIVE || out.mode == TCU_SHIFT);
  bool capActive = driving && gearIdx >= 0 &&
                   (hotMode >= HOTMODE_ACTIVE || (g567 && hotMode >= HOTMODE_WARN));
  int32_t dec = g.m_hotmode_dec > 0 ? g.m_hotmode_dec : 5;
  int32_t inc = g.m_hotmode_inc > 0 ? g.m_hotmode_inc : 5;

  if (capActive) {
    int32_t target = Cal::Curve(Cal::HotmodeMax()[gearIdx], in.temp);
    if (hotTqCap <= 0) {
      // Enter smoothly from current motor torque (never jump above it or below target).
      hotTqCap = in.m_t > target ? in.m_t : target;
    }
    if (hotTqCap > target) {
      hotTqCap -= dec;
      if (hotTqCap < target)
        hotTqCap = target;
    } else if (hotTqCap < target) {
      hotTqCap += inc;
      if (hotTqCap > target)
        hotTqCap = target;
    }
  } else if (hotTqCap > 0) {
    if (!driving) {
      hotTqCap = 0;
    } else {
      int32_t release = in.m_t > 500 ? in.m_t : 500;
      hotTqCap += inc;
      if (hotTqCap >= release)
        hotTqCap = 0;
    }
  }

  // Apply the torque cap via out.tqDelta (sent on CAN 0x301 bytes 4-5).
  if (hotTqCap > 0 && driving && in.canOk && in.m_t > hotTqCap) {
    int32_t hotDelta = hotTqCap - in.m_t; // negative Nm reduction request
    if (hotDelta < out.tqDelta)
      out.tqDelta = hotDelta;
  }
  out.hotMode = hotMode;
  out.hotTqCap = hotTqCap;
}

/* POS valve rule (Damien, 13 Dec 2026; his 2 Dec bench: POS on with C/D/E
 * unpowered locks 6th, POS off blocks the clutch feeds):
 *  - on whenever a gear is being engaged, held or shifted;
 *  - in the SAFE state it stays on while the output shaft turns (or its
 *    speed is not known), so the limp gear is 6th as the README describes,
 *    and drops once the car has stopped; once off it stays off;
 *  - off in P, N and INIT.
 * Like the park-lock rule, a fault can never switch it off mid-drive. */
void Tcu::PosOutput(const TcuInputs &in) {
  switch (out.mode) {
  case TCU_ENGAGE:
  case TCU_DRIVE:
  case TCU_SHIFT:
    out.posOn = true;
    break;
  case TCU_SAFE:
    out.posOn = out.posOn && (!in.speedsValid || in.n_ab >= POS_HOLD_NAB_RPM);
    break;
  default:
    out.posOn = false;
    break;
  }
  /* 330e bistable park lock (ParkCtrl on): POS is the valve that pushes
   * the park piston out of Park, so it is on whenever Park is not
   * selected - in N, while leaving P, and in gear-in, drive and shifts -
   * and off in P and while P is selected (the N -> P delay, or P held
   * off while still moving). With ParkCtrl off the rule above stays. */
  if (cfg.parkCtrl)
    out.posOn = in.selector != SEL_P;
}

// Allow an output on for at most maxMs per request (see tcu.h).
bool OnTimeLimit::Tick(bool request, int32_t maxMs, int32_t tickMs) {
  if (!request) {
    onMs = 0;
    return false;
  }
  if (onMs >= maxMs)
    return false;
  onMs += tickMs;
  return true;
}

// Footbrake from the ParkBrake source (see tcu.h).
bool FootbrakeFrom(int src, bool canOk, bool canBrake, bool paramBrake,
                   bool pinFitted, bool pinBrake) {
  switch (src) {
  case PARKBRAKE_PARAM:
    return paramBrake;
  case PARKBRAKE_BYPASS:
    return true;
  case PARKBRAKE_INPUT:
    return pinFitted && pinBrake;
  default: // PARKBRAKE_CAN
    return canOk && canBrake;
  }
}

// Change state only after n equal samples that differ from it.
bool Debounce::Tick(bool raw, int n) {
  if (raw == state) {
    count = 0;
  } else if (++count >= n) {
    state = raw;
    count = 0;
  }
  return state;
}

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
#ifndef TCU_H
#define TCU_H

#include "engage.h"
#include "gears.h"
#include "interlock.h"
#include "sas.h"
#include "tcc.h"
#include <stdint.h>

/* TCU top-level state machine, run every 10 ms.
 *
 * It decides the target gear, runs the gear-in (engage.h) and shift
 * (sas.h) sequences, works out line pressure, and checks the interlock.
 * Its outputs are pressures per element plus line pressure; the caller
 * turns those into currents (eds.h) and sends them to the TLE92466ED drivers.
 *
 * Nothing here touches hardware or parameters, so it runs in the host
 * unit tests. stm32_tcu.cpp copies parameters into TcuConfig and sensor
 * readings into TcuInputs.
 */

enum TcuMode
{
   TCU_INIT = 0,   // waiting for the drivers to come up
   TCU_PARK,       // selector P: elements open, park lock requested
   TCU_NEUTRAL,    // selector N: B pre-filled, others open
   TCU_ENGAGE,     // N -> 1 or N -> R running
   TCU_DRIVE,      // in gear
   TCU_SHIFT,      // single-swap shift running
   TCU_SAFE,       // fault: every coil at 0 A -> mechanical 6th + max line
};

/// Park lock as the TCU drives it (spot value parkSt). Not a sensor
/// reading: park_in / notpark_in are separate.
/// Longest the park-hold magnet may be on per energise, ms (OEM 1 s [C]).
/// It only latches the piston after a release; it is never used to hold
/// N with no oil pressure (TIS describes that, we do not support it).
#define PARK_MAG_LIMIT_MS 1000
/// Leaving P counts the motor as fast enough at ParkRelRpm less this many
/// rpm. The TCU asks the VCU for exactly ParkRelRpm, so a motor that
/// settles a few rpm under its target would otherwise keep P in for ever.
/// Why 25 rpm is safe: on the OEM mechanical pump curve KL_PPUMPE_SYS [C]
/// (7.2 bar at 250 rpm, 20 bar at 800 rpm) 17 bar is reached at about
/// 671 rpm, so 700 - 25 = 675 rpm still makes the release pressure.
/// A control tolerance, not a measured value.
#define PARK_REL_BAND_RPM 25

enum ParkState
{
   PARK_ENGAGED = 0,   // in P
   PARK_RELEASING = 1, // leaving P: waiting for the source / P->N delay
   PARK_RELEASED = 2,  // out of P (330e: held out by the bistable detent)
   PARK_ENGAGING = 3,  // N -> P delay running
   PARK_UNHELD = 4,    // INIT / SAFE: POS, PZYL and magnet off
};

enum Selector
{
   SEL_P = 0,
   SEL_R = 1,
   SEL_N = 2,
   SEL_D = 3,
};

/// Mode parameter: who picks the gear in D.
enum TcuShiftMode
{
   SHIFT_AUTO = 0,   // TCU picks the gear on simple input-speed thresholds
   SHIFT_MANUAL = 1, // driver tips up/down on the shifter (tipUp/tipDown)
   SHIFT_VCU = 2,    // the VCU requests a gear over CAN1 (gearReq)
};

enum TcuFault
{
   TF_NONE = 0,
   TF_INTERLOCK = 1,   // interlock rejected a command
   TF_DRIVER = 2,      // driver chip fault on a pressure valve
   TF_UNDERVOLT = 3,   // battery below the load-off threshold
   TF_SPEED = 4,       // speed sensors disagree with the engaged gear
   TF_CONFIG = 5,      // valve map or driver configuration invalid
};

struct TcuConfig
{
   SasConfig sas;
   EngageConfig engage;
   uint8_t shiftMode;     // Mode (TcuShiftMode)
   int32_t applyP;        // pressure command for an applied element, mbar
   int32_t lineOffset;    // added to the OEM line pressure, mbar
   int32_t lineMax;       // ceiling on line pressure, mbar
   int32_t engageMaxNab;  // N -> D engages 1st at or below this output
                          // speed and a higher gear above it (see
                          // Tcu::GearInGear); R never above it, rpm
   int32_t autoUpRpm;     // Auto: upshift above this input speed
   int32_t autoDownRpm;   // Auto (and Manual protection): downshift if the
                          // input speed falls below this
   int32_t manMaxRpm;     // Manual: refuse a tip down that would put the
                          // input above this, rpm
   int32_t manMinRpm;     // Manual: refuse a tip up that would put the
                          // input below this, rpm
   int32_t uvLimit;       // loads off below this, mV (OEM 7400)
   int32_t gearCheckPct;  // allowed n_t/n_ab ratio error in gear, %
   int32_t gearCheckMinNab; // gear check only above this output speed, rpm
   int32_t gearCheckMs;   // ratio error must last this long
   int32_t tqRampMs;      // torque intervention ramp-out (OEM T_RAMEE = 100 ms)
   int32_t dntTauMs;      // input speed gradient filter (OEM T_FNGTGLS = 70 ms)
   uint8_t topGear;       // highest gear allowed (1..8)
   uint8_t tqInterv;      // 0 = no torque intervention, 1 = upshifts, 2 = both
   uint8_t canLossMode;   // CanLossMode: what to do when the VCU frames stop
   // Interlock, on commanded coil currents (see interlock.h)
   int32_t ilOpenLow;     // A/B open below this, 0.1 mA (Ian: 60 mA)
   int32_t ilOpenHigh;    // C/D/E open above this, 0.1 mA (Ian: 790 mA)
   int32_t iMax;          // coil current ceiling, 0.1 mA (same as the EDS layer)
   bool tempCorrection;   // EDS temperature correction on (same as the EDS layer)

   // Park lock (Ian, 330E_LIN_OIL_PUMP.md 11 Q9d / 12.1). Leaving P waits
   // until the motor turns at parkRelRpm (less PARK_REL_BAND_RPM) or the
   // measured line pressure reaches the calibration's P_SYSMINPSAUS
   // (17 bar); the motor speed is asked for (nMotReq) while waiting and
   // for parkRelHoldMs after the release. parkRelRpm = 0 skips the wait.
   // If the wait lasts parkRelTmoMs the TCU stops asking for the speed and
   // the 17 bar and releases anyway, as the OEM does (see parkRelTmo).
   int32_t parkRelRpm;    // KL_NMINEMPARKSP_LLS_HAS 700 rpm [C]
   int32_t parkRelHoldMs; // T_NMINEMPAUS_LLS_HAS 2000 ms [C]
   int32_t parkRelTmoMs;  // KL_TPSYSCGPSAUS 2000 ms [C], 0 = wait for ever
   int32_t pnDelayMs;     // P -> N state delay, T_VPARKSPPN 150 ms [C]
   bool parkCtrl;         // drive POS and the park magnet for the 330e
                          // bistable park lock (off = stub, outputs stay off)
   int32_t pzylI;         // no longer used for the outputs: the 330e has no
                          // separate PZYL coil (kept so saved sets still load)
   int32_t parkMagMinMs;  // park magnet on at least (100 ms [C])
   int32_t parkMagMaxMs;  // and at most (1000 ms [C]) per Park engage; capped
                          // at PARK_MAG_LIMIT_MS whatever the parameter says
   // Park engage (TIS cross-check T.3 / T.4). N -> P only once the car is
   // below parkEngKmh (TIS: never above 5 km/h) AND the output shaft is
   // below parkEngNab (OEM N_ABBRTVPSEIN 5 rpm [C], the stricter of the
   // two). Until then the TCU stays in N with PZYL still energised.
   int32_t parkEngKmh;    // km/h, 0 = no km/h check
   int32_t nabPerKmh;     // output rpm per km/h (axle ratio and tyre [I])
   int32_t parkEngNab;    // rpm output speed, 0 = no rpm check
   // Park release needs the footbrake (TIS: footbrake + R/D/N). false =
   // bypassed (bench only).
   bool parkNeedBrake;

   // Gear-in (11 Q9d): minimum line pressure, and a pressure source: the
   // pump has delivered for gearInPumpMs or the motor turns at gearInMotRpm
   // [I]. Both 0 = no source check.
   int32_t gearInMinP;    // P_SYSMINIEP 8000 mbar [C]
   int32_t gearInPumpMs;  // 1000 ms [I]
   int32_t gearInMotRpm;  // [I]

   // LIN pump fault reaction (11 Q9a), PumpFaultAct.
   uint8_t pumpFaultAct;  // PumpFaultAction
   int32_t pumpFaultRpm;  // minimum motor speed to ask for (500-700 [I])

   // Shift up / down inputs in Auto: a tip shifts one gear and keeps
   // Auto off for this long (0 = tips ignored in Auto).
   int32_t tipOverrideMs;

   // Channel 7 (K0 / TCC slot), see calset.h Ch7Mode.
   uint8_t ch7Mode;       // resolved: CH7_TCC, CH7_K0 or CH7_OPEN
   int32_t k0P;           // K0 mode pressure, mbar (0 = open: no engine)
   int32_t tccP;          // TCC lock-up pressure, mbar (TBD)
   int32_t tccOnRpm;      // lock above this input speed (TBD)
   int32_t tccOffRpm;     // open below this input speed (TBD)
   uint8_t tccMinGear;    // lowest gear with lock-up (TBD)
   int32_t tccRamp;       // apply ramp, mbar per 10 ms (TBD)
   uint8_t tccMode;       // TCCMODE_SIMPLE (the rule above) or TCCMODE_SCHEDULE
   TccConfig tcc;         // TCCMODE_SCHEDULE settings (tcc.h); maxP = tccP

   // DriveMode Track (drivemode.h): no Auto upshift on lift-off.
   bool noLiftUpshift;
   int32_t liftTqNm;      // input torque at or below this counts as lift-off
};

/// PumpFaultAct parameter: what the TCU does on a LIN pump fault class.
enum PumpFaultAction
{
   PUMPFAULT_REPORT = 0, // report only (default)
   PUMPFAULT_MOTOR = 1,  // ask the VCU for pumpFaultRpm in P/N (clutches
                         // open) so the mechanical pump makes pressure
   PUMPFAULT_STOP = 2,   // no new gear-in until the fault is gone
};

enum CanLossMode
{
   CANLOSS_NEUTRAL = 0, // drop to neutral
   CANLOSS_HOLD = 1,    // default (Damien, 2026-11-23): hold the gear at
                        // LineMax, no upshifts, step down as the car slows
};

struct TcuInputs
{
   int32_t m_t;       // Nm, actual input torque from the inverter
   int32_t n_t;       // rpm, input speed
   int32_t n_ab;      // rpm, output speed
   int32_t n_mot;     // rpm, motor speed (for line pressure maps)
   int32_t temp;      // degC
   int32_t vbat;      // mV
   uint8_t selector;  // Selector
   uint8_t gearReq;   // SHIFT_VCU: requested gear 1..8, 0 = hold
   bool tipUp;        // SHIFT_MANUAL: one-shot tip up from the shifter
   bool tipDown;      // SHIFT_MANUAL: one-shot tip down from the shifter
   bool canOk;        // torque/request frames arriving
   bool speedsValid;  // input and output speed sensors working
   bool driverFault;  // a pressure valve driver reported a fault
   bool configError;  // valve map invalid
   bool faultClear;   // request to leave TCU_SAFE (only at standstill)
   uint8_t manualGear; // SHIFT_MANUAL: gear picked with ManualGear, 1..8,
                       // 0 = none (tips only)
   int32_t pMeas;     // measured line pressure, mbar, < 0 = no sensor
   int32_t pumpDeliverMs; // LIN pump delivering this long, ms (0 = not)
   bool pumpFault;    // LIN pump reports a fault class
   int32_t pedal;     // accelerator pedal, % (TCC schedule)
   bool tccFault;     // lock-up slip fault: keep the TCC open
   bool brake;        // footbrake pressed (VCU CAN or BrakeIn parameter)
   bool tempFault;    // ATF temp sensor open/short/invalid: disable hotmode
};

struct TcuOutputs
{
   int32_t p[CL_COUNT]; // per element, mbar
   int32_t pSys;        // line pressure, mbar
   int32_t tqDelta;     // torque intervention request to the inverter, Nm
   uint8_t mode;        // TcuMode
   uint8_t gear;        // engaged gear (enum Gear)
   uint8_t target;      // gear being aimed for
   uint8_t zKzu, zKab;  // OEM state numbers of the running shift
   uint8_t engPhase;    // EngagePhase
   uint8_t fault;       // TcuFault (latched)
   uint8_t interlock;   // last InterlockResult
   uint8_t applied;     // CLUTCH_BIT mask of clutches not open (interlock)
   bool parkRequest;    // park lock should be engaged
   bool safeOutputs;    // caller must switch every coil off
   bool tqHold;         // gear-in: hold motor torque near 0 until clamped
   bool canLossHold;    // CAN lost, holding the gear (COMM_CANLOSS_MODE = hold)
   bool coast;          // the running shift is a coast (negative torque) shift
   int32_t tSyn;        // predicted ms to sync, for logging
   int32_t gls;         // GLS correction, mbar
   int32_t pCh7;        // channel 7 (K0 / TCC) pressure, mbar
   int32_t nMotReq;     // minimum motor speed asked of the VCU, rpm (0 = none)
   int32_t pzylI;       // park cylinder valve current, 0.1 mA
   bool parkMagnet;     // park-hold magnet on
   bool parkWait;       // leaving P, waiting for motor speed or pressure
   bool parkBrakeWait;  // leaving P, waiting for the footbrake
   bool parkInhibit;    // P selected but the car still moves: held in N;
                        // or leaving P with the output shaft turning
   bool parkRelTmo;     // the last release went ahead on timeout (no motor
                        // speed or pressure in time); cleared back in P
   bool tipAuto;        // Auto with a tip override running
   bool gearInWait;     // gear-in held: no pressure source yet
   uint8_t giGear;      // gear chosen for gear-in from N (GEAR_N = none or
                        // waiting, e.g. R while the car still moves)
   bool inertia;        // the running shift is in its inertia phase
   uint8_t parkState;   // ParkState
   bool tccLocked;      // TCC lock-up commanded closed
   /* POS valve on. With ParkCtrl off: on in gear-in, drive and shifts.
    * With ParkCtrl on (330e bistable park lock) POS is also the valve that
    * pushes the park piston out, so it is on whenever Park is not selected
    * (N, gear-in, drive, shifts, and while leaving P) and off in P and
    * while P is selected. In the safe state it
    * STAYS on while the car moves (Damien, 13 Dec 2026: the limp gear is
    * 6th, which needs POS) and drops once the car has stopped. */
   bool posOn;
   uint8_t fastMask;    // CLUTCH_BIT of a clutch in its quick fill (no slew)
   uint8_t shiftRes;    // ShiftResult of the last shift
   int32_t shiftMs;     // ms into the running (or last) shift
   int32_t slipMs;      // measured slip time of the last shift, ms
   int32_t flareRpm;    // input-speed overshoot of the last shift, rpm
   int32_t mtHyd;       // torque latched for the maps of the last shift, Nm
   int32_t tqLatMs;     // measured torque request -> motor response delay, ms
   uint8_t hotMode;     // HotModeState (Q030 ATF over-temp protection)
   int32_t hotTqCap;    // active hotmode torque ceiling, Nm (0 = uncapped)
};

/// Q030 ATF over-temperature hotmode state (D_c_TOilCCHot1_Th / CGT_HOTMODE / CGT_HMME).
enum HotModeState
{
   HOTMODE_OFF = 0,        // normal ATF temperature
   HOTMODE_WARN = 1,       // >= 130 degC (or >= 127 degC in gears 5..7)
   HOTMODE_ACTIVE = 2,     // >= 133 degC (CGT_HOTMODE)
   HOTMODE_TORQUE_CUT = 3, // >= 137 degC (CGT_HMME)
};

/// How the last shift ended (spot value shiftRes).
enum ShiftResult
{
   SHIFTRES_OK = 0,       // finished normally
   SHIFTRES_TIMEOUT = 1,  // ran past KL_TMAXCG, finished by the timeout ramp
   SHIFTRES_BACK = 2,     // aborted back to the old gear (before torque transfer)
   SHIFTRES_FORWARD = 3,  // aborted forward into the new gear (after it)
   SHIFTRES_SAFE = 4,     // a hard fault put the TCU into the safe state
};

/* Soft abort limits [Sam]. A shift is aborted when the speed sensors stop
 * working or the input speed flares more than this past its sync speed.
 * Ian's adaptation tolerates 150-175 rpm of flare before it corrects;
 * twice that is clearly wrong. Below the POS hold speed (output rpm) the
 * car counts as stopped for the POS rule in the safe state (the same 50
 * rpm the park-hold rule uses). */
#define SHIFT_ABORT_FLARE_RPM 350
#define POS_HOLD_NAB_RPM 50

/// One energise of an output never lasts longer than maxMs: after that it
/// is switched off and stays off until the request goes away and comes
/// back. Used on the park magnet so a stuck request (or the bench test)
/// cannot cook the coil or pretend to hold N without oil pressure.
/// Where the footbrake for the park release comes from (ParkBrake).
/// Bypass is for the bench only: on a car the lock must not come out
/// without the brake.
enum ParkBrakeSrc
{
   PARKBRAKE_CAN = 0,    // VCU frame byte 6 bit 2 (lost with CAN)
   PARKBRAKE_PARAM = 1,  // the BrakeIn parameter
   PARKBRAKE_BYPASS = 2, // not asked for at all
   PARKBRAKE_INPUT = 3   // the 12 V brake switch input (PD1)
};

/// Footbrake state for the TCU from the selected source. canOk: the VCU
/// frame is arriving. pinFitted: the brake input exists; without it the
/// Input source always reads "not pressed", so P stays in rather than
/// coming out without a brake signal.
bool FootbrakeFrom(int src, bool canOk, bool canBrake, bool paramBrake,
                   bool pinFitted, bool pinBrake);

/// A switch input that must read the same for n samples in a row before
/// its state changes (contact bounce). Starts released.
class Debounce
{
public:
   Debounce() : state(false), count(0) {}
   bool Tick(bool raw, int n);
   bool State() const { return state; }

private:
   bool state;
   int count;
};

class OnTimeLimit
{
public:
   OnTimeLimit() : onMs(0) {}
   /// Call every tickMs; returns whether the output may be on now.
   bool Tick(bool request, int32_t maxMs, int32_t tickMs);

private:
   int32_t onMs;
};

/** Bench pulse for the park magnet (ParkHoldTest), every 10 ms.
 *
 * Why this exists: the old code fed the park sequence request and the
 * ParkHoldTest request into ONE OnTimeLimit. That limiter switches off
 * after 1 s and stays off until its request drops to false. So once the
 * test had been left on for more than 1 s, or the sequence had just used
 * the magnet, a later ParkHoldTest could find the limiter already timed
 * out and PHOLD stayed at 0 mA. Here the bench test has its own limiter
 * and every change from "not requested" to "requested" starts a fresh
 * pulse of at most PARK_MAG_LIMIT_MS. Pure logic, tested on the host. */
class ParkTestPulse
{
public:
   ParkTestPulse() : limit(), lastReq(false) {}
   /// req = ParkHoldTest on and allowed (standstill in P or N, not safe).
   /// Returns true while PHOLD should be on for the test.
   bool Tick(bool req);

private:
   OnTimeLimit limit;
   bool lastReq;
};

class Tcu
{
public:
   Tcu();
   void Configure(const TcuConfig &c) { cfg = c; }
   /// The drivers are up; leave TCU_INIT.
   void Ready() { if (out.mode == TCU_INIT) out.mode = TCU_NEUTRAL; }
   void Tick10ms(const TcuInputs &in);
   /// Enter the safe state from outside (e.g. driver ISR).
   void ForceSafe(TcuFault f);
   const TcuOutputs &Out() const { return out; }

   /// Coil current the EDS layer will be given for a pressure, 0.1 mA.
   int32_t CommandCurrent(int clutch, int32_t p_mbar, int32_t temp) const;

private:
   void SetNeutral(const TcuInputs &in);
   void HoldGear(int gear);
   int32_t LinePressure(const TcuInputs &in, int32_t minP) const;
   int ChooseTarget(const TcuInputs &in, bool manual) const;
   void ParkOutputs(const TcuInputs &in);
   void Ch7(const TcuInputs &in);
   bool PressureSource(const TcuInputs &in) const;
   int32_t StartShift(const TcuInputs &in, int next);
   void EndShiftAbortBack(const TcuInputs &in);
   void PosOutput(const TcuInputs &in);
   int32_t DrainMs(int clutch, const TcuInputs &in) const;
   void UpdateHotmode(const TcuInputs &in);
   SasInputs MakeSasInputs(const TcuInputs &in);
   bool GearPlausible(const TcuInputs &in, int gear) const;
   int GearInGear(const TcuInputs &in, int wantDir) const;

   TcuConfig cfg;
   TcuOutputs out;
   SasShift sas;
   Engage engage;
   int32_t dntFilt;     // rpm/s, filtered
   int32_t lastNt;
   int32_t ndSynFilt;   // filtered d(ndSyn)/dt, rpm/s
   int32_t lastNdSyn;
   int32_t tqRamp;      // torque intervention being ramped out
   int32_t tqRampStep;
   int32_t gearErrMs;
   bool firstTick;
   bool fromPark;      // engaging out of P: hold 17 bar line for the park release
   int32_t pnMs;       // ms into the P -> N release
   int32_t npMs;       // ms into the N -> P delay
   int32_t relMs;      // ms since the last park release (-1 = none yet)
   int32_t engMs;      // ms since Park was engaged (-1 = not engaged yet)
   uint8_t prevMode;   // mode at the end of the previous tick
   int32_t relWaitMs;  // ms spent waiting for motor speed / pressure in P
   int32_t tipLeft;    // ms of tip override left (Auto)
   bool fromDrive;     // the N -> P delay started from a drive range
   bool revRoll;       // R was engaged and the car has not stopped since
   bool tccLocked;
   Tcc tccCtl;         // scheduled lock-up control (TccMode = Schedule)
   /* Drain lockout (KF_TENTLEER): ms until each clutch has drained after
    * it was released. A shift that would re-apply a clutch still draining
    * waits, so it is not filled on top of the oil that is leaving. */
   int32_t drainLeft[CL_COUNT];
   TqLatency tqLat;    // measures the torque request -> response delay
   int heldTarget;     // a tip that had to wait for a clutch to drain
   int32_t heldLeft;   // how much longer that tip is kept, ms
   uint8_t hotMode;    // HotModeState with hysteresis
   int32_t hotTqCap;   // ramped hotmode torque ceiling, Nm (0 = uncapped)
};

/* A manual tip that arrives while the clutch it needs is still draining
 * is kept this long (ms) and then carried out, rather than lost. [Sam] */
#define TIP_HOLD_MAX_MS 500

#endif // TCU_H

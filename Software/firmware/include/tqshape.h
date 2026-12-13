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
#ifndef TQSHAPE_H
#define TQSHAPE_H

#include <stdint.h>
#include "cal_330e.h"

/* Torque request shaping for one shift ("Motoreingriff", ME).
 *
 * In plain words: during a shift the TCU asks the motor (through the
 * ZombieVerter, CAN 0x301 bytes 4-5, signed Nm) to change its torque for a
 * moment. On an upshift it asks for LESS torque so the motor speed can drop
 * to the new gear without a jolt. On a downshift at light load it may ask
 * for a LITTLE more torque to help the motor speed rise, then a small cut
 * just after the new gear catches. The TCU only asks; the ZombieVerter
 * decides what to give (it clamps, and drops the request if 0x301 stops).
 *
 * Shape of an upshift request (all from the OEM tables of the shift pair,
 * looked up once at the start with the latched input torque):
 *   wait   until (predicted start of the speed change) + KF_TVMEA
 *          + KL_TVCGMEA (cold add-on) - TqLeadMs. KF_TVMEA is mostly
 *          negative, so the cut starts a little BEFORE the speed moves.
 *          The reference event is Ian's reading [I]: the start of the
 *          ratio change, which this code predicts as the end of the
 *          on-coming clutch's ramp 1 (the F11 logs show the real cut
 *          starting a median 31 ms before the ratio moves). If the speed
 *          change starts earlier than predicted, the cut starts at once.
 *   ramp   in over T_FMEHAUPTPOSA (20-60 ms) so the inverter sees no step
 *   main   the full KF_MEHAUPT value x TqScale
 *   fade   from KL_TSYNMTMEHAUPTE before sync, scaled by
 *          KF_FTSYNNTMEHAUPTE (a factor against the time to sync)
 *   out    once in sync, ramp to 0 over T_RAMEE (100 ms)
 *
 * Shape of a downshift request:
 *   wait   KF_TVMTNMOTMEHAUPT after the start (380 ms on 2->1) - TqLeadMs
 *   ramp   in with the factor KF_FMTMEHAUPTA (0 -> 1 over about 150 ms)
 *   main   KF_MEHAUPT (positive, light load only; 0 above about 200 Nm)
 *          x TqScale, CAPPED at TQ_POS_CAP_NM (see below)
 *   gap    the add ends KF_TSYNNTKFMTMEHAUPTE before sync (110 ms)
 *   post   KF_MENACH (a small cut) from KF_TSYNMENACHA before sync
 *          (70-80 ms), faded out after sync with KL_FMENACHE (1 -> 0 over
 *          150 ms). T_SYNMENACHE is not carried [I simplification].
 *
 * Positive requests are never sent on a coast upshift, and a positive
 * request is never bigger than TQ_POS_CAP_NM, whatever the table says.
 */

/* Largest torque ADD the TCU will ever ask for, Nm. Why 25 Nm (Damien,
 * 13 Dec 2026: "a small amount"): Ian's F11 road logs
 * (egs_shift_validation/FINDINGS.md) show the real car gives NO rev-match
 * boost on power-on downshifts at all (only a short 0.29 s cut around
 * sync), and a coast 3->2 raise of only +12 to +24 Nm. The 330e _EL
 * downshift table asks for +10 to +54 Nm, the Normal one up to +156 Nm.
 * 25 Nm covers the real coast raise and the typical _EL value at light
 * load, and stays small enough to be harmless if the timing is off. The
 * ZombieVerter applies the same +25 Nm cap on its side. */
#define TQ_POS_CAP_NM 25

/// User tuning of the torque request (parameters TqScale, TqLeadMs).
struct TqShapeConfig
{
   int32_t scalePct; // TqScale: depth of every cut / add, % (0 = none)
   int32_t leadMs;   // TqLeadMs: start this much earlier (CAN / inverter delay)
};

/// What the shift code tells the shaper every 10 ms.
struct TqShapeTick
{
   int32_t tShift;  // ms since the shift started
   int32_t tSyn;    // predicted ms to sync (SAS_TSYN_NONE if unknown)
   int32_t n_t;     // input speed, rpm
   bool inertia;    // the speed change is running
   bool synced;     // input speed is at the new gear's sync speed
   bool closing;    // downshift: the on-coming clutch is closing
};

class TqShape
{
public:
   TqShape();
   /** Set up an upshift request. tRefMs = predicted start of the speed
    * change (ms from the shift start). m_t = latched input torque. */
   void StartUp(const UpShiftCal &u, int32_t tRefMs, int32_t m_t, int32_t n_t,
                int32_t temp, bool coast, const TqShapeConfig &c);
   /// Set up a downshift request.
   void StartDown(const DownShiftCal &d, int32_t m_t, int32_t n_t, int32_t n_mot,
                  const TqShapeConfig &c);
   /// One 10 ms step; returns the request in Nm (negative = less torque).
   int32_t Tick(const TqShapeTick &t);
   void Stop() { phase = TQ_DONE; value = 0; }
   int32_t Value() const { return value; }

private:
   enum Phase { TQ_WAIT, TQ_RAMPIN, TQ_MAIN, TQ_FADE, TQ_GAP, TQ_POST, TQ_OUT, TQ_DONE };
   const UpShiftCal *u;
   const DownShiftCal *d;
   uint8_t phase;
   int32_t base;     // main request after TqScale and the cap, Nm
   int32_t post;     // downshift post cut after TqScale, Nm
   int32_t tStart;   // shift time at which the main request starts, ms
   int32_t rampMs;   // upshift ramp-in time, ms
   int32_t endLead;  // main request ends this long before sync, ms
   int32_t postLead; // downshift post cut starts this long before sync, ms
   int32_t outMs;    // ramp-out time, ms
   int32_t tPhase;   // ms in the current phase
   int32_t outFrom;  // value when the ramp-out started
   int32_t mt;       // latched input torque
   int32_t value;    // last output, Nm
};

/* Measures how long the motor takes to follow a torque request: from the
 * tick a request of at least 10 Nm appears to the tick the reported motor
 * torque (0x300) has moved by half of it (at least 4 Nm). Spot value
 * tqLatMs; use it to set TqLeadMs before any loaded shift. */
class TqLatency
{
public:
   TqLatency() : armed(false), last(0), t(0), m0(0), req(0), result(0) {}
   void Tick(int32_t request, int32_t m_t, int32_t tickMs);
   int32_t Result() const { return result; } // ms, 0 = none measured yet
private:
   bool armed;
   int32_t last, t, m0, req, result;
};

#endif // TQSHAPE_H

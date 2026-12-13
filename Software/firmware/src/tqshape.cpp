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
#include "tqshape.h"
#include "caltypes.h"
#include "sas.h"

#define TQ_TICK_MS 10

// Absolute value.
static int32_t AbsV(int32_t v) { return v < 0 ? -v : v; }
// a x pct / 100.
static int32_t Pct(int32_t a, int32_t pct) { return (int32_t)(((int64_t)a * pct) / 100); }

TqShape::TqShape()
    : u(0), d(0), phase(TQ_DONE), base(0), post(0), tStart(0), rampMs(0),
      endLead(0), postLead(0), outMs(0), tPhase(0), outFrom(0), mt(0), value(0) {}

// Work out the whole upshift request once, from the latched torque.
void TqShape::StartUp(const UpShiftCal &uc, int32_t tRefMs, int32_t m_t, int32_t n_t,
                      int32_t temp, bool coast, const TqShapeConfig &c) {
  u = &uc;
  d = 0;
  mt = m_t;
  base = Pct(Cal::Map(uc.mehaupt, n_t, m_t), c.scalePct);
  // The map gives positive values at negative torque (coast). No torque
  // is ever added on a coast upshift.
  if (coast && base > 0)
    base = 0;
  if (base > TQ_POS_CAP_NM)
    base = TQ_POS_CAP_NM;
  post = 0;
  tStart = tRefMs + Cal::Map(uc.tvmea, n_t, m_t) + Cal::Curve(uc.tvcgmea, temp) - c.leadMs;
  if (tStart < 0)
    tStart = 0;
  rampMs = uc.t_fmehauptposa > TQ_TICK_MS ? uc.t_fmehauptposa : TQ_TICK_MS;
  endLead = AbsV(Cal::Curve(uc.tsynmtmehaupte, m_t));
  postLead = 0;
  outMs = uc.t_ramee;
  tPhase = 0;
  value = 0;
  phase = base != 0 ? TQ_WAIT : TQ_DONE;
}

// Work out the whole downshift request once, from the latched torque.
void TqShape::StartDown(const DownShiftCal &dc, int32_t m_t, int32_t n_t, int32_t n_mot,
                        const TqShapeConfig &c) {
  d = &dc;
  u = 0;
  mt = m_t;
  int32_t add = Cal::Map(dc.mehaupt, n_t, m_t);
  if (add < 0)
    add = 0; // the main downshift request is an add, never a cut
  base = Pct(add, c.scalePct);
  if (base > TQ_POS_CAP_NM)
    base = TQ_POS_CAP_NM;
  post = Pct(Cal::Map(dc.menach, n_t, m_t), c.scalePct);
  if (post > 0)
    post = 0; // the post request is a cut, never an add
  tStart = Cal::Map(dc.tvmtnmotmehaupt, m_t, n_mot) - c.leadMs;
  if (tStart < 0)
    tStart = 0;
  rampMs = 0;
  endLead = AbsV(Cal::Map(dc.tsynntkfmtmehaupte, n_t, m_t));
  postLead = AbsV(Cal::Map(dc.tsynmenacha, n_t, m_t));
  outMs = dc.t_ramee;
  tPhase = 0;
  value = 0;
  phase = base != 0 ? TQ_WAIT : (post != 0 ? TQ_GAP : TQ_DONE);
}

// True once the predicted time to sync is at or below lead ms.
static bool Within(int32_t tSyn, int32_t lead) {
  return tSyn != SAS_TSYN_NONE && tSyn <= lead;
}

// One 10 ms step of the request envelope.
int32_t TqShape::Tick(const TqShapeTick &t) {
  uint8_t was = phase;
  switch (phase) {
  case TQ_WAIT:
    value = 0;
    // Downshift: if sync comes before the add was due, skip to the post cut.
    if (d && (Within(t.tSyn, endLead) || t.synced || t.closing)) {
      phase = TQ_GAP;
      break;
    }
    // Upshift already in sync before the cut was due: nothing to do.
    if (u && t.synced) {
      phase = TQ_DONE;
      break;
    }
    if (t.tShift >= tStart || (u && t.inertia))
      phase = TQ_RAMPIN;
    break;
  case TQ_RAMPIN:
    if (u) {
      int32_t f = ((tPhase + TQ_TICK_MS) * 100) / rampMs;
      value = Pct(base, f > 100 ? 100 : f);
      if (f >= 100)
        phase = TQ_MAIN;
    } else {
      int32_t f = Cal::Map(d->fmtmehaupta, tPhase + TQ_TICK_MS, mt);
      value = Pct(base, f > 100 ? 100 : f);
      if (f >= 100)
        phase = TQ_MAIN;
    }
    if (Within(t.tSyn, endLead) || t.synced || t.closing)
      phase = u ? TQ_FADE : TQ_GAP;
    break;
  case TQ_MAIN:
    value = base;
    if (Within(t.tSyn, endLead) || t.synced || t.closing)
      phase = u ? TQ_FADE : TQ_GAP;
    break;
  case TQ_FADE: {
    // Upshift: KF_FTSYNNTMEHAUPTE is a factor (%) on the time to sync,
    // whose axis counts negative before sync ("-90 = 90 ms before").
    int32_t ts = t.tSyn == SAS_TSYN_NONE ? 0 : -t.tSyn;
    int32_t f = Cal::Map(u->ftsynntmehaupte, ts, t.n_t);
    if (f > 100)
      f = 100;
    int32_t v = Pct(base, f);
    // Never let the fade make the request bigger again.
    value = AbsV(v) < AbsV(value) ? v : value;
    if (t.synced) {
      outFrom = value;
      phase = TQ_OUT;
    }
    break;
  }
  case TQ_GAP:
    // Downshift: add finished, wait for the post cut.
    value = 0;
    if (post == 0) {
      phase = TQ_DONE;
    } else if (Within(t.tSyn, postLead) || t.synced || t.closing) {
      phase = TQ_POST;
    }
    break;
  case TQ_POST:
    if (!t.synced) {
      value = post;
      tPhase = -TQ_TICK_MS; // fade timer starts at sync
    } else {
      int32_t f = Cal::Curve(d->fmenache, tPhase);
      value = Pct(post, f > 100 ? 100 : (f < 0 ? 0 : f));
      if (f <= 0)
        phase = TQ_DONE;
    }
    break;
  case TQ_OUT: {
    int32_t len = outMs > 0 ? outMs : TQ_TICK_MS;
    int32_t left = len - tPhase - TQ_TICK_MS;
    value = left > 0 ? (int32_t)(((int64_t)outFrom * left) / len) : 0;
    if (left <= 0)
      phase = TQ_DONE;
    break;
  }
  default:
    value = 0;
    break;
  }
  if (value > TQ_POS_CAP_NM)
    value = TQ_POS_CAP_NM; // last guard on any add
  tPhase = phase == was ? tPhase + TQ_TICK_MS : 0;
  return value;
}

// Delay from a torque request step to the motor torque following it.
void TqLatency::Tick(int32_t request, int32_t m_t, int32_t tickMs) {
  if (!armed && last == 0 && AbsV(request) >= 10) {
    armed = true;
    t = 0;
    m0 = m_t;
    req = request;
  } else if (armed) {
    t += tickMs;
    int32_t need = AbsV(req) / 2 > 4 ? AbsV(req) / 2 : 4;
    if (AbsV(m_t - m0) >= need) {
      result = t;
      armed = false;
    } else if (t > 500 || request == 0) {
      armed = false; // no clear answer this time
    }
  }
  last = request;
}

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
#include "cal_330e.h"
#include "calset.h"
#include "caltypes.h"
#include "gears.h"
#include "start_values.h"
#include "tqshape.h"
#include "sas.h"
#include "test.h"
#include <vector>

/* Simple drivetrain model for the shift sequences: output speed fixed,
 * input speed moves towards the new gear's sync at a fixed rate while the
 * shift is in its inertia phase. */
struct ShiftRun {
  std::vector<int> kzu, kab;
  bool done = false, timedOut = false, sawTq = false;
  int ms = 0;
  int32_t maxKzu = 0;
  std::vector<int> glsKzu, glsKab; // states seen while the GLS was non-zero
  int syncToIdleMs = -1;           // upshift: from reaching sync to KZU idle
  bool coast = false;
  int kzuAtKabEnd = -1;    // on-coming state when the off-going let go
  bool kabDroppedEarly = false; // off-going at 0 while on-coming still fills
  // Added 13 Dec 2026 (torque shaping, diagnostics)
  std::vector<int32_t> tq;   // torque request every tick
  int inertiaAt = -1;        // ms the input speed started to move
  int syncAtMs = -1;         // ms the input speed reached the new sync
  int transferAt = -1;       // ms TransferStarted() first said yes
  int fastFillMs = 0;        // ms the quick-fill flag was set
  int fastFillLast = -1;     // last ms the quick-fill flag was set
  int fillEndMs = -1;        // ms the on-coming clutch left its fill states
  int32_t slipMs = 0, flareRpm = 0, shiftMs = 0, mtHyd = 0;
  int32_t tqMax = -32768, tqMin = 32767;
  int32_t sumKzu = 0;        // sum of on-coming pressure, to compare runs
};

static void Push(std::vector<int> &v, int s) {
  if (v.empty() || v.back() != s)
    v.push_back(s);
}

static SasConfig Cfg() {
  SasConfig c = {};
  c.pMax = 12750;
  c.syncBand = 30;
  c.glsGainPct = 100;
  c.rampMaxDownMs = 1000;
  c.slipPct = 100;      // SlipScale default
  c.tq.scalePct = 100;  // TqScale default
  c.tq.leadMs = 0;      // TqLeadMs default
  return c;
}

static ShiftRun Run(int from, int to, int32_t m_t, bool plantMoves,
                    int32_t rate = 3000 /* rpm/s */,
                    const SasConfig &cfg = Cfg()) {
  const int32_t nab = 1000;
  int32_t nt = Gears::SyncSpeed(from, nab);
  int32_t target = Gears::SyncSpeed(to, nab);
  int off, on;
  Gears::SingleSwap(from, to, off, on);
  SasShift s;
  ShiftRun r;
  bool moving = false;
  auto inputs = [&]() {
    SasInputs in;
    in.m_t = m_t;
    in.n_t = nt;
    in.n_mot = nt;
    in.temp = 60;
    in.ndSyn = nt - target;
    in.ndSynIst = nt - Gears::SyncSpeed(from, nab);
    in.dnt = moving ? (target > nt ? rate : -rate) : 0;
    int32_t left = target - nt;
    in.tSyn = moving && left != 0 ? (left < 0 ? -left : left) * 1000 / rate
                                  : SAS_TSYN_NONE;
    return in;
  };
  CHECK(s.Start(from, to, off, on, cfg, inputs()));
  r.coast = s.IsCoast();
  int syncAt = -1;
  for (int i = 0; i < 1000 && s.Active(); i++) {
    const SasOutputs &o = s.Out();
    if (syncAt < 0 && o.zKzu == KZU_RAMP3 && nt == target)
      syncAt = r.ms;
    if (syncAt >= 0 && r.syncToIdleMs < 0 && o.zKzu == KZU_IDLE)
      r.syncToIdleMs = r.ms - syncAt;
    Push(r.kzu, o.zKzu);
    Push(r.kab, o.zKab);
    if (o.pKzu > r.maxKzu)
      r.maxKzu = o.pKzu;
    if (o.tqDelta != 0)
      r.sawTq = true;
    r.tq.push_back(o.tqDelta);
    if (o.tqDelta > r.tqMax)
      r.tqMax = o.tqDelta;
    if (o.tqDelta < r.tqMin)
      r.tqMin = o.tqDelta;
    r.sumKzu += o.pKzu;
    if (o.fastFill) {
      r.fastFillMs += 10;
      r.fastFillLast = r.ms;
    }
    if (r.fillEndMs < 0 && o.zKzu != KZU_WAIT && o.zKzu != KZU_QUICK_FILL &&
        o.zKzu != KZU_FILL_EQ_UP && o.zKzu != KZU_FILL_EQ_DOWN && o.zKzu != KZU_IDLE)
      r.fillEndMs = r.ms;
    if (r.transferAt < 0 && s.TransferStarted())
      r.transferAt = r.ms;
    // Once the speed change has started it carries on to the new sync.
    if (plantMoves && o.inertia)
      moving = true;
    if (moving && r.inertiaAt < 0)
      r.inertiaAt = r.ms;
    if (nt == target) {
      if (moving && r.syncAtMs < 0)
        r.syncAtMs = r.ms;
      moving = false;
    }
    if (moving) {
      int32_t step = rate / 100;
      if (nt < target)
        nt = nt + step > target ? target : nt + step;
      else if (nt > target)
        nt = nt - step < target ? target : nt - step;
    }
    // Note the states a tick started in, and whether it ran the GLS.
    int pk = o.zKzu, pa = o.zKab;
    s.Tick(inputs());
    if (r.kzuAtKabEnd < 0 && s.Out().zKab == KAB_END)
      r.kzuAtKabEnd = s.Out().zKzu;
    {
      int z = s.Out().zKzu;
      bool filling = z == KZU_WAIT || z == KZU_QUICK_FILL || z == KZU_FILL_EQ_UP ||
                     z == KZU_FILL_EQ_DOWN;
      if (filling && s.Out().zKab != KAB_END && s.Active() && s.Out().pKab <= 0)
        r.kabDroppedEarly = true;
    }
    if (s.Out().gls != 0) {
      Push(r.glsKzu, pk);
      Push(r.glsKab, pa);
    }
    r.ms += 10;
  }
  Push(r.kzu, s.Out().zKzu);
  Push(r.kab, s.Out().zKab);
  if (s.Out().pKzu > r.maxKzu)
    r.maxKzu = s.Out().pKzu;
  if (syncAt >= 0 && r.syncToIdleMs < 0 && s.Out().zKzu == KZU_IDLE)
    r.syncToIdleMs = r.ms - syncAt;
  r.done = s.Out().done;
  r.timedOut = s.Out().timedOut;
  r.slipMs = s.Out().slipMs;
  r.flareRpm = s.Out().flareRpm;
  r.shiftMs = s.Out().shiftMs;
  r.mtHyd = s.Out().mtHyd;
  return r;
}

static void PrintRun(const char *what, int from, int to, const ShiftRun &r) {
  printf("%s %d%d ms=%d kzu:", what, from, to, r.ms);
  for (int v : r.kzu) printf(" %d", v);
  printf(" kab:");
  for (int v : r.kab) printf(" %d", v);
  int first = -1, last = -1;
  for (size_t i = 0; i < r.tq.size(); i++)
    if (r.tq[i] != 0) { if (first < 0) first = (int)i * 10; last = (int)i * 10; }
  printf(" tq[%d..%d] %d-%d inertia=%d sync=%d transfer=%d fill=%d ff=%d slip=%d flare=%d\n",
         r.tqMin, r.tqMax, first, last, r.inertiaAt, r.syncAtMs, r.transferAt, r.fillEndMs,
         r.fastFillMs, r.slipMs, r.flareRpm);
}

/* ---- Added 13 Dec 2026: shift logic changes ------------------------ */

static bool Seq(const std::vector<int> &got, std::initializer_list<int> want);

/* Golden traces: every one of the 14 single-step shifts at 150 Nm on the
 * 330e EV set (DriveMode Normal) goes through the OEM state sequence and
 * takes the time recorded here (host model: output 1000 rpm, input speed
 * moving at 3000 rpm/s). If a calibration change moves these on purpose,
 * re-record them (DumpSasRuns prints them). */
static void TestGoldenTraces() {
  static const int upMs[7] = {1910, 1750, 1390, 1360, 1240, 1090, 1060};
  // Includes OEM KL_TVCGSAENDRS warm shift-end hold (70-120 ms per clutch).
  static const int dnMs[7] = {1320, 1080, 660, 580, 590, 520, 680};
  for (int g = 1; g < 8; g++) {
    ShiftRun u = Run(g, g + 1, 150, true);
    CHECK(u.done && !u.timedOut);
    CHECK(Seq(u.kzu, {2, 4, 9, 10, 13, 0}));
    CHECK(Seq(u.kab, {2, 3, 4, 9, 16}));
    CHECK(u.ms >= upMs[g - 1] - 10 && u.ms <= upMs[g - 1] + 10);
    ShiftRun d = Run(g + 1, g, 150, true);
    CHECK(d.done && !d.timedOut);
    CHECK(Seq(d.kzu, {2, 5, 9, 12, 18, 0}));
    // 5->4 and up start with the KAB delay (T_VKABRS > 0)
    if (g >= 4)
      CHECK(Seq(d.kab, {1, 10, 11, 12, 13, 14, 15, 16}));
    else
      CHECK(Seq(d.kab, {10, 11, 12, 13, 14, 15, 16}));
    CHECK(d.ms >= dnMs[g - 1] - 10 && d.ms <= dnMs[g - 1] + 10);
    // Diagnostics: slip time = start of the speed change to sync
    CHECK(u.slipMs > 0 && u.slipMs <= u.syncAtMs - u.inertiaAt + 10);
    CHECK_EQ(u.mtHyd, 150);
    CHECK_EQ(u.flareRpm, 0); // the model never overshoots
  }
}

static int FirstTq(const ShiftRun &r) {
  for (size_t i = 0; i < r.tq.size(); i++)
    if (r.tq[i] != 0)
      return (int)i * 10;
  return -1;
}

static int LastPositiveTq(const ShiftRun &r) {
  int last = -1;
  for (size_t i = 0; i < r.tq.size(); i++)
    if (r.tq[i] > 0)
      last = (int)i * 10;
  return last;
}

/* Torque request envelope (tqshape). */
static void TestTqEnvelope() {
  SasConfig c = Cfg();
  // Power-on upshift 1->2: a cut (never an add) that starts around the
  // start of the ratio change (KF_TVMEA reference [I]; F11: the cut leads
  // the ratio change by a median 31 ms) and is gone by sync + T_RAMEE.
  ShiftRun u = Run(1, 2, 150, true);
  CHECK(u.tqMin < 0);
  CHECK(u.tqMax <= 0);
  int first = FirstTq(u);
  CHECK(first >= u.inertiaAt - 100 && first <= u.inertiaAt + 30);
  int last = 0;
  for (size_t i = 0; i < u.tq.size(); i++)
    if (u.tq[i] != 0)
      last = (int)i * 10;
  CHECK(last <= u.syncAtMs + Cal::Up()[0].t_ramee + 20);

  // TqLeadMs moves the start: +50 ms earlier, -30 ms later.
  c.tq.leadMs = 50;
  CHECK_EQ(FirstTq(Run(1, 2, 150, true, 3000, c)), first - 50);
  c.tq.leadMs = -30;
  CHECK_EQ(FirstTq(Run(1, 2, 150, true, 3000, c)), first + 30);
  c.tq.leadMs = 0;

  // TqScale: 0 = no request at all, 50 % = half the cut.
  c.tq.scalePct = 0;
  ShiftRun z = Run(1, 2, 150, true, 3000, c);
  CHECK(!z.sawTq);
  c.tq.scalePct = 50;
  ShiftRun h = Run(1, 2, 150, true, 3000, c);
  CHECK(h.tqMin * 2 >= u.tqMin - 2 && h.tqMin * 2 <= u.tqMin + 2);
  c.tq.scalePct = 100;

  // Coast upshifts never ask for positive torque; nothing anywhere asks
  // for more than +25 Nm, even at TqScale 150 %.
  SasConfig big = Cfg();
  big.tq.scalePct = 150;
  int32_t worst = -32768;
  for (int g = 1; g < 8; g++) {
    ShiftRun cu = Run(g, g + 1, -30, true, 3000, big);
    CHECK(cu.tqMax <= 0);
    int32_t mts[3] = {-30, 50, 150};
    for (int32_t mt : mts) {
      ShiftRun dn = Run(g + 1, g, mt, true, 3000, big);
      if (dn.tqMax > worst)
        worst = dn.tqMax;
      // A downshift add ends before sync (KF_TSYNNTKFMTMEHAUPTE).
      if (dn.syncAtMs > 0)
        CHECK(LastPositiveTq(dn) < dn.syncAtMs);
    }
    ShiftRun up = Run(g, g + 1, 300, true, 3000, big);
    if (up.tqMax > worst)
      worst = up.tqMax;
  }
  CHECK(worst <= TQ_POS_CAP_NM);
  CHECK_EQ(Run(2, 1, -30, true, 3000, big).tqMax, TQ_POS_CAP_NM); // the cap bites
  // A power-on downshift 2->1 asks for an add, then the KF_MENACH dip.
  ShiftRun d21 = Run(2, 1, 150, true);
  CHECK(d21.tqMax > 0 && d21.tqMin < 0);
}

/* Quick fill skips the slew limit only while the clutch is filling. */
static void TestFastFill() {
  for (int g = 1; g < 8; g++) {
    for (int dir = 0; dir < 2; dir++) {
      ShiftRun r = dir ? Run(g + 1, g, 150, true) : Run(g, g + 1, 150, true);
      CHECK(r.fastFillMs > 0);
      CHECK(r.fillEndMs > 0 && r.fastFillLast < r.fillEndMs);
    }
  }
}

/* SlipScale stretches or shortens the slip-time target (KF_WTSGLS), so the
 * on-coming pressure trace changes; the shift still finishes. */
static void TestSlipScale() {
  SasConfig c = Cfg();
  ShiftRun n = Run(1, 2, 150, true, 3000, c);
  c.slipPct = 200;
  ShiftRun slow = Run(1, 2, 150, true, 3000, c);
  c.slipPct = 50;
  ShiftRun quick = Run(1, 2, 150, true, 3000, c);
  CHECK(slow.done && quick.done && !slow.timedOut && !quick.timedOut);
  CHECK(slow.sumKzu != n.sumKzu);
  CHECK(quick.sumKzu != n.sumKzu);
}

/* Aborts: back (before torque transfer) stops at once with nothing asked;
 * forward (after) runs the timeout ramp into the new gear. */
static void TestAborts() {
  int off, on;
  Gears::SingleSwap(1, 2, off, on);
  SasInputs in = {};
  in.m_t = 150;
  in.n_t = Gears::SyncSpeed(1, 1000);
  in.n_mot = in.n_t;
  in.temp = 60;
  in.ndSyn = in.n_t - Gears::SyncSpeed(2, 1000);
  in.tSyn = SAS_TSYN_NONE;
  SasShift s;
  CHECK(s.Start(1, 2, off, on, Cfg(), in));
  CHECK(!s.TransferStarted());
  CHECK(s.Out().fastFill);
  s.Tick(in);
  s.Abort();
  CHECK(!s.Active());
  CHECK(!s.Out().fastFill);
  CHECK_EQ(s.Out().tqDelta, 0);

  CHECK(s.Start(1, 2, off, on, Cfg(), in));
  int n = 0;
  while (!s.TransferStarted() && n++ < 200)
    s.Tick(in);
  CHECK(s.TransferStarted());
  s.AbortForward();
  for (n = 0; n < 300 && s.Active(); n++)
    s.Tick(in);
  CHECK(!s.Active());
  CHECK(s.Out().done && s.Out().timedOut);
  CHECK_EQ(s.Out().pKzu, 12750); // on-coming clutch closed
}

/* gen_cal.py output against Ian's per-shift starting values (CSV): the
 * firmware's own lookups on the generated tables must give his numbers
 * (to 2 units of the stored integer: ms, Nm, mbar, mbar/s). */
static void TestStartValues() {
  int bad = 0;
  for (const StartMapRow &r : startMaps) {
    int32_t got = Cal::Map(*r.m, r.x, r.y);
    if (got < r.want - 2 || got > r.want + 2) {
      if (bad++ < 5)
        printf("  map row %d: got %d want %d\n", (int)(&r - startMaps), got, r.want);
    }
  }
  for (const StartCurveRow &r : startCurves) {
    int32_t got = Cal::Curve(*r.c, r.x);
    if (got < r.want - 2 || got > r.want + 2) {
      if (bad++ < 5)
        printf("  curve row %d: got %d want %d\n", (int)(&r - startCurves), got, r.want);
    }
  }
  CHECK_EQ(bad, 0);
  CHECK(sizeof(startMaps) / sizeof(startMaps[0]) > 500);
  CHECK(sizeof(startCurves) / sizeof(startCurves[0]) > 300);
}

/* EV set: the EV labels come from their own _EL tables (their values are
 * checked against Ian's CSV in TestStartValues), everything else is the
 * very same Normal table, not a copy. Some _EL tables hold the same numbers
 * as Normal, and gen_cal stores those once, so only "some differ" is
 * checked for the EV labels. */
static void TestEvSet() {
  int upDiffer = 0, dnDiffer = 0;
  for (int i = 0; i < CAL_NUM_PAIRS; i++) {
    const UpShiftCal &e = calUpEv[i], &n = calUp[i];
    upDiffer += (e.wtsgls.z != n.wtsgls.z) + (e.mehaupt.z != n.mehaupt.z) +
                (e.tvmea.z != n.tvmea.z);
    CHECK(e.pkzu.z == n.pkzu.z && e.pofmtn.z == n.pofmtn.z &&
          e.pkab.z == n.pkab.z && e.tfcgnt.z == n.tfcgnt.z);
    CHECK(e.pgofmt.y == n.pgofmt.y && e.pokzuflare.y == n.pokzuflare.y);
    CHECK(e.pofmtcg.z == n.pofmtcg.z && e.t_fmehauptposa == n.t_fmehauptposa);
    const DownShiftCal &de = calDownEv[i], &dn = calDown[i];
    dnDiffer += (de.wtsgls.z != dn.wtsgls.z) + (de.mehaupt.z != dn.mehaupt.z) +
                (de.menach.z != dn.menach.z);
    CHECK(de.pkzu.z == dn.pkzu.z && de.pkab.z == dn.pkab.z);
    CHECK(de.pgokzu.y == dn.pgokzu.y && de.fmenache.y == dn.fmenache.y);
  }
  CHECK(upDiffer > 7);
  CHECK(dnDiffer > 7);
  CHECK(CAL_EV_LABELS > 40);
}

void DumpSasRuns() {
  for (int g = 1; g < 8; g++) {
    PrintRun("up", g, g + 1, Run(g, g + 1, 150, true));
    PrintRun("dn", g + 1, g, Run(g + 1, g, 150, true));
    PrintRun("upC", g, g + 1, Run(g, g + 1, -30, true));
    PrintRun("dnC", g + 1, g, Run(g + 1, g, -30, true));
  }
}

static bool Seq(const std::vector<int> &got, std::initializer_list<int> want) {
  bool same = got.size() == want.size();
  size_t i = 0;
  for (int w : want)
    if (same && got[i++] != w)
      same = false;
  if (!same) {
    printf("  got sequence:");
    for (int v : got)
      printf(" %d", v);
    printf("\n");
  }
  return same;
}

static void TestUpshift12() {
  ShiftRun r = Run(1, 2, 150, true);
  CHECK(r.done);
  CHECK(!r.timedOut);
  // OEM KZU states: quick fill, fill-equalise, ramp 1, ramp 2, ramp 3, idle.
  // The 1->2 delays T_VKZU12 and T_VKABHS12 are 0, so wait (1) and the
  // KAB delay (1) are left in the first tick, inside Start().
  CHECK(Seq(r.kzu, {2, 4, 9, 10, 13, 0}));
  // OEM KAB states: hold, ramp, shift pressure, takeover, end
  CHECK(Seq(r.kab, {2, 3, 4, 9, 16}));
  CHECK(r.maxKzu <= 12750);
  CHECK(r.ms < 2700); // inside KL_TMAXCG
}

static void TestDownshift21() {
  ShiftRun r = Run(2, 1, 150, true);
  CHECK(r.done);
  CHECK(!r.timedOut);
  // KZU: quick fill, fill-equalise, ramp, hold to sync, close, idle
  CHECK(Seq(r.kzu, {2, 5, 9, 12, 18, 0}));
  // KAB: (hold 10 is left inside Start) ramp, slip, ramp to sync, hold in
  // sync, overlap, end
  CHECK(Seq(r.kab, {10, 11, 12, 13, 14, 15, 16}));
}

static void TestAllPairsFinish() {
  for (int g = 1; g < 8; g++) {
    ShiftRun up = Run(g, g + 1, 100, true);
    CHECK(up.done);
    CHECK(!up.timedOut);
    ShiftRun dn = Run(g + 1, g, 100, true);
    CHECK(dn.done);
    CHECK(!dn.timedOut);
  }
}

/* Overlap (TIS "all shifts overlap"): the off-going clutch keeps some
 * pressure until the on-coming one is past its fill and taking torque. */
static void TestOverlap() {
  for (int g = 1; g < 8; g++) {
    for (int d = 0; d < 2; d++) {
      ShiftRun r = d ? Run(g + 1, g, 150, true) : Run(g, g + 1, 150, true);
      CHECK(r.done);
      CHECK(!r.kabDroppedEarly);
      CHECK(r.kzuAtKabEnd != KZU_WAIT && r.kzuAtKabEnd != KZU_QUICK_FILL &&
            r.kzuAtKabEnd != KZU_FILL_EQ_UP && r.kzuAtKabEnd != KZU_FILL_EQ_DOWN);
    }
  }
}

static void TestTimeout() {
  // Input speed never moves: the shift must time out and still finish
  // with the on-coming element closed.
  ShiftRun r = Run(1, 2, 150, false);
  CHECK(r.timedOut);
  CHECK(r.done);
  CHECK_EQ(r.maxKzu, 12750);
  ShiftRun d = Run(2, 1, 150, false);
  CHECK(d.timedOut);
  CHECK(d.done);
}

static void TestRejects() {
  SasShift s;
  SasInputs in = {};
  CHECK(!s.Start(1, 3, CL_A, CL_E, Cfg(), in)); // not adjacent
  CHECK(!s.Start(0, 1, CL_A, CL_E, Cfg(), in));
  CHECK(!s.Active());
}


/* GLS scaling (Ian, QA2): KP 1 count = 0.02 mbar per rpm/s, KI 1 count =
 * 0.02/64 mbar per rpm/s per 10 ms, output x50/64. */
static void TestGlsScaling() {
  // 50 KP counts = 1 mbar per rpm/s; 64 rpm/s -> 64 mbar -> x50/64 = 50.
  CHECK_EQ(SasShift::GlsScale(50, 64, 0), 50);
  CHECK_EQ(SasShift::GlsScale(50, -64, 0), -50);
  CHECK_EQ(SasShift::GlsScale(1, 1000, 0), 15); // 20 mbar x 50/64 = 15.6
  // KI: 3200 x 64 accumulated counts = 64 mbar -> 50 mbar.
  CHECK_EQ(SasShift::GlsScale(0, 0, 3200 * 64), 50);
  // OEM 1->2: KP 2, KI 27. 1000 rpm/s error for one step:
  // P = 40 mbar, I = 27000/3200 = 8.4 mbar, sum x50/64 = 37 mbar.
  CHECK_EQ(calUp[0].kp_glskzu, 2);
  CHECK_EQ(calUp[0].ki_glskzu, 27);
  CHECK_EQ(SasShift::GlsScale(2, 1000, 27 * 1000), 37);
  // The +/-3 bar clamp comes from P_MAXOBGLS / P_MAXUNGLS.
  CHECK_EQ(calGlobal.p_maxobgls, 3000);
  CHECK_EQ(calGlobal.p_maxungls, 3000);
  // KAB start delay KL_TVGLSKABCG12 is 250/150/50 ms over -15/0/30 degC.
  CHECK_EQ(Cal::Curve(calUp[0].tvglskabcg, -15), 250);
  CHECK_EQ(Cal::Curve(calUp[0].tvglskabcg, 0), 150);
  CHECK_EQ(Cal::Curve(calUp[0].tvglskabcg, 30), 50);
  // Other QA2 gain examples: 1->2 KAB KP 3 / KI 11, 2->1 KZU 2 / 8,
  // 2->1 KAB 1 / 13.
  CHECK_EQ(calUp[0].kp_glskab, 3);
  CHECK_EQ(calUp[0].ki_glskab, 11);
  CHECK_EQ(calDown[0].kp_glskzu, 2);
  CHECK_EQ(calDown[0].ki_glskzu, 8);
  CHECK_EQ(calDown[0].kp_glskab, 1);
  CHECK_EQ(calDown[0].ki_glskab, 13);
  // Start criterion FUN_0010e60e: KL_NDGLSPOSHS12 350 rpm, KL_NDGLSNEGHS12
  // -160..-300 rpm over torque, ND_GLSRS21 150 rpm.
  CHECK_EQ(Cal::Curve(calUp[0].ndglsposhs, 100), 350);
  CHECK_EQ(Cal::Curve(calUp[0].ndglsneghs, 50), -160);
  CHECK_EQ(Cal::Curve(calUp[0].ndglsneghs, 350), -300);
  CHECK_EQ(calDown[0].nd_glsrs, 150);
  // RS-KAB block: KL_POHKAB21 0.4..1.0 bar, KL_TRAHKAB21 100 ms, both
  // factors 1.0.
  CHECK_EQ(Cal::Curve(calDown[0].pohkab, 24), 400);
  CHECK_EQ(Cal::Curve(calDown[0].pohkab, 448), 1000);
  CHECK_EQ(Cal::Curve(calDown[0].trahkab, 0), 100);
  CHECK_EQ(calDown[0].f_trahkab, 100);
  CHECK_EQ(calDown[0].f_prahkab, 100);
  // KZU start delay KL_TVGLSKZUCG12 is 180-200 ms.
  CHECK(Cal::Curve(calUp[0].tvglskzucg, 60) >= 180);
  CHECK(Cal::Curve(calUp[0].tvglskzucg, -20) <= 200);
}

/* Which clutch carries the slip controller: power-on upshift KZU, coast
 * upshift KAB, power-on downshift KAB, coast downshift KZU. */
static void TestGlsOwner() {
  ShiftRun up = Run(1, 2, 150, true);
  CHECK(!up.coast);
  CHECK(Seq(up.glsKzu, {KZU_RAMP2}));
  ShiftRun upC = Run(1, 2, -40, true);
  CHECK(upC.coast);
  CHECK(upC.done);
  CHECK(!upC.timedOut);
  for (int s : upC.glsKab)
    CHECK(s == KAB_SHIFT_P_UP || s == KAB_TAKEOVER);
  CHECK(!upC.glsKab.empty());
  ShiftRun dn = Run(2, 1, 150, true);
  CHECK(!dn.coast);
  CHECK(Seq(dn.glsKab, {KAB_SLIP_DOWN}));
  // Slower speed change so the KZU start delay (KL_TVGLSKZUCG21) passes
  // before sync in this simple plant.
  ShiftRun dnC = Run(2, 1, -40, true, 1000);
  CHECK(dnC.coast);
  CHECK(dnC.done);
  for (int s : dnC.glsKzu)
    CHECK(s == KZU_HOLD_SYNC);
  CHECK(!dnC.glsKzu.empty());
}

/* No third (takeover) ramp: after sync KL_PGRASYN runs for T_SYN, then
 * KL_PORASYN up to PMAX, then the on-coming clutch is done. T_RAMAX is the
 * timeout ramp only (10 ms on 1->2). */
static void TestUpshiftAfterSync() {
  CHECK_EQ(calUp[0].t_syn, 300);
  CHECK_EQ(calUp[0].t_ramax, 10);
  const CalCurve &por = calUp[0].porasyn;
  CHECK_EQ(por.n, 3);
  CHECK_EQ(por.x[2], 450);
  CHECK_EQ(por.y[0], 100);
  CHECK_EQ(por.y[2], 12750);
  ShiftRun r = Run(1, 2, 150, true);
  CHECK(r.done);
  // (sync is detected inside SyncBand, a tick or so before the plant's
  // exact sync, hence the -30 ms)
  CHECK(r.syncToIdleMs >= calUp[0].t_syn + por.x[2] - 30);
  CHECK(r.syncToIdleMs <= calUp[0].t_syn + por.x[2] + 40);
  CHECK_EQ(r.maxKzu, 12750);
}

// Learned fill offsets (adapt.h) add to the on-coming clutch's fill
// pressure only, up and down.
static void TestFillOffset() {
  const int pairs[2][2] = {{3, 4}, {6, 5}};
  for (auto &pr : pairs) {
    int off, on;
    Gears::SingleSwap(pr[0], pr[1], off, on);
    int16_t ofs[5] = {0, 0, 0, 0, 0};
    ofs[on] = 120;
    ofs[off] = -999; // must not be used
    SasConfig ca = Cfg(), cb = Cfg();
    cb.fillOfs = ofs;
    SasInputs in = {};
    in.m_t = 100;
    in.n_t = Gears::SyncSpeed(pr[0], 1000);
    in.n_mot = in.n_t;
    in.temp = 60;
    in.ndSyn = in.n_t - Gears::SyncSpeed(pr[1], 1000);
    in.tSyn = SAS_TSYN_NONE;
    SasShift a, b;
    CHECK(a.Start(pr[0], pr[1], off, on, ca, in));
    CHECK(b.Start(pr[0], pr[1], off, on, cb, in));
    int fillState = pr[0] < pr[1] ? KZU_FILL_EQ_UP : KZU_FILL_EQ_DOWN;
    bool seen = false;
    int inState = 0; // the first tick in the state still outputs quick fill
    for (int i = 0; i < 300 && !seen; i++) {
      a.Tick(in);
      b.Tick(in);
      inState = a.Out().zKzu == fillState && b.Out().zKzu == fillState ? inState + 1 : 0;
      if (inState == 2) {
        CHECK_EQ(b.Out().pKzu - a.Out().pKzu, 120);
        CHECK_EQ(b.Out().pKab, a.Out().pKab);
        seen = true;
      }
    }
    CHECK(seen);
  }
}


/* Q030 oil-temperature shift calibration levers (19 Dec 2026):
 *  1. KF_POFMTCG12..78: per-shift cold/hot fill-pressure offset
 *  2. KF_POKZUMTCG12..78: per-shift oncoming shift-pressure offset (torque x temp)
 *  3. SasConfig::fastFillPct: partial-drain quick-fill pulse scaling / skip
 *  5a. KL_TVCGMEA12..34: cold torque-cut delay below 10 degC
 *  5b. KL_TVCGSAENDHS/RS_A..E: cold shift-end transition hold */
static void TestQ030TempCurves() {
  Cal::Select(CALVAR_330E);
  Cal::SelectMode(DM_NORMAL_OEM);

  // --- 1. KF_POFMTCG12..78 verified Q030 table points & live fill pressure ---
  CHECK_EQ(Cal::Map(calUp[0].pofmtcg, 50, -30), 625);  // 1->2 cold -30 C
  CHECK_EQ(Cal::Map(calUp[0].pofmtcg, 50, 0), 150);    // 1->2 cold 0 C
  CHECK_EQ(Cal::Map(calUp[0].pofmtcg, 50, 75), 0);     // 1->2 warm
  CHECK_EQ(Cal::Map(calUp[0].pofmtcg, 50, 110), 30);   // 1->2 hot leakage boost
  CHECK_EQ(Cal::Map(calUp[3].pofmtcg, 50, -30), 2650); // 4->5 cold -30 C
  CHECK_EQ(Cal::Map(calUp[3].pofmtcg, 50, 0), 700);    // 4->5 cold 0 C
  CHECK_EQ(Cal::Map(calUp[3].pofmtcg, 50, 110), 150);  // 4->5 hot 110 C
  // Boundary clamping beyond table ends
  CHECK_EQ(Cal::Map(calUp[3].pofmtcg, 50, -50), 2650);
  CHECK_EQ(Cal::Map(calUp[3].pofmtcg, 50, 150), 150);

  // Live 4->5 fill-equalise pressure: cold (0 C) > hot (110 C) > warm (70 C)
  {
    int off, on;
    Gears::SingleSwap(4, 5, off, on);
    auto fillEqAt = [&](int32_t temp) {
      SasShift s;
      SasConfig c = Cfg();
      c.fastFillPct = -1; // enter KZU_FILL_EQ_UP immediately
      SasInputs in = {};
      in.m_t = 100;
      in.n_t = Gears::SyncSpeed(4, 1000);
      in.n_mot = in.n_t;
      in.temp = temp;
      in.ndSyn = in.n_t - Gears::SyncSpeed(5, 1000);
      in.tSyn = SAS_TSYN_NONE;
      CHECK(s.Start(4, 5, off, on, c, in));
      for (int i = 0; i < 10; i++) {
        s.Tick(in);
        if (s.Out().zKzu == KZU_FILL_EQ_UP && i >= 2)
          return s.Out().pKzu;
      }
      return -1;
    };
    int32_t pCold = fillEqAt(0);
    int32_t pWarm = fillEqAt(70);
    int32_t pHot = fillEqAt(110);
    CHECK(pCold > pWarm + 600); // +700 mbar cold fill offset at 0 C
    CHECK(pHot > pWarm + 100);  // +150 mbar hot-oil leakage boost at 110 C
  }

  // --- 2. KF_POKZUMTCG12..78: cold low-tq boost, cold high-tq reduction, hot boost ---
  CHECK_EQ(Cal::Map(calUp[0].pokzumtcg, 0, -20), 533);    // 1->2 cold low torque boost
  CHECK_EQ(Cal::Map(calUp[0].pokzumtcg, 550, -20), -759); // 1->2 cold high torque trim
  CHECK_EQ(Cal::Map(calUp[0].pokzumtcg, 150, 110), 263);  // 1->2 hot leakage boost
  CHECK_EQ(Cal::Map(calUp[1].pokzumtcg, 0, -20), 1000);   // 2->3 cold low torque boost
  CHECK_EQ(Cal::Map(calUp[1].pokzumtcg, 550, -20), -475); // 2->3 cold high torque trim

  // Verify KZU_RAMP1 target pressure uses KF_POKZUMTCG in a live 1->2 shift
  {
    int off, on;
    Gears::SingleSwap(1, 2, off, on);
    auto ramp1EndP = [&](int32_t mt, int32_t temp) {
      SasShift s;
      SasConfig c = Cfg();
      SasInputs in = {};
      in.m_t = mt;
      in.n_t = Gears::SyncSpeed(1, 600);
      in.n_mot = in.n_t;
      in.temp = temp;
      in.ndSyn = in.n_t - Gears::SyncSpeed(2, 600);
      in.tSyn = SAS_TSYN_NONE;
      CHECK(s.Start(1, 2, off, on, c, in));
      int32_t pLast = 0;
      for (int i = 0; i < 150; i++) {
        s.Tick(in);
        if (s.Out().zKzu == KZU_RAMP1)
          pLast = s.Out().pKzu;
        else if (s.Out().zKzu == KZU_RAMP2)
          return pLast;
      }
      return -1;
    };
    int32_t pColdLo = ramp1EndP(0, -20);
    int32_t pWarmLo = ramp1EndP(0, 70);
    int32_t pColdHi = ramp1EndP(550, -20);
    int32_t pWarmHi = ramp1EndP(550, 70);
    CHECK(pColdLo > pWarmLo + 400); // cold low-torque boost
    CHECK(pColdHi < pWarmHi - 400); // cold high-torque harshness trim
  }

  // --- 3. Partial-drain fast-fill scaling (SasConfig::fastFillPct) ---
  {
    int off, on;
    Gears::SingleSwap(1, 2, off, on);
    auto countQfTicks = [&](int32_t pct) {
      SasShift s;
      SasConfig c = Cfg();
      c.fastFillPct = pct;
      SasInputs in = {};
      in.m_t = 100;
      in.n_t = Gears::SyncSpeed(1, 600);
      in.n_mot = in.n_t;
      in.temp = 0; // cold oil: long quick-fill pulse (~220 ms on clutch E)
      in.ndSyn = in.n_t - Gears::SyncSpeed(2, 600);
      in.tSyn = SAS_TSYN_NONE;
      CHECK(s.Start(1, 2, off, on, c, in));
      int qfTicks = 0;
      for (int i = 0; i < 50; i++) {
        s.Tick(in);
        if (s.Out().zKzu == KZU_QUICK_FILL)
          qfTicks++;
        else
          break;
      }
      return qfTicks;
    };
    int fullTicks = countQfTicks(100);
    int halfTicks = countQfTicks(50);
    int skipTicks = countQfTicks(-1);
    CHECK(fullTicks >= 20);                 // >= 200 ms at 0 C
    CHECK(halfTicks >= fullTicks / 2 - 2 && halfTicks <= fullTicks / 2 + 2);
    CHECK_EQ(skipTicks, 0);                 // skipped straight to fill-equalise
  }

  // --- 5a. KL_TVCGMEA12..34 cold torque-cut delay ---
  CHECK_EQ(Cal::Curve(calUp[0].tvcgmea, -20), 150);
  CHECK_EQ(Cal::Curve(calUp[0].tvcgmea, 0), 75);
  CHECK_EQ(Cal::Curve(calUp[0].tvcgmea, 10), 0);
  CHECK_EQ(Cal::Curve(calUp[1].tvcgmea, -30), 50);
  CHECK_EQ(Cal::Curve(calUp[1].tvcgmea, 0), 10);
  CHECK_EQ(Cal::Curve(calUp[1].tvcgmea, 20), 0);
  {
    TqShape cold, warm;
    TqShapeConfig tc = {100, 0};
    cold.StartUp(calUp[0], 100, 200, 2000, -20, false, tc);
    warm.StartUp(calUp[0], 100, 200, 2000, 40, false, tc);
    int firstCold = -1, firstWarm = -1;
    for (int ms = 0; ms < 600; ms += 10) {
      TqShapeTick tt = {ms, SAS_TSYN_NONE, 2000, false, false, false};
      if (cold.Tick(tt) != 0 && firstCold < 0)
        firstCold = ms;
      if (warm.Tick(tt) != 0 && firstWarm < 0)
        firstWarm = ms;
    }
    CHECK(firstCold > 0 && firstWarm > 0);
    CHECK_EQ(firstCold - firstWarm, 150); // exact KL_TVCGMEA12 delay at -20 C
  }

  // --- 5b. KL_TVCGSAENDHS/RS_A..E cold shift-end hold ---
  for (int c = 0; c < 5; c++) {
    CHECK_EQ(Cal::Curve(calClutch[c].tvcgsaendhs, -20), 200);
    CHECK_EQ(Cal::Curve(calClutch[c].tvcgsaendrs, -20), 200);
  }
  CHECK_EQ(Cal::Curve(calClutch[CL_A].tvcgsaendhs, 40), 10);
  CHECK_EQ(Cal::Curve(calClutch[CL_B].tvcgsaendhs, 40), 100);
  CHECK_EQ(Cal::Curve(calClutch[CL_C].tvcgsaendrs, 40), 120);
  CHECK_EQ(Cal::Curve(calClutch[CL_D].tvcgsaendrs, 40), 70);
  // Measure ticks spent in zKzu == KZU_IDLE before out.done on cold (-20 C) vs warm (40 C)
  {
    auto idleHoldMs = [](int from, int to, int32_t temp) {
      int off, on;
      Gears::SingleSwap(from, to, off, on);
      SasShift s;
      SasConfig c = Cfg();
      SasInputs in = {};
      in.m_t = 150;
      int32_t nFrom = Gears::SyncSpeed(from, 500);
      int32_t nTo = Gears::SyncSpeed(to, 500);
      in.n_t = nFrom;
      in.n_mot = nFrom;
      in.temp = temp;
      in.ndSyn = nFrom - nTo;
      in.tSyn = SAS_TSYN_NONE;
      CHECK(s.Start(from, to, off, on, c, in));
      int holdTicks = 0;
      bool moving = false;
      for (int i = 0; i < 1000 && !s.Out().done; i++) {
        if (s.Out().inertia)
          moving = true;
        if (moving) {
          int32_t step = nTo > in.n_t ? 30 : -30;
          in.n_t += step;
          if ((step > 0 && in.n_t > nTo) || (step < 0 && in.n_t < nTo))
            in.n_t = nTo;
          in.n_mot = in.n_t;
          in.ndSyn = in.n_t - nTo;
          int32_t rem = in.n_t > nTo ? in.n_t - nTo : nTo - in.n_t;
          in.tSyn = rem == 0 ? 0 : (rem * 10) / 30;
        }
        s.Tick(in);
        if (s.Out().zKzu == KZU_IDLE && !s.Out().done)
          holdTicks++;
      }
      CHECK(s.Out().done && !s.Out().timedOut);
      return holdTicks * 10;
    };
    int32_t upCold = idleHoldMs(1, 2, -20); // Clutch E: 200 ms cold vs 10 ms warm
    int32_t upWarm = idleHoldMs(1, 2, 40);
    CHECK_EQ(upCold, 200);
    CHECK_EQ(upWarm, 10);
    int32_t dnCold = idleHoldMs(2, 1, -20); // Clutch C: 200 ms cold vs 120 ms warm
    int32_t dnWarm = idleHoldMs(2, 1, 40);
    CHECK_EQ(dnCold, 200);
    CHECK_EQ(dnWarm, 120);
  }

  Cal::SelectMode(DM_NORMAL);
}

void TestSas() {
  TestQ030TempCurves();
  TestFillOffset();
  TestGlsScaling();
  TestGlsOwner();
  TestUpshiftAfterSync();
  TestUpshift12();
  TestDownshift21();
  TestAllPairsFinish();
  TestOverlap();
  TestTimeout();
  TestRejects();
  TestGoldenTraces();
  TestTqEnvelope();
  TestFastFill();
  TestSlipScale();
  TestAborts();
  TestStartValues();
  TestEvSet();
}

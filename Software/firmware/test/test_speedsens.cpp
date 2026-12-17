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
#include "speedsens.h"
#include "anaconv.h"
#include "test.h"
#include <stdio.h>

/* Three channels scanned back to back by ADC1 + DMA at 153.8 kHz
 * (12 MHz / 78 cycles), processed a half-buffer (64 scans) at a time. */
static void TestScanEdges() {
  const uint32_t hz = 153846;
  const int HALF = 64;
  SpeedSensor a, b, c;
  a.Configure(hz, 60, 100, 30);
  b.Configure(hz, 60, 100, 30);
  c.Configure(hz, 60, 100, 30);
  SpeedSensor *const sens[3] = {&a, &b, &c};
  ScanEdges se;
  uint16_t lo = (uint16_t)AnaConv::ToCounts(1000), hi = (uint16_t)AnaConv::ToCounts(1100);
  for (int i = 0; i < 3; i++)
    se.edge[i].Configure(lo, hi);
  const uint16_t vLow = (uint16_t)AnaConv::ToCounts(700), vHigh = (uint16_t)AnaConv::ToCounts(1400);
  // ch0 1000 rpm (1 kHz), ch1 10000 rpm (10 kHz, the fastest Bob sized
  // the RC for), ch2 standing still.
  const double fHz[3] = {1000.0, 10000.0, 0.0};
  uint16_t buf[2 * HALF * 3];
  uint32_t scan = 0;
  for (int tick = 0; tick < 30; tick++) {
    // 10 ms = 1538.46 scans; run whole halves until the time is reached
    while (scan * 100.0 / hz < (tick + 1)) {
      for (int h = 0; h < 2; h++) {
        uint16_t *blk = buf + h * HALF * 3;
        for (int k = 0; k < HALF; k++, scan++) {
          double t = scan / (double)hz;
          for (int ch = 0; ch < 3; ch++) {
            double ph = fHz[ch] * t;
            ph -= (long)ph;
            blk[k * 3 + ch] = (fHz[ch] > 0 && ph < 0.5) ? vHigh : vLow;
          }
        }
        se.Block(blk, HALF, 3, sens);
      }
    }
    a.Tick10ms();
    b.Tick10ms();
    c.Tick10ms();
  }
  CHECK(a.Valid());
  CHECK(a.Rpm() >= 990 && a.Rpm() <= 1010);
  CHECK(b.Valid());
  CHECK(b.Rpm() >= 9900 && b.Rpm() <= 10100);
  CHECK(!c.Valid());
  CHECK_EQ(c.Rpm(), 0);
  CHECK_EQ(se.Scans(), scan);
  CHECK_EQ(se.Min(0), vLow);
  CHECK_EQ(se.Max(0), vHigh);
  CHECK_EQ(se.Max(2), vLow);
  se.ResetLevels();
  CHECK_EQ(se.Min(0), 4095);
  CHECK_EQ(se.Max(0), 0);

  // The block loop must find exactly the edges AdcEdge::Sample finds,
  // noise around the thresholds included (hysteresis), across blocks.
  {
    SpeedSensor x;
    x.Configure(hz, 60, 100, 0);
    SpeedSensor *const one[1] = {&x};
    x.Edge(1); // arm: the next window counts every edge
    x.Tick10ms();
    ScanEdges sb;
    AdcEdge ref;
    sb.edge[0].Configure(1200, 1400);
    ref.Configure(1200, 1400);
    uint32_t seed = 12345, refEdges = 0, refSum = 0, lastRef = 0, cnt = 0;
    uint16_t blk[HALF];
    for (int b = 0; b < 200; b++) {
      for (int k = 0; k < HALF; k++) {
        seed = seed * 1103515245u + 12345u;
        uint16_t v = (uint16_t)(1000 + (seed >> 16) % 600); // 1000..1599
        blk[k] = v;
        cnt++;
        if (ref.Sample(v)) {
          refEdges++;
          refSum += cnt - lastRef;
          lastRef = cnt;
        }
      }
      sb.Block(blk, HALF, 1, one);
    }
    CHECK(refEdges > 100);
    // Same edges, same periods: the averaged rpm must match exactly.
    x.Tick10ms();
    int32_t want = (int32_t)(((uint64_t)hz * 60u * refEdges) / ((uint64_t)refSum * 60));
    CHECK_EQ(x.Rpm(), want);
    CHECK_EQ(sb.edge[0].High(), ref.High());
  }
}

/* ---- Speed filter (SpdFilt, 17 Dec 2026) -------------------------------
 * The old SpeedSensor code, kept here to prove that SpdFilt = 1 gives the
 * same readings as before. */
namespace {
struct OldSensor {
  uint32_t hz, teeth, timeoutMs, minRpm, sum = 0, n = 0, ms = 0xFFFF;
  bool seen = false, valid = false;
  int32_t rpm = 0;
  void Edge(uint32_t p) {
    seen = true;
    if (p == 0 || ms >= timeoutMs)
      return;
    sum += p;
    n++;
  }
  void Tick() {
    uint32_t s = sum, c = n;
    bool e = seen;
    sum = n = 0;
    seen = false;
    if (c == 0 && e) {
      ms = 0;
    } else if (c > 0) {
      ms = 0;
      rpm = (int32_t)(((uint64_t)hz * 60u * c) / ((uint64_t)s * teeth));
      valid = true;
    } else {
      if (ms < 0xFFFF)
        ms += 10;
      if (ms >= timeoutMs) {
        rpm = 0;
        valid = false;
      }
    }
    if (rpm < (int32_t)minRpm)
      rpm = 0;
  }
};

/* Tooth train simulator on the real 153846 Hz scan time base. Speed per
 * window from a callback; each period gets +-jitter %, an edge goes
 * missing with probability missPct / 1000 and an extra (noise) edge is
 * added somewhere in a period with probability extraPct / 1000. */
struct ToothSim {
  static constexpr double HZ = 153846.0;
  uint32_t lcg = 12345;
  double tNext = 0, tLastDelivered = -1;
  double winEnd = 0;
  double Rand() { // 0..1
    lcg = lcg * 1664525u + 1013904223u;
    return (lcg >> 8) / 16777216.0;
  }
  /// One 10 ms window at rpm (0 = no edges); feeds both sensors.
  template <class A, class B>
  void Window(double rpm, int teeth, double jitterPct, int missPm, int extraPm, A &a, B &b,
              double rpmEnd = -1) {
    double winStart = winEnd;
    winEnd += HZ / 100.0;
    if (rpmEnd < 0)
      rpmEnd = rpm;
    if (rpm <= 0) {
      tNext = winEnd; // shaft stopped: next edge counted from here
    }
    while (rpm > 0 && tNext < winEnd) {
      // Speed at this edge (a straight line from rpm to rpmEnd).
      double r = rpm + (rpmEnd - rpm) * (tNext - winStart) / (winEnd - winStart);
      double period = HZ * 60.0 / (r * teeth) * (1.0 + jitterPct / 100.0 * (2 * Rand() - 1));
      double t = tNext;
      tNext += period;
      bool miss = Rand() * 1000 < missPm;
      bool extra = Rand() * 1000 < extraPm;
      if (!miss)
        Deliver(t, a, b);
      if (extra)
        Deliver(t + period * (0.3 + 0.4 * Rand()), a, b);
    }
    a.Tick10ms();
    b.Tick();
  }
  template <class A, class B> void Deliver(double t, A &a, B &b) {
    uint32_t ti = (uint32_t)t, tl = (uint32_t)tLastDelivered;
    uint32_t p = tLastDelivered < 0 ? 0 : ti - tl;
    tLastDelivered = t;
    a.Edge(p);
    b.Edge(p);
  }
};
struct OldTickAdapter { // lets OldSensor sit in the "A" slot
  OldSensor &o;
  void Edge(uint32_t p) { o.Edge(p); }
  void Tick10ms() { o.Tick(); }
};
struct NullSensor {
  void Edge(uint32_t) {}
  void Tick() {}
};

struct Stats {
  double mean, sd;
  int32_t mn, mx;
};
Stats StatsOf(const int32_t *v, int n) {
  double s = 0, s2 = 0;
  Stats r = {0, 0, v[0], v[0]};
  for (int i = 0; i < n; i++) {
    s += v[i];
    s2 += (double)v[i] * v[i];
    r.mn = v[i] < r.mn ? v[i] : r.mn;
    r.mx = v[i] > r.mx ? v[i] : r.mx;
  }
  r.mean = s / n;
  double var = s2 / n - r.mean * r.mean;
  r.sd = var > 0 ? __builtin_sqrt(var) : 0;
  return r;
}

/// 185 rpm output shaft on oil drag (TeethOut 40 = 123 Hz) with noise.
Stats NoisyRun(uint8_t depth) {
  SpeedSensor s;
  s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
  s.SetFilter(depth);
  NullSensor nul;
  ToothSim sim;
  static int32_t v[500];
  for (int i = 0; i < 520; i++) {
    sim.Window(185, 40, 5, 5, 5, s, nul);
    if (i >= 20)
      v[i - 20] = s.Rpm();
  }
  return StatsOf(v, 500);
}
} // namespace

static void TestSpeedFilter() {
  // 1) SpdFilt = 1 is the old code, reading for reading, over a noisy run
  //    with steps, a stop and a restart.
  {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
    s.SetFilter(1);
    OldSensor o{(uint32_t)ToothSim::HZ, 40, 100, 30};
    ToothSim sim;
    int diff = 0;
    for (int i = 0; i < 1500; i++) {
      double rpm = i < 400 ? 185 : (i < 700 ? 1200 : (i < 800 ? 0 : 400));
      sim.Window(rpm, 40, 5, 15, 15, s, o);
      if (s.Rpm() != o.rpm || s.Valid() != o.valid)
        diff++;
    }
    CHECK_EQ(diff, 0);
  }

  // 2) Noise at 185 rpm (the 17 Dec bench case): before / after.
  Stats before = NoisyRun(1), after = NoisyRun(3);
  printf("  spdfilt 185 rpm, 0.5%% extra + 0.5%% missed edges, +-5%% jitter:\n"
         "    SpdFilt 1: mean %.1f sd %.1f min %d max %d\n"
         "    SpdFilt 3: mean %.1f sd %.1f min %d max %d\n",
         before.mean, before.sd, (int)before.mn, (int)before.mx, after.mean, after.sd,
         (int)after.mn, (int)after.mx);
  CHECK(after.sd * 3 < before.sd);
  CHECK(after.mean > 185 * 0.97 && after.mean < 185 * 1.03);
  CHECK(after.mx < 185 * 1.25);
  CHECK(after.mn > 185 * 0.75);

  // 3) Step 185 -> 370 rpm, and a real halving 370 -> 185: windows until
  //    the reading is within 5 % of the new speed.
  for (uint8_t depth = 1; depth <= 3; depth += 2) {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
    s.SetFilter(depth);
    NullSensor nul;
    ToothSim sim;
    for (int i = 0; i < 50; i++)
      sim.Window(185, 40, 0, 0, 0, s, nul);
    int up = -1, down = -1;
    for (int i = 0; i < 20; i++) {
      sim.Window(370, 40, 0, 0, 0, s, nul);
      if (up < 0 && s.Rpm() > 370 * 0.95 && s.Rpm() < 370 * 1.05)
        up = i + 1;
    }
    for (int i = 0; i < 20; i++) {
      sim.Window(185, 40, 0, 0, 0, s, nul);
      if (down < 0 && s.Rpm() > 185 * 0.95 && s.Rpm() < 185 * 1.05)
        down = i + 1;
    }
    printf("  spdfilt step SpdFilt %d: 185->370 in %d windows, 370->185 in %d\n", depth, up, down);
    // (An instant 2x jump costs one or two edges in the spike check.)
    CHECK(up > 0 && up <= depth + 2);
    CHECK(down > 0 && down <= depth + 2);
  }

  // 4) Lag on a ramp at high speed: input shaft 2000 -> 6000 rpm in 1 s
  //    (30 teeth, up to 3 kHz). Lag = how far behind the true speed the
  //    reading is, as time.
  for (uint8_t depth = 1; depth <= 3; depth += 2) {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 30, 100, 30);
    s.SetFilter(depth);
    NullSensor nul;
    ToothSim sim;
    double lagSum = 0;
    int nLag = 0;
    for (int i = 0; i < 100; i++) {
      double rpm = 2000 + 40.0 * i; // 4000 rpm/s
      sim.Window(rpm, 30, 0, 0, 0, s, nul, rpm + 40.0);
      if (i >= 10) {
        lagSum += (rpm + 40.0 - s.Rpm()) / 4.0; // ms behind the true speed now
        nLag++;
      }
    }
    printf("  spdfilt ramp 4000 rpm/s SpdFilt %d: reading %.1f ms behind\n", depth, lagSum / nLag);
    CHECK(lagSum / nLag < 5.0 * depth + 3.0);
  }

  // 4b) Pulling away hard from low speed: 40 -> 400 rpm in 300 ms
  //     (1200 rpm/s, periods shrink fast). The filter must keep up, not
  //     lock onto the old period.
  {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
    s.SetFilter(3);
    NullSensor nul;
    ToothSim sim;
    for (int i = 0; i < 20; i++)
      sim.Window(40, 40, 0, 0, 0, s, nul);
    for (int i = 0; i < 30; i++)
      sim.Window(40 + 12.0 * i, 40, 0, 0, 0, s, nul, 52 + 12.0 * i);
    printf("  spdfilt pull-away 40->400 rpm in 300 ms: reads %d at 400\n", (int)s.Rpm());
    CHECK(s.Rpm() > 400 - 1.2 * 25 && s.Rpm() < 400); // within ~25 ms of lag
  }

  // 5) Stop and restart: 0 and not valid after SpdTimeout, nothing stale
  //    afterwards, and the first reading after the restart is the new speed.
  {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
    s.SetFilter(3);
    NullSensor nul;
    ToothSim sim;
    for (int i = 0; i < 30; i++)
      sim.Window(370, 40, 0, 0, 0, s, nul);
    CHECK(s.Valid());
    int zeroAt = -1;
    for (int i = 0; i < 15; i++) {
      sim.Window(0, 40, 0, 0, 0, s, nul);
      if (zeroAt < 0 && s.Rpm() == 0)
        zeroAt = (i + 1) * 10;
      if (i < 9)
        CHECK_EQ(s.Rpm(), 370); // held, as before, until the timeout
    }
    CHECK_EQ(zeroAt, 100);
    CHECK(!s.Valid());
    int firstAt = -1;
    for (int i = 0; i < 6; i++) {
      sim.Window(185, 40, 0, 0, 0, s, nul);
      if (s.Rpm() != 0 && firstAt < 0) {
        firstAt = i + 1;
        CHECK(s.Rpm() > 185 * 0.97 && s.Rpm() < 185 * 1.03); // not mixed with 370
      }
    }
    CHECK(firstAt > 0 && firstAt <= 2);
    CHECK(s.Valid());
    // Below SpdMinRpm reads 0, as before (20 rpm < 30).
    for (int i = 0; i < 30; i++)
      sim.Window(20, 40, 0, 0, 0, s, nul);
    CHECK_EQ(s.Rpm(), 0);
  }

  // 6) Changing SpdFilt live starts the history again, no jump.
  {
    SpeedSensor s;
    s.Configure((uint32_t)ToothSim::HZ, 40, 100, 30);
    NullSensor nul;
    ToothSim sim;
    for (int i = 0; i < 10; i++)
      sim.Window(1000, 40, 0, 0, 0, s, nul);
    s.SetFilter(3);
    for (int i = 0; i < 3; i++) {
      sim.Window(1000, 40, 0, 0, 0, s, nul);
      CHECK(s.Rpm() > 950 && s.Rpm() < 1050);
    }
    s.SetFilter(0); // out of range: 1
    sim.Window(1000, 40, 0, 0, 0, s, nul);
    CHECK(s.Rpm() > 950 && s.Rpm() < 1050);
  }
}

void TestSpeedSens() {
  // 60 teeth, 1000 rpm -> 1000 edges/s -> 500 ticks at 500 kHz
  CHECK_EQ(SpeedSensor::PeriodToRpm(500000, 500, 60), 1000);
  CHECK_EQ(SpeedSensor::PeriodToRpm(500000, 0, 60), 0);

  SpeedSensor s;
  s.Configure(500000, 60, 100, 30);
  CHECK(!s.Valid());
  // First edge after start-up is dropped (period may span a wrap)
  s.Edge(500);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 0);
  for (int i = 0; i < 10; i++)
    s.Edge(500);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 1000);
  CHECK(s.Valid());
  // Tooth count is a parameter: same edges with 30 teeth = double speed
  s.Configure(500000, 30, 100, 30);
  for (int i = 0; i < 10; i++)
    s.Edge(500);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 2000);
  // Averaging over the window
  s.Configure(500000, 60, 100, 30);
  s.Edge(400);
  s.Edge(600);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 1000);
  // Holds through short gaps, 0 after the timeout
  for (int i = 0; i < 9; i++)
    s.Tick10ms();
  CHECK_EQ(s.Rpm(), 1000);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 0);
  CHECK(!s.Valid());
  // Below the minimum speed reads 0: 20 rpm = 25000 ticks per tooth
  s.Edge(25000);
  s.Tick10ms();
  s.Edge(25000);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 0);

  // A 40 kHz time base: 60 teeth at 1000 rpm =
  // 1000 edges/s = 40 samples per edge.
  s.Configure(40000, 60, 100, 30);
  s.Edge(40);
  s.Tick10ms();
  for (int i = 0; i < 10; i++)
    s.Edge(40);
  s.Tick10ms();
  CHECK_EQ(s.Rpm(), 1000);

  TestScanEdges();
  TestSpeedFilter();
}

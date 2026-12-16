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
/* Host test of the scheduler guard (schedguard.h), B9.
 *
 * A model of TIM4 and of libopeninv's Stm32Scheduler, closer to the chip
 * than the B8 test was: four channels, each with a compare value, a flag
 * (SR CCxIF) and an interrupt enable (DIER CCxIE); a counter that can be
 * stopped (CEN); the interrupt fires whenever a flag AND its enable are
 * both set. AddTask() is modelled step by step as in stm32scheduler.cpp
 * (stop counter, compare = 0, enable interrupt, counter = 0, start,
 * nextTask++), with the interrupt able to come in between any two steps.
 * Run() is libopeninv's: a task's flag is cleared after the task, and the
 * flags of channels not yet added are cleared too.
 *
 * Three guards are modelled after Run():
 *   GUARD_NONE   - B7 (no guard)
 *   GUARD_EGR    - B8 (sets the flag by hand, TIM_EGR CCxG)
 *   GUARD_RESYNC - B9 (moves the compare value to now + period, only once
 *                  all tasks are added; never sets a flag)
 *
 * One model tick = one timer count = 10 us. The prescaler is only loaded
 * at the first overflow, so the first lap after start-up can run at
 * 72 MHz (fastFirstLap); both cases are tested, as is a timer that does or
 * does not flag a match when started with counter == compare.
 */
#include "schedguard.h"
#include "test.h"

namespace {

enum Guard { GUARD_NONE, GUARD_EGR, GUARD_RESYNC };

struct Model {
  // TIM4
  uint16_t cnt = 1234; // whatever it was before the scheduler started
  bool cen = false;
  uint16_t ccr[4] = {0, 0, 0, 0};
  bool sr[4] = {false, false, false, false};
  bool dier[4] = {false, false, false, false};
  bool matchOnEnable = true; // CNT == CCR when started sets the flag
  // The prescaler (100 kHz) is only loaded at the first overflow, so the
  // first lap after start-up runs at 72 MHz: 720 counts per model tick.
  bool fastFirstLap = true, pscLoaded = false;
  // Scheduler
  int nextTask = 0;
  uint16_t period[4] = {0, 0, 0, 0};
  const uint16_t periodMs[3] = {1, 10, 100};
  bool armed = false;
  Guard guard = GUARD_NONE;
  // Time and load
  long t = 0;
  long ms1Ticks = 5, ms10Ticks = 20, ms100Ticks = 30;
  long longEvery = 0, longTicks = 0; // every Nth Ms10 call takes longTicks
  long ms10Calls = 0;
  long holdEvery = 0, holdTicks = 0; // interrupt held off now and then
  // Measurements
  long isrEntries = 0, softFlagSets = 0;
  long isrSinceMain = 0, maxIsrSinceMain = 0; // ISR entries in a row
  long lastMain = 0, maxMainGap = 0;           // main loop starvation
  long ms1Calls = 0, lastMs1 = -1, maxMs1Gap = 0;
  long firstMs100 = -1, lastMs100 = -1, maxMs100Gap = 0; // watchdog feed
  long slotCnt = 0, lastSlot = -1, maxSlotGap = 0;
  bool hung = false;
  const long hangTicks = 200000; // 2 s with main() stuck = hung

  void Count() {
    cnt++;
    if (cnt == 0)
      pscLoaded = true; // update event: prescaler loaded
    for (int i = 0; i < 4; i++)
      if (cnt == ccr[i])
        sr[i] = true;
  }
  void Tick() {
    t++;
    if (!cen)
      return;
    if (fastFirstLap && !pscLoaded) {
      for (int k = 0; k < 720 && !pscLoaded; k++)
        Count();
      return;
    }
    Count();
  }
  void Busy(long n) {
    for (long i = 0; i < n; i++)
      Tick();
  }
  bool Pending() const {
    for (int i = 0; i < 4; i++)
      if (sr[i] && dier[i])
        return true;
    return false;
  }
  void Ms1() {
    if (lastMs1 >= 0 && t - lastMs1 > maxMs1Gap)
      maxMs1Gap = t - lastMs1;
    lastMs1 = t;
    ms1Calls++;
    if (++slotCnt >= 10) { // one LIN slot every 10 calls
      slotCnt = 0;
      if (lastSlot >= 0 && t - lastSlot > maxSlotGap)
        maxSlotGap = t - lastSlot;
      lastSlot = t;
    }
    Busy(ms1Ticks);
  }
  void RunTask(int i) {
    if (i == 0)
      Ms1();
    else if (i == 1)
      Busy((longEvery && ++ms10Calls % longEvery == 0) ? longTicks : ms10Ticks);
    else {
      if (firstMs100 < 0)
        firstMs100 = t;
      if (lastMs100 >= 0 && t - lastMs100 > maxMs100Gap)
        maxMs100Gap = t - lastMs100;
      lastMs100 = t;
      Busy(ms100Ticks);
    }
  }
  void Run() { // Stm32Scheduler::Run()
    for (int i = 0; i < 4; i++) {
      if (i < nextTask && sr[i]) {
        ccr[i] = (uint16_t)(ccr[i] + period[i]);
        RunTask(i);
        sr[i] = false;
      } else if (i >= nextTask) {
        sr[i] = false;
      }
    }
  }
  void GuardAfterRun() {
    if (guard == GUARD_EGR) { // B8 SchedCatchUp()
      uint16_t c = cnt;
      bool f[3] = {sr[0], sr[1], sr[2]};
      for (int ch = 0; ch < 3; ch++)
        if (SchedMissed(c, ccr[ch], f[ch])) {
          sr[ch] = true; // TIM_EGR CCxG
          softFlagSets++;
        }
    } else if (guard == GUARD_RESYNC) { // B9 SchedResync()
      if (!armed)
        return;
      uint16_t c = cnt;
      bool f[3] = {sr[0], sr[1], sr[2]};
      for (int ch = 0; ch < 3; ch++)
        if (SchedMissed(c, ccr[ch], f[ch]))
          ccr[ch] = SchedResyncValue(cnt, periodMs[ch]);
    }
  }
  void Isr() {
    isrEntries++;
    if (++isrSinceMain > maxIsrSinceMain)
      maxIsrSinceMain = isrSinceMain;
    Tick(); // entry/exit cost
    Run();
    GuardAfterRun();
  }
  // Serve the interrupt until it stops asking (tail-chaining), then give
  // main() one tick. Returns false if main() never got back in.
  bool MainStep() {
    long start = t;
    while (Pending()) {
      Isr();
      if (t - start > hangTicks) {
        hung = true;
        return false;
      }
    }
    if (t - lastMain > maxMainGap)
      maxMainGap = t - lastMain;
    lastMain = t;
    isrSinceMain = 0;
    Tick();
    return true;
  }
  void Start() { // timer_enable_counter
    cen = true;
    if (matchOnEnable)
      for (int i = 0; i < 4; i++)
        if (cnt == ccr[i])
          sr[i] = true;
  }
  bool AddTask(int k) { // Stm32Scheduler::AddTask(), one step at a time
    cen = false;                                  if (!MainStep()) return false;
    ccr[k] = 0;                                   if (!MainStep()) return false;
    period[k] = (uint16_t)(periodMs[k] * 100);    if (!MainStep()) return false;
    dier[k] = true;                               if (!MainStep()) return false;
    cnt = 0;                                      if (!MainStep()) return false;
    Start();                                      if (!MainStep()) return false;
    nextTask++;                                   if (!MainStep()) return false;
    return true;
  }
  bool Boot() {
    for (int k = 0; k < 3; k++)
      if (!AddTask(k))
        return false;
    armed = true;
    return MainStep();
  }
  void Sim(long ticks) { // main loop after start-up
    long end = t + ticks;
    while (t < end && !hung) {
      if (holdEvery && t % holdEvery == 0) {
        Busy(holdTicks); // something else holds the interrupt off
        continue;
      }
      MainStep();
    }
  }
};

struct Result {
  bool hung;
  long ms1Gap, slotGap, ms1Calls, mainGap, maxIsrRow, softFlags, firstMs100;
};

Result Scenario(Guard g, bool matchOnEnable, bool fastLap, long holdEvery, long holdTicks,
                long longEvery, long longTicks, long ms1Ticks, long ticks) {
  Model m;
  m.guard = g;
  m.matchOnEnable = matchOnEnable;
  m.fastFirstLap = fastLap;
  m.holdEvery = holdEvery;
  m.holdTicks = holdTicks;
  m.longEvery = longEvery;
  m.longTicks = longTicks;
  m.ms1Ticks = ms1Ticks;
  if (m.Boot()) {
    // measure only after start-up
    m.maxMs1Gap = m.maxSlotGap = m.maxMainGap = m.maxIsrSinceMain = 0;
    m.lastMs1 = m.lastSlot = -1;
    m.ms1Calls = 0;
    m.Sim(ticks);
  }
  return {m.hung, m.maxMs1Gap, m.maxSlotGap, m.ms1Calls, m.maxMainGap,
          m.maxIsrSinceMain, m.softFlagSets, m.firstMs100};
}

} // namespace

void TestSchedGuard() {
  // Pure checks of the helpers on the 16-bit circle.
  CHECK(!SchedMissed(1000, 1100, false));   // compare still ahead
  CHECK(SchedMissed(1100, 1100, false));    // exactly at it, no flag: missed
  CHECK(SchedMissed(1290, 1100, false));    // 1.9 ms behind: missed
  CHECK(!SchedMissed(1290, 1100, true));    // flag set: it will run anyway
  CHECK(SchedMissed(10, 65500, false));     // behind, across the wrap
  CHECK(!SchedMissed(65500, 10, false));    // ahead, across the wrap
  CHECK(!SchedMissed(0, 10000, false));     // 100 ms task, a full period ahead
  CHECK_EQ(SchedResyncValue(1290, 1), 1390);
  CHECK_EQ(SchedResyncValue(65500, 1), 64); // wraps
  CHECK_EQ(SchedResyncValue(65000, 100), (uint16_t)(65000 + 10000));
  // A resynced compare value is never "missed" straight away.
  for (uint32_t n = 0; n < 65536; n += 7)
    for (int p = 0; p < 3; p++) {
      const uint16_t ms[3] = {1, 10, 100};
      CHECK(!SchedMissed((uint16_t)n, SchedResyncValue((uint16_t)n, ms[p]), false));
    }

  Result r, b7;
  // 1) Start-up, all four timer variants: B9 starts like B7 and the
  //    100 ms task (which feeds the watchdog) runs no later than in B7.
  for (int v = 0; v < 4; v++) {
    bool moe = v & 1, fast = v & 2;
    b7 = Scenario(GUARD_NONE, moe, fast, 0, 0, 0, 0, 5, 100000);
    r = Scenario(GUARD_RESYNC, moe, fast, 0, 0, 0, 0, 5, 100000);
    CHECK(!b7.hung);
    CHECK(!r.hung);
    CHECK_EQ(r.softFlags, 0);
    CHECK(r.firstMs100 >= 0 && r.firstMs100 <= b7.firstMs100);
  }

  // 2) No disturbance: B9 behaves exactly like B7.
  b7 = Scenario(GUARD_NONE, true, true, 0, 0, 0, 0, 5, 500000);
  r = Scenario(GUARD_RESYNC, true, true, 0, 0, 0, 0, 5, 500000);
  CHECK_EQ(r.ms1Gap, b7.ms1Gap);
  CHECK_EQ(r.slotGap, b7.slotGap);
  CHECK_EQ(r.ms1Calls, b7.ms1Calls);
  CHECK_EQ(r.slotGap, 1000); // exactly 10 ms between LIN slots

  // 3) Interrupt held off 1.9 ms every 50 ms (the bench symptom).
  b7 = Scenario(GUARD_NONE, true, true, 5000, 190, 0, 0, 5, 500000);
  CHECK(b7.slotGap > 60000); // B7: > 600 ms between LIN slots
  r = Scenario(GUARD_RESYNC, true, true, 5000, 190, 0, 0, 5, 500000);
  CHECK(!r.hung);
  CHECK(r.ms1Gap <= 300);    // at most 3 ms between 1 ms calls
  CHECK(r.slotGap <= 1300);  // LIN slots at most 13 ms apart
  CHECK(r.ms1Calls >= 4700); // up to 2 calls per 1.9 ms hold skipped

  // 4) The 10 ms task runs 2.5 ms long every 5th call.
  b7 = Scenario(GUARD_NONE, true, true, 0, 0, 5, 250, 5, 500000);
  CHECK(b7.ms1Gap > 60000);
  r = Scenario(GUARD_RESYNC, true, true, 0, 0, 5, 250, 5, 500000);
  CHECK(!r.hung);
  CHECK(r.ms1Gap <= 400);
  CHECK(r.slotGap <= 1400);

  // 5) The catch-up cannot loop. B9 never sets a flag by hand, so every
  //    interrupt comes from a real timer match. Overload: the 1 ms task
  //    itself takes 1.1 ms. B8 (flag set by hand) then keeps the
  //    interrupt running back to back and main() never gets back in.
  //    B9 lets main() back in within a few ms.
  for (int v = 0; v < 4; v++) {
    bool moe = v & 1, fast = v & 2;
    Result b8 = Scenario(GUARD_EGR, moe, fast, 0, 0, 5, 190, 110, 300000);
    CHECK(b8.hung);
    CHECK(b8.softFlags > 1000);
    r = Scenario(GUARD_RESYNC, moe, fast, 0, 0, 5, 190, 110, 300000);
    CHECK(!r.hung);
    CHECK_EQ(r.softFlags, 0);
    CHECK(r.maxIsrRow <= 3);
    CHECK(r.mainGap <= 400);
    CHECK(r.firstMs100 >= 0);
  }
  // 1 ms task at 1.5 ms: main() still gets back in.
  r = Scenario(GUARD_RESYNC, true, true, 0, 0, 0, 0, 150, 500000);
  CHECK(!r.hung);
  CHECK_EQ(r.softFlags, 0);
  CHECK(r.maxIsrRow <= 3);
  CHECK(r.mainGap <= 400);
  // Many mixed disturbances: B9 never hangs or loops.
  const long holds[4] = {0, 3000, 5000, 7000};
  const long holdLen[4] = {0, 120, 190, 400};
  const long longs[3] = {0, 3, 7};
  const long ms1[4] = {5, 60, 120, 200};
  for (int a = 0; a < 4; a++)
    for (int b = 0; b < 3; b++)
      for (int c = 0; c < 4; c++)
        for (int e = 0; e < 4; e++) {
          r = Scenario(GUARD_RESYNC, e & 1, e & 2, holds[a], holdLen[a],
                       longs[b], 300, ms1[c], 200000);
          CHECK(!r.hung);
          CHECK_EQ(r.softFlags, 0);
          CHECK(r.maxIsrRow <= 4);
          CHECK(r.mainGap <= 2000);
          CHECK(r.ms1Gap <= 2000); // never anything like 655 ms
          CHECK(r.firstMs100 >= 0);
        }
}

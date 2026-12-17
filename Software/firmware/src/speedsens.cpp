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
/*
 * Speed sensors: edge periods from the timer capture to rpm, with a
 * timeout so a dead sensor reads 0 and not valid.
 */
#include "speedsens.h"

// No edges yet: speed 0, not valid.
SpeedSensor::SpeedSensor()
    : timerHz(1000000), teeth(60), timeoutMs(100), minRpm(30), sumTicks(0),
      count(0), edgeSeen(false), msSinceEdge(0xFFFF), rpm(0), valid(false),
      refTicks(0), heldTicks(0), lastLong(false), lastMerged(false),
      depthReq(1), depth(1), winPos(0), pulseMinUs(0), fwdMinUs(0),
      fwdMaxUs(0), revMinUs(0), revMaxUs(0), holdHz(0), dir(DIR_UNKNOWN),
      candDir(DIR_UNKNOWN), candCount(0), pulseUs(0), shortCount(0) {
  for (int i = 0; i < SPD_FILT_MAX; i++)
    winTicks[i] = winCount[i] = 0;
}

// Filter depth in 10 ms windows (1 = old behaviour). Taken on the next tick.
void SpeedSensor::SetFilter(uint8_t windows) {
  if (windows < 1)
    windows = 1;
  if (windows > SPD_FILT_MAX)
    windows = SPD_FILT_MAX;
  depthReq = windows;
}

// Timer rate, teeth per turn, timeout and minimum speed.
void SpeedSensor::Configure(uint32_t hz, uint16_t t, uint16_t timeout,
                            uint16_t minR) {
  timerHz = hz;
  teeth = t ? t : 1;
  timeoutMs = timeout;
  minRpm = minR;
}

// Pulse checks (see speedsens.h). Defaults: all 0 = no filter, no
// direction (windows 0..0 never match).
void SpeedSensor::ConfigureDir(uint16_t pulseMin, uint16_t fwdMin, uint16_t fwdMax,
                               uint16_t revMin, uint16_t revMax, uint16_t hold) {
  pulseMinUs = pulseMin;
  fwdMinUs = fwdMin;
  fwdMaxUs = fwdMax;
  revMinUs = revMin;
  revMaxUs = revMax;
  holdHz = hold;
}

// End of one high pulse. widthTicks = how long it was high, periodTicks =
// time since the previous good tooth (both in timer ticks).
bool SpeedSensor::Pulse(uint32_t widthTicks, uint32_t periodTicks) {
  // Ticks to us in 32 bits (quick in the interrupt); anything over 4000
  // ticks (26 ms at the scan rate) is far too long anyway: shown as 65535.
  uint32_t us = widthTicks < 4000 ? (widthTicks * 1000000u) / timerHz : 0xFFFFu;
  if (us < pulseMinUs) {
    // Too short to be a sensor pulse: noise. Not a tooth.
    if (shortCount < 0xFFFFFFFFu)
      shortCount++;
    return false;
  }
  if (DefersEdges())
    Edge(periodTicks); // the tooth, now that it has passed the check
  pulseUs = us > 0xFFFF ? 0xFFFF : (uint16_t)us;
  // Fast (more than holdHz pulses a second) with a known direction: keep
  // it. periodTicks * holdHz < timerHz is "period shorter than 1/holdHz".
  if (dir != DIR_UNKNOWN && holdHz > 0 && periodTicks > 0 &&
      (uint64_t)periodTicks * holdHz < timerHz)
    return true;
  uint8_t d = DIR_UNKNOWN;
  if (us >= fwdMinUs && us <= fwdMaxUs)
    d = DIR_FWD;
  else if (us >= revMinUs && us <= revMaxUs)
    d = DIR_REV;
  if (d == DIR_UNKNOWN)
    return true; // fits neither window: no change
  candCount = (d == candDir && candCount < 255) ? candCount + 1 : 1;
  candDir = d;
  if (candCount >= DIR_CONFIRM)
    dir = d;
  return true;
}

// One edge with the time since the last one, in timer ticks.
void SpeedSensor::Edge(uint32_t periodTicks) {
  edgeSeen = true;
  // After a timeout the period may span a timer wrap: drop it. The next
  // edge starts counting again, with no reference period yet.
  if (periodTicks == 0 || msSinceEdge >= timeoutMs) {
    refTicks = heldTicks = 0;
    lastLong = lastMerged = false;
    return;
  }
  // No filter, or nothing to compare with yet (first period after a stop):
  // use it as it is.
  if (depth <= 1 || refTicks == 0) {
    Accept(periodTicks, true);
    return;
  }
  uint32_t ref = refTicks;
  if (heldTicks != 0) {
    // The last period was short. If it and this one add up to about one
    // normal period, the edge between them was noise: count them as one.
    uint32_t both = heldTicks + periodTicks, held = heldTicks;
    heldTicks = 0;
    if (both * 10 >= ref * 6 && both * 10 <= ref * 16) {
      Accept(both, false);
      lastMerged = true;
      return;
    }
    // Not one period: the speed really went up. Use both.
    Accept(held, true);
    Accept(periodTicks, true);
    return;
  }
  if (periodTicks * 10 < ref * 6) {
    if (!lastMerged) {
      heldTicks = periodTicks; // much shorter than usual: wait for the next
      return;
    }
    Accept(periodTicks, true); // short again right after a merge: real
    return;
  }
  if (periodTicks * 10 > ref * 16) {
    if (!lastLong) {
      lastLong = true; // much longer than usual (missed edge?): drop once
      return;
    }
    Accept(periodTicks, true); // long again: the speed really fell
    return;
  }
  Accept(periodTicks, false);
}

// A good period: count it and update the reference. The reference is a
// slow average of the normal periods (one quarter of each new one), so a
// single odd period does not move it much; a confirmed real change
// (trust) replaces it at once.
void SpeedSensor::Accept(uint32_t periodTicks, bool trust) {
  sumTicks += periodTicks;
  count++;
  refTicks = trust ? periodTicks : (3 * refTicks + periodTicks) / 4;
  lastLong = lastMerged = false;
}

// Edge period to rpm for a tooth count.
int32_t SpeedSensor::PeriodToRpm(uint32_t hz, uint32_t period, uint16_t t) {
  if (period == 0 || t == 0)
    return 0;
  return (int32_t)(((uint64_t)hz * 60u) / ((uint64_t)period * t));
}

// Speed from the good edges of the last "depth" 10 ms windows; speed 0
// and not valid once edges stop for the timeout.
void SpeedSensor::Tick10ms() {
  uint32_t s = sumTicks, n = count;
  bool seen = edgeSeen;
  sumTicks = 0;
  count = 0;
  edgeSeen = false;
  if (depthReq != depth) {
    // New filter depth: start the history again.
    depth = depthReq;
    for (int i = 0; i < SPD_FILT_MAX; i++)
      winTicks[i] = winCount[i] = 0;
    winPos = 0;
  }
  // Keep this window in place of the oldest, then add up the last "depth".
  winTicks[winPos] = s;
  winCount[winPos] = n;
  winPos = winPos + 1 >= depth ? 0 : winPos + 1;
  uint64_t sAll = 0;
  uint32_t nAll = 0;
  for (int i = 0; i < depth; i++) {
    sAll += winTicks[i];
    nAll += winCount[i];
  }
  if (seen)
    msSinceEdge = 0; // also the first edge after a timeout: speed follows
  else if (msSinceEdge < 0xFFFF)
    msSinceEdge += 10;
  if (msSinceEdge >= timeoutMs) {
    // No edge for the timeout: speed 0, and forget the old edges so
    // nothing stale comes back after a stop.
    rpm = 0;
    valid = false;
    dir = DIR_UNKNOWN; // stopped: the next pulses decide afresh
    candDir = DIR_UNKNOWN;
    candCount = 0;
    for (int i = 0; i < SPD_FILT_MAX; i++)
      winTicks[i] = winCount[i] = 0;
  } else if (nAll > 0) {
    // Average period over the good edges: total ticks / number of edges.
    rpm = (int32_t)(((uint64_t)timerHz * 60u * nAll) / (sAll * teeth));
    valid = true;
  }
  // Otherwise no good edge in the last windows: keep the last speed until
  // the timeout.
  if (rpm < minRpm)
    rpm = 0;
}

// No scans yet, levels window empty.
ScanEdges::ScanEdges() : n(0) {
  for (int c = 0; c < SCAN_MAX_CH; c++)
    last[c] = rise[c] = per[c] = 0;
  ResetLevels();
}

// Empty the min / max window.
void ScanEdges::ResetLevels() {
  for (int c = 0; c < SCAN_MAX_CH; c++) {
    mn[c] = 4095;
    mx[c] = 0;
  }
}

// Inner loop of Block(): min / max until the threshold test hits.
// Returns the sample that hit, or end. Few live values, so it all stays in
// registers (README "CPU load"). Not inlined: inlined into Block(), GCC
// -Os runs out of registers and keeps lo / hi on the stack.
__attribute__((noinline)) static const uint16_t *ScanRun(const uint16_t *p, const uint16_t *end,
                                                         int step, uint32_t mode,
                                                         uint32_t *lohi) {
  // mode = flip << 16 | thr: four register arguments, so nothing in the
  // loop comes from the stack.
  const uint32_t flip = mode >> 16, thr = mode & 0xFFFFu;
  uint32_t l = lohi[0], h = lohi[1];
  for (; p < end; p += step) {
    uint32_t v = *p;
    l = v < l ? v : l;
    h = v > h ? v : h;
    if ((v ^ flip) >= thr)
      break;
  }
  lohi[0] = l;
  lohi[1] = h;
  return p;
}

// One DMA half-buffer: edges and levels, channel by channel. Runs about
// 2400 times a second, so the inner loop is kept to a load, min / max and
// one compare: the AdcEdge test "at or below lo while high / at or above
// hi while low" becomes (v ^ flip) >= thr, with flip = 0xFFFF while high
// (0xFFFF - v >= 0xFFFF - lo is v <= lo). Same result as AdcEdge::Sample
// (host test TestScanEdges).
void ScanEdges::Block(const volatile uint16_t *buf, int scans, int nch,
                      SpeedSensor *const *sens) {
  if (nch > SCAN_MAX_CH)
    nch = SCAN_MAX_CH;
  // The DMA is filling the other half: this half is stable while we read.
  const uint16_t *base = (const uint16_t *)buf;
  for (int c = 0; c < nch; c++) {
    AdcEdge &e = edge[c];
    const uint32_t thrRise = e.Hi(), thrFall = 0xFFFFu - e.Lo();
    bool high = e.High();
    uint32_t lohi[2] = {mn[c], mx[c]};
    const uint16_t *first = base + c;
    const uint16_t *end = first + scans * nch;
    const uint16_t *p = first;
    while ((p = ScanRun(p, end, nch, high ? (0xFFFF0000u | thrFall) : thrRise, lohi)) < end) {
      high = !high;
      uint32_t at = n + (uint32_t)((p - first) / nch) + 1;
      SpeedSensor *s = sens[c];
      if (high) {
        rise[c] = at;
        if (!s->DefersEdges()) {
          // No short-pulse filter: count the tooth now, as always.
          per[c] = at - last[c];
          s->Edge(per[c]); // dropped inside after a timeout
          last[c] = at;
        }
      } else if (s->DefersEdges()) {
        // Pulse over: a tooth only if it was long enough. A rejected
        // pulse leaves last[] alone, so the next good tooth's period
        // runs from the previous good one.
        if (s->Pulse(at - rise[c], rise[c] - last[c]))
          last[c] = rise[c];
      } else {
        s->Pulse(at - rise[c], per[c]); // width and direction only
      }
      p += nch;
    }
    e.SetHigh(high);
    mn[c] = (uint16_t)lohi[0];
    mx[c] = (uint16_t)lohi[1];
  }
  n += (uint32_t)scans;
}

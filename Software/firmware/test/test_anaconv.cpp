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
#include "anaconv.h"
#include "speedsens.h"
#include "test.h"
#include <stdlib.h>

/// Counts an ideal ADC would read for sensor resistance rs on a
/// temperature input (pull-up rpu to 5 V, 10k/10k divider).
// ADC counts for sensor rs on a temperature input with pull-up rpu to
// 5 V (plain divider; the ADC sees the connector voltage). Clipped at
// full scale like the real ADC.
static int32_t TempCounts(int64_t rs, int64_t rpu) {
  int64_t v = 5000 * rs / (rpu + rs);
  int64_t c = (v * 4095 + 1650) / 3300;
  return (int32_t)(c > 4095 ? 4095 : c);
}

static bool Near(int32_t a, int32_t b, int32_t pct) {
  return llabs((long long)a - b) * 100 <= (long long)b * pct;
}

void TestAnaConv() {
  using namespace AnaConv;
  // mV <-> counts, 3.3 V reference
  CHECK_EQ(ToMv(0), 0);
  CHECK_EQ(ToMv(4095), 3300);
  CHECK_EQ(ToCounts(3300), 4095);
  // MCU die temperature, data sheet typical curve
  CHECK_EQ(McuTempC(ToCounts(1430)), 25);
  CHECK_EQ(McuTempC(ToCounts(1430 - 43 * 6)), 85); // 1.172 V
  CHECK_EQ(McuTempC(ToCounts(1430 + 43 * 6)), -35);

  // Board NTC: 10k B3950 to GND, 10k pull-up to 3V3.
  int32_t tb = 999;
  CHECK(BoardNtcC(2048, &tb)); // R = 10k: 25 degC
  CHECK_EQ(tb, 25);
  CHECK(BoardNtcC(3996, &tb));
  CHECK_EQ(tb, -40);
  CHECK(BoardNtcC(4000, &tb)); // colder than the table: clamped
  CHECK_EQ(tb, -40);
  CHECK(BoardNtcC(142, &tb));
  CHECK_EQ(tb, 125);
  CHECK(BoardNtcC(100, &tb)); // hotter than the table: clamped
  CHECK_EQ(tb, 125);
  CHECK(BoardNtcC(1951, &tb)); // between 25 (2048) and 30 (1825)
  CHECK_EQ(tb, 27);
  CHECK(BoardNtcC(815, &tb));
  CHECK_EQ(tb, 60);
  tb = 999;
  CHECK(!BoardNtcC(4095, &tb)); // open: pulled up
  CHECK(!BoardNtcC(0, &tb));    // shorted
  CHECK_EQ(tb, 999);
  // tBoard source: NTC when fitted and valid, else the die sensor.
  CHECK_EQ(BoardTempC(true, 2048, ToCounts(1430), &tb), 1);
  CHECK_EQ(tb, 25);
  CHECK_EQ(BoardTempC(true, 4095, ToCounts(1430 - 43 * 6), &tb), 0);
  CHECK_EQ(tb, 85);
  CHECK_EQ(BoardTempC(false, 2048, ToCounts(1430 - 43 * 6), &tb), 0);
  CHECK_EQ(tb, 85);
  CHECK_EQ(ToCounts(1650), 2048);
  CHECK_EQ(ToCounts(-5), 0);

  // Battery: 18.33 V full scale (Bob: 0.18 divider, V = Vadc x 5.556)
  CHECK_EQ(VbatMv(4095, 18330), 18330);
  CHECK(Near(VbatMv(ToCounts(12000 * 18 / 100), 18330), 12000, 1));

  // Temperature inputs: 2.7k pull-up to 5 V, ADC sees the connector
  // voltage directly (no divider). Sensor values from hot oil to about
  // 6 C come back within 1 %.
  const int32_t rs[] = {100, 470, 1180, 2200, 2500, 4000, 5000};
  for (int32_t r : rs)
    CHECK(Near(TempInputOhms(TempCounts(r, 2700), 2700), r, 1));
  // Damien's measurement: 2.25 V at PC1 is about 2209 ohm, 25 C oil
  // on the table (24 C on the Beta fit).
  CHECK(Near(TempInputOhms(ToCounts(2250), 2700), 2209, 1));
  CHECK_EQ(AtfTempC(TempInputOhms(ToCounts(2250), 2700)), 25);
  // Live TCU reading 17 Dec 2026: 2672 counts = 2153 mV, 2041 ohm, 27 C.
  CHECK_EQ(TempInputOhms(2672, 2700), 2041);
  CHECK_EQ(AtfTempC(TempInputOhms(2672, 2700)), 27);
  // Near the 3.3 V top of the ADC a cold sensor and an open wire look the
  // same: open (-1), which AtfRMin flags.
  CHECK_EQ(TempInputOhms(TEMPIN_CLIP_COUNTS, 2700), -1);
  CHECK(TempInputOhms(TEMPIN_CLIP_COUNTS - 1, 2700) > 5000);
  CHECK_EQ(TempInputOhms(TempCounts(100000000, 2700), 2700), -1); // open
  CHECK_EQ(TempInputOhms(TempCounts(6000, 2700), 2700), -1); // clipped
  CHECK_EQ(TempInputOhms(4095, 2700), -1);
  CHECK_EQ(TempInputOhms(0, 2700), 0); // short

  // Interpolation works on a falling-resistance (NTC) table, and on an
  // ascending (PTC-style) table.
  const int32_t rPts[] = {70, 190, 450, 1180, 3800, 26000};
  const int32_t tPts[] = {140, 100, 70, 40, 10, -30};
  CHECK_EQ(TempFromOhms(1180, rPts, tPts, 6), 40);
  CHECK_EQ(TempFromOhms(10, rPts, tPts, 6), 140);      // clamp hot end
  CHECK_EQ(TempFromOhms(90000, rPts, tPts, 6), -30);   // clamp cold end
  CHECK_EQ(TempFromOhms(815, rPts, tPts, 6), 55);      // halfway 450..1180
  // Oil and motor curves: Damien's 2 Dec 2026 points, within 1 C of the
  // 10 degC Beta table. Ends clamp. (16 C oil is 17 C because of
  // interpolation; 40 C is 39 C for the same reason.)
  CHECK_EQ(AtfTempC(4860), 6);
  CHECK_EQ(AtfTempC(3075), 17);
  CHECK_EQ(AtfTempC(2180), 25);
  CHECK_EQ(AtfTempC(1630), 33);
  CHECK_EQ(AtfTempC(1290), 39);
  CHECK_EQ(AtfTempC(1070), 45);
  CHECK_EQ(AtfTempC(915), 49);
  CHECK_EQ(AtfTempC(52733), -40);
  CHECK_EQ(AtfTempC(76), 150);
  CHECK_EQ(AtfTempC(20), 150);     // clamp hot end
  CHECK_EQ(AtfTempC(90000), -40);  // clamp cold end
  CHECK_EQ(MotTempC(5680), 7);
  CHECK_EQ(MotTempC(3650), 16);
  CHECK_EQ(MotTempC(2420), 25);
  CHECK_EQ(MotTempC(1720), 33);
  CHECK_EQ(MotTempC(1300), 39);
  CHECK_EQ(MotTempC(1050), 45);
  CHECK_EQ(MotTempC(870), 50);
  CHECK_EQ(MotTempC(89270), -40);
  CHECK_EQ(MotTempC(52), 150);
  // Ascending table works as well (PTC-style sensor)
  const int32_t rUp[] = {500, 1000};
  const int32_t tUp[] = {0, 100};
  CHECK_EQ(TempFromOhms(750, rUp, tUp, 2), 50);

  // Speed sensor edge finder: 0.7 V low / 1.4 V high, thresholds 0.9 /
  // 1.2 V. Noise between the thresholds must not make extra edges.
  AdcEdge e;
  e.Configure(ToCounts(900), ToCounts(1200));
  const int32_t lo = ToCounts(700), hi = ToCounts(1400), mid = ToCounts(1050);
  int edges = 0;
  for (int cyc = 0; cyc < 10; cyc++) {
    int32_t wave[] = {lo, lo, mid, hi, mid, hi, hi, mid, lo, mid, lo};
    for (int32_t v : wave)
      edges += e.Sample((uint16_t)v);
  }
  CHECK_EQ(edges, 10);
  // A signal that never goes below the low threshold gives one edge only
  AdcEdge e2;
  e2.Configure(ToCounts(900), ToCounts(1200));
  edges = 0;
  for (int i = 0; i < 20; i++)
    edges += e2.Sample((uint16_t)(i & 1 ? hi : mid));
  CHECK_EQ(edges, 1);

  // End to end: a 1000 rpm, 60-tooth square wave sampled at 40 kHz
  // (20 samples high, 20 low) through AdcEdge into SpeedSensor.
  SpeedSensor s;
  s.Configure(40000, 60, 100, 30);
  AdcEdge e3;
  e3.Configure(ToCounts(900), ToCounts(1200));
  uint32_t n = 0, last = 0;
  bool first = true;
  for (int win = 0; win < 3; win++) {
    for (int i = 0; i < 400; i++, n++) { // 10 ms
      if (e3.Sample((uint16_t)((n / 20) & 1 ? hi : lo))) {
        if (!first)
          s.Edge(n - last);
        first = false;
        last = n;
      }
    }
    s.Tick10ms();
  }
  CHECK_EQ(s.Rpm(), 1000);
}

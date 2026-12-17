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

namespace AnaConv {

// ADC counts to millivolts at the pin (12-bit, 3.3 V reference).
int32_t ToMv(int32_t c) { return (c * VREF_MV + ADC_FS / 2) / ADC_FS; }

// STM32 internal temperature sensor counts to degC (data sheet typical values).
int32_t McuTempC(int32_t counts) {
  // (1430 mV - V) / 4.3 mV + 25, rounded
  int32_t num = (1430 - ToMv(counts)) * 10;
  return (num >= 0 ? (num + 21) / 43 : (num - 21) / 43) + 25;
}

static const uint16_t boardNtc[] = {BOARD_NTC_TABLE};

// Board NTC counts to degC; false if the reading is open or shorted.
bool BoardNtcC(int32_t c, int32_t *degC) {
  if (c >= BOARD_NTC_OPEN || c <= BOARD_NTC_SHORT)
    return false;
  const int n = sizeof(boardNtc) / sizeof(boardNtc[0]);
  // NTC: counts fall as the temperature rises (TempMeas::Lookup, NTC).
  if (c >= boardNtc[0]) {
    *degC = BOARD_NTC_TMIN;
    return true;
  }
  for (int i = 1; i < n; i++) {
    if (c >= boardNtc[i]) {
      int32_t a = boardNtc[i - 1] - c, b = boardNtc[i - 1] - boardNtc[i];
      *degC = BOARD_NTC_TMIN + BOARD_NTC_STEP * (i - 1) +
              (BOARD_NTC_STEP * a + b / 2) / b;
      return true;
    }
  }
  *degC = BOARD_NTC_TMIN + BOARD_NTC_STEP * (n - 1);
  return true;
}

// Board temperature from the NTC if fitted and sane, else the chip's own sensor.
int BoardTempC(bool ntcFitted, int32_t ntcCounts, int32_t dieCounts, int32_t *degC) {
  if (ntcFitted && BoardNtcC(ntcCounts, degC))
    return 1;
  *degC = McuTempC(dieCounts);
  return 0;
}

// Millivolts at the pin to ADC counts (inverse of ToMv).
int32_t ToCounts(int32_t mv) {
  int32_t c = (mv * ADC_FS + VREF_MV / 2) / VREF_MV;
  return c < 0 ? 0 : (c > ADC_FS ? ADC_FS : c);
}

// Battery voltage from its divider: fsMv = volts at full ADC scale.
int32_t VbatMv(int32_t c, int32_t fsMv) {
  return (int32_t)(((int64_t)c * fsMv) / ADC_FS);
}

// Sensor resistance on a temperature input, ohm (see anaconv.h).
// The sensor and the 2.7k pull-up form a simple potential divider from
// 5 V, and the ADC pin sees the connector voltage directly (the 10k in
// the line only feeds the filter capacitor, there is no resistor to
// ground after it).
int32_t TempInputOhms(int32_t counts, int32_t rPullUp) {
  // The ADC tops out at 3.3 V. A reading at or near the top could be a
  // cold sensor or a broken wire, and we can't tell which, so call it
  // open (-1) and let the AtfRMin / AtfRMax check flag it.
  if (counts >= TEMPIN_CLIP_COUNTS)
    return -1;
  // Voltage at the connector, mV (the same as at the ADC pin).
  int32_t v = ToMv(counts);
  if (v <= 0)
    return 0; // shorted to ground
  // Pull-up divider: v = 5 V x Rs / (Rpu + Rs), so
  // Rs = v x Rpu / (5 V - v).
  return (int32_t)(((int64_t)v * rPullUp) / (5000 - v));
}

// Resistance to degC through the user's R / T table (interpolated).
// Oil (ATF) and motor NTC curves. Damien's 2 Dec 2026 resistances,
// 6-50 C, fitted with a Beta model (oil R25 = 2199 ohm, B = 3398 K;
// motor R25 = 2398 ohm, B = 3868 K). 10 degC steps from -40 to 150 C.
// Values from 10 C to 50 C are in the fitted range. The rest are
// extrapolated and provisional.
static const int32_t kNtcDegC[] = {
    -40, -30, -20, -10, 0, 10, 20, 30, 40, 50,
    60, 70, 80, 90, 100, 110, 120, 130, 140, 150};
static const int32_t kAtfOhms[] = {
    52733, 28959, 16675, 10013, 6241, 4022, 2671, 1822, 1274, 911,
    664, 493, 373, 286, 223, 176, 140, 113, 92, 76};
static const int32_t kMotOhms[] = {
    89270, 45120, 24069, 13467, 7862, 4768, 2992, 1936, 1288, 879,
    614, 437, 318, 235, 177, 135, 104, 82, 65, 52};
static const int kNtcPts = sizeof(kNtcDegC) / sizeof(kNtcDegC[0]);

int32_t AtfTempC(int32_t ohms) {
  return TempFromOhms(ohms, kAtfOhms, kNtcDegC, kNtcPts);
}

int32_t MotTempC(int32_t ohms) {
  return TempFromOhms(ohms, kMotOhms, kNtcDegC, kNtcPts);
}

int32_t TempFromOhms(int32_t r, const int32_t *rp, const int32_t *tp, int n) {
  if (n <= 0)
    return 0;
  if (n == 1)
    return tp[0];
  bool desc = rp[n - 1] < rp[0];
  // Clamp at the ends.
  if (desc ? r >= rp[0] : r <= rp[0])
    return tp[0];
  if (desc ? r <= rp[n - 1] : r >= rp[n - 1])
    return tp[n - 1];
  for (int i = 1; i < n; i++) {
    bool in = desc ? r >= rp[i] : r <= rp[i];
    if (in) {
      int32_t dr = rp[i] - rp[i - 1];
      if (dr == 0)
        return tp[i];
      return tp[i - 1] +
             (int32_t)(((int64_t)(r - rp[i - 1]) * (tp[i] - tp[i - 1])) / dr);
    }
  }
  return tp[n - 1];
}

} // namespace AnaConv

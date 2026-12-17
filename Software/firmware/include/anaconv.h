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
#ifndef ANACONV_H
#define ANACONV_H

#include <stdint.h>

/* Analogue front ends on the board (Bob's firmware_answers.md, 5),
 * as plain integer maths so it runs in the host tests. The ADC reference
 * is the 3.3 V supply (VDDA through L2), not a precision reference.
 */

/* Speed sensors on PA0 (ISS), PA1 (OSS) and PA2 (n6): two-wire current
 * sensors into a 220 ohm shunt, 7 mA / 14 mA = about 1.5 V / 3.1 V (bench
 * 17 Dec 2026: 1.54 V / 2.83 V at the pin after the RC filter). Both
 * levels sit inside the digital input's undefined band, so the pins are
 * sampled by ADC1 + DMA (Damien's choice) and an edge is a crossing of the
 * high threshold after the signal has been below the low one (hysteresis).
 * The thresholds are parameters (SpdAdcLo / SpdAdcHi, default 1750 / 2300).
 */
class AdcEdge
{
public:
   AdcEdge() : lo(0), hi(4095), high(false) {}
   void Configure(uint16_t loCounts, uint16_t hiCounts) {
      lo = loCounts;
      hi = hiCounts;
   }
   /// Feed one sample; true on a rising edge.
   bool Sample(uint16_t v) {
      if (!high && v >= hi) {
         high = true;
         return true;
      }
      if (high && v <= lo)
         high = false;
      return false;
   }
   bool High() const { return high; }
   uint16_t Lo() const { return lo; }
   uint16_t Hi() const { return hi; }
   /// For block processing (ScanEdges): carry the state across blocks.
   void SetHigh(bool h) { high = h; }

private:
   uint16_t lo, hi;
   bool high;
};

namespace AnaConv
{
const int32_t ADC_FS = 4095;
const int32_t VREF_MV = 3300;
/// Pull-ups to 5 V on the temperature inputs, ohm: 2.7k on both (Bob's
/// BOM; R21 on TempIn1 in Damien's schematic).
const int32_t TEMPIN1_PULLUP = 2700;
const int32_t TEMPIN2_PULLUP = 2700;

/// ADC counts -> mV at the pin.
int32_t ToMv(int32_t counts);
/// mV at the pin -> ADC counts (for thresholds set in mV).
int32_t ToCounts(int32_t mv);
/// Battery: divider 1.8k / (8.2k + 1.8k) = 0.18, so V = Vadc x 5.556 and
/// 3.3 V at the pin = 18.33 V. fsMv is the VbatScale parameter.
int32_t VbatMv(int32_t counts, int32_t fsMv);

/** Sensor resistance on a temperature input, ohm.
 *
 * How the input is wired (Damien's schematic, TempIn1 to PC1; TempIn2 is
 * built the same way): the connector pin has a 2.7k pull-up (R21) to
 * +5 V and a TVS diode to ground. From there a 10k resistor (R23) runs
 * to the ADC pin, which has a 1 uF capacitor to ground. The 10k and the
 * 1 uF are only a noise filter: nothing pulls the ADC pin down, and the
 * ADC input draws almost no current, so the ADC sees the same voltage
 * as the connector pin.
 *
 * So the sensor (Rs) and the pull-up make a plain divider from 5 V:
 *   V  = 5 V x Rs / (rPullUp + Rs)
 *   Rs = V x rPullUp / (5 V - V)
 * Example: 2.25 V with the 2.7k pull-up gives 2209 ohm (about 25 C oil).
 *
 * Limit: the ADC can only measure up to 3.3 V, which is about 5.2k with
 * the 2.7k pull-up (about 5 C on the oil curve, 7-8 C on the motor
 * curve). Readings at or above TEMPIN_CLIP_COUNTS (about 3.26 V, 5.1k)
 * can't be told apart from a broken wire, so they return -1 (open) and
 * the AtfRMin / AtfRMax check flags a sensor fault. A shorted input
 * returns 0.
 *
 * (Before 17 Dec 2026 this function wrongly assumed a 10k/10k divider
 * in front of the ADC, so it doubled the voltage and read a healthy
 * sensor at room temperature as about 100k, i.e. open.)
 */
const int32_t TEMPIN_CLIP_COUNTS = 4050;
int32_t TempInputOhms(int32_t counts, int32_t rPullUp);

/** Temperature from a resistance table (any monotonic order, n points).
 * Clamped at the ends. */
int32_t TempFromOhms(int32_t ohms, const int32_t *rPts, const int32_t *tPts, int n);

/** Oil (ATF) or motor temperature, degC, from the sensor resistance.
 * Both use a 10 degC resistance table (TempFromOhms: straight lines
 * between the points, clamped at the ends). The tables come from
 * Damien's 2 Dec 2026 bench readings (6-50 C) fitted with a Beta model:
 *   oil   R25 = 2199 ohm, B = 3398 K
 *   motor R25 = 2398 ohm, B = 3868 K
 * Entries from 10 C to 50 C are in the fitted range. Entries outside
 * 6-50 C are extrapolated and provisional until we have colder and
 * hotter readings. */
int32_t AtfTempC(int32_t ohms);
int32_t MotTempC(int32_t ohms);

/** STM32F107 internal temperature sensor (ADC1_IN16), degC. Data sheet
 * typical values: V25 = 1.43 V, slope 4.3 mV/degC, T = (V25 - V) / slope
 * + 25. Not calibrated per part: V25 spreads 1.34..1.52 V, so the reading
 * can be some 20 degC off. A die temperature, used as the board
 * temperature when the board NTC reads invalid. */
int32_t McuTempC(int32_t counts);

/* Board NTC TH1 on PB0, in the libopeninv / ZombieVerter TempMeas
 * style: a table of ADC counts at fixed temperature steps, interpolated.
 * Circuit (Bob): 10k NTC at 25 degC, B 3950 K, to GND,
 * 10k pull-up to 3V3, so counts = 4095 x R / (R + 10k) with
 * R = 10k x exp(3950 x (1/T - 1/298.15)), -40..125 degC in 5 degC steps.
 */
#define BOARD_NTC_TMIN -40 // degC, first table entry
#define BOARD_NTC_STEP 5 // degC between table entries
#define BOARD_NTC_TABLE                                                        \
  3996, 3955, 3900, 3830, 3740, 3629, 3495, 3337, 3156, 2955, 2738, 2510,      \
      2278, 2048, 1825, 1614, 1419, 1241, 1081, 940, 815, 707, 613, 532, 462,  \
      401, 350, 305, 267, 234, 206, 181, 160, 142
/// Counts outside this window mean open (pulled up) or shorted: not valid.
#define BOARD_NTC_OPEN 4050 // ADC counts (12 bit)
#define BOARD_NTC_SHORT 40 // ADC counts (12 bit)
/** Board NTC temperature, degC, clamped to the table ends. Returns false
 * (and leaves *degC alone) for an open or shorted sensor. */
bool BoardNtcC(int32_t counts, int32_t *degC);
/** tBoard source: the NTC if fitted and valid, else the die sensor.
 * Returns 1 when the NTC was used, 0 for the die. */
int BoardTempC(bool ntcFitted, int32_t ntcCounts, int32_t dieCounts, int32_t *degC);
} // namespace AnaConv

#endif // ANACONV_H

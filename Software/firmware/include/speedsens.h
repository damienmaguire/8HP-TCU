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
#ifndef SPEEDSENS_H
#define SPEEDSENS_H

#include "anaconv.h" // AdcEdge
#include <stdint.h>

/* Hall speed sensor: edge periods -> rpm.
 *
 * Source: 330E_MECHATRONIC_PINOUT.md section 1. The OEM firmware is set
 * up for 60 pulses per revolution on all three channels, a 30 rpm minimum
 * and a 100 ms timeout [C], but public 8HP data says about 28 teeth
 * (input) and 40 (output) [H]. The tooth count is therefore a parameter
 * per sensor, to be set after a bench spin test (open question Q3).
 *
 * The sensor pins are scanned by ADC1 at SPEED_TIMER_HZ (hwdefs.h) and
 * ScanEdges below finds the edges; it calls Edge() with the number of
 * scans since the previous edge (32 bit, no wrap in practice).
 * Tick10ms() turns the edges into an average speed. No edge for
 * timeoutMs means 0 rpm.
 *
 * Filter (SetFilter, parameter SpdFilt, 17 Dec 2026). At low speed there
 * are only one or two edges per 10 ms, so one extra edge (noise) or one
 * missed edge made a single reading jump to about 2x or 0.5x. With a
 * depth of 2 or more:
 *  - Spike rejection, per edge. Each period is compared with the usual
 *    period (a slow average of the recent good ones). A period under 0.6x
 *    the usual one is held back and added to the next one: if the two
 *    together look like one normal period, it was an extra edge and they
 *    count as one period. A period over 1.6x the usual one (a missed
 *    edge) is dropped once; if the next one is long too, the speed really
 *    fell and it is used. A real sudden change gets through after one or
 *    two edges.
 *  - Smoothing: the speed is worked out from all the good edges and
 *    their total time over the last "depth" 10 ms windows (a time-weighted
 *    average period), so it stays right at low and high speed.
 * Depth 1 is exactly the old behaviour (this window only, no rejection).
 *
 * Direction and pulse width (ConfigureDir, 17 Dec 2026). The 8HP speed
 * sensors are two-wire current sensors: a steady low current, and one
 * short high-current pulse per tooth. The length of that pulse tells the
 * direction: about 60 us forward and 120 us reverse (OEM 330e software
 * windows 60 +- 10 us and 120 +- 18 us [C], Ian's RE). ScanEdges times
 * each high pulse (from the rising to the falling threshold crossing) and
 * hands it to Pulse():
 *  - Noise filter: a pulse shorter than pulseMinUs is not a tooth (a real
 *    one is never under about 45-50 us). It is counted in ShortCount()
 *    and ignored: no tooth, and it does not split the tooth period.
 *    With pulseMinUs = 0 this filter is off and the teeth are counted at
 *    the rising edge exactly as before.
 *  - Direction: a width inside the forward window means forward, inside
 *    the reverse window reverse; anything else leaves the direction as
 *    it was. Two pulses in a row must agree before it changes. Above
 *    holdHz pulses per second the direction is held, not re-read (the
 *    OEM does the same above 850 Hz [C]: a gearbox cannot reverse at
 *    speed). After the speed timeout (stopped) it is unknown again.
 * The widths are measured at the ADC, after the RC filter on the board,
 * so they read a little longer than the sensor's own pulse; the windows
 * are parameters to allow for that (README "Speed sensor direction").
 */
class SpeedSensor
{
public:
   SpeedSensor();
   void Configure(uint32_t timerHz, uint16_t teeth, uint16_t timeoutMs,
                  uint16_t minRpm);
   /// From the capture ISR: timer ticks between this edge and the last.
   void Edge(uint32_t periodTicks);
   /// Filter depth in 10 ms windows, 1..SPD_FILT_MAX (1 = no filter).
   /// Safe to call any time: the history is cleared on the next Tick10ms
   /// if the depth changed.
   void SetFilter(uint8_t windows);
   /// Every 10 ms: update the speed.
   void Tick10ms();
   int32_t Rpm() const { return rpm; }
   /// True while edges are arriving (false after a timeout).
   bool Valid() const { return valid; }

   /// rpm from an average period: 60 * f / (period * teeth).
   static int32_t PeriodToRpm(uint32_t timerHz, uint32_t periodTicks,
                              uint16_t teeth);

   static const uint8_t SPD_FILT_MAX = 8;

   /// Direction readout (Dir()).
   enum { DIR_UNKNOWN = 0, DIR_FWD = 1, DIR_REV = 2 };
   /// Pulses in a row that must agree before the direction changes.
   static const uint8_t DIR_CONFIRM = 2;
   /// Pulse checks, all in microseconds at the ADC; holdHz in pulses per
   /// second (0 = never hold). pulseMinUs 0 = no short-pulse filter.
   void ConfigureDir(uint16_t pulseMinUs, uint16_t fwdMinUs, uint16_t fwdMaxUs,
                     uint16_t revMinUs, uint16_t revMaxUs, uint16_t holdHz);
   /// True when teeth are only counted once their pulse has ended and
   /// passed the short-pulse filter (pulseMinUs > 0).
   bool DefersEdges() const { return pulseMinUs > 0; }
   /// From ScanEdges at the end of each high pulse: its width and the time
   /// from the previous good tooth to this one, both in timer ticks.
   /// Returns false if the pulse was too short (noise, ignored).
   bool Pulse(uint32_t widthTicks, uint32_t periodTicks);
   /// 0 unknown, 1 forward, 2 reverse.
   uint8_t Dir() const { return dir; }
   /// Width of the last good pulse in us (0 = none yet).
   uint16_t PulseUs() const { return pulseUs; }
   /// Pulses rejected as too short since start-up.
   uint32_t ShortCount() const { return shortCount; }

private:
   void Accept(uint32_t periodTicks, bool trust);

   uint32_t timerHz;
   uint16_t teeth;
   uint16_t timeoutMs;
   uint16_t minRpm;
   volatile uint32_t sumTicks;
   volatile uint32_t count;
   volatile bool edgeSeen;
   uint32_t msSinceEdge;
   int32_t rpm;
   bool valid;
   // Filter. Spike rejection state (edge interrupt only):
   uint32_t refTicks;   // usual period (slow average), 0 = none yet
   uint32_t heldTicks;  // a short period held back, 0 = none
   bool lastLong;       // the last period was dropped as too long
   bool lastMerged;     // the last good period was two merged ones
   // Smoothing (Tick10ms only): good edges and ticks per 10 ms window.
   volatile uint8_t depthReq; // asked for by SetFilter
   uint8_t depth;             // in use
   uint8_t winPos;
   uint32_t winTicks[SPD_FILT_MAX];
   uint32_t winCount[SPD_FILT_MAX];
   // Direction and pulse width (Pulse(), edge interrupt; dir is reset by
   // Tick10ms after a timeout).
   uint16_t pulseMinUs, fwdMinUs, fwdMaxUs, revMinUs, revMaxUs, holdHz;
   volatile uint8_t dir;
   uint8_t candDir, candCount; // the last reading and how often in a row
   volatile uint16_t pulseUs;
   volatile uint32_t shortCount;
};

/// OEM substitute temperature when the ATF sensor is faulty [C].
const int32_t ATF_SUBSTITUTE_C = 120;

/** Speed front end: ADC1 scans the speed pins back to back
 * (continuous scan, circular DMA), and the DMA half / full interrupts hand
 * over a block of scans. Block() walks one block, channel by channel,
 * finds the rising edges with AdcEdge (hysteresis) and gives each sensor
 * the period since its last edge in scans. The scan count is the time
 * base, so the sensors are configured with the scan rate as timerHz.
 * Buffer layout: buf[scan * nch + ch]. Also keeps the lowest and highest
 * level seen per channel for the sensor diagnosis (mV levels).
 * It also times each high pulse (rising to falling crossing) for the
 * direction and the short-pulse filter (SpeedSensor::Pulse). When that
 * filter is on, a tooth is reported at the end of its pulse, with the time
 * from the previous good tooth's rising edge to this one's.
 */
#define SCAN_MAX_CH 3
class ScanEdges
{
public:
   ScanEdges();
   AdcEdge edge[SCAN_MAX_CH];
   /// Process `scans` scans of `nch` channels; sens[ch] gets the edges.
   void Block(const volatile uint16_t *buf, int scans, int nch, SpeedSensor *const *sens);
   uint32_t Scans() const { return n; }
   uint16_t Min(int ch) const { return mn[ch]; }
   uint16_t Max(int ch) const { return mx[ch]; }
   /// Start a new min / max window (100 ms task).
   void ResetLevels();

private:
   uint32_t n;                 // scans processed so far
   uint32_t last[SCAN_MAX_CH]; // scan count at the last good rising edge
   uint32_t rise[SCAN_MAX_CH]; // scan count at the latest rising edge
   uint32_t per[SCAN_MAX_CH];  // period given to Edge() at that rise
   uint16_t mn[SCAN_MAX_CH], mx[SCAN_MAX_CH];
};

#endif // SPEEDSENS_H

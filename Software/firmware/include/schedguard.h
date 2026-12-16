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
#ifndef SCHEDGUARD_H_INCLUDED
#define SCHEDGUARD_H_INCLUDED

#include <stdint.h>

/* Scheduler guard (B9, replaces the B8 guard).
 *
 * The libopeninv scheduler runs each task when TIM4 (counting at 100 kHz,
 * 0..65535) reaches that task's compare value, then moves the compare
 * value on by the task period (100 counts for the 1 ms task). If the timer
 * interrupt is served more than one period late, the new compare value is
 * already behind the counter. The timer then does not match again until
 * the counter has gone all the way round: 65536 counts = 655.36 ms. For the
 * 1 ms task that means no LIN slots and no valve updates for that long
 * (the bench LIN log of 16 December 2026: bursts of slots 10 ms apart,
 * then 665 ms = 10 ms + 655.36 ms of silence).
 *
 * SchedMissed() spots that case: the task is not waiting to run (its flag
 * is clear) but its compare value is at or behind the counter.
 * SchedResyncValue() gives the new compare value: now + one period, so the
 * task runs one period later. Missed runs are skipped, not made up.
 *
 * Why not B8's way: B8 raised the task's flag by hand with the timer's
 * "generate compare event" bit (TIM_EGR CCxG). Then the timer interrupt
 * (the highest priority in this firmware) can trigger itself: whenever
 * the tasks cannot get back on time, every pass sets the flag again and
 * the interrupt runs back to back, so the main loop (terminal / web UI),
 * the LIN UART and CAN interrupts get no time, and while main() is still
 * adding the tasks the 100 ms task (which feeds the watchdog) is never
 * added. B8 hung the processor on the bench (16 December 2026). B9 never
 * sets a flag, and does nothing until all tasks have been added, so the
 * interrupt only ever comes from a real timer match.
 *
 * "At or behind" is worked out on the 16-bit circle: counter - compare is
 * 0..32767 when the compare value has already been passed. A compare value
 * that is still ahead gives 32768..65535. Every task period here (1, 10 and
 * 100 ms = 100, 1000, 10000 counts) is well under half the circle.
 * The counter must be read BEFORE the flags, so that a match that happens
 * between the two reads shows up as a set flag, not as a miss.
 */
static inline bool SchedMissed(uint16_t counter, uint16_t compare, bool flagSet) {
  if (flagSet)
    return false; // the timer already asked for this task; it will run
  return (uint16_t)(counter - compare) < 0x8000u;
}

/* New compare value for a missed task: one period (in ms, 100 counts per
 * ms) after the counter value "now". */
static inline uint16_t SchedResyncValue(uint16_t now, uint16_t periodMs) {
  return (uint16_t)(now + periodMs * 100u);
}

#endif

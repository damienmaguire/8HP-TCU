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
#include "linpump.h"
#include <cstdio>
#include "test.h"

/// Pump response for id: data + LIN checksum.
static void Resp(uint8_t id, const uint8_t d[8], uint8_t out[9], bool enh = true) {
  for (int i = 0; i < 8; i++)
    out[i] = d[i];
  out[8] = Lin::Checksum(enh, Lin::Pid(id), d, 8);
}

/// A valid 0x32: op point op, alive cnt.
static void Status32(uint8_t op, uint8_t cnt, uint8_t out[9], uint8_t eb0 = 0,
                     uint8_t eb1 = 0, bool stopped = false) {
  uint8_t d[8] = {eb0, eb1, op, (uint8_t)(stopped ? 0 : 0x40), 25, 135, 0, (uint8_t)(cnt & 0x0F)};
  d[6] = Lin::Crc8(&d[2], 1);
  Resp(LINPUMP_ID_STATUS, d, out);
}

struct Bus {
  int n30, n32, n33, n34;
  uint8_t cmd[8];
  uint8_t alive32, alive33, alive34;
  bool answer;
  uint8_t eb0;
  bool stopped; // report 0 rpm
};

/// Run the master for ms; the fake pump answers every poll with valid
/// frames (if b.answer).
static void Run(LinPump &p, Bus &b, int ms, bool active, bool run, int32_t oil) {
  for (int t = 0; t < ms; t++) {
    LinSlot s;
    if (!p.Tick1ms(active, run, oil, &s))
      continue;
    if (s.publish) {
      CHECK_EQ(s.id, LINPUMP_ID_CMD);
      for (int i = 0; i < 8; i++)
        b.cmd[i] = s.data[i];
      b.n30++;
      continue;
    }
    uint8_t r[9];
    if (s.id == LINPUMP_ID_STATUS) {
      b.n32++;
      if (b.answer) {
        Status32(run ? 0x55 : 0xAA, ++b.alive32, r, b.eb0, 0, b.stopped);
        CHECK(p.OnResponse(s.id, r, 9));
      }
    } else if (s.id == LINPUMP_ID_AUX1) {
      b.n33++;
      uint8_t d[8] = {0, 0, 0x50, 0x12, 0x34, 0x56, 0x78, (uint8_t)(++b.alive33 & 15)};
      Resp(s.id, d, r);
      if (b.answer)
        CHECK(p.OnResponse(s.id, r, 9));
    } else {
      b.n34++;
      uint8_t d[8] = {0, 0, 0x21, 0x27, 0x05, 0, 0, (uint8_t)(++b.alive34 & 15)};
      Resp(s.id, d, r);
      if (b.answer)
        CHECK(p.OnResponse(s.id, r, 9));
    }
  }
}

/// The required command sequence, written out step by step as a reference:
/// the cold start of the working Universal-Inverter pump controller (BMW_PHEV
/// commit 9522306, src/bmwoilpump.cpp: UpdateStartState, FillCommand), but
/// with byte 6 = 0xB7 (CRC of 0x55) from the first run frame instead of
/// 0x73 and then a copy of the pump's byte 6.
/// It is stepped every 10 ms (one update before each batch of ten 1 ms ticks).
struct UiRef {
  enum { COLD, READY, STARTING, ECHO } st;
  uint16_t stateTicks, statusAge;
  uint8_t status32[8];
  bool newStatus;
  UiRef() : st(COLD), stateTicks(0), statusAge(180), newStatus(false) {
    for (int i = 0; i < 8; i++)
      status32[i] = 0;
  }
  void Update(bool run) { // UpdateStartState()
    if (statusAge < 180)
      statusAge++;
    if (stateTicks < 0xFFFF)
      stateTicks++;
    if (st != COLD && statusAge >= 180) {
      st = COLD;
      stateTicks = 0;
    }
    switch (st) {
    case COLD:
      if (stateTicks >= 90)
        st = READY;
      break;
    case READY:
      if (run && stateTicks >= 90 + 10) {
        st = STARTING;
        newStatus = false;
      }
      break;
    case STARTING:
      if (!run)
        st = READY;
      else if (newStatus && status32[0] == 0)
        st = ECHO;
      break;
    default:
      break;
    }
    newStatus = false;
  }
  void Frame(uint8_t d[7], bool run) const { // FillCommand(), bytes 0..6
    bool sendRun = run && (st == STARTING || st == ECHO);
    d[0] = sendRun ? 0x55 : 0xAA;
    d[1] = 0;
    d[2] = st == COLD ? 0x0A : 0x42;
    d[3] = d[4] = d[5] = 0;
    d[6] = sendRun ? 0xB7 : 0x73; // CRC-8 of byte 0; never 0x73 with run
  }
  void OnStatus(const uint8_t f[8]) { // ProcessResponse()
    for (int i = 0; i < 8; i++)
      status32[i] = f[i];
    statusAge = 0;
    newStatus = true;
  }
};

/// Run the TCU pump code and the reference side by side against the same
/// fake pump and compare every distinct 0x30 frame (bytes 0..6).
/// pumpModel 0: the pump's byte 6 is the CRC of its byte 2 (Ian's decode);
/// 1: the pump's byte 6 is an echo of the byte 6 it was last sent.
/// The pump answers from answerFrom ms; the run request is dropped from
/// runOffFrom to runOffTo ms. Returns the number of frame changes seen.
static int CompareWithUi(int pumpModel, int answerFrom, int runOffFrom, int runOffTo, int totalMs) {
  LinPump p;
  UiRef ref;
  uint8_t pending[8];
  bool havePending = false;
  uint8_t lastOp = 0xAA, lastB6 = 0x73;
  unsigned alive = 0;
  uint8_t prevT[7] = {0xEE, 0, 0, 0, 0, 0, 0}, prevR[7] = {0xEE, 0, 0, 0, 0, 0, 0};
  int n = 0;
  for (int t = 1; t <= totalMs; t++) {
    bool run = !(t >= runOffFrom && t < runOffTo);
    if ((t - 1) % 10 == 0) {
      if (havePending)
        ref.OnStatus(pending);
      havePending = false;
      ref.Update(run);
    }
    LinSlot s;
    if (!p.Tick1ms(true, run, 40, &s))
      continue;
    if (s.publish) {
      uint8_t rf[7];
      ref.Frame(rf, run);
      lastOp = s.data[0];
      lastB6 = s.data[6];
      bool tc = false, rc = false;
      for (int i = 0; i < 7; i++) {
        tc |= s.data[i] != prevT[i];
        rc |= rf[i] != prevR[i];
      }
      // The TCU and the reference may change frame one 20 ms slot apart
      // (the reference steps every 10 ms), so compare frame by frame at
      // the points where either one changes.
      if (tc || rc) {
        n++;
        bool same = true;
        for (int i = 0; i < 7; i++)
          same &= s.data[i] == rf[i];
        CHECK(same);
        if (!same)
          printf("   frame mismatch at %d ms: TCU %02X %02X %02X %02X %02X %02X %02X, ref %02X %02X %02X %02X %02X %02X %02X\n",
                 t, s.data[0], s.data[1], s.data[2], s.data[3], s.data[4], s.data[5], s.data[6],
                 rf[0], rf[1], rf[2], rf[3], rf[4], rf[5], rf[6]);
        for (int i = 0; i < 7; i++) {
          prevT[i] = s.data[i];
          prevR[i] = rf[i];
        }
      }
      continue;
    }
    if (s.id == LINPUMP_ID_STATUS && t >= answerFrom) {
      uint8_t d[8] = {0, 0, lastOp, 0x40, 25, 135, 0, (uint8_t)(++alive & 15)};
      d[6] = pumpModel == 0 ? Lin::Crc8(&d[2], 1) : lastB6;
      uint8_t r[9];
      Resp(s.id, d, r);
      p.OnResponse(s.id, r, 9);
      for (int i = 0; i < 8; i++)
        pending[i] = d[i];
      havePending = true;
    }
  }
  return n;
}

void TestLinPump() {
  // Protected IDs on the wire: F0 / 32 / 73 / B4 (Ian, section 3)
  CHECK_EQ(Lin::Pid(0x30), 0xF0);
  CHECK_EQ(Lin::Pid(0x32), 0x32);
  CHECK_EQ(Lin::Pid(0x33), 0x73);
  CHECK_EQ(Lin::Pid(0x34), 0xB4);
  CHECK_EQ(Lin::Pid(0x3C), 0x3C);
  CHECK_EQ(Lin::Pid(0x3D), 0x7D);

  // CRC-8, poly 0x1D, init 0, no final XOR: AA -> 73, 55 -> B7, CC -> A9,
  // 33 -> 6D (Ian's table)
  const uint8_t aa = 0xAA, x55 = 0x55, cc = 0xCC, x33 = 0x33;
  CHECK_EQ(Lin::Crc8(&aa, 1), 0x73);
  CHECK_EQ(Lin::Crc8(&x55, 1), 0xB7);
  CHECK_EQ(Lin::Crc8(&cc, 1), 0xA9);
  CHECK_EQ(Lin::Crc8(&x33, 1), 0x6D);
  const uint8_t zero = 0;
  CHECK_EQ(Lin::Crc8(&zero, 1), 0x00);

  // LIN checksums (classic / enhanced)
  const uint8_t f[8] = {0xAA, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x73, 0x00};
  CHECK_EQ(Lin::ChecksumClassic(f, 8), 0xD7);
  CHECK_EQ(Lin::ChecksumEnhanced(0xF0, f, 8), 0xE6);
  CHECK_EQ(Lin::Checksum(false, 0xF0, f, 8), 0xD7);
  const uint8_t ff[8] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};
  CHECK_EQ(Lin::ChecksumClassic(ff, 8), 0x00);

  // Read-back parsing
  const uint8_t bus[] = {0x00, 0x55, 0x32, 1, 2, 3, 4, 5, 6, 7, 8, 9};
  CHECK_EQ(Lin::FindData(bus, sizeof(bus), 0x32), 3);
  CHECK_EQ(Lin::FindData(bus, sizeof(bus), 0xF0), -1);

  // Inactive: bus silent
  {
    LinPump p;
    Bus b = {};
    Run(p, b, 200, false, true, 40);
    CHECK_EQ(b.n30 + b.n32 + b.n33 + b.n34, 0);
    CHECK(p.State() == LP_OFF);
    CHECK(!p.TransceiverAwake());
  }

  // Schedule 30,32,30,33,30,34 on 10 ms slots: 0x30 every 20 ms, each
  // status frame every 60 ms
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    int seq[12], k = 0;
    for (int t = 0; t < 120; t++) {
      LinSlot s;
      if (p.Tick1ms(true, false, 40, &s)) {
        CHECK_EQ(t % 10, 0);
        if (k < 12)
          seq[k++] = s.id;
      }
    }
    CHECK_EQ(k, 12);
    const int want[6] = {0x30, 0x32, 0x30, 0x33, 0x30, 0x34};
    for (int i = 0; i < 12; i++)
      CHECK_EQ(seq[i], want[i % 6]);
    Run(p, b, 600, true, false, 40);
    CHECK_EQ(b.n30, 30);
    CHECK_EQ(b.n32, 10);
    CHECK_EQ(b.n33, 10);
    CHECK_EQ(b.n34, 10);
  }
  // Slot time is a parameter
  {
    LinPump p;
    LinPumpConfig c = {true, 15, 1800, 400, 1000, 1000, 1500, 100, true};
    p.Configure(c);
    Bus b = {};
    Run(p, b, 900, true, false, 40);
    CHECK_EQ(b.n30, 30); // 0x30 every 30 ms
  }

  // 0x30 layout: off then run, oil temperature, byte 6, alive counter.
  // Start-up sequence of the working Universal-Inverter pump controller:
  // 900 ms "off" with the cold temperature byte, then at least 100 ms "off"
  // with the real temperature, then run, then byte 6 copied from the pump.
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 1, true, false, 16);
    // First frame after the bus comes up: op AA, NO clear-errors flag,
    // cold temperature byte (whatever the sump temperature is)
    CHECK_EQ(b.cmd[0], 0xAA);
    CHECK_EQ(b.cmd[1], 0);
    CHECK_EQ(b.cmd[2], 0x0A);
    CHECK_EQ(b.cmd[3], 0);
    CHECK_EQ(b.cmd[4], 0);
    CHECK_EQ(b.cmd[5], 0);
    CHECK_EQ(b.cmd[6], 0x73);
    CHECK_EQ(b.cmd[7], 0);
    CHECK(p.StartPhase() == LPH_COLD);
    // Still the cold part at 800 ms, counter +1 per 0x30 (one every 20 ms)
    Run(p, b, 799, true, false, 16);
    CHECK_EQ(b.cmd[1], 0);
    CHECK_EQ(b.cmd[2], 0x0A);
    CHECK_EQ(b.cmd[7], (uint8_t)((b.n30 - 1) & 0x0F));
    // After 900 ms: real temperature (16 degC = 0x42), still off
    Run(p, b, 120, true, false, 16);
    CHECK(p.StartPhase() == LPH_READY);
    CHECK_EQ(b.cmd[0], 0xAA);
    CHECK_EQ(b.cmd[2], 0x42);
    CHECK_EQ(b.cmd[6], 0x73);
    // Run asked for: 55 goes out with byte 6 = 0xB7 from the first run frame
    Run(p, b, 1, true, true, 16);
    Run(p, b, 60, true, true, 16);
    CHECK_EQ(b.cmd[0], 0xAA); // run wanted, but the 100 ms "off" is not over
    CHECK(p.State() == LP_RUN);
    Run(p, b, 60, true, true, 16);
    CHECK_EQ(b.cmd[0], 0x55);
    Run(p, b, 100, true, true, 16);
    CHECK(p.StartPhase() == LPH_ECHO);
    CHECK_EQ(b.cmd[0], 0x55);
    CHECK_EQ(b.cmd[6], 0xB7);
    // Alive counter keeps counting, wraps 0..15, high nibble 0
    Run(p, b, 20 * 13, true, true, 16);
    CHECK_EQ(b.cmd[7], (uint8_t)((b.n30 - 1) & 0x0F));
    Run(p, b, 20 * 16, true, true, 16);
    CHECK_EQ(b.cmd[7], (uint8_t)((b.n30 - 1) & 0x0F));
    // Temperature byte is fixed at 0x42 after the cold step, whatever the
    // real oil temperature is (as in the working Universal-Inverter code)
    Run(p, b, 20, true, true, 300);
    CHECK_EQ(b.cmd[2], 0x42);
    Run(p, b, 20, true, true, -100);
    CHECK_EQ(b.cmd[2], 0x42);
    // Clear on request: one frame with 0x02
    p.ClearErrors();
    Run(p, b, 20, true, true, 40);
    CHECK_EQ(b.cmd[1], LINPUMP_FLAG_CLEAR);
    Run(p, b, 20, true, true, 40);
    CHECK_EQ(b.cmd[1], 0);
    // Limp / warm-up flags pass through, clear is not sticky
    p.SetFlags(LINPUMP_FLAG_LIMP | 0x80);
    Run(p, b, 20, true, true, 40);
    CHECK_EQ(b.cmd[1], LINPUMP_FLAG_LIMP);
  }

  // Decode 0x32 / 0x33 / 0x34
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 700, true, true, 40);
    const LinPumpStatus &s = p.Status();
    CHECK_EQ(s.opPoint, 0x55);
    CHECK_EQ(s.rpm, 0x40 * 32);
    CHECK_EQ(s.currentmA, 25 * 200);   // 0.2 A/bit
    CHECK_EQ(s.supplymV, 13500);       // 0.1 V/bit
    CHECK_EQ(s.tempRaw, 0x50);
    CHECK_EQ(s.pumpId, 0x12345678u);
    CHECK_EQ(s.hwVersion, 0x21);
    CHECK_EQ(s.swVersion, 0x2705);
    CHECK_EQ(p.Classes(), 0); // IEP85 SW variant, no errors
    CHECK_EQ(p.StatusWord(), 0u);
  }
  // Voltage substitute 14.0 V before any valid 0x32
  {
    LinPump p;
    CHECK_EQ(p.Status().supplymV, 14000);
  }

  // Receive checks
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 1100, true, true, 40); // past the 1 s start-up blank
    uint8_t r[9];
    uint8_t cnt = b.alive32;
    // Wrong LIN checksum: dropped
    Status32(0x55, ++cnt, r);
    r[8] ^= 0xFF;
    CHECK(!p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK_EQ(p.LinChecksumErrors(), 1);
    // Byte 6 of the status frame is swapped for the CRC-8 the decoder
    // expects before it is checked, as in the working Universal-Inverter
    // code (on this pump it is an echo byte): a frame whose byte 6 is not
    // that CRC is accepted, with no CRC fault, and the raw byte stays
    // available for the command.
    for (int k = 0; k < 4; k++) {
      uint8_t d[8] = {0, 0, 0x55, 0x40, 25, 135, 0x00, (uint8_t)(++cnt & 15)};
      Resp(LINPUMP_ID_STATUS, d, r);
      CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    }
    CHECK(!(p.StatusWord() & LINPUMP_ST_CRC8));
    CHECK(!(p.Classes() & LPC_PERMANENT));
    CHECK_EQ(p.CrcErrors(), 0);
    CHECK_EQ(p.Status().rpm, 0x40 * 32);
  }
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 1100, true, true, 40);
    uint8_t r[9];
    uint8_t cnt = b.alive32;
    // One repeat is accepted, the second repeat in a row is a fault
    Status32(0x55, cnt, r);
    CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK(!(p.StatusWord() & LINPUMP_ST_ALIVE));
    CHECK(!p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK(p.StatusWord() & LINPUMP_ST_ALIVE);
    CHECK(p.Classes() & LPC_COMM);
    // Clear resets the TCU-side bits; diagnosis blocked for 400 ms
    p.ClearErrors();
    Run(p, b, 30, true, true, 40);
    CHECK(!(p.StatusWord() & LINPUMP_ST_ALIVE));
    CHECK_EQ(p.Classes(), 0);
    // Jump by 2 is fine, by 3 is a fault
    cnt = b.alive32;
    Status32(0x55, cnt + 2, r);
    CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    Status32(0x55, cnt + 5, r);
    CHECK(!p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK(p.StatusWord() & LINPUMP_ST_ALIVE);
    // Wrap 15 -> 0 is a step of 1
    p.ClearErrors();
    Status32(0x55, 15, r);
    CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    Status32(0x55, 0, r);
    CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK_EQ(p.AliveErrors(), 2);
  }

  // Error bytes and classes: EB0 0x40 = level-2 safety (permanent),
  // EB0 0x10 = pump comms, EB1 bit 0 = temporary
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    b.eb0 = 0x40;
    Run(p, b, 300, true, true, 40);
    CHECK_EQ(p.Classes(), 0); // inside the 400 ms after the start-up clear
    Run(p, b, 600, true, true, 40);
    CHECK_EQ(p.Classes(), 0); // status ignored for the first 1 s (Q5)
    Run(p, b, 200, true, true, 40);
    CHECK_EQ(p.Classes(), LPC_PERMANENT);
    CHECK_EQ(p.Status().eb0, 0x40);
    CHECK(p.State() == LP_RUN); // report only: keeps running
    b.eb0 = 0x10;
    Run(p, b, 60, true, true, 40);
    CHECK_EQ(p.Classes(), LPC_COMM);
    b.eb0 = 0x80;
    Run(p, b, 60, true, true, 40);
    CHECK(p.Classes() & LPC_PERMANENT);
    uint8_t r[9];
    Status32(0x55, ++b.alive32, r, 0, 0x01);
    CHECK(p.OnResponse(LINPUMP_ID_STATUS, r, 9));
    CHECK_EQ(p.Classes(), LPC_TEMPORARY);
  }
  // Wrong SW variant in 0x34 (not IEP85) -> permanent (version)
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 1100, true, true, 40);
    uint8_t d[8] = {0, 0, 0x41, 0x47, 0x00, 0, 0, (uint8_t)(++b.alive34 & 15)};
    uint8_t r[9];
    Resp(LINPUMP_ID_AUX2, d, r);
    CHECK(p.OnResponse(LINPUMP_ID_AUX2, r, 9));
    CHECK(p.StatusWord() & LINPUMP_ST_SWVER);
    CHECK(p.Classes() & LPC_PERMANENT);
  }

  // Bus fault: no valid 0x32 for 1.8 s
  {
    LinPump p;
    Bus b = {};
    b.answer = false;
    Run(p, b, 1790, true, true, 40);
    CHECK(!(p.Classes() & LPC_BUS));
    Run(p, b, 20, true, true, 40);
    CHECK(p.Classes() & LPC_BUS);
    CHECK(p.Classes() & LPC_COMM);
    CHECK(p.State() == LP_RUN); // keeps sending: retry and report
    CHECK(b.n30 > 80);
    b.answer = true;
    p.ClearErrors();
    Run(p, b, 500, true, true, 40);
    CHECK_EQ(p.Classes(), 0);
  }

  // Run rule: n_t < 500 (+50 hysteresis), 0..125 degC, pSys < 20 bar,
  // 800 ms off delay
  {
    LinPumpRule r;
    LinRuleConfig c = {500, 50, 0, 125, 20000, 800, -15, 0};
    r.Configure(c);
    CHECK(!r.Update(LINREQ_OFF, 0, 40, 5000));
    CHECK(r.Update(LINREQ_FORCE, 3000, 200, 30000));
    r.Update(LINREQ_OFF, 0, 40, 5000);
    CHECK(r.Update(LINREQ_AUTO, 100, 40, 5000));
    CHECK(r.Update(LINREQ_AUTO, 540, 40, 5000)); // inside the hysteresis
    // Above 550: off only after the 800 ms delay
    int ticks = 0;
    while (r.Update(LINREQ_AUTO, 600, 40, 5000) && ticks < 200)
      ticks++;
    CHECK_EQ(ticks, 79);
    CHECK(!r.Update(LINREQ_AUTO, 520, 40, 5000)); // above 500 from off
    CHECK(r.Update(LINREQ_AUTO, -300, 40, 5000)); // reverse
    LinPumpRule q;
    LinRuleConfig c0 = {500, 50, 0, 125, 20000, 0, -15, 0};
    q.Configure(c0);
    CHECK(!q.Update(LINREQ_AUTO, 0, -1, 5000));   // too cold
    CHECK(q.Update(LINREQ_AUTO, 0, 0, 5000));
    CHECK(q.Update(LINREQ_AUTO, 0, 125, 5000));
    CHECK(!q.Update(LINREQ_AUTO, 0, 126, 5000));  // too hot
    CHECK(q.Update(LINREQ_AUTO, 0, 40, 19999));
    CHECK(!q.Update(LINREQ_AUTO, 0, 40, 20000));  // pressure high enough
  }

  // Ian section 11 (alive counter not reset by a bus restart, "not
  // delivering" check 1000/1500 ms, replies optional) with the start-up
  // sequence: the run command only goes out after the "off" period.
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 21, true, true, 40);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_OFF); // run wanted, first frames are still AA
    Run(p, b, 1100, true, true, 40);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_RUN); // then 55
    Run(p, b, 40, true, true, 40);
    uint8_t before = b.cmd[7];
    Run(p, b, 50, false, false, 40); // bus off
    Run(p, b, 1, true, true, 40);    // back on: next 0x30 goes on counting
    CHECK_EQ(b.cmd[7], (uint8_t)((before + 1) & 0x0F));
    CHECK_EQ(b.cmd[0], LINPUMP_OP_OFF); // and the "off" period starts again
    CHECK(p.StartPhase() == LPH_COLD);
    CHECK(p.DeliveringMs() == 0);
    Run(p, b, 2300, true, true, 40);
    CHECK(p.DeliveringMs() > 1000);
    CHECK_EQ(p.Classes(), 0);
  }
  // Start-up sequence details
  {
    // A pump that never answers is held "off" and is not retried (the working
    // Universal-Inverter code does the same): one short run period while the
    // silence timer runs out, then off until the first status frame arrives.
    {
      LinPump s;
      Bus d = {};
      int attempts = 0;
      bool wasRun = false;
      for (int ms = 0; ms < 10000; ms++) {
        Run(s, d, 1, true, true, 40);
        bool isRun = d.cmd[0] == LINPUMP_OP_RUN;
        if (isRun && !wasRun)
          attempts++;
        wasRun = isRun;
      }
      CHECK_EQ(attempts, 0); // timer starts at its limit: never gets past "off"
      CHECK(d.n30 > 0);
      CHECK_EQ(d.cmd[0], LINPUMP_OP_OFF);
      // The first status frame that arrives restarts the sequence
      d.answer = true;
      Run(s, d, 1200, true, true, 40);
      CHECK(s.StartPhase() == LPH_ECHO);
      CHECK_EQ(d.cmd[0], LINPUMP_OP_RUN);
    }
    // Pump silent for 1.8 s: start again with the "off" period
    LinPump p;
    Bus b = {};
    b.answer = true;
    Run(p, b, 1500, true, true, 40);
    CHECK(p.StartPhase() == LPH_ECHO);
    b.answer = false;
    Run(p, b, 1900, true, true, 40);
    CHECK(p.StartPhase() != LPH_ECHO);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_OFF);
    b.answer = true;
    Run(p, b, 1500, true, true, 40);
    CHECK(p.StartPhase() == LPH_ECHO);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_RUN);
    // Stop request: off, byte 6 still copied from the pump; run again at once
    Run(p, b, 100, true, false, 40);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_OFF);
    CHECK(p.StartPhase() == LPH_ECHO);
    Run(p, b, 100, true, true, 40);
    CHECK_EQ(b.cmd[0], LINPUMP_OP_RUN);
    // Run request dropped before the pump accepted it: back to "off"
    LinPump q;
    Bus c = {};
    c.answer = true;
    c.eb0 = 0x40; // pump keeps reporting an error, never accepts
    Run(q, c, 1200, true, true, 40);
    CHECK(q.StartPhase() == LPH_STARTING);
    CHECK_EQ(c.cmd[0], LINPUMP_OP_RUN);
    CHECK_EQ(c.cmd[6], 0xB7); // run frame: byte 6 is B7 even before "all well"
    Run(q, c, 100, true, false, 40);
    CHECK(q.StartPhase() == LPH_READY);
    CHECK_EQ(c.cmd[0], LINPUMP_OP_OFF);
    // No clear-errors flag at the start of the bus, only on request
    CHECK_EQ(c.cmd[1], 0);
  }
  {
    LinPump p;
    Bus b = {};
    b.answer = true;
    b.stopped = true; // pump answers but reports 0 rpm
    Run(p, b, 2490, true, true, 40); // 1000 ms "off" period + 1490 ms run
    CHECK(!(p.StatusWord() & LINPUMP_ST_NODELIV));
    Run(p, b, 20, true, true, 40);
    CHECK(p.StatusWord() & LINPUMP_ST_NODELIV);
    CHECK(p.Classes() & LPC_DELIVERY);
    b.stopped = false;
    Run(p, b, 100, true, true, 40);
    CHECK(!(p.StatusWord() & LINPUMP_ST_NODELIV));
    // Idle (AA) never raises it
    LinPump q;
    Bus c = {};
    c.answer = true;
    c.stopped = true;
    Run(q, c, 3000, true, false, 40);
    CHECK(!(q.StatusWord() & LINPUMP_ST_NODELIV));
  }
  {
    LinPump p;
    LinPumpConfig cfg = {true, 10, 1800, 400, 1000, 1000, 1500, 100, false};
    p.Configure(cfg);
    Bus b = {};
    b.answer = true;
    b.eb0 = 0x40;
    Run(p, b, 2000, true, true, 40);
    CHECK_EQ(p.Status().eb0, 0x40); // still decoded
    CHECK_EQ(p.Classes(), 0);       // but never a fault class
  }
  // The command frames follow the required sequence frame by frame: cold
  // start 0x0A, off with 0x42, then run with byte 6 = 0xB7 from the first run
  // frame. Both pump models, a run request that drops and comes back, and a
  // pump that starts answering late.
  {
    // Frame changes expected: off 0x0A, off 0x42, run B7
    CHECK_EQ(CompareWithUi(0, 0, 100000, 100000, 4000), 3);
    CHECK_EQ(CompareWithUi(1, 0, 100000, 100000, 4000), 3);
    CHECK(CompareWithUi(0, 0, 2500, 3200, 5000) >= 5);
    CHECK(CompareWithUi(1, 0, 2500, 3200, 5000) >= 5);
    CHECK(CompareWithUi(0, 2500, 100000, 100000, 6000) >= 3);
  }
  // Byte 6 on run frames: the first run frame carries 0xB7, and no run frame
  // ever carries 0x73. Off frames always carry 0x73. Checked on every 0x30
  // frame in several cases: a normal pump, a pump that reports a fault, a run
  // request that drops and comes back, and a pump that starts answering late.
  {
    for (int scen = 0; scen < 4; scen++) {
      LinPump p;
      Bus b = {};
      b.answer = scen != 3;
      b.eb0 = scen == 1 ? 0x40 : 0x00;
      int runFrames = 0, badRun = 0, badOff = 0;
      bool firstRunOk = false;
      for (int ms = 0; ms < 6000; ms++) {
        if (scen == 3 && ms == 2500)
          b.answer = true;
        bool run = !(scen == 2 && ms >= 2500 && ms < 3200);
        int before = b.n30;
        Run(p, b, 1, true, run, 40);
        if (b.n30 == before)
          continue; // no 0x30 this millisecond
        if (b.cmd[0] == LINPUMP_OP_RUN) {
          if (runFrames++ == 0)
            firstRunOk = b.cmd[6] == 0xB7;
          if (b.cmd[6] != 0xB7)
            badRun++;
        } else if (b.cmd[6] != 0x73) {
          badOff++;
        }
      }
      CHECK(runFrames > 0);
      CHECK(firstRunOk);
      CHECK_EQ(badRun, 0);
      CHECK_EQ(badOff, 0);
    }
  }
  // Cold allowance: down to -15 degC for at most 5 s, back once warm
  {
    LinPumpRule r;
    LinRuleConfig c = {500, 50, 0, 125, 20000, 0, -15, 5000};
    r.Configure(c);
    CHECK(!r.Update(LINREQ_AUTO, 0, -16, 5000));
    int ticks = 0;
    while (r.Update(LINREQ_AUTO, 0, -10, 5000) && ticks < 1000)
      ticks++;
    CHECK_EQ(ticks, 500);
    CHECK(!r.Update(LINREQ_AUTO, 0, -10, 5000));
    CHECK(r.Update(LINREQ_AUTO, 0, 1, 5000));
    CHECK(r.Update(LINREQ_AUTO, 0, -10, 5000)); // allowance back
  }
}

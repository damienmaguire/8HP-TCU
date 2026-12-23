# GWS__35UP bench CAN specification

Module: BMW gear selector GWS__35UP (G11/G12 part 6825606; G30/G31/G32 part 7947692). Firmware analysed: swfl_00002a78 (hotkey_SC) and swfl_00007026 (hotkey_G08), owned hardware, bench use only.
Tags: [C] confirmed in firmware, [I] inferred, [H] hypothesis, [U] undetermined, [X] external source (F11 captures / ZombieVerter), not this firmware. Addresses are firmware addresses of the 2a78 build unless stated.

## A. Immobiliser / blocker check - verdict: NO
No immobiliser, ISN or challenge-response is in the operating path, so nothing blocks bench use.
 - [C] Searched both images for AES S-box and inverse S-box, AES T-table start, SHA-1 and SHA-256 constants, MD5 constants, DES permutation, TEA/XTEA delta, CRC-32 tables: none found. The only integrity code is CRC-8 (poly 0x1D) at 0x9CEE (256 u16 entries).
 - [C] The module needs nothing "unlocked" to send 0x197 or to use 0x3FD/0x202; the only gating found is data validity (CRC, alive counter, timeout, plausibility), not authentication.
 - [I] Plain-language: CRC + alive counter answer "was this message damaged or stuck?", not "who sent it?". Anyone can compute them, so they are not a lock.
 - [U] Diagnostic security access was intentionally not looked at (out of scope). It only matters for flashing.

## B. Platform
 - [C] PowerPC e200 VLE, big-endian. Vector table at 0x8000. Application segment 0x8000-0x5FDFF (359,936 B) + 0x5FE00 (512 B).
 - [I] SPC560B/MPC560xB-family: FlexCAN bases (table at 0xB11C) 0xFFFC0000, 0xFFFC4000, 0xFFFC8000, 0xFFFCC000, 0xFFFD0000, 0xFFFD4000; STM 0xFFF3C000; INTC 0xFFF48000; PIT 0xC3FF0000; eMIOS 0xC3FA0000/0xC3FA4000; SRAM base 0x40000000.
 - [C] AUTOSAR-style stack with config chain Can_Init(0xB14C) -> CanIf_Init(0xB310) -> PduR (0x14150) -> Com_Init(0xBB54, callouts 0xBAE4). OSEK-style task table at 0x134E0; two OS alarms found with cycles 10 and 20 (units [I] ms).
 - [I] Bit rate 500 kbit/s: Can baud-rate structure at 0xB134 contains 0x01F4. Not cross-checked against FlexCAN CTRL/clock.
 - Build differences: see README section 3. Tables identical except RX ID #9 (0x512 vs 0x510).

## C. Pass 1 - message inventory
CanIf TX pool (0xB500, entries {ID, handle}): 0x197 (h12), 0x5DE (h13), 0x55E (h14), 0x65E (h15) [C].
CanIf RX table (0xB540): 0x6F0..0x6FD (diagnostic requests, 14 IDs), 0x3C, 0x3A0, 0x330, 0x328, 0x1A1, 0x202, 0x393, 0x3FD, 0x512 (0x510 in 7026), 0xA7, 0xB7 [C].
Com RX IPDU table (0xBC48, stride 0x24, DLC = high byte of u16 at +0x22): DLC by Com IPDU index 0..10 = 8,8,8,6,5,2,4,5,6,7,8 [C]. Index-to-CAN-ID: 0:0x3C 1:0x3A0 2:0x330 3:0x328 4:0x1A1 5:0x202 6:0x393 7:0x3FD 9:0xA7 10:0xB7; index 8 (DLC 6) is the non-0xA7/0xB7 remaining entry, probably the 0x512 route [I]. Only IPDU 7 (0x3FD) has an E2E callout (FUN_0001637E) [C].

| Dir | CAN ID | DLC | Cycle / timing | Role | Evidence |
|---|---|---|---|---|---|
| TX | 0x197 | 4 | [U] scheduler cycle not recovered; F-series lever in F11 logs ~23 ms [X] | Lever position, P button, CRC, alive counter | [C] ID, DLC, layout |
| TX | 0x5DE | [U] (signals cover 4 bytes) | event: every 5 s while a fault is active, once ~1 s after clear (10 ms task) [C/I] | Fault/event frame (0x40, code, state) | [C] |
| TX | 0x55E | [U] (8 in F11 logs [X]) | [U] (~641 ms in F11 logs [X]) | Network-management heartbeat (0x500 + 0x5E) | [C] ID only |
| TX | 0x65E | [U] | on request | Diagnostic response (0x600 + 0x5E) | [C] ID |
| RX | 0x3FD | 5 | 100 ms [X]; timeout 33 x 10 ms [I] | Gear display + E2E (CRC, counter) | [C] |
| RX | 0x202 | 2 | event/100 ms [X] | Backlight code | [C] |
| RX | 0x3C | 8 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x3A0 | 8 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x330 | 8 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x328 | 6 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x1A1 | 5 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x393 | 4 | [U] | not decoded | ID/DLC [C]* |
| RX | 0xA7 | 7 | [U] | not decoded | ID/DLC [C]* |
| RX | 0xB7 | 8 | [U] | not decoded | ID/DLC [C]* |
| RX | 0x512 (2a78) / 0x510 (7026) | [U] | [U] | routed outside the Com table (likely network management) [H] | ID [C] |
| RX | 0x6F0..0x6FD | - | - | Diagnostic request IDs (14) | [C] ID list |

*The ID-to-DLC pairing goes through the CanIf -> PduR -> Com index chain. It is solid for 0x3FD and 0x202 (independent checks: CRC callout, DLC, F11 captures); for the other eight it is [I].

Timing facts [C/I]: RX timeout for 0x3FD = 33 x 10 ms after the last valid frame, 100 x 10 ms before the first valid frame (counter reloads 0x21 / 100 in FUN_0001637E / FUN_000162BE; decremented by FUN_0001635A in the 10 ms task) [I: the 10 ms comes from alarm table entry cycle 10 -> task 12]. A table of 17 u16 values that look like timeouts sits in the Com config at 0xBF94 (150, 3000, 10000, 2500, 1325, 28000, 30500, 775, 750, 150, 10500, 10000, 825, 27500, 30000, 165, 500); what each belongs to and the unit are [U], so no Com-level cycle or deadline is claimed here.

## D. Pass 2 - signals

### D1. 0x3FD (RX, DLC 5) - gear display
Bit numbering below is Motorola start-bit notation as stored in the Com table (start = MSB of the field), bit 0 = LSB of byte 0. Field-to-byte mapping confirmed by F11 captures (gear values 0x20/0x40/0x60/0x80 in byte 2) [C+X].

| Byte | Bits | Name | Values | Evidence |
|---|---|---|---|---|
| 0 | 7..0 | CRC8 | see D4 | [C] |
| 1 | 3..0 | Alive counter | 0..14 valid, 15 invalid; must change (same value > 3 frames in a row = fault) | [C] |
| 1 | 7..4 | ManualGearNum | 0 -> state 0x9390; 1..9 -> 0x93AF; >=10 fault (0x941C) | [C] values, [H] meaning |
| 2 | 7..5 | Gear | 0 none (0x56DD), 1 P (0x56E2), 2 R (0x571A), 3 N (0x5725), 4 D (0x5A03), 5..7 invalid (0x5A3C) | [C] states, [X] letters |
| 2 | 4..3 | Field20 | 0 -> 0x5C77, 1 -> 0x5D8F, 2/3 invalid (0x5DB0) | [C], meaning [U] |
| 2 | 2..0 | SportFlag | 2a78: 0,3,4 -> 0x5BC4; 1,2 -> 0x5BFB (sport/M-S indicator); 5..7 invalid (0x5C48). 7026: 0,3,4 default; 1,2 -> 0x5BFB; 5 -> 0x5BFB + extra flag; 6,7 invalid | [C] |
| 3 | 7..0 | not read | in CRC only (F11: 0xFC) | [C] |
| 4 | 7..0 | not read | in CRC only (F11: 0xFF) | [C] |
| 3 | 1..0 | (25,2) group member exists in the Com table but is never read | | [C] |

Validity: the module raises "invalid" (output 0xAA instead of 0x55) if any of: timeout, counter = 15, counter unchanged for > 3 frames, CRC mismatch for > 2 frames, gear invalid > 2 frames, Field20 invalid > 2 frames [C] (FUN_00016482).
Two consequences [I]: an unchanged counter fails; counter order does not matter as long as it changes (the firmware does not check +1 steps).

### D2. 0x202 (RX, DLC 2) - backlight
 - byte0 [C] = coded value. FUN_00016132: if byte0 < 0x10 the level comes from the table at 0x9EF4 = 08 04 05 01 08 03 08 00 06 08 02 08 07 08 08 08 (index = raw value). So raw 7 -> level 0, 3 -> 1, 10 -> 2, 5 -> 3, 1 -> 4, 2 -> 5, 8 -> 6, 12 -> 7; every other raw value -> level 8. If byte0 >= 0x10 the level is 8 and the status is 3 (invalid) [C].
 - LED enable [I]: FUN_0001967A switches all LED channels off (pattern 0x60DB) unless the raw code is one of {3,5,7,8,10,12} and its status is "valid" (1). So 0xFE/0xFF (F11, ZombieVerter) do not enable LEDs on this module [I]. Use a coded value (e.g. 0x0C).
 - byte1 [U] not mapped in Com (ZombieVerter sends 0).
 - PWM duty per level [U].

### D3. 0x197 (TX, DLC 4) - lever and P button
Intel notation, bit 0 = LSB of byte 0 (the TX signal table is LSB-start) [C].

| Byte | Bits | Name | Values |
|---|---|---|---|
| 0 | 7..0 | CRC8 | DataID 0x3F,0x00 + bytes 1..3 |
| 1 | 3..0 | Alive counter | 0..14, wraps 14 -> 0 (FUN_00016A8A) [C] |
| 1 | 7..4 | Lever position | 0xE power-up/not valid, 0 centre, 1, 2, 3, 4, 5, 6, 0xF invalid [C] |
| 2 | 7..0 | constant | 0xFF (three signals: bits 16-17 = 3, 18-19 = 3, 20-23 = 0xF) [C] |
| 3 | 1..0 | Park button | 0 released, 1 pressed, 2 channels disagree, 3 both invalid [C]; polarity [I] |
| 3 | 7..2 | constant | 1s (0xFC) [C] |

Lever position codes come from a state word (RAM 0x40001A7A): 0x3B20 -> 0xE; 0x3C93 -> 0; 0x3CAC -> 1; 0x3D54 -> 2; 0x3D6B -> 3; 0x5096 -> 6; 0x50A9 -> 5; 0x5151 -> 4; anything else, or a failed validity check, -> 0xF with state word 0x516E [C]. Which physical movement gives which state is decided by a gear-dependent state machine (one function each for P/R/N/D/other: 0x1C4DA, 0x1C660, 0x1C6D4, 0x1C7EA, 0x1C8C4, chosen from the gear received in 0x3FD) [C]. The gear is latched into the lever state machine only while the lever is in a rest-type state (FUN_0001C9A0) [C]. So the lever codes only mean something once a valid 0x3FD is being received [I].
Build difference: 7026 maps 0x5096, 0x50A9 and 0x5151 all to 6 [C].
Names [H]: 1/2 = push toward R (half/full), 3 = pull toward D (half), 4/5/6 = side/M-S gate positions, by analogy with the ZombieVerter F30 table (0x1E, 0x2E, 0x3E, 0x4E, 0x5E, 0x6E). [X] The F-series lever in F11 captures uses a different byte layout (byte2 = 0x0F, byte3 = 0xC0, DLC 4), so ZombieVerter's F30_Lever decoder will NOT decode this module as is.
Park button electrical [C/I]: two analogue channels (10-bit ADC counts [I]).
 - Channel A valid 0x138..0x311; below 0x177 = pressed state (0x6C3A); above 0x2A8 = released (0x6C05); between = hold previous; outside valid range = invalid (0x6DC2).
 - Channel B valid 0x10B..0x2DE; at or above 0x278 = pressed; below 0x140 = released; between = hold; outside = invalid.
 - Combined (FUN_00016B44): both released -> 0; both pressed -> 1; one pressed and one released -> 2; (released, invalid) -> 0; (pressed, invalid) -> 1; both invalid -> 3. Before this, if an internal inhibit flag (FUN_0001B148 == 1) is set, any 'pressed' state is replaced by 'released', so the frame reports 0 [I].
 - Monitors [I, units are task ticks that increment by 4 per call; if the task is 4 ms these are ms]: pressed for 120000 -> stuck-button fault; disagree 2000 then up to 5 events; invalid 5000.

### D4. CRC-8 and alive counter
 - Algorithm [C]: poly 0x1D, init 0, no reflection, no final XOR, table lookup crc = T[crc XOR byte] with T = CRC-8/0x1D at 0x9CEE.
 - 0x3FD: data = 0x39, 0x00, byte1, byte2, byte3, byte4 (byte0 excluded). 0x197: data = 0x3F, 0x00, byte1, byte2, byte3.
 - Equivalent to the ZombieVerter form for 0x3FD [verified]: init 0, bytes 1..4 only, final XOR 0x70.
 - Test vector (matches an F11 capture): ctr 3, P, bytes3/4 = FC FF -> AB 03 20 FC FF.
 - 0x197 vectors (module output form): centre, ctr 0 -> F1 00 FF FC; ctr 1 -> 7E 01 FF FC; ctr 2 -> F2 02 FF FC; park pressed ctr 1 -> 63 01 FF FD; power-up not-valid lever (0xE) ctr 0 -> 61 E0 FF FC.

### D5. 0x5DE (TX) - fault/event frame
 byte0 = 0x40 [C]; byte1..2 = 16-bit event code, one of 0x02CD, 0x01D3, 0x0189 [C] (byte order low,high [I]); byte3 bits 1..0 = 1 active / 0 cleared [C], bits 5..2 = 5 [C], bits 7..6 = 0 [C] -> byte3 = 0x15 (active) or 0x14 (cleared). Sent every 5000 ms while active; one frame about 1000 ms after the condition clears [C/I: 10 ms task]. DLC [U].

### D6. LED outputs [C unless tagged]
 Five LED output channels. Pattern words: P 0x60E4, R 0x611C, N 0x6123, D 0x6690, D+sport/M-S 0x66AF, all off 0x60DB, error patterns 0x6757 / 0x6B89. Selected from the gear state (D2 table) and sport flag, then forced off if: 0x202 code not in {3,5,7,8,10,12}, or backlight status not valid, or the output self-check (FUN_00019C10, measures each LED channel's feedback, 8 bad cycles -> 0x33 -> 0x3C -> 0x55 shutdown) has tripped, or the internal sensor plausibility status is not OK (FUN_0001BBA0 != 0x96) [C]. Channel-to-letter naming (P/R/N/D/S) [I].

## E. Wake / network management
 - 0x55E is a TX NM-style heartbeat [C ID, U payload]. [U] Whether the module needs a wake line or a bus wake frame is not determined; the firmware does not show a decisive KL15 input in the code reviewed. 0x512 (0x510 in 7026) is an RX ID outside the Com table and is the best candidate for a network-management/wake input [H].

## Bench bring-up - step by step (owned module, bare bench)

Everything below is for a GWS__35UP lever on your own bench. Evidence tags: [C] confirmed in firmware, [I] inferred, [H] hypothesis, [U] undetermined, [X] seen in an external source (F11 captures, ZombieVerter source), not in this firmware.

**Step 0 - what you need.** A 12 V bench supply with a current limit, a CAN interface that ACKs frames (NOT listen-only: a lone module with nobody ACKing will just keep retrying and may look dead), 120 ohm termination at each end (about 60 ohm across CAN-H/CAN-L), and the connector pinout. [U] The pinout (KL30 +12 V, ground, CAN-H, CAN-L and whether a KL15/wake line exists) cannot be recovered from firmware: take it from your wiring diagram or the module's connector, and confirm by continuity before applying power.

**Step 1 - bit rate.** Set the interface to 500 kbit/s. [I] The CAN driver config holds the constant 0x01F4 (= 500) in the baud-rate structure at 0xB134; the FlexCAN timing registers were not decoded against the (unknown) clock, so confirm on the bench: at the wrong rate you will see error frames, not clean IDs.

**Step 2 - power up and listen.** Apply 12 V on KL30 with ground. Record for 10 s before sending anything. Expect, if the module is awake on power alone: 0x55E (network heartbeat), possibly 0x197 (lever status). [U] Whether the module wakes on power alone, needs a KL15/wake line, or needs a bus wake frame is not determined by this analysis. [X] The F-series lever in the F11 logs sends 0x55E about every 641 ms. If nothing at all appears, go to Step 3 anyway (the module may be waiting for the first valid frame) and then check the wake/pin question.

**Step 3 - send the two frames the module needs (do this at 100 ms).**

3a. 0x3FD, DLC 5, every 100 ms [X: F11 EGS cycle]. Byte layout: [CRC][ctr | manual-number<<4][gear | flags][byte3][byte4].
 - CRC-8, polynomial 0x1D, initial value 0, no reflection, no final XOR [C]. The CRC is run over: 0x39, 0x00, byte1, byte2, byte3, byte4 (byte 0 is excluded) [C]. Verified against 2293 of 2293 F11 frames.
 - Alive counter: byte1 low nibble, count 0..14, wrap 14 -> 0. 15 means invalid. The value has to change: the same counter on more than 3 consecutive frames is treated as a fault [C].
 - Gear: byte2 bits 7..5: 1 = P, 2 = R, 3 = N, 4 = D, 0 = none [C values; letters [X]]. Start with P: byte2 = 0x20.
 - Keep byte1 high nibble = 0, byte2 low 5 bits = 0. Bytes 3/4: not read by the module, but must be inside the CRC. Use 0xFC 0xFF (what an F11 EGS sends) [C].
 - Ready-made frames (CRC already computed), counter 0 / 1 / 14, byte3 = FC, byte4 = FF:
        P  : 11 00 20 FC FF | 8C 01 20 FC FF | E4 0E 20 FC FF
        R  : 41 00 40 FC FF | DC 01 40 FC FF | B4 0E 40 FC FF
        N  : 71 00 60 FC FF | EC 01 60 FC FF | 84 0E 60 FC FF
        D  : E1 00 80 FC FF | 7C 01 80 FC FF | 14 0E 80 FC FF
        D+S: 6E 00 81 FC FF | F3 01 81 FC FF | 9B 0E 81 FC FF   [I: byte2 0x81 = D with sport/M-S indicator]
   (byte2 0x20, counter 3 gives AB 03 20 FC FF, which is byte-for-byte an F11 capture.)

3b. 0x202, DLC 2, backlight. IMPORTANT, differs from the F-series habit: byte0 must be one of the coded values 3, 5, 7, 8, 10 or 12 [C]. The firmware decodes byte0 through a table (0x9EF4); raw 7,3,10,5,1,2,8,12 map to brightness levels 0..7. 0xFE/0xFF (what F11 and ZombieVerter send) are accepted but flagged "out of range, default level 8, status invalid", and [I] the LED output logic then forces all LEDs off, because it only enables LEDs when raw code is in {3,5,7,8,10,12} and the status is "valid". Start with byte0 = 0x0C (code 12 = level 7) and byte1 = 0x00. Send it every 100 ms. [H] Level 7 is the brightest; the level-to-PWM duty is not decoded [U].

**Step 4 - check the module is happy.** Within about 0.3 s of the first valid 0x3FD you should see 0x197 frames whose lever nibble is 0 (centre) rather than 0xF (invalid) [I]. Verify the 0x197 CRC (DataID 0x3F 0x00, bytes 1..3) and that the counter in byte1 low nibble runs 0..14.

**Step 5 - read the lever and P button from 0x197 (DLC 4).** Layout [C]: byte0 CRC, byte1 = (lever position << 4) | alive counter, byte2 = 0xFF constant, byte3 = 0xFC | park-button state.
 - Lever position nibble: 0xE = power-up/not yet valid, 0 = centre, 1/2/3 = deflection states, 4/5/6 = side-gate states, 0xF = invalid [C]. Names (1 = R half, 2 = R full, 3 = D half, 4/5/6 = side/M-S gate) are [H]: move the lever through each detent and write down what you get. Note that the firmware decides what a lever movement means from the gear it received in 0x3FD, so test each gear state (P, R, N, D) separately [C].
 - Park button: byte3 low two bits: 0 = released, 1 = pressed, 2 = the two sensor channels disagree, 3 = both invalid [C]; polarity (1 = pressed) [I].

**Step 6 - drive the indicators.** Change the 0x3FD gear field (and the counter) and watch the LED: P, R, N, D and the sport/M-S LED are five separate output channels [C]; naming of the fifth [I]. Gear field 1/2/3/4 selects LED pattern 0x60E4 / 0x611C / 0x6123 / 0x6690; D with byte2 low bits = 1 (0x81) selects 0x66AF (sport/M-S) [C]. Backlight: vary 0x202 byte0 over the coded values.

**Step 7 - fault behaviour to expect (use it as a test).**
 - Stop 0x3FD: after 33 x 10 ms the firmware marks the data timed out; at power-up it waits 100 x 10 ms [I: 10 ms task]. Indicators go to the fail-safe pattern (all off) [I].
 - Freeze the counter, send counter 15, or break the CRC for more than 3 frames: data flagged invalid [C].
 - Module raises an event frame 0x5DE when it logs a fault: 0x40, code (low,high), then 0x15 = active or 0x14 = cleared in byte 3; repeated every 5 s while active [C/I].

**If the LEDs stay dark after Steps 3-6:** (1) check 0x202 byte0 is one of 3,5,7,8,10,12; (2) check CRC and a moving counter on 0x3FD; (3) the LED stage also has an output self-check (it measures each LED channel and shuts down after 8 bad cycles) [C], so an unpowered/overloaded supply or a lever that is not really connected to its own sensors can keep LEDs off [I]; (4) [U] other vehicle frames the module listens to (0x3C, 0x3A0, 0x330, 0x328, 0x1A1, 0x393, 0xA7, 0xB7, 0x512) are not decoded here and may gate behaviour; if a real car is available, capture them and replay.

## G. Limits and sensors summary
 - 0x3FD: timeout 330 ms (running), 1 s (start-up) [I]; counter: change required, 0..14; CRC mismatch > 2 frames = invalid; gear invalid > 2 frames = invalid.
 - 0x202: only coded values; levels 0..7 plus 8 default.
 - Park button: see D3 ADC windows. Lever: state-machine codes only, no thresholds recovered [U].
 - 10 ms tick [I], 4-count monitor tick [I], 5 s event repeat [C/I].

# CAN maps for the fast "listen" mode

These files use the JSON format of Dave Fiddes' openinverter_can_tool
(`oic can export` / `oic can import`), version 2. oi-dash only *reads*
them to know how to decode frames. Nothing in oi-dash writes a map to a
device.

There are three maps. Use them together:
`oi-dash --listen maps/tcu_8hp_fast.json --listen maps/tcu_8hp_shift.json --listen maps/tcu_8hp_extra.json`.

## tcu_8hp_fast.json (proposal, not on any device)

| CAN id | Contents (bit position / length) |
|---|---|
| 0x3E0 | nIn 0/16, nOut 16/16, pSys 32/16 (mbar), gear 48/4, target 52/4, selector 56/4, opmode 60/4 |
| 0x3E1 | iA, iB, iC, iD (mA, 16 bits each) |
| 0x3E2 | iE, iSYS, iK0, iPOS (mA, 16 bits each) |
| 0x3E3 | shiftMs 0/16, shiftRes 16/4, engphase 20/4, slipMs 24/16, flareRpm 40/12, mtHyd 52/12 |
| 0x3E4 | atfTemp 0/16, vbat 16/16 (mV), tqLatMs 32/16, tcufault 48/8, slip 56/8 (gain 0.25, so 4 rpm steps up to 508 rpm) |

The ids 0x3E0-0x3E4 are only a suggestion. Pick ids that are free on the bus
you plug into.

**TCU firmware:** from TCU commit 3bf680b the TCU sends mapped frames on
CAN1 every 10 ms (`CanPeriod` = 1, default) or every 100 ms (`CanPeriod` = 0).
Older firmware (7ce9e5a and before) accepts a map but never sends it. These
five frames at 10 ms are about 11 % of a 500 kbit/s bus. The ZombieVerter
sends its mapped frames every 100 ms. See the main README, "Fast mode", for
the backup and load steps.

Check a map file (offline, no CAN needed) and print the matching
`oic can add` commands:

```
python tools/check_can_map.py maps/tcu_8hp_fast.json --profile tcu_8hp --node 22
```

## tcu_8hp_shift.json (proposal, not on any device)

Adds what the Shifts view needs: pressures, clutch states, the torque request
and the valve currents measured by the TCU. Load it **after** the fast map
with `--no-clear`.

| CAN id | Contents (bit position / length) |
|---|---|
| 0x3E5 | pA 0/16, pB 16/16, pC 32/16, pD 48/16 (mbar) |
| 0x3E6 | pE 0/16, imA 16/12, imB 28/12, imC 40/12 (mA), inertia 52/2, zkzu 54/6 |
| 0x3E7 | imD 0/12, imE 12/12 (mA), mTq 24/12 (Nm), tqDelta 36/12 (Nm), zkab 48/6, coast 54/2, tqClass 56/8 (gain 0.1) |

oi-dash reads fields as signed, except signals with an enum in the profile
(gear, target, selector, opmode, shiftRes, engphase, tcufault, inertia,
coast) and those marked "unsigned: true" (zkzu, zkab), which are read as
unsigned. Flags still use 2 bits, so other tools that read everything as
signed don't show a 1-bit flag as -1.
The 12-bit currents reach 2047 mA, which covers the valves (up to 1500 mA,
2000 for POS). Together with the fast map: 8 frames, 43 values, about 17.8 %
bus load at 10 ms on 500 kbit/s (21.6 % with worst-case stuff bits), about
1.8 % at `CanPeriod` = 0. Check with:

```
python tools/check_can_map.py maps/tcu_8hp_shift.json --profile tcu_8hp --with maps/tcu_8hp_fast.json
```

## tcu_8hp_extra.json

Adds one more frame with slow values that are handy on the bench. Load it
**after** the other two maps with `--no-clear`.

| CAN id | Contents (bit position / length) |
|---|---|
| 0x3E8 | tBoard 0/16, tleTemp 16/16 (°C), imPOS 32/16, imPZYL 48/16 (mA) |

All three maps together use 9 tx frames, within the TCU's limit of 10.
Check with:

```
python tools/check_can_map.py maps/tcu_8hp_extra.json --profile tcu_8hp --with maps/tcu_8hp_fast.json --with maps/tcu_8hp_shift.json
```

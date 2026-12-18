# oi-dash

A good-looking live dashboard for openinverter (libopeninv) devices: round
dials, a big gear read-out, valve-current bars, scrolling graphs with a
marker at every shift, and CSV recording. It only reads, with one
deliberate exception: the 8HP TCU's **virtual gear lever**, which writes
the `ManualGear` parameter and nothing else (see "Virtual gear lever").

The first target is Damien Maguire's open-source **ZF 8HP TCU**
(8HP-TCU firmware). A basic **ZombieVerter** profile is included too, and
any other libopeninv device can be added with a small profile file.

It is built on top of Dave Fiddes'
[openinverter-can-tool](https://github.com/davefiddes/openinverter-can-tool)
(the `oic` command). oi-dash uses it as an ordinary library and does not
change it.

## Quick start (8HP TCU)

This folder is `Software/oi-dash/` in the 8HP-TCU repository. Each command
goes on its own line.

**1. Prerequisites.** Linux (Ubuntu 22.04 or later) with Python 3.10 or
later, a CAN adapter that works with SocketCAN (for example a CANable with
candleLight firmware, or a PCAN-USB), and a desktop to show the window.

```
sudo apt install python3-venv can-utils
```

**2. Install into a private Python environment.**

```
cd 8HP-TCU/Software/oi-dash
```

```
python3 -m venv .venv
```

```
source .venv/bin/activate
```

```
pip install -e ".[test]"
```

Repeat `source .venv/bin/activate` in every new terminal. If you would
rather not activate it, call `.venv/bin/oi-dash` directly.

**3. Bring up the CAN adapter** at 500 kbit/s (once after each plug-in or
reboot):

```
sudo ip link set can0 up type can bitrate 500000
```

Check that frames arrive with `candump can0`. oi-dash finds the adapter
through `~/.canrc` (see "CAN adapter set-up" below).

**4. Start the dashboard.**

Fast mode, listening to the frames the TCU broadcasts from its CAN map.
This is the best choice for shift analysis. The three map files are
described in `maps/README.md` and under "Fast mode":
`maps/tcu_8hp_fast.json` (main values), `maps/tcu_8hp_shift.json` (shift
pressures, clutch states and torque) and `maps/tcu_8hp_extra.json` (board
and driver temperatures, POS and PZYL measured current). The maps must
already be loaded on the TCU (see "Fast mode"; oi-dash never loads a map
itself).

```
oi-dash --profile tcu_8hp --listen maps/tcu_8hp_fast.json --listen maps/tcu_8hp_shift.json --listen maps/tcu_8hp_extra.json --view shifts
```

SDO mode, which asks the TCU for one value at a time. Slower, but it needs
no CAN map on the TCU:

```
oi-dash --profile tcu_8hp --sdo
```

Demo mode, with made-up data and no hardware:

```
oi-dash --demo
```

Replay a recording made earlier:

```
oi-dash --replay ~/oi-dash-logs/tcu_8hp_20261214_101500.csv
```

**5. Virtual gear lever.** On a live TCU the **GEAR LEVER** panel sets
`ManualGear` over CAN and nothing else. P and R need a second click to
confirm. Start with `--no-lever` for a strictly read-only dashboard. See
"Virtual gear lever".

**6. Record.** Click **Record** in the top bar to write a CSV of every
signal to `~/oi-dash-logs/` (25 rows a second; start with
`--record-rate 100` for finer shift timing). Click it again to stop. Add
`--record NAME.csv` to record from the moment the dashboard starts.

**7. Per-shift CSV.** Open the **Shifts** tab and click **Export CSV** to
save one row per shift as `shifts_<date>_<time>.csv` in `~/oi-dash-logs/`.
**Save as ...** lets you pick another place. See "Shifts view".

## What it never does

oi-dash only **reads**, apart from the gear lever. It never:

* writes any parameter other than `ManualGear` (and only when you click
  the gear lever),
* sends `start`, `stop`, `save`, `load`, `reset` or `defaults`,
* creates, changes or clears a CAN map,
* sends any CAN frame in "listen" mode, except the lever's own SDO
  request and read-back when you click it.

The SDO poller sends nothing but read requests, through a wrapper that only
has a read function. A test checks the package for any write calls, and
that only `gearlever.py` can write. Start with `--no-lever` and the
dashboard writes nothing at all (the top bar then says READ-ONLY).

## Install (Ubuntu 22.04, Python 3.10)

Install the Python virtual-environment package (once per machine):

```
sudo apt install python3-venv
```

Go to the oi-dash folder:

```
cd 8HP-TCU/Software/oi-dash
```

Create a private Python environment for it:

```
python3 -m venv .venv
```

Switch to that environment (repeat this in every new terminal):

```
source .venv/bin/activate
```

Install oi-dash and everything it needs (PySide6, pyqtgraph,
openinverter_can_tool, python-can):

```
pip install -e ".[test]"
```

Run that install line again after updating oi-dash to a version with a new
command (for example `oi-gear`), so the new command appears.

## CAN adapter set-up

oi-dash finds the CAN adapter the same way `oic` does: through python-can's
`~/.canrc` file. If `oic` already works on the machine, so does oi-dash.
Here is an example `~/.canrc` with a socketcan adapter (for example a
CANable with candleLight firmware) in one section and an slcan adapter in
another:

```ini
[default]
interface = socketcan
channel = can0

[slcan]
interface = slcan
channel = /dev/ttyACM0
bitrate = 500000
```

For socketcan, bring the interface up first (500 kbit/s here):

```
sudo ip link set can0 up type can bitrate 500000
```

## Running it

**Demo mode, no hardware needed.** This is the default:

```
oi-dash --demo
```

**ZombieVerter demo:**

```
oi-dash --profile zombieverter --demo
```

**Live from the TCU over SDO.** Node 22 is the default in the TCU profile:

```
oi-dash --profile tcu_8hp --sdo
```

Same again, using the `[slcan]` section of `~/.canrc`:

```
oi-dash --profile tcu_8hp --sdo --context slcan
```

The first SDO connection downloads the device's parameter database and
caches it, exactly like `oic` does. Without a device database (for example
if the download times out) it can use the ids written in the profile:

```
oi-dash --profile tcu_8hp --sdo --no-device-db
```

**Fast mode: listening to frames the device broadcasts.** You need a CAN map
on the device and the matching map file (see "Fast mode" below):

```
oi-dash --profile tcu_8hp --listen maps/tcu_8hp_fast.json
```

**Fast mode with the shift map too** (best for shift analysis, see "Shifts view"):

```
oi-dash --profile tcu_8hp --listen maps/tcu_8hp_fast.json --listen maps/tcu_8hp_shift.json --view shifts
```

**Play back a recording:**

```
oi-dash --replay ~/oi-dash-logs/tcu_8hp_20261214_101500.csv
```

**Record from the start,** instead of pressing the Record button:

```
oi-dash --profile tcu_8hp --sdo --record bench_run1.csv
```

**Open straight on the Shifts view,** for example in the demo (the Shifts
button on the top bar switches at any time):

```
oi-dash --demo --view shifts
```

**Write the per-shift table to a CSV when you close the window:**

```
oi-dash --profile tcu_8hp --sdo --view shifts --export-shifts shifts.csv
```

**Analyse a recording without opening a window:**

```
oi-shifts recording.csv -o shifts.csv
```

**Without the gear lever** (a strictly read-only dashboard):

```
oi-dash --profile tcu_8hp --listen maps/tcu_8hp_fast.json --no-lever
```

**All options:**

```
oi-dash --help
```

`python -m oi_dash` works the same way as `oi-dash`.

## The screen

* **Dials:** input speed `nIn`, output speed `nOut`, line pressure `pSys`
  (shown in bar), ATF temperature `atfTemp`, supply `vbat` (shown in V) and
  **torque**. The coloured bands are warning and danger zones from the
  profile. A dial turns grey if its value hasn't updated for 3 seconds.
* **Torque dial:** the needle is `mTq`, the torque the TCU is working with,
  from -100 to 300 Nm, red above 249 Nm (the BMW 330e motor's limit). Below
  zero the arc grows to the left of 0. The small amber triangle on the ring,
  and the "REQ" number under the unit, is `tqDelta`, the torque request the
  TCU sends to the inverter. In listen mode both come only from the shift
  map (0x3E7), so load `maps/tcu_8hp_shift.json` too; they then update every
  10 ms like the other mapped frames (every 100 ms with `CanPeriod` = 0).
  Over SDO they are read now and then, and every round during a shift.
  With CmdSource = Param, `mTq` may simply sit at a fixed value until the
  inverter's torque estimate is fed in.

* **Gear:** the big number is `gear`. While `target` differs, it turns amber
  and shows "SHIFTING > n". The P R N D row is `selector`. Underneath is the
  last completed shift.
* **Gear lever** (TCU profile, live only): P R N, 1 to 8 and Down / Up
  buttons that set `ManualGear` on the TCU. See "Virtual gear lever" below.
* **Valve current bars:** setpoints `iA` to `iE`, `iSYS`, `iK0` and `iPOS` in mA.
  The white tick on each bar is the current measured by the driver chip
  (`imA` and so on, which the firmware updates every 100 ms).
* **Status tiles:** `opmode`, `engphase`, `shiftMd`, `tcufault`, and the
  last-shift readouts `shiftMs`, `shiftRes`, `slipMs`, `flareRpm`, `tqLatMs`,
  `mtHyd`, plus `slip` and `tBoard`.
* **Graphs:** three rows (speeds, clutch pressures, valve currents). The
  **Signals** button on each row picks any other signal. The window box at
  the top picks 10 s to 5 min.
* **Shift markers:** a dashed line on every graph at each completed shift,
  labelled e.g. "3→4 312ms OK". The line is green for OK, amber for a
  timeout, pink for an abort and red for Safe (`shiftRes` 0 to 4).
* **Record** writes a CSV to `~/oi-dash-logs/`, or to `--log-dir` if you give
  one. **Pause** freezes the screen, but recording carries on.

The status bar shows the source state, values per second and error count,
plus any profile signals the connected firmware doesn't have.

## Virtual gear lever

On the bench the TCU takes its gear from the parameter `ManualGear`
(1 = P, 2 = R, 3 = N, 4 to 11 = 1st to 8th), as long as `ShiftMode` is
Manual and `CmdSource` is Param. The **GEAR LEVER** panel, under the big
gear read-out, sets it for you over CAN instead of the web page.

**What you click**

* **P, R, N** and **1 to 8** pick that gear.
* **P and R need two clicks.** The first click turns the button red ("R?")
  and says "click again within 3 s". Click it again to send. If you don't,
  or you click anything else, nothing is sent.
* **Down / Up** move one gear from the current selection. They only work
  between 1st and 8th and stop at the ends (no wrapping into N or R).
  The current selection is read fresh from the TCU before each step.

**What you see**

* **Selected (ManualGear):** what the TCU says `ManualGear` is, read back
  straight after each click, with the time. The matching button is
  outlined in blue.
* **TCU gear:** the TCU's own `gear` reading. A green tick means it has got
  there; amber "(not in R yet)" means it was asked but hasn't arrived after
  4 s (for example R refused while the output turns).
* **Last shift:** `shiftMs` and `shiftRes`.
* The message line: green "read back OK", or red **"NOT TAKEN: asked R,
  TCU reads back N"** if the read-back doesn't match, or "failed: ..." if the
  TCU didn't answer. A warning appears if `ShiftMode` isn't Manual or
  `CmdSource` isn't Param (those are only read, never changed).

**When it is greyed out**

* in demo and replay (there's no TCU),
* when no fresh `gear` value has arrived from the TCU for 2 s,
* while a click is still on its way.

**How it talks to the TCU**

Each click is one standard openinverter SDO parameter write, the same as
`oic write ManualGear 6`, to the TCU's node 22 (requests on 0x616, replies
on 0x596), followed by one SDO read of `ManualGear` (plus reads of
`ShiftMode` and `CmdSource`). The value is checked against the limits in
the TCU's own parameter database first. It **never saves**, so after a power
cycle the TCU comes back in its saved gear (N on the bench). No other CAN
frames are sent.

* With `--sdo` the lever borrows the poller's connection. They take turns,
  so a click can wait for one poll to finish.
* With `--listen` the lever opens its own small SDO connection to the TCU,
  used only when you click. Listening carries on as normal. That connection
  only receives the TCU's SDO replies (0x596, filtered by the kernel on
  socketcan), so it costs next to no CPU. This needs an
  adapter that can be opened twice at once, which socketcan (`can0`) can.
  An slcan adapter can only be opened once, so use `--sdo` with slcan.

The top bar says **WRITES ManualGear ONLY** while the lever is active.

**From the command line** (`oi-gear`, or `python -m oi_dash.gearlever`):

Read the current selection only:

```
oi-gear
```

Select 3rd:

```
oi-gear 3
```

One gear up (or `down`):

```
oi-gear up
```

Neutral:

```
oi-gear N
```

Reverse (P and R need `--confirm`):

```
oi-gear R --confirm
```

It takes the same CAN options as `oi-dash` (`--context`, `--channel`,
`--node`, `--no-device-db` and so on), prints what the TCU read back and
returns an error code if it didn't take. Close the dashboard first if your
adapter can only be opened once.

## Shifts view (per-shift analysis)

The **Shifts** button (top bar) opens a table with one row per shift and, when
you click a row, six plots of that shift. It works the same live (SDO or fast
CAN map), in demo mode and when replaying a CSV. The numbers come from
`oi_dash/shifts.py`, which has no Qt in it, so the same code also runs from
the command line (`oi-shifts`) and in the unit tests.

It was built for Ian's wish list (8HP-TCU bench and F11 comparison). It is
read-only like the rest of oi-dash: it never sends a frame.

**How a shift is found.** A shift is running while `opmode` = 5 (shift), or
while `gear` differs from `target` (both 1 to 8). Going from neutral into 1st
is not a shift. If the flag clears and comes back with the same gears within
a moment it is treated as one shift.

**The phase markers** (all times are seconds after the shift flag):

| Marker | How it is found |
|---|---|
| flag | the shift starts (the TCU's own flag) |
| fill end | the on-coming clutch state `zkzu` reaches 9 (KZU_RAMP1, the touch point) |
| ratio start | nIn / nOut has left the old gear's ratio by more than 3 % (2 samples) |
| sync | nIn / nOut is within 1.5 % of the new ratio for 0.1 s |
| close | the shift flag clears |

From these: **fill time**, **torque phase** (fill end to ratio start), **flag to
ratio**, **slip time** (10 to 90 % of the ratio step, the method used on the
F11), **flag to sync** and **total**. The detail panel and the plots show the
F11 reference next to each of them (0.73 s flag to ratio, 0.28 s slip, 1.09 s
flag to sync, a cut of about 34 Nm for about 0.5 s that starts about 30 ms
before the ratio moves). These are the medians in
`egs_shift_validation/FINDINGS.md` section 4, and they are built into
`F11_REFERENCE` in `oi_dash/shifts.py`. They differ per shift type (power-on
up, power-on down, coast down) and the table uses the one for the shift's type.
Note that the F11's flag is the EGS flag, which is not the same event as the
TCU's flag, so a small offset is normal.

### Ian's seven items

| # | What it shows | Where it comes from | Not available |
|---|---|---|---|
| 1 | Markers and times above, with the F11 reference | `nIn`, `nOut`, `gear`, `target`, `opmode`, `zkzu` | fill end needs `zkzu`; without it the torque phase is measured from the flag and says so |
| 2 | Off-going (KAB) and on-coming (KZU) pressure on one plot, then commanded and measured current of the two clutches | clutches found from the shift matrix in the firmware (`single_swap()`), `pA` to `pE`, `iA` to `iE`, `imA` to `imE` | a shift that changes two elements (not used by the TCU) has no pair. The measured current updates only every 100 ms in the firmware |
| 3 | dnIn/dt (smoothed like the TCU's DntTau, 70 ms) with peak and mean; ratio nIn/nOut against the expected old and new ratio | `nIn`, `nOut` | **cal target slip gradient: n/a.** The calibration holds a table (`KF_WTSGLS`, a target slip time map) but the firmware does not publish a spot value. A target-gradient readout in the TCU would fill it in |
| 4 | Torque request (`tqDelta`) against actual (`mTq`), cut depth, raise depth, duration, start relative to ratio start, how far the motor followed and how late | `tqDelta`, `mTq` | **qualifier: there is no qualifier signal.** reduce / raise comes from the sign of `tqDelta`. A request below 4 Nm counts as none |
| 5 | Flare (input above the old gear's sync speed on an upshift, or the new gear's on a downshift, as the firmware defines it) and tie-up (output speed dip below its trend before the shift, plus the biggest output jerk) in the torque phase. The TCU's own `flareRpm` is shown next to it | `nIn`, `nOut`, `flareRpm` | |
| 6 | Oil temperature at flag, fill end, ratio start, sync and close | `atfTemp` | |
| 7 | Type (power-on up, power-on down, coast down), pedal %, input torque | `coast`, else `mtHyd`, else the sign of `mTq`; `mTq`; `tqClass` | **pedal: no pedal signal.** It is estimated as `mTq` x 100 / `tqClass`, the way the TCU does, and is labelled "estimated" |

Anything that cannot be measured shows **n/a (signal not available)** or a
more specific reason (for example "sync not reached in this shift"). Hover
over an n/a cell in the table to see why. The line above the table lists the
signals that were never received. Nothing is guessed to fill a gap.

### The sample rate matters (important for SDO mode)

A shift lasts about a second. Over **SDO the TCU is read one value at a time**
(see "How fast is SDO polling?"), so `nIn` arrives at perhaps 10 to 20 Hz.
oi-dash polls the shift signals (the ones with `rate: shift` in the profile)
on every round while a shift is running and only occasionally otherwise,
which helps, but the timings stay **coarse** (tens of ms of error, and short
things like a 30 ms head start cannot be seen). Rows with fewer than 30
samples a second are shown with "about" signs and a warning, and the CSV has
a `timing_quality` column.

For real timings use **fast mode**, where the TCU broadcasts the values every
10 ms. Two map files together carry everything the Shifts view uses:
`maps/tcu_8hp_fast.json` and the new `maps/tcu_8hp_shift.json` (frames
0x3E5 to 0x3E7). See "Fast mode" below for loading. Recordings are written
25 times a second by default, which is 40 ms resolution and is marked
coarse; for finer timing use `--record-rate 100` (up to 100) when recording
in fast mode.

### The per-shift CSV

On the Shifts view, **Export CSV** saves the table straight into the log
folder (`~/oi-dash-logs/`, or `--log-dir`) as `shifts_<date>_<time>.csv`,
with no file dialog. **Save as ...** asks where to put it. Either way the
file is written in the background and the line above the table says
"Saved N shift(s) to ..." (or "Export failed: ..." and why). The log
folder is created if it doesn't exist yet, so nothing ends up in the
folder oi-dash was started from.

**Export CSV** / **Save as ...**, `--export-shifts` and `oi-shifts` all write the same
file: one row per shift, with the shift number, time, gears, type, result, the
two clutches, every marker time, every metric above (column names end in the
unit: `_s`, `_ms`, `_rpm`, `_nm`, `_c`), the F11 reference values used, a
`timing_quality` column and a `notes` column with the reason for every n/a.
Cells that could not be measured contain the text `n/a`. A sample made from
the demo can be made with `--demo --view shifts` and **Export CSV**.

### Demo

`oi-dash --demo --view shifts` produces up-shifts, power-on downshifts
(kick-down) and coast downshifts of about 1 to 1.7 s with a fill phase,
a pressure swap, a torque cut or raise, and now and then a bit of flare and
tie-up. The numbers are made up but follow the same pattern as the real
gearbox, so you can try the view without a car. `--demo-speed 6` runs it six
times faster than real time (for screenshots); the shift times are still
true seconds.

### One thing found while building this

The TCU updates its "last shift" readouts (`shiftMs`, `slipMs`, `flareRpm`)
**all through a shift, not once at the end**, so the old marker on the
dashboard graphs could show a half-finished number. The shift marker now also
waits until those readouts have stopped changing for `quiet` seconds
(`shift_markers.quiet: 0.25` in the profile; the default 0 keeps the old
behaviour for other profiles).

## Recordings (CSV)

* Row 1 is the header: `time_s`, `wallclock`, then every signal name in the profile.
* Row 2 starts with `#units` and lists each signal's unit, in the device's
  own units (mbar, mV, mA and so on).
* After that there are 25 rows a second by default (`--record-rate` changes
  it, up to 100), holding the latest value of every signal.

The file opens straight in LibreOffice and can be sent to Ian, and
`--replay` plays it back.

## Profiles

Profiles live in `oi_dash/profiles/*.yaml`. Each has two parts:

* **`signals`**: the exact firmware names and ids from `param_prj.h`, the
  unit, optional display scaling (for example mV shown as V), text names for
  numbers, and `rate`. `fast` signals are read on every SDO round, `slow`
  ones now and then.
* **`layout`**: the dials (with min, max and zones), gear display, bars,
  tiles, graph rows and the shift-marker rule.

When connected over SDO, the device's own parameter database wins over the
ids and enum texts in the profile. That way a firmware with renumbered ids
still shows correctly.

To add another device, copy a profile, change the names and pass the file
path to `--profile`.

## Fast mode (CAN map) - manual set-up only

**Signed or unsigned fields.** A map file doesn't say whether a field can be
negative, so oi-dash reads fields as signed (speeds, torques and
temperatures can go below zero), except for signals that have text names
in the profile with no negative numbers (gear, selector, opmode, shiftRes
and so on) and signals marked `unsigned: true` (zkzu, zkab). Those are read
as unsigned, so R (9) in the 4-bit gear field shows as R and not -7. Add
`unsigned: true` to any new signal that is never negative, or
`unsigned: false` to force one signed.

Reading over SDO asks for one value at a time. That's fine for most things,
but a 300 ms shift only gets a few points per signal. The fast way is for the
device to broadcast chosen values in its own frames, which oi-dash just
listens to.

`maps/tcu_8hp_fast.json` is a **proposed** map, in Dave's JSON format, that
fits the main TCU values into five frames (0x3E0 to 0x3E4).
`maps/README.md` shows the layout. The Shifts view also wants the pressures,
clutch states and torque request, which do not fit in those five frames, so
there is a second **proposed** map, `maps/tcu_8hp_shift.json`, with three more
frames (0x3E5 to 0x3E7). Use both together.

**oi-dash never loads a map onto a device.** That's a deliberate manual step
using Dave's `oic` tool.
`tools/check_can_map.py` checks a map file offline and prints the `oic`
commands without running them:

```
python tools/check_can_map.py maps/tcu_8hp_fast.json --profile tcu_8hp --node 22
```

Check both together (this also prints the bus load of the two):

```
python tools/check_can_map.py maps/tcu_8hp_shift.json --profile tcu_8hp --with maps/tcu_8hp_fast.json
```

Both maps together are 8 tx frames and 43 mapped values (the TCU's limits are
10 and 50). At 10 ms on a 500 kbit/s bus that is **about 17.8 % load, 21.6 %
with worst-case stuff bits**. That is a little over a 20 % target in the worst
case; with `CanPeriod` = 0 (100 ms) it is about 1.8 %. To listen to both
maps at once, give `--listen` twice (see "Running it").

Before anyone loads a map: `oic can import` **clears the existing tx and rx
maps** unless you give it `--no-clear`. Export a backup first with
`oic can export`.

**TCU firmware:** mapped frames are sent from TCU commit 3bf680b on
(13 Dec 2026). Older TCU firmware (7ce9e5a and before) accepts a map but
never sends it. The TCU sends its mapped frames on CAN1 every 10 ms by
default (parameter `CanPeriod` = 1; set it to 0 for every 100 ms). The
five frames of `tcu_8hp_fast.json` at 10 ms add about 11 % load on a
500 kbit/s bus (13 % worst case with bit stuffing). The ZombieVerter sends
its mapped frames every 100 ms.

Loading the map onto the TCU (Damien does this by hand; node 22, run with
the motor stopped, and never save to flash while the box is shifting):

1. Back up the existing map: `oic -n 22 can export tcu_map_backup.json`
2. Back up the parameters: `oic -n 22 save tcu_params_backup.json`
3. Load the fast map: `oic -n 22 can import maps/tcu_8hp_fast.json`
   (this **clears** the existing tx and rx maps; add `--no-clear` to keep
   them, as long as the total stays within 10 tx frames), then add the shift
   map on top of it: `oic -n 22 can import --no-clear maps/tcu_8hp_shift.json`
4. Check it: `oic -n 22 can list`
5. Keep it after a power cycle: `oic -n 22 cmd save`

## How fast is SDO polling?

These figures were measured with `tools/sdo_bench_virtual.py`, which runs a
pretend device on a python-can virtual bus:

* about 13,800 values/s with an instant reply. That's the PC-side limit.
* about 860 values/s with a 1 ms reply delay.

On a real bus, each read is a request and a reply (about 0.5 ms on the wire
at 500 kbit/s) plus the USB adapter's turnaround. These are estimates until
tested on the bench:

| Adapter | Estimated values/s | One TCU "fast" round (23 values) |
|---|---|---|
| PCIe or native socketcan | 800-1500 | 15-30 ms |
| candleLight / gs_usb (socketcan over USB) | 300-600 | 40-80 ms |
| slcan (serial over USB) | 100-300 | 80-230 ms |

Slow signals (temperatures, measured currents, supply and so on) are spread
over 8 rounds. The status bar shows the real rate once connected.

To run the benchmark yourself:

```
python tools/sdo_bench_virtual.py --seconds 5 --reply-delay-ms 1
```

## Tests

The tests cover:

* profile loading and the profile names and ids checked against the TCU's
  `param_prj.h` (when the source is on the machine);
* CAN map decoding checked against the libopeninv packing code, including
  signed and unsigned fields (tests/test_unsigned.py: gear 9 reads as R,
  a negative torque stays negative, the DBC path too);
* passive listening on a virtual bus;
* SDO polling against a pretend device, which also proves no writes are sent;
* CSV write, read and replay, and the shift-marker logic;
* the shift analysis (tests/test_shifts.py): made-up shifts with known
  timings (clean up-shift, flare, tie-up, torque cut, coast down, missing
  signals, two shifts in a row, slow SDO-style data, replay speed), the
  per-shift CSV, the oi-shifts command, the second CAN map and the SDO
  "poll faster while shifting" schedule;
* the gear ratios and clutch table checked against the TCU's gears.cpp
  (when the source is on the machine);
* a headless smoke test that opens the window with every profile, and one that
  opens the Shifts view and clicks a shift;
* the Shifts export and screen speed (tests/test_export.py): 10 minutes of
  fast-mode data (about 4,700 values a second, shifts including R) must not
  slow the screen updates, a backlog is taken in a bit at a time, and the
  export writes in the background into a log folder that doesn't exist yet,
  with a clear message, also when it fails;
* the gear lever (tests/test_gearlever.py): gear numbers, up/down limits,
  that only `ManualGear` is ever written, read-back and "not taken", the
  P/R second click and its 3 s timeout, greyed out in demo and when data
  stops, the `oi-gear` command, and both the `--sdo` and `--listen` paths
  against the pretend device on a virtual bus.

Run them with:

```
QT_QPA_PLATFORM=offscreen python -m pytest -q
```

To save a picture of the window without a screen (the file is not stored
in git):

```
QT_QPA_PLATFORM=offscreen oi-dash --demo --size 1600x950 --after 34 --screenshot oi-dash_demo.png
```

## Files

```
oi-dash/
  oi_dash/
    app.py              command-line options, picks the data source
    main_window.py      puts the screen together, 25 updates per second
    profile.py          reads the profile YAML files
    store.py            keeps values and history, spots completed shifts
    shifts.py           per-shift analysis (no Qt), per-shift CSV, the oi-shifts command
    gearlever.py        the virtual gear lever (writes ManualGear only) and the oi-gear command
    recorder.py         CSV writing and reading
    profiles/           tcu_8hp.yaml, zombieverter.yaml
    sources/            sdo.py (polling), canmap.py (listen), demo.py, replay.py
    widgets/            gauge.py, gear.py, lever.py, bars.py, tiles.py, graphs.py, shifts_view.py, theme.py
  maps/                 proposed TCU CAN maps (fast, shift) and notes
  tools/                check_can_map.py (offline), sdo_bench_virtual.py
  tests/                pytest tests and a pretend openinverter device
```

## Open questions

1. **Fast mode on the TCU:** done in TCU commit 3bf680b (mapped frames every
   10 ms, `CanPeriod` parameter for 100 ms).
2. **CAN ids for the fast frames:** 0x3E0 to 0x3E4 are only a suggestion.
   Which ids are free on the TCU bus?
3. **Gauge ranges:** do 0-7000 rpm, 0-20 bar line pressure and valve bars at
   1500 mA (2000 for POS) suit the 330e box?

License: GPL-3.0-or-later, the same as openinverter-can-tool.

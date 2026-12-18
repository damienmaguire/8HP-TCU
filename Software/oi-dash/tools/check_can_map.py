#!/usr/bin/env python3
"""Check an openinverter CAN map JSON file and print the 'oic' commands
that would load it onto a device.

THIS SCRIPT NEVER TALKS TO CAN OR TO ANY DEVICE. It only reads the file
and prints text. Loading a map onto a device is a deliberate, manual step
that Damien does himself with Dave's 'oic' tool, after reading the
warnings printed below.

What it checks:
  * every bit position / length is inside the 8 data bytes,
  * no two values overlap in the same frame,
  * gain and offset are in the range openinverter accepts,
  * (with --profile) every name is known to the dashboard profile,
  * how much of a 500 kbit/s bus the frames use (at the TCU's 10 ms rate),
  * (with --with OTHER.json) the same checks for two maps loaded together:
    no CAN id used twice, and the frame / item totals the TCU can hold.
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))


def bits_used(position: int, length: int):
    """Which of the 64 bits (0..63, little-endian numbering) a value uses."""
    if length > 0:
        return set(range(position, position + length))
    # big-endian: openinverter counts DOWN from the end position, byte by byte
    out, bit, left = set(), position, -length
    while left > 0:
        out.add(bit)
        left -= 1
        if bit % 8 == 0:
            bit += 15      # jump to the top bit of the next byte
        else:
            bit -= 1
    return out


def check(doc: dict, profile=None):
    problems = []
    for direction in ("tx", "rx"):
        for msg in doc.get(direction, []):
            used = {}
            cid = msg["can_id"]
            for p in msg["params"]:
                pos, length = int(p["position"]), int(p["length"])
                name = p["param"]
                if length == 0 or not -32 <= length <= 32:
                    problems.append(f"{direction} 0x{cid:x} {name}: length {length} not allowed")
                    continue
                bits = bits_used(pos, length)
                if min(bits) < 0 or max(bits) > 63:
                    problems.append(f"{direction} 0x{cid:x} {name}: does not fit in 8 bytes")
                for b in bits:
                    if b in used:
                        problems.append(f"{direction} 0x{cid:x} {name}: overlaps {used[b]} at bit {b}")
                        break
                    used[b] = name
                if not -8388.608 <= float(p["gain"]) <= 8388.607:
                    problems.append(f"{direction} 0x{cid:x} {name}: gain out of range")
                if not -128 <= int(p["offset"]) <= 127:
                    problems.append(f"{direction} 0x{cid:x} {name}: offset out of range")
                if profile is not None and name not in profile.signals:
                    problems.append(f"{direction} 0x{cid:x} {name}: not in profile '{profile.name}'")
    return problems


# A standard CAN frame with 8 data bytes is 111 bits on the wire (including
# the gap between frames) and up to about 135 bits when stuff bits are added
# in the worst case. The numbers below are for 500 kbit/s.
FRAME_BITS_NOMINAL = 111
FRAME_BITS_WORST = 135
TCU_MAX_TX_FRAMES = 10      # libopeninv MAX_MESSAGES
TCU_MAX_ITEMS = 50          # libopeninv MAX_ITEMS (values over tx and rx together)


def bus_load(n_frames: int, period_ms: float = 10.0, bitrate: int = 500_000):
    """(nominal %, worst-case %) of the bus used by n_frames sent every period_ms."""
    per_s = 1000.0 / period_ms
    return (100.0 * n_frames * per_s * FRAME_BITS_NOMINAL / bitrate,
            100.0 * n_frames * per_s * FRAME_BITS_WORST / bitrate)


def totals(docs):
    """Frames, values and the list of CAN ids across one or more maps."""
    ids, items = [], 0
    for doc in docs:
        for msg in doc.get("tx", []):
            ids.append(int(msg["can_id"]))
        items += sum(len(m["params"]) for d in ("tx", "rx") for m in doc.get(d, []))
    return ids, items


def oic_commands(doc: dict, node: int):
    lines = []
    for direction in ("tx", "rx"):
        for msg in doc.get(direction, []):
            frame = "--extended" if msg.get("is_extended_frame") else "--standard"
            for p in msg["params"]:
                lines.append(f"oic -n {node} can add {frame} {direction} 0x{msg['can_id']:x} "
                             f"{p['param']} {p['position']} {p['length']} {p['gain']:g} {p['offset']}")
    return lines


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("map", type=Path)
    ap.add_argument("--profile", help="also check names against this oi-dash profile")
    ap.add_argument("--node", type=int, default=22, help="node id used in the printed commands")
    ap.add_argument("--with", dest="other", type=Path, action="append", default=[],
                    help="another map that will be loaded on the same device at the same time")
    args = ap.parse_args()
    doc = json.loads(args.map.read_text(encoding="utf-8"))
    profile = None
    if args.profile:
        from oi_dash.profile import load_profile
        profile = load_profile(args.profile)
    problems = check(doc, profile)
    if problems:
        print("PROBLEMS:")
        for p in problems:
            print("  " + p)
        return 1
    print(f"{args.map}: OK ({sum(len(m['params']) for m in doc.get('tx', []))} tx values)")
    others = [json.loads(p.read_text(encoding="utf-8")) for p in args.other]
    for other_path, other in zip(args.other, others):
        more = check(other, profile)
        if more:
            print(f"PROBLEMS in {other_path}:")
            for p in more:
                print("  " + p)
            return 1
    ids, items = totals([doc] + others)
    clash = sorted({i for i in ids if ids.count(i) > 1})
    if clash:
        print("PROBLEMS: CAN id used by more than one map: " + ", ".join(f"0x{i:x}" for i in clash))
        return 1
    nom, worst = bus_load(len(ids))
    label = " + ".join(p.name for p in [args.map] + args.other)
    print(f"Together ({label}): {len(ids)} tx frames, {items} mapped values")
    print(f"  bus load at 10 ms on 500 kbit/s: about {nom:.1f} % (up to {worst:.1f} % with worst-case stuff bits)")
    print(f"  at 100 ms (CanPeriod = 0): about {nom / 10:.1f} %")
    if len(ids) > TCU_MAX_TX_FRAMES or items > TCU_MAX_ITEMS:
        print(f"PROBLEMS: the TCU holds at most {TCU_MAX_TX_FRAMES} tx frames and {TCU_MAX_ITEMS} values")
        return 1
    print(f"  TCU limits: {len(ids)}/{TCU_MAX_TX_FRAMES} tx frames, {items}/{TCU_MAX_ITEMS} values")
    print()
    print("These are the commands that WOULD load this map. Nothing has been sent.")
    print("Before running any of them by hand: back up the current map with")
    print(f"  oic -n {args.node} can export backup_map.json")
    print("and note that 'oic can import' CLEARS the existing tx AND rx maps unless")
    print("you give it --no-clear. Maps live in RAM until you run 'oic cmd save'.")
    print()
    for line in oic_commands(doc, args.node):
        print("  " + line)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

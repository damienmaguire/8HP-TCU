#!/usr/bin/env python3
"""Measure how fast the SDO poller can go, using a fake device on a
python-can *virtual* bus (no hardware, nothing leaves this computer).

This only measures the PC side (python-can + canopen + oi-dash). On a real
bus each reply also waits for the wire and for the device to answer, so the
real rate is lower - see the README for estimates.

    python tools/sdo_bench_virtual.py --seconds 5 --reply-delay-ms 0
"""
from __future__ import annotations

import argparse
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "tests"))

from fake_oi_node import FakeOiNode  # noqa: E402
from oi_dash.profile import load_profile  # noqa: E402
from oi_dash.sources.sdo import SdoPollSource  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--reply-delay-ms", type=float, default=0.0,
                    help="pretend the device takes this long to answer")
    args = ap.parse_args()
    profile = load_profile("tcu_8hp")
    channel = f"bench{time.time_ns()}"
    values = {s.id: 1000.0 for s in profile.signals.values()}
    node = FakeOiNode(channel, profile.node_id, values, reply_delay_s=args.reply_delay_ms / 1000)
    node.start()
    src = SdoPollSource(profile, use_device_db=False, interface="virtual", channel=channel,
                        timeout=0.2)
    got = []
    src.start(lambda t, v: got.append(len(v)))
    time.sleep(args.seconds)
    src.stop()
    node.stop()
    n = sum(got)
    print(f"{n} values in {args.seconds:.1f} s = {n / args.seconds:.0f} values/s "
          f"(reply delay {args.reply_delay_ms} ms, errors {src.errors})")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

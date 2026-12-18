"""Command line start-up: pick a profile and a data source, open the window.

Run  "oi-dash --help"  for all the options.
"""
from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import List, Optional

from .profile import list_profiles, load_profile


def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="oi-dash",
        description="Live dashboard for openinverter / libopeninv devices. Read-only, except the "
                    "8HP TCU's virtual gear lever, which writes ManualGear only (see --no-lever).")
    p.add_argument("-p", "--profile", default="tcu_8hp",
                   help=f"built-in profile name ({', '.join(list_profiles())}) or a YAML file")
    src = p.add_mutually_exclusive_group()
    src.add_argument("--demo", action="store_true", help="built-in simulator, no hardware (default)")
    src.add_argument("--sdo", action="store_true", help="poll values over CAN SDO (slow, always works)")
    src.add_argument("--listen", metavar="MAP", action="append",
                     help="listen to broadcast frames described by an 'oic can map export' JSON or a DBC. "
                          "Give it more than once to listen to several maps "
                          "(e.g. maps/tcu_8hp_fast.json and maps/tcu_8hp_shift.json)")
    src.add_argument("--replay", metavar="CSV", help="play back a recording")
    can = p.add_argument_group("CAN options (same meaning as the 'oic' tool)")
    can.add_argument("-c", "--context", help="python-can configuration context from ~/.canrc")
    can.add_argument("--interface", help="python-can interface, e.g. socketcan or slcan (overrides ~/.canrc)")
    can.add_argument("--channel", help="python-can channel, e.g. can0 or /dev/ttyACM0")
    can.add_argument("--bitrate", type=int, help="bit rate, e.g. 500000 (only needed for slcan etc.)")
    can.add_argument("-n", "--node", type=int, help="SDO node id (default from profile: TCU 22, ZV 3)")
    can.add_argument("-t", "--timeout", type=float, default=0.1, help="SDO reply timeout in seconds")
    can.add_argument("-d", "--database", type=Path,
                     help="use this parameter database JSON instead of downloading it from the device")
    can.add_argument("--no-device-db", action="store_true",
                     help="don't download the device database; use the ids in the profile")
    p.add_argument("--no-lever", action="store_true",
                   help="hide the virtual gear lever: the dashboard then writes nothing at all")
    p.add_argument("--speed", type=float, default=1.0, help="replay speed (2 = twice as fast)")
    p.add_argument("--loop", action="store_true", help="replay: start again at the end")
    p.add_argument("--record", type=Path, help="start recording to this CSV file straight away")
    p.add_argument("--log-dir", type=Path, help="folder for the Record button (default ~/oi-dash-logs)")
    p.add_argument("--record-rate", type=float, default=25.0, metavar="HZ",
                   help="rows per second in the recording (default 25). Use up to 100 for finer shift "
                        "timing when the data arrives that fast (fast CAN-map mode)")
    p.add_argument("--demo-speed", type=float, default=1.0, metavar="X",
                   help="(for screenshots) run the demo X times faster than real time; the shift "
                        "numbers are still true seconds")
    p.add_argument("--view", choices=["dashboard", "shifts"], default="dashboard",
                   help="which view to open first (the Shifts button switches at any time)")
    p.add_argument("--export-shifts", type=Path, metavar="CSV",
                   help="write the per-shift summary table to this CSV when the window closes")
    p.add_argument("--select-shift", metavar="TEXT",
                   help="(for screenshots) before the screenshot, select the newest shift whose "
                        "type contains TEXT, for example 'coast down' or 'power-on up'")
    p.add_argument("--screenshot", type=Path, help="(for docs/tests) save a PNG of the window and exit")
    p.add_argument("--after", type=float, default=6.0, help="seconds to wait before --screenshot")
    p.add_argument("--window", type=int, choices=[10, 30, 60, 120, 300], default=30,
                   help="graph time window in seconds")
    p.add_argument("--size", default="1500x920", help="window size WIDTHxHEIGHT")
    return p


def make_source(args, profile):
    if args.sdo:
        from .sources.sdo import SdoPollSource
        return SdoPollSource(profile, context=args.context, node_id=args.node,
                             timeout=args.timeout, db_file=args.database,
                             use_device_db=not args.no_device_db, interface=args.interface,
                             channel=args.channel, bitrate=args.bitrate)
    if args.listen:
        from .sources.canmap import CanListenSource
        # enum signals (gear, selector ...) and "unsigned: true" ones are read unsigned
        return CanListenSource([Path(f) for f in args.listen], context=args.context, interface=args.interface,
                               channel=args.channel, bitrate=args.bitrate,
                               unsigned=profile.unsigned_names)
    if args.replay:
        from .sources.replay import ReplaySource
        return ReplaySource(Path(args.replay), speed=args.speed, loop=args.loop)
    from .sources.demo import DemoSource
    speed = max(1.0, args.demo_speed)
    return DemoSource(profile, period_s=0.01 / speed, speedup=speed)


def make_lever(args, profile, source):
    """Set up the virtual gear lever, if this profile has one.

    Returns (lever, reason). lever is None when it can't write, and reason
    says why (shown greyed out on the panel).
      --sdo     the lever borrows the poller's CAN connection (taking turns)
      --listen  the lever opens its own SDO connection to the TCU, used only
                when a button is clicked (listening carries on regardless)
      demo / replay: no lever, there is no TCU to talk to."""
    if args.no_lever or "gear_lever" not in profile.layout:
        return None, ""
    if not getattr(source, "live", False):
        return None, "Demo / replay - the lever only works on a live TCU"
    from .gearlever import CanLink, GearLever, LeverConfig
    cfg = LeverConfig.from_dict(profile.layout["gear_lever"])
    node = args.node if args.node is not None else profile.node_id
    if args.sdo:
        link = CanLink(node, cfg, source=source, timeout=max(args.timeout, 0.3))
    else:
        link = CanLink(node, cfg, context=args.context, interface=args.interface,
                       channel=args.channel, bitrate=args.bitrate, db_file=args.database,
                       use_device_db=not args.no_device_db, timeout=max(args.timeout, 0.5))
    return GearLever(link, cfg), ""


def main(argv: Optional[List[str]] = None) -> int:
    args = build_parser().parse_args(argv)
    profile = load_profile(args.profile)
    source = make_source(args, profile)
    lever, lever_off = make_lever(args, profile, source)

    from PySide6.QtCore import QTimer
    from PySide6.QtWidgets import QApplication
    from .main_window import MainWindow

    app = QApplication.instance() or QApplication(sys.argv[:1])
    app.setApplicationName("oi-dash")
    win = MainWindow(profile, source, record_path=args.record, log_dir=args.log_dir,
                     record_hz=args.record_rate, export_shifts=args.export_shifts,
                     start_view=args.view, lever=lever, lever_off_reason=lever_off,
                     show_lever=not args.no_lever)
    w, h = (int(x) for x in args.size.lower().split("x"))
    win.resize(w, h)
    win.window_box.setCurrentIndex(win.window_box.findData(args.window))
    win.show()
    if args.screenshot:
        def grab():
            if args.select_shift and win.shifts_view is not None:
                win.shifts_view.select_type(args.select_shift)
                app.processEvents()
            win.grab().save(str(args.screenshot))
            win.close()
            app.quit()
        QTimer.singleShot(int(args.after * 1000), grab)
    return app.exec()

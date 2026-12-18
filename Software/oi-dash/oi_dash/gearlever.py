"""The virtual gear lever: picking P, R, N or a gear on the TCU over CAN.

On the bench the 8HP TCU takes its gear from the parameter ManualGear
(with ShiftMode = Manual and CmdSource = Param):

    1 = P    2 = R    3 = N    4 = 1st  5 = 2nd ... 11 = 8th
    (0 = "Selector", hand control back to the real selector; the lever
     never sends 0)

This module is the ONLY part of oi-dash that writes anything to a device,
and it is kept deliberately narrow:

  * It only ever writes ONE parameter: ManualGear. The name is fixed in
    this file; there is no way to ask it to write anything else.
  * It writes using openinverter_can_tool's own ParamWriter (exactly what
    "oic write ManualGear 3" does): one CANopen SDO download to the TCU's
    node (22 by default, so requests on 0x616 and replies on 0x596). The
    value is checked against the min/max in the device's own database
    first.
  * It never sends save, so a power cycle always brings the TCU back to
    the saved gear (N on the bench).
  * It sends no other raw CAN frames.
  * After every write it reads ManualGear back to prove the TCU took it.

There is no Qt in here, so the same code is used by the dashboard's lever
panel (widgets/lever.py) and by the "oi-gear" command at the bottom.
"""
from __future__ import annotations

import argparse
import struct
import sys
import threading
from dataclasses import dataclass, field
from pathlib import Path
from typing import Callable, Dict, List, Optional

# The one and only parameter this module writes.
MANUAL_GEAR = "ManualGear"

# ManualGear numbers (from MANGEARS in the TCU's param_prj.h).
P, R, N = 1, 2, 3
FIRST, EIGHTH = 4, 11
GEAR_TEXT: Dict[int, str] = {0: "Selector", 1: "P", 2: "R", 3: "N", 4: "1st", 5: "2nd",
                             6: "3rd", 7: "4th", 8: "5th", 9: "6th", 10: "7th", 11: "8th"}

# P and R need a deliberate second click (or --confirm on the command line).
NEEDS_CONFIRM = (P, R)

# Values the lever can send: P, R, N and 1st..8th. Never 0.
ALLOWED = tuple(range(P, EIGHTH + 1))


def code_for(text: str) -> int:
    """Turn what a person types or clicks into a ManualGear number.
    "P", "R", "N", "1".."8", "1st".."8th" (any case)."""
    t = str(text).strip().upper()
    if t in ("P", "R", "N"):
        return {"P": P, "R": R, "N": N}[t]
    digits = "".join(ch for ch in t if ch.isdigit())
    if digits and t in (digits, digits + "ST", digits + "ND", digits + "RD", digits + "TH"):
        g = int(digits)
        if 1 <= g <= 8:
            return FIRST + g - 1
    raise ValueError(f"'{text}' is not a gear. Use P, R, N or 1 to 8.")


def stepped(current: Optional[int], direction: int) -> Optional[int]:
    """The gear one step up (+1) or down (-1) from the current selection.

    Up/down only work between 1st and 8th: from 8th "up" stays at 8th and
    from 1st "down" stays at 1st. From P, R, N (or unknown) there is no
    step, so the answer is None and nothing is sent: pick a gear first."""
    if current is None or not FIRST <= current <= EIGHTH:
        return None
    return max(FIRST, min(EIGHTH, current + (1 if direction > 0 else -1)))


def expected_tcu_gear(code: int) -> Optional[int]:
    """Which value of the TCU's own 'gear' reading (0=N, 1..8, 9=R) we
    expect once the TCU has done what ManualGear asked."""
    if code in (P, N):
        return 0
    if code == R:
        return 9
    if FIRST <= code <= EIGHTH:
        return code - FIRST + 1
    return None


@dataclass
class LeverConfig:
    """The gear_lever section of a profile (see profiles/tcu_8hp.yaml)."""
    # Fallback id for ManualGear when no device database is available
    # (the device database, when we have it, always wins).
    param_id: int = 171
    param_min: float = 0
    param_max: float = 11
    # Signals shown next to the lever (names from the profile's signals).
    gear: Optional[str] = "gear"
    selector: Optional[str] = "selector"
    result: Optional[str] = None
    time: Optional[str] = None
    # Read-only checks shown as a warning, e.g. ShiftMode must be Manual.
    # name -> {id, want, text}
    checks: Dict[str, Dict] = field(default_factory=dict)

    @classmethod
    def from_dict(cls, d: Optional[Dict]) -> "LeverConfig":
        d = d or {}
        p = d.get("param") or {}
        if p.get("name", MANUAL_GEAR) != MANUAL_GEAR:
            raise ValueError("gear_lever can only write ManualGear")
        return cls(param_id=int(p.get("id", 171)), param_min=float(p.get("min", 0)),
                   param_max=float(p.get("max", 11)), gear=d.get("gear", "gear"),
                   selector=d.get("selector", "selector"), result=d.get("result"),
                   time=d.get("time"), checks=dict(d.get("checks") or {}))


@dataclass
class LeverResult:
    """What happened when the lever was used."""
    ok: bool                         # True = written AND read back correctly
    wanted: Optional[int] = None     # ManualGear we tried to send
    readback: Optional[int] = None   # ManualGear the TCU reports afterwards
    message: str = ""                # plain-English summary for the screen
    warnings: List[str] = field(default_factory=list)   # e.g. ShiftMode not Manual


def _decode(data: bytes) -> float:
    (raw,) = struct.unpack("<i", bytes(data[:4]).ljust(4, b"\0"))
    return raw / 32.0


def _oi_index(param_id: int):
    return 0x2100 | (param_id >> 8), param_id & 0xFF


def minimal_database(cfg: LeverConfig, checks: bool = True):
    """A tiny parameter database holding only ManualGear (and the read-only
    check values), for when the device database can't be had. The ids come
    from the profile, which copies them from the TCU's param_prj.h."""
    import canopen
    from openinverter_can_tool.fpfloat import fixed_from_float
    from openinverter_can_tool.paramdb import OIVariable
    od = canopen.ObjectDictionary()
    var = OIVariable(MANUAL_GEAR, cfg.param_id)
    var.isparam = True
    var.min = fixed_from_float(cfg.param_min)
    var.max = fixed_from_float(cfg.param_max)
    od.add_object(var)
    if checks:
        for name, spec in cfg.checks.items():
            if spec.get("id") is not None:
                od.add_object(OIVariable(name, int(spec["id"])))
    return od


class CanLink:
    """How the lever reaches the CAN bus.

    shared:  borrow the SDO poller's own connection (oi-dash --sdo). The
             poller and the lever take turns using a lock, so their SDO
             requests never overlap.
    own:     open a connection just for the lever (oi-dash --listen, and
             the oi-gear command). On socketcan this sits happily next to
             the listening connection; nothing is sent until you click.
    """

    def __init__(self, node_id: int, cfg: LeverConfig, *, source=None,
                 context: Optional[str] = None, interface: Optional[str] = None,
                 channel: Optional[str] = None, bitrate: Optional[int] = None,
                 db_file: Optional[Path] = None, use_device_db: bool = True,
                 timeout: float = 0.5):
        self.node_id = node_id
        self.cfg = cfg
        self.source = source           # an SdoPollSource for the shared mode
        self.context, self.interface, self.channel, self.bitrate = context, interface, channel, bitrate
        self.db_file = db_file
        self.use_device_db = use_device_db
        self.timeout = timeout
        self.lock = getattr(source, "sdo_lock", None) or threading.Lock()
        self._network = None
        self._own_network = False
        self.node = None
        self.db = None

    @property
    def shared(self) -> bool:
        return self.source is not None

    def describe(self) -> str:
        how = "shares the SDO poller's connection" if self.shared else "own SDO connection"
        return f"SDO write to node {self.node_id} (0x{0x600 + self.node_id:03X}/0x{0x580 + self.node_id:03X}), {how}"

    def _open_network(self):
        import canopen
        network = canopen.Network()
        kwargs = {}
        for key in ("context", "interface", "channel", "bitrate"):
            if getattr(self, key):
                kwargs[key] = getattr(self, key)
        # Only let through the TCU's SDO replies (0x580 + node, 0x596 for
        # node 22). Without this filter the connection's receive thread
        # looked at every frame on the bus (about 1,200 a second with the
        # fast maps) just to throw them away, which cost the dashboard
        # around a fifth of a CPU core on the barn PC. On socketcan the
        # filter is done by the Linux kernel, so other frames never even
        # reach Python. Sending (the SDO requests) is not affected.
        kwargs["can_filters"] = self.can_filters()
        network.connect(**kwargs)
        return network

    def can_filters(self):
        """python-can receive filter: the TCU's SDO reply id only."""
        return [{"can_id": 0x580 + self.node_id, "can_mask": 0x7FF, "extended": False}]

    def _load_db(self, network):
        """The device's parameter database, same as 'oic' gets it."""
        if self.db_file:
            from openinverter_can_tool.paramdb import import_database
            return import_database(Path(self.db_file))
        if not self.use_device_db:
            return None
        import appdirs
        from openinverter_can_tool import constants as oi
        from openinverter_can_tool.paramdb import import_cached_database
        cache = Path(appdirs.user_cache_dir(oi.APPNAME, oi.APPAUTHOR))
        return import_cached_database(network, self.node_id, cache, max(self.timeout, 0.3))

    def connect(self):
        """Get (or reuse) an OpenInverterNode for the TCU. Called with the
        lock held, from a background thread."""
        if self.node is not None and self.shared and getattr(self.source, "network", None) is not self._network:
            self.close()     # the poller has reconnected (or stopped): start again
        if self.node is not None:
            return self.node
        from openinverter_can_tool.oi_node import OpenInverterNode
        if self.shared:
            network = getattr(self.source, "network", None)
            if network is None:
                raise RuntimeError("the SDO poller is not connected yet")
            db = getattr(self.source, "db", None)
        else:
            network = self._open_network()
            self._own_network = True
            try:
                db = self._load_db(network)
            except Exception as err:
                network.disconnect()
                raise RuntimeError(f"could not read the TCU's parameter database ({err})") from err
        if db is None or MANUAL_GEAR not in db.names:
            # No device database (or an odd one): use the profile's ids.
            db = minimal_database(self.cfg)
        self._network, self.db = network, db
        node = OpenInverterNode(network, self.node_id, db)
        node.sdo.RESPONSE_TIMEOUT = self.timeout
        node.sdo.MAX_RETRIES = 1     # one try; a lost reply shows as an error
        self.node = node
        return node

    def close(self) -> None:
        if self.node is not None and self._network is not None:
            try:
                self._network.unsubscribe(0x580 + self.node_id, self.node.sdo.on_response)
            except Exception:
                pass
        if self._own_network and self._network is not None:
            try:
                self._network.disconnect()
            except Exception:
                pass
        self.node, self._network, self._own_network = None, None, False


class GearLever:
    """Select / step / read ManualGear. Safe to call from a background
    thread; every call takes the lock for its whole duration."""

    LOCK_WAIT_S = 3.0

    def __init__(self, link, cfg: Optional[LeverConfig] = None):
        # link: a CanLink, or (in tests) anything with .lock, .connect()
        # returning a node with .sdo, a .db, and .close().
        self.link = link
        self.cfg = cfg or getattr(link, "cfg", None) or LeverConfig()

    def describe(self) -> str:
        return self.link.describe() if hasattr(self.link, "describe") else "SDO write"

    def close(self) -> None:
        self.link.close()

    # ---- the three things the lever can do ------------------------------
    def read(self) -> LeverResult:
        """Read ManualGear (and the checks) without writing anything."""
        return self._locked(lambda node: self._read_back(node, None))

    def select(self, code: int) -> LeverResult:
        """Write ManualGear = code, then read it back."""
        if code not in ALLOWED:
            return LeverResult(False, code, message=f"refused: {code} is not P, R, N or 1st-8th")
        return self._locked(lambda node: self._write(node, code))

    def step(self, direction: int) -> LeverResult:
        """One gear up (+1) or down (-1) from what the TCU says ManualGear
        is right now (read fresh, not from memory)."""
        def job(node):
            now = self._read_gear(node)
            new = stepped(now, direction)
            if new is None:
                return LeverResult(False, None, now,
                                   f"up/down only work in 1st-8th (selection is "
                                   f"{GEAR_TEXT.get(now, now)}); pick a gear first")
            if new == now:
                end = "8th" if direction > 0 else "1st"
                return LeverResult(True, now, now, f"already in {end}; nothing sent")
            return self._write(node, new)
        return self._locked(job)

    # ---- the details -----------------------------------------------------
    def _locked(self, job: Callable) -> LeverResult:
        if not self.link.lock.acquire(timeout=self.LOCK_WAIT_S):
            return LeverResult(False, message="CAN busy (the poller is waiting for the TCU); not sent")
        try:
            node = self.link.connect()
            return job(node)
        except Exception as err:     # timeout, abort, no adapter ...
            return LeverResult(False, message=f"failed: {err}")
        finally:
            self.link.lock.release()

    def _param_id(self, name: str) -> Optional[int]:
        db = getattr(self.link, "db", None)
        if db is not None and name in db.names:
            return db.names[name].id
        if name == MANUAL_GEAR:
            return self.cfg.param_id
        spec = self.cfg.checks.get(name) or {}
        return spec.get("id")

    def _read_value(self, node, name: str) -> Optional[float]:
        pid = self._param_id(name)
        if pid is None:
            return None
        return _decode(node.sdo.upload(*_oi_index(int(pid))))

    def _read_gear(self, node) -> int:
        return int(round(self._read_value(node, MANUAL_GEAR)))

    def _checks(self, node) -> List[str]:
        """Read-only sanity checks, e.g. ShiftMode must be Manual or the
        TCU ignores ManualGear. A failed read is just skipped."""
        out = []
        for name, spec in self.cfg.checks.items():
            try:
                v = self._read_value(node, name)
            except Exception:
                continue
            if v is not None and "want" in spec and int(round(v)) != int(spec["want"]):
                out.append(f"{name} is {int(round(v))}, needs {spec['want']} "
                           f"({spec.get('text', '')}) for ManualGear to work".replace(" ()", ""))
        return out

    def _write(self, node, code: int) -> LeverResult:
        from openinverter_can_tool.param_utils import ParamWriter
        problems: List[str] = []
        # The standard openinverter_can_tool write: checks min/max from the
        # database, then one SDO download. It reports problems through the
        # log function instead of raising, so we collect them.
        ParamWriter(node, self.link.db, problems.append).write(MANUAL_GEAR, float(code))
        if problems:
            return LeverResult(False, code, message="not sent: " + "; ".join(problems))
        return self._read_back(node, code)

    def _read_back(self, node, wanted: Optional[int]) -> LeverResult:
        got = self._read_gear(node)
        warnings = self._checks(node)
        if wanted is None:
            return LeverResult(True, None, got, f"ManualGear is {GEAR_TEXT.get(got, got)}", warnings)
        if got == wanted:
            return LeverResult(True, wanted, got, f"ManualGear = {GEAR_TEXT[wanted]} (read back OK)",
                               warnings)
        return LeverResult(False, wanted, got,
                           f"NOT TAKEN: asked {GEAR_TEXT.get(wanted, wanted)}, TCU reads back "
                           f"{GEAR_TEXT.get(got, got)}", warnings)


# ---- the oi-gear command ---------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(
        prog="oi-gear",
        description="Virtual gear lever: set the TCU's ManualGear over CAN (SDO), then read it "
                    "back. Never saves. With no gear given it only reads.")
    p.add_argument("gear", nargs="?",
                   help="P, R, N, 1-8, up or down (leave out to just read the selection)")
    p.add_argument("--confirm", action="store_true", help="needed for P and R")
    p.add_argument("-p", "--profile", default="tcu_8hp", help="profile with a gear_lever section")
    can = p.add_argument_group("CAN options (same meaning as the 'oic' tool)")
    can.add_argument("-c", "--context", help="python-can configuration context from ~/.canrc")
    can.add_argument("--interface", help="python-can interface, e.g. socketcan")
    can.add_argument("--channel", help="python-can channel, e.g. can0")
    can.add_argument("--bitrate", type=int, help="bit rate (only needed for slcan etc.)")
    can.add_argument("-n", "--node", type=int, help="SDO node id (default from profile: TCU 22)")
    can.add_argument("-t", "--timeout", type=float, default=0.5, help="SDO reply timeout in seconds")
    can.add_argument("-d", "--database", type=Path, help="parameter database JSON file")
    can.add_argument("--no-device-db", action="store_true",
                     help="don't download the device database; use the ids in the profile")
    return p


def main(argv: Optional[List[str]] = None, lever: Optional[GearLever] = None) -> int:
    args = build_parser().parse_args(argv)
    if lever is None:
        from .profile import load_profile
        profile = load_profile(args.profile)
        if "gear_lever" not in profile.layout:
            print(f"profile '{profile.name}' has no gear_lever section", file=sys.stderr)
            return 2
        cfg = LeverConfig.from_dict(profile.layout["gear_lever"])
        link = CanLink(args.node if args.node is not None else profile.node_id, cfg,
                       context=args.context, interface=args.interface, channel=args.channel,
                       bitrate=args.bitrate, db_file=args.database,
                       use_device_db=not args.no_device_db, timeout=args.timeout)
        lever = GearLever(link, cfg)
    try:
        g = (args.gear or "").strip().lower()
        if not g:
            res = lever.read()
        elif g in ("up", "down", "+", "-"):
            res = lever.step(+1 if g in ("up", "+") else -1)
        else:
            try:
                code = code_for(g)
            except ValueError as err:
                print(err, file=sys.stderr)
                return 2
            if code in NEEDS_CONFIRM and not args.confirm:
                print(f"{GEAR_TEXT[code]} needs --confirm (nothing sent)", file=sys.stderr)
                return 2
            res = lever.select(code)
    finally:
        lever.close()
    print(res.message)
    for w in res.warnings:
        print("warning:", w)
    return 0 if res.ok else 1


if __name__ == "__main__":
    raise SystemExit(main())

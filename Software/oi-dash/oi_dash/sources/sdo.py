"""Reading values one by one over CANopen SDO (the "slow but always works" way).

This uses Dave Fiddes' openinverter_can_tool library, exactly the way its
"oic" command does: it opens a canopen.Network with a python-can
configuration ("context" from ~/.canrc), fetches the device's parameter
database (cached on disk after the first time), then asks the device for
each value in turn.

READ-ONLY: this module only ever *uploads* (reads) from the device. It never
writes a parameter, never sends save/start/stop/reset and never touches the
CAN map. The ReadOnlySdo wrapper below makes that hard to break by accident.

The virtual gear lever (gearlever.py) may borrow this poller's CAN
connection to write ManualGear. To stop the two talking over each other,
every read here holds "sdo_lock", and the lever takes the same lock.
"""
from __future__ import annotations

import struct
import threading
import time
from pathlib import Path
from typing import Dict, List, Optional

from ..profile import Profile
from .base import DataSource

# openinverter stores every value as a 32-bit number with 5 fractional bits
# (so raw 32 means 1.0). Same as openinverter_can_tool.fpfloat.
_FIXED_POINT_DIVISOR = 32.0


def oi_index(param_id: int):
    """openinverter parameter id -> CANopen (index, subindex).
    Same rule as openinverter_can_tool.paramdb.OIVariable."""
    return 0x2100 | (param_id >> 8), param_id & 0xFF


def decode_value(data: bytes) -> float:
    """4 bytes from an SDO upload -> the real number."""
    (raw,) = struct.unpack("<i", bytes(data[:4]).ljust(4, b"\0"))
    return raw / _FIXED_POINT_DIVISOR


class ReadOnlySdo:
    """Gives the poller an SDO client that can only read."""

    def __init__(self, sdo_client):
        self._client = sdo_client

    def upload(self, index: int, subindex: int) -> bytes:
        return self._client.upload(index, subindex)

    def __getattr__(self, name):
        raise AttributeError(f"'{name}' is not allowed: oi-dash is read-only")


class SdoPollSource(DataSource):
    live = True

    def __init__(self, profile: Profile, context: Optional[str] = None,
                 node_id: Optional[int] = None, timeout: float = 0.1,
                 db_file: Optional[Path] = None, use_device_db: bool = True,
                 interface: Optional[str] = None, channel: Optional[str] = None,
                 bitrate: Optional[int] = None, min_round_s: float = 0.0):
        super().__init__()
        self.profile = profile
        self.context = context
        self.node_id = node_id if node_id is not None else profile.node_id
        self.timeout = timeout
        self.db_file = db_file
        self.use_device_db = use_device_db
        self.interface, self.channel, self.bitrate = interface, channel, bitrate
        self.min_round_s = min_round_s
        self.missing: List[str] = []
        self._last: Dict[str, float] = {}   # latest value read, to spot a running shift
        # Shared with the gear lever (see the note at the top of this file).
        self.sdo_lock = threading.Lock()
        self.network = None   # the open CAN connection, once run() has made it
        self.db = None        # the device's parameter database, if we got it
        where = context or channel or "default ~/.canrc"
        self.description = f"SDO poll, node {self.node_id} ({where})"

    # Split out so the tests can swap in a fake network.
    def _open_network(self):
        import canopen
        network = canopen.Network()
        kwargs = {}
        if self.context:
            kwargs["context"] = self.context
        if self.interface:
            kwargs["interface"] = self.interface
        if self.channel:
            kwargs["channel"] = self.channel
        if self.bitrate:
            kwargs["bitrate"] = self.bitrate
        network.connect(**kwargs)
        return network

    def _load_db(self, network):
        """Get the device's parameter database the same way 'oic' does."""
        from openinverter_can_tool import constants as oi
        from openinverter_can_tool.paramdb import import_cached_database, import_database
        if self.db_file:
            return import_database(Path(self.db_file))
        import appdirs  # installed with openinverter_can_tool
        cache = Path(appdirs.user_cache_dir(oi.APPNAME, oi.APPAUTHOR))
        return import_cached_database(network, self.node_id, cache, max(self.timeout, 0.3))

    def _make_client(self, network):
        """A plain SDO client for our node (same as OpenInverterNode uses)."""
        import canopen
        from canopen.sdo.client import SdoClient
        client = SdoClient(0x600 + self.node_id, 0x580 + self.node_id,
                           canopen.ObjectDictionary())
        client.network = network
        client.RESPONSE_TIMEOUT = self.timeout
        client.MAX_RETRIES = 0   # a missed reply just means we try next round
        network.subscribe(0x580 + self.node_id, client.on_response)
        return ReadOnlySdo(client)

    def build_schedule(self, shifting: bool = False) -> List[List[str]]:
        """One polling "round" reads every fast signal; every slow_every
        rounds the slow ones are added. Returns the list of rounds.

        Signals marked "shift" in the profile are slow while the gearbox is
        quiet, but join the fast list while a shift is running, so the
        Shifts view gets pressures and clutch states often enough."""
        fast = [n for n in self.profile.fast_names if n not in self.missing]
        slow = [n for n in self.profile.slow_names if n not in self.missing]
        shift = [n for n in self.profile.shift_names if n not in self.missing]
        if shifting:
            fast += shift
        else:
            slow += shift
        rounds = []
        every = max(1, self.profile.slow_every)
        for i in range(every):
            # spread slow signals over the rounds instead of all at once
            share = slow[i::every]
            rounds.append(fast + share)
        return rounds

    def _shift_running(self) -> bool:
        """Is the TCU in the middle of a shift? (Looks only at values we
        have already read.) Used to read the "shift" signals more often."""
        roles = (self.profile.layout.get("shifts") or {})
        last = self._last
        op, gear, target = last.get(roles.get("opmode")), last.get(roles.get("gear")), last.get(roles.get("target"))
        if op is not None and int(round(op)) == 5:
            return True
        return (gear is not None and target is not None and 1 <= gear <= 8
                and 1 <= target <= 8 and int(round(gear)) != int(round(target)))

    def run(self) -> None:
        self.status = "connecting"
        network = self._open_network()
        self.network = network
        try:
            if self.use_device_db or self.db_file:
                self.status = "reading parameter database"
                try:
                    with self.sdo_lock:
                        db = self._load_db(network)
                    self.db = db
                    self.missing = self.profile.merge_device_db(db)
                except Exception as err:   # fall back to ids from the profile
                    self.status = f"no device database ({err}); using profile ids"
                    self.errors += 1
            sdo = self._make_client(network)
            ids = {s.name: s.id for s in self.profile.signals.values() if s.id is not None}
            self.missing += [n for n in self.profile.signals if n not in ids and n not in self.missing]
            rounds = self.build_schedule()
            self.status = "polling"
            consecutive_fail = 0
            r = 0
            shifting = False
            while not self.stopping():
                t_round = time.monotonic()
                now_shifting = self._shift_running()
                if now_shifting != shifting:      # switch between quiet and shift schedules
                    shifting = now_shifting
                    rounds = self.build_schedule(shifting)
                for name in rounds[r % len(rounds)]:
                    if self.stopping():
                        break
                    try:
                        with self.sdo_lock:   # take turns with the gear lever
                            data = sdo.upload(*oi_index(ids[name]))
                        consecutive_fail = 0
                    except Exception as err:   # timeout or abort
                        self.errors += 1
                        consecutive_fail += 1
                        if "0x06020000" in str(err) or "not exist" in str(err).lower():
                            self.missing.append(name)   # device lacks it
                            rounds = self.build_schedule(shifting)
                            break
                        if consecutive_fail > 20:
                            self.status = "no reply from device - retrying"
                            time.sleep(0.5)
                        continue
                    value = decode_value(data)
                    self._last[name] = value
                    self.emit(time.time(), {name: value})
                    if self.status != "polling":
                        self.status = "polling"
                r += 1
                spare = self.min_round_s - (time.monotonic() - t_round)
                if spare > 0:
                    time.sleep(spare)
        finally:
            self.network = None
            try:
                network.disconnect()
            except Exception:
                pass

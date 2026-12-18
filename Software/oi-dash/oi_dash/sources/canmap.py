"""Listening to CAN frames the device broadcasts by itself (the fast way).

openinverter devices can be told (with "oic can map add tx ...") to send
chosen values in their own CAN frames, e.g. every 10 ms. This source just
listens - it never sends anything - and decodes those frames using either:

  * the JSON map file written by "oic can map export map.json", or
  * a DBC file written by "oic can map export --format dbc map.dbc"
    (or any other DBC you have).

The JSON map is decoded with the exact openinverter rule:
    sent number = value * gain + offset   so   value = (number - offset) / gain
(Note: the DBC export in openinverter_can_tool uses offset = -offset, which
is only exact when gain is 1. Using the JSON map avoids that.)

Signed or unsigned? The map file doesn't say, so fields are read as signed
(a speed or torque can be negative), except the names listed as
"unsigned" - the dashboard passes the profile's enum signals (gear,
selector, opmode ...) and any marked "unsigned: true". Without that a
4-bit gear field holding R = 9 would read as -7. The same list is applied
to DBC files too, for DBCs that mark such fields as signed.
"""
from __future__ import annotations

import json
import time
from pathlib import Path
from typing import Dict, Iterable, List, Optional, Tuple

import cantools

from .base import DataSource


class OiMapDecoder:
    """Decode frames described by an openinverter JSON CAN map (tx part)."""

    def __init__(self, doc: dict, direction: str = "tx", unsigned: Iterable[str] = ()):
        unsigned = set(unsigned)
        if "version" not in doc or direction not in doc:
            raise ValueError("Not an openinverter CAN map JSON file")
        # can_id -> list of (name, cantools signal, gain, offset)
        self.frames: Dict[int, List[Tuple[str, object, float, float]]] = {}
        for msg in doc[direction]:
            entries = []
            seen: Dict[str, int] = {}
            for p in msg["params"]:
                name = p["param"]
                if name in seen:      # same value mapped twice: name_1, name_2...
                    seen[name] += 1
                    name = f"{name}_{seen[name]}"
                else:
                    seen[name] = 0
                length = int(p["length"])
                pos = int(p["position"])
                # signed unless the profile says this value is never negative
                signed = p["param"] not in unsigned
                if length > 0:
                    sig = cantools.database.can.signal.Signal(
                        name=name, start=pos, length=length,
                        byte_order="little_endian", is_signed=signed)
                else:
                    # same conversion openinverter_can_tool uses for its DBC
                    sig = cantools.database.can.signal.Signal(
                        name=name, start=pos + length + 8, length=-length,
                        byte_order="big_endian", is_signed=signed)
                entries.append((name, sig, float(p["gain"]), float(p["offset"])))
            msg_obj = cantools.database.can.message.Message(
                frame_id=int(msg["can_id"]), name=f"oi_{msg['can_id']:x}", length=8,
                signals=[e[1] for e in entries],
                is_extended_frame=bool(msg.get("is_extended_frame", False)))
            self.frames[int(msg["can_id"])] = [(n, msg_obj, g, o) for n, _s, g, o in entries]

    @classmethod
    def from_file(cls, path: Path, unsigned: Iterable[str] = ()) -> "OiMapDecoder":
        with open(path, encoding="utf-8") as fh:
            return cls(json.load(fh), unsigned=unsigned)

    @property
    def ids(self) -> List[int]:
        return sorted(self.frames)

    @property
    def names(self) -> List[str]:
        return [n for entries in self.frames.values() for n, *_ in entries]

    def decode(self, can_id: int, data: bytes) -> Dict[str, float]:
        entries = self.frames.get(can_id)
        if not entries:
            return {}
        msg = entries[0][1]
        raw = msg.decode(bytes(data).ljust(8, b"\0"), decode_choices=False, scaling=False)
        out = {}
        for (name, _m, gain, offset), sig in zip(entries, msg.signals):
            out[name] = (raw[sig.name] - offset) / gain if gain else float(raw[sig.name])
        return out


class DbcDecoder:
    """Decode frames using a DBC file (signal names = dashboard names)."""

    def __init__(self, path: Path, unsigned: Iterable[str] = ()):
        self.db = cantools.database.load_file(str(path))
        self.by_id = {m.frame_id: m for m in self.db.messages}
        # Fields the profile says are never negative: read them unsigned
        # even if the DBC marks them signed (the oic DBC export does).
        unsigned = set(unsigned)
        for m in self.db.messages:
            changed = False
            for s in m.signals:
                if s.name in unsigned and s.is_signed:
                    s.is_signed = False
                    changed = True
            if changed:
                m.refresh()    # rebuild cantools' decoder for the new setting

    @property
    def ids(self) -> List[int]:
        return sorted(self.by_id)

    @property
    def names(self) -> List[str]:
        return [s.name for m in self.db.messages for s in m.signals]

    def decode(self, can_id: int, data: bytes) -> Dict[str, float]:
        msg = self.by_id.get(can_id)
        if msg is None:
            return {}
        try:
            vals = msg.decode(bytes(data).ljust(msg.length, b"\0"), decode_choices=False)
        except Exception:
            return {}
        return {k: float(v) for k, v in vals.items()}


class CombinedDecoder:
    """Several maps listened to at once (for example the fast map plus the
    shift map). Each CAN id may only appear in one of them."""

    def __init__(self, decoders: List[object], labels: Optional[List[str]] = None):
        self.decoders = decoders
        self.by_id: Dict[int, object] = {}
        for i, dec in enumerate(decoders):
            for can_id in dec.ids:
                if can_id in self.by_id:
                    where = labels[i] if labels else f"map {i + 1}"
                    raise ValueError(f"CAN id 0x{can_id:x} is used by two maps ({where} repeats it)")
                self.by_id[can_id] = dec

    @property
    def ids(self) -> List[int]:
        return sorted(self.by_id)

    @property
    def names(self) -> List[str]:
        return [n for d in self.decoders for n in d.names]

    def decode(self, can_id: int, data: bytes) -> Dict[str, float]:
        dec = self.by_id.get(can_id)
        return dec.decode(can_id, data) if dec else {}


def load_decoder(path, unsigned: Iterable[str] = ()):
    """Load one map file, or several (a list): a combined decoder.
    unsigned: names of values to read as unsigned (see the top of this file)."""
    unsigned = list(unsigned)
    if isinstance(path, (list, tuple)):
        paths = [Path(p) for p in path]
        if len(paths) == 1:
            return load_decoder(paths[0], unsigned)
        return CombinedDecoder([load_decoder(p, unsigned) for p in paths], [p.name for p in paths])
    path = Path(path)
    if path.suffix.lower() == ".dbc":
        return DbcDecoder(path, unsigned)
    return OiMapDecoder.from_file(path, unsigned)


class CanListenSource(DataSource):
    """Passive listener. Opens the bus in receive-only fashion: we only call
    bus.recv(); it has no code that transmits."""

    live = True

    def __init__(self, map_file, context: Optional[str] = None,
                 interface: Optional[str] = None, channel: Optional[str] = None,
                 bitrate: Optional[int] = None, bus=None, unsigned: Iterable[str] = ()):
        super().__init__()
        self.decoder = load_decoder(map_file, unsigned)
        self.context, self.interface, self.channel, self.bitrate = context, interface, channel, bitrate
        self._bus = bus     # tests can hand in a ready-made (virtual) bus
        where = context or channel or "default ~/.canrc"
        files = map_file if isinstance(map_file, (list, tuple)) else [map_file]
        self.description = f"CAN listen, {' + '.join(Path(f).name for f in files)} ({where})"
        self.frames_seen = 0

    def _open_bus(self):
        import can
        kwargs = {}
        if self.context:
            kwargs["context"] = self.context
        if self.interface:
            kwargs["interface"] = self.interface
        if self.channel:
            kwargs["channel"] = self.channel
        if self.bitrate:
            kwargs["bitrate"] = self.bitrate
        # Only accept the frames we can decode (saves CPU on a busy bus).
        kwargs["can_filters"] = [{"can_id": i, "can_mask": 0x1FFFFFFF if i > 0x7FF else 0x7FF}
                                 for i in self.decoder.ids]
        return can.Bus(**kwargs)

    def run(self) -> None:
        bus = self._bus or self._open_bus()
        self.status = "listening"
        try:
            last_rx = time.monotonic()
            while not self.stopping():
                msg = bus.recv(timeout=0.2)
                if msg is None:
                    if time.monotonic() - last_rx > 2.0:
                        self.status = "listening - no mapped frames seen"
                    continue
                vals = self.decoder.decode(msg.arbitration_id, msg.data)
                if vals:
                    last_rx = time.monotonic()
                    self.frames_seen += 1
                    self.status = "listening"
                    t = msg.timestamp if msg.timestamp and msg.timestamp > 1e9 else time.time()
                    self.emit(t, vals)
        finally:
            if self._bus is None:
                bus.shutdown()

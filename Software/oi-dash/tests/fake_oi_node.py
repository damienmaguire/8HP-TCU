"""A tiny pretend openinverter device for tests.

It sits on a python-can *virtual* bus and answers CANopen SDO "upload"
(read) requests the way libopeninv does: index 0x2100 | (id >> 8),
subindex id & 0xFF, value as a 32-bit number with 5 fractional bits.
Any write request is answered with an abort and counted, so tests can
prove the dashboard never writes. For the gear lever tests, ids listed in
"writable" accept a 4-byte expedited write (stored and listed in
"written"); with ignore_writes=True they reply OK but keep the old value,
like a device that refuses quietly.
"""
from __future__ import annotations

import struct
import threading
import time
from typing import Dict, Iterable, List, Optional, Tuple

import can


class FakeOiNode:
    def __init__(self, channel: str, node_id: int, values: Dict[int, float],
                 reply_delay_s: float = 0.0, writable: Optional[Iterable[int]] = None,
                 ignore_writes: bool = False):
        self.channel = channel
        self.node_id = node_id
        self.values = values
        self.reply_delay_s = reply_delay_s
        self.writes_seen = 0
        self.reads_seen = 0
        self.writable = set(writable or ())
        self.ignore_writes = ignore_writes
        self.written: List[Tuple[int, float]] = []   # (param id, value) for accepted writes
        self._bus = can.Bus(interface="virtual", channel=channel)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._run, daemon=True)

    def start(self):
        self._thread.start()

    def stop(self):
        self._stop.set()
        self._thread.join(1.0)
        self._bus.shutdown()

    def _reply(self, data: bytes):
        self._bus.send(can.Message(arbitration_id=0x580 + self.node_id, data=data,
                                   is_extended_id=False))

    def _run(self):
        while not self._stop.is_set():
            msg = self._bus.recv(timeout=0.05)
            if msg is None or msg.arbitration_id != 0x600 + self.node_id:
                continue
            cmd = msg.data[0]
            index = msg.data[1] | (msg.data[2] << 8)
            sub = msg.data[3]
            if self.reply_delay_s:
                time.sleep(self.reply_delay_s)
            if (cmd & 0xE0) == 0x40:          # upload (read) request
                self.reads_seen += 1
                pid = ((index & ~0x2100) << 8) | sub
                if (index & 0xFF00) == 0x2100 and pid in self.values:
                    raw = int(self.values[pid] * 32)
                    self._reply(bytes([0x43, index & 0xFF, index >> 8, sub]) + struct.pack("<i", raw))
                else:
                    self._reply(bytes([0x80, index & 0xFF, index >> 8, sub]) + struct.pack("<I", 0x06020000))
            else:                              # anything else = a write: count it
                self.writes_seen += 1
                pid = ((index & ~0x2100) << 8) | sub
                expedited = (cmd & 0xE2) == 0x22
                if expedited and (index & 0xFF00) == 0x2100 and pid in self.writable:
                    (raw,) = struct.unpack("<i", bytes(msg.data[4:8]))
                    self.written.append((pid, raw / 32))
                    if not self.ignore_writes:
                        self.values[pid] = raw / 32
                    self._reply(bytes([0x60, index & 0xFF, index >> 8, sub, 0, 0, 0, 0]))
                else:                          # refuse
                    self._reply(bytes([0x80, index & 0xFF, index >> 8, sub]) + struct.pack("<I", 0x08000000))

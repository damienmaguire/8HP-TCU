import json
import struct
import time

import can
import pytest

from fake_oi_node import FakeOiNode
from oi_dash.profile import load_profile
from oi_dash.recorder import CsvRecorder, read_csv
from oi_dash.sources.canmap import CanListenSource, OiMapDecoder
from oi_dash.sources.demo import DemoSource
from oi_dash.sources.replay import ReplaySource
from oi_dash.sources.sdo import ReadOnlySdo, decode_value, oi_index
from oi_dash.store import ShiftDetector, SignalStore


# ---------- helpers that mirror libopeninv CanMap::Send ---------------------
def oi_encode(entries, values):
    """Pack values exactly like libopeninv's CanMap::Send (little and
    big-endian, 'all in first word' / 'all in second word' cases)."""
    data = [0, 0]
    for e in entries:
        val = values[e["param"]] * e["gain"] + e["offset"]
        n = abs(e["length"])
        ival = int(val) & ((1 << n) - 1)
        pos = e["position"]
        if e["length"] < 0:
            ival = int.from_bytes(ival.to_bytes(4, "little"), "big")
            if pos < 32:
                data[0] |= ival >> (31 - pos)
            else:
                data[1] |= ival >> (63 - pos)
        else:
            if pos > 31:
                data[1] |= (ival << (pos - 32)) & 0xFFFFFFFF
            elif pos + n <= 32:
                data[0] |= (ival << pos) & 0xFFFFFFFF
            else:
                data[0] |= (ival << pos) & 0xFFFFFFFF
                data[1] |= ival >> (32 - pos)
    return struct.pack("<II", data[0] & 0xFFFFFFFF, data[1] & 0xFFFFFFFF)


def test_fixed_point_and_index():
    assert oi_index(2195) == (0x2108, 0x93)
    assert decode_value(struct.pack("<i", 32 * 1234)) == 1234
    assert decode_value(struct.pack("<i", -16)) == -0.5


def test_readonly_wrapper_blocks_writes():
    class Dummy:
        def upload(self, i, s):
            return b"\0\0\0\0"

        def download(self, *a):
            raise AssertionError("must not be reachable")
    ro = ReadOnlySdo(Dummy())
    assert ro.upload(1, 2) == b"\0\0\0\0"
    with pytest.raises(AttributeError):
        ro.download(1, 2, b"")


def test_oi_map_decode_matches_libopeninv():
    entries = [
        {"param": "nIn", "position": 0, "length": 16, "gain": 1.0, "offset": 0},
        {"param": "flareRpm", "position": 16, "length": 12, "gain": 1.0, "offset": 0},
        {"param": "slip", "position": 28, "length": 8, "gain": 0.25, "offset": 3},
        {"param": "vbat", "position": 55, "length": -16, "gain": 1.0, "offset": 0},
        {"param": "gear", "position": 56, "length": 4, "gain": 1.0, "offset": 0},
    ]
    doc = {"version": 2, "tx": [{"can_id": 0x3E0, "params": entries}], "rx": []}
    dec = OiMapDecoder(doc)
    values = {"nIn": 2345, "flareRpm": -120, "slip": 200, "vbat": 13800, "gear": 5}
    out = dec.decode(0x3E0, oi_encode(entries, values))
    assert out["nIn"] == 2345
    assert out["flareRpm"] == -120          # signed
    assert out["slip"] == pytest.approx(200)
    assert out["vbat"] == 13800             # big-endian
    assert out["gear"] == 5


def test_shipped_tcu_map_decodes():
    doc = json.load(open("maps/tcu_8hp_fast.json"))
    dec = OiMapDecoder(doc)
    profile = load_profile("tcu_8hp")
    assert set(dec.names) <= set(profile.signals)
    msg = doc["tx"][0]
    vals = {"nIn": 812, "nOut": 260, "pSys": 6000, "gear": 3, "target": 4, "selector": 3, "opmode": 5}
    assert dec.decode(msg["can_id"], oi_encode(msg["params"], vals)) == pytest.approx(vals)


def test_listen_source_on_virtual_bus():
    doc = json.load(open("maps/tcu_8hp_fast.json"))
    msg = doc["tx"][0]
    channel = f"t{time.time_ns()}"
    rx_bus = can.Bus(interface="virtual", channel=channel)
    tx_bus = can.Bus(interface="virtual", channel=channel)
    src = CanListenSource("maps/tcu_8hp_fast.json", bus=rx_bus)
    got = []
    src.start(lambda t, v: got.append(v))
    vals = {"nIn": 800, "nOut": 170, "pSys": 6100, "gear": 2, "target": 2, "selector": 3, "opmode": 4}
    for _ in range(5):
        tx_bus.send(can.Message(arbitration_id=msg["can_id"], data=oi_encode(msg["params"], vals),
                                is_extended_id=False))
        time.sleep(0.02)
    tx_bus.send(can.Message(arbitration_id=0x123, data=b"\1\2", is_extended_id=False))  # ignored
    time.sleep(0.2)
    src.stop()
    rx_bus.shutdown()
    tx_bus.shutdown()
    assert len(got) == 5
    assert got[-1]["nIn"] == 800 and got[-1]["gear"] == 2


def test_sdo_poll_against_fake_device():
    from oi_dash.sources.sdo import SdoPollSource
    profile = load_profile("tcu_8hp")
    channel = f"s{time.time_ns()}"
    values = {s.id: 0.0 for s in profile.signals.values()}
    values[2012] = 812.0       # nIn
    values[2196] = 1.0         # shiftRes
    del values[2200]           # pretend this firmware has no mtHyd
    node = FakeOiNode(channel, 22, values)
    node.start()
    src = SdoPollSource(profile, use_device_db=False, interface="virtual", channel=channel,
                        timeout=0.2)
    got = {}
    src.start(lambda t, v: got.update(v))
    time.sleep(1.5)
    src.stop()
    node.stop()
    assert got.get("nIn") == 812.0
    assert got.get("shiftRes") == 1.0
    assert "mtHyd" in src.missing          # dropped after the device said "no such object"
    assert node.writes_seen == 0           # read-only
    assert node.reads_seen > 50


def test_csv_round_trip(tmp_path):
    path = tmp_path / "log.csv"
    rec = CsvRecorder(path, ["nIn", "gear"], {"nIn": "rpm"})
    rec.write(100.0, {"nIn": 800})
    rec.write(100.0, {"nIn": 801})            # same time: skipped
    rec.write(100.5, {"nIn": 900, "gear": 3})
    rec.close()
    names, rows = read_csv(path)
    assert names == ["nIn", "gear"]
    assert rows == [(100.0, {"nIn": 800.0}), (100.5, {"nIn": 900.0, "gear": 3.0})]


def test_replay_source(tmp_path):
    path = tmp_path / "log.csv"
    rec = CsvRecorder(path, ["nIn"])
    for i in range(5):
        rec.write(10 + i * 0.01, {"nIn": 800 + i})
    rec.close()
    src = ReplaySource(path, speed=1.0)
    got = []
    src.start(lambda t, v: got.append(v["nIn"]))
    time.sleep(0.5)
    src.stop()
    assert got == [800, 801, 802, 803, 804]
    assert src.status == "finished"


def test_demo_produces_shifts_and_markers():
    profile = load_profile("tcu_8hp")
    src = DemoSource(profile, period_s=0.002, speedup=10.0)
    store = SignalStore(profile.signals)
    sm = profile.layout["shift_markers"]
    det = ShiftDetector(sm["trigger"], sm["gear"], sm["label"], result=sm["result"],
                        settle_s=0.0, text_of=lambda n, v: profile.signals[n].text(v))
    def sink(t, v):
        store.add(t, v)
        det.feed(t, v)
        det.poll(t + 1)
    src.start(sink)
    time.sleep(2.5)
    src.stop()
    assert set(store.latest) <= set(profile.signals)
    assert det.markers, "demo should have shifted at least once"
    assert "ms" in det.markers[0].label


def test_shift_detector_settles():
    det = ShiftDetector(["shiftMs", "shiftRes"], "gear", "{from}>{to} {shiftMs}", settle_s=0.5)
    det.feed(0.0, {"gear": 1, "shiftMs": 0, "shiftRes": 0})
    assert det.poll(1.0) is None                  # first values: no shift
    det.feed(2.0, {"gear": 2})
    det.feed(2.1, {"shiftMs": 312})               # arrives a bit later (SDO)
    assert det.poll(2.2) is None                  # still settling
    m = det.poll(2.6)
    assert m is not None and m.label == "1>2 312" and m.t == 2.0


def test_no_write_calls_in_package():
    """Belt and braces: the dashboard package must not contain calls that
    change a device (SDO download, save/start/stop, CAN map changes)."""
    import pathlib
    banned = [".download(", ".save()", ".start(oi", "add_can_map", "clear_map", "remove_can_map",
              "load_defaults", ".reset()", "bus.send(", "network.send_message"]
    for f in pathlib.Path("oi_dash").rglob("*.py"):
        text = f.read_text()
        for b in banned:
            assert b not in text, f"{b} found in {f}"
        # The gear lever (gearlever.py) is the only file allowed to write,
        # and it may only write ManualGear (tests/test_gearlever.py).
        if f.name != "gearlever.py":
            assert "ParamWriter" not in text and ".raw =" not in text, f"write found in {f}"


def test_shift_detector_two_quick_shifts():
    det = ShiftDetector(["shiftMs"], "gear", "{from}>{to}", settle_s=0.6)
    det.feed(0.0, {"gear": 1, "shiftMs": 0})
    det.feed(1.0, {"gear": 2, "shiftMs": 300})
    det.feed(1.3, {"gear": 3, "shiftMs": 280})     # inside the settle time
    labels = [m.label for m in (det.poll(1.31), det.poll(2.0)) if m]
    assert labels == ["1>2", "2>3"]


def test_shift_detector_waits_until_live_readouts_stop_changing():
    """The firmware updates shiftMs all through the shift, so with quiet_s the
    label must show the FINAL number, not the one at the first poll."""
    def run(quiet):
        det = ShiftDetector(["shiftMs"], "gear", "{from}>{to} {shiftMs}", settle_s=0.5, quiet_s=quiet)
        det.feed(0.0, {"gear": 2, "shiftMs": 0})
        marker = None
        for k in range(1, 40):
            t = k * 0.1
            if t <= 1.5:                          # the shift runs: the number grows
                det.feed(t, {"gear": 2 if t < 0.2 else 3, "shiftMs": int(t * 600)})
            marker = marker or det.poll(t)
        return marker
    assert run(0.0).label == "2>3 60" or run(0.0).label.startswith("2>3")
    assert run(0.0).label != run(0.25).label
    assert run(0.25).label == "2>3 900"

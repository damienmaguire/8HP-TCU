"""Signed or unsigned CAN map fields (oi_dash/sources/canmap.py).

The TCU packs gear into 4 bits; R = 9 = 0b1001, which a signed reader
turns into -7. Signals with an enum (with no negative numbers) or
"unsigned: true" in the profile must be read unsigned; real signed values
such as torques and speeds must stay signed.
"""
import json
import time

import can
import cantools
import pytest

from oi_dash.profile import load_profile, profile_from_dict
from oi_dash.sources.canmap import CanListenSource, DbcDecoder, OiMapDecoder, load_decoder
from test_sources import oi_encode

PROFILE = load_profile("tcu_8hp")
UNSIGNED = PROFILE.unsigned_names
FAST = json.load(open("maps/tcu_8hp_fast.json"))
SHIFT = json.load(open("maps/tcu_8hp_shift.json"))


def _frame(doc, can_id, values):
    msg = next(m for m in doc["tx"] if m["can_id"] == can_id)
    return oi_encode(msg["params"], {p["param"]: values.get(p["param"], 0) for p in msg["params"]})


def test_which_tcu_signals_are_unsigned():
    expected = {"gear", "target", "selector", "opmode", "shiftRes", "engphase",
                "inertia", "coast", "zkzu", "zkab", "tcufault"}
    assert expected <= set(UNSIGNED)
    for signed in ("mTq", "tqDelta", "nIn", "nOut", "flareRpm", "mtHyd", "slip", "atfTemp",
                   "tBoard", "tleTemp", "tqClass"):
        assert signed not in UNSIGNED, signed


def test_gear_9_reads_as_reverse():
    data = _frame(FAST, 0x3E0, {"nIn": 790, "nOut": -240, "gear": 9, "target": 9,
                                "selector": 1, "opmode": 4})
    out = OiMapDecoder(FAST, unsigned=UNSIGNED).decode(0x3E0, data)
    assert out["gear"] == 9 and out["target"] == 9
    assert PROFILE.signals["gear"].text(out["gear"]) == "R"
    assert out["nOut"] == -240                     # speeds stay signed
    # what it did before the fix: every field signed
    assert OiMapDecoder(FAST).decode(0x3E0, data)["gear"] == -7


def test_4bit_field_full_range():
    dec = OiMapDecoder(FAST, unsigned=UNSIGNED)
    for v in range(16):
        assert dec.decode(0x3E0, _frame(FAST, 0x3E0, {"gear": v}))["gear"] == v


def test_shift_map_flags_unsigned_torques_signed():
    dec = OiMapDecoder(SHIFT, unsigned=UNSIGNED)
    out = {}
    vals = {"inertia": 3, "zkzu": 40, "mTq": -120, "tqDelta": -25, "zkab": 63, "coast": 2,
            "imA": 850}
    for can_id in (0x3E6, 0x3E7):
        out.update(dec.decode(can_id, _frame(SHIFT, can_id, vals)))
    assert out["zkzu"] == 40 and out["zkab"] == 63          # above 31: would be negative signed
    assert out["inertia"] == 3 and out["coast"] == 2        # 2-bit: would be -1 / -2 signed
    assert out["mTq"] == -120 and out["tqDelta"] == -25     # negative torque stays negative
    assert out["imA"] == 850


def test_fault_and_shift_result_unsigned():
    dec = OiMapDecoder(FAST, unsigned=UNSIGNED)
    a = dec.decode(0x3E3, _frame(FAST, 0x3E3, {"shiftRes": 12, "engphase": 9, "flareRpm": -150}))
    assert a["shiftRes"] == 12 and a["engphase"] == 9 and a["flareRpm"] == -150
    b = dec.decode(0x3E4, _frame(FAST, 0x3E4, {"tcufault": 200, "atfTemp": -20}))
    assert b["tcufault"] == 200 and b["atfTemp"] == -20


def test_combined_maps_pass_the_list_on():
    dec = load_decoder(["maps/tcu_8hp_fast.json", "maps/tcu_8hp_shift.json"], UNSIGNED)
    assert dec.decode(0x3E0, _frame(FAST, 0x3E0, {"gear": 9}))["gear"] == 9
    assert dec.decode(0x3E7, _frame(SHIFT, 0x3E7, {"mTq": -50}))["mTq"] == -50


def test_profile_rules():
    doc = {"signals": {
        "a": {"id": 1, "enum": "0=Off, 1=On"},
        "dirn": {"id": 2, "enum": "-1=Reverse, 0=Neutral, 1=Drive"},
        "b": {"id": 3, "unsigned": True},
        "c": {"id": 4, "enum": "0=X, 1=Y", "unsigned": False},
        "d": {"id": 5},
    }}
    prof = profile_from_dict(doc)
    assert prof.unsigned_names == ["a", "b"]
    # the ZombieVerter's dir has -1 = Reverse, so it stays signed
    assert "dir" not in load_profile("zombieverter").unsigned_names


def test_dbc_path(tmp_path):
    """A DBC that marks everything signed (as the oic DBC export does)."""
    S = cantools.database.can.signal.Signal
    msg = cantools.database.can.message.Message(
        frame_id=0x3E0, name="tcu", length=8, signals=[
            S(name="gear", start=48, length=4, byte_order="little_endian", is_signed=True),
            S(name="mTq", start=0, length=12, byte_order="little_endian", is_signed=True),
        ])
    path = tmp_path / "t.dbc"
    path.write_text(cantools.database.can.Database(messages=[msg]).as_dbc_string())
    data = msg.encode({"gear": -7, "mTq": -120})     # the bit pattern of 9 in 4 bits
    assert DbcDecoder(path).decode(0x3E0, data)["gear"] == -7
    out = load_decoder(path, UNSIGNED).decode(0x3E0, data)
    assert out == {"gear": 9.0, "mTq": -120.0}


def test_listen_source_and_app_use_the_profile():
    from oi_dash.app import build_parser, make_source
    channel = f"u{time.time_ns()}"
    args = build_parser().parse_args(["--listen", "maps/tcu_8hp_fast.json",
                                      "--interface", "virtual", "--channel", channel])
    src = make_source(args, PROFILE)
    assert isinstance(src, CanListenSource)
    assert src.decoder.decode(0x3E0, _frame(FAST, 0x3E0, {"gear": 9}))["gear"] == 9
    # and end to end on a virtual bus
    rx = can.Bus(interface="virtual", channel=channel)
    tx = can.Bus(interface="virtual", channel=channel)
    live = CanListenSource("maps/tcu_8hp_fast.json", bus=rx, unsigned=UNSIGNED)
    got = []
    live.start(lambda t, v: got.append(v))
    for _ in range(3):
        tx.send(can.Message(arbitration_id=0x3E0, data=_frame(FAST, 0x3E0, {"gear": 9, "nOut": -200}),
                            is_extended_id=False))
        time.sleep(0.02)
    time.sleep(0.2)
    live.stop()
    rx.shutdown()
    tx.shutdown()
    assert got and got[-1]["gear"] == 9 and got[-1]["nOut"] == -200

import re
from pathlib import Path

import pytest

from oi_dash.profile import list_profiles, load_profile, profile_from_dict

# the review copy first, then the TCU repository checkout
TCU_PARAM_PRJ = next((Path(p) for p in (
    "/workspace/tcu-review-7ce9e5a/Software/firmware/include/param_prj.h",
    "/workspace/tcu8hp/8HP-TCU/Software/firmware/include/param_prj.h") if Path(p).exists()),
    Path("/workspace/tcu8hp/8HP-TCU/Software/firmware/include/param_prj.h"))


def test_builtin_profiles_load():
    assert {"tcu_8hp", "zombieverter"} <= set(list_profiles())
    for name in list_profiles():
        p = load_profile(name)
        assert p.signals and p.layout


def test_tcu_profile_basics():
    p = load_profile("tcu_8hp")
    assert p.node_id == 22
    assert p.signal("shiftRes").enum[1] == "Timeout"
    assert p.signal("vbat").text(13800) == "13.80"
    assert p.signal("gear").text(3) == "3rd"
    assert [p.signal(n).id for n in ("shiftMs", "shiftRes", "slipMs", "flareRpm", "tqLatMs", "mtHyd")] \
        == [2195, 2196, 2197, 2198, 2199, 2200]


@pytest.mark.skipif(not TCU_PARAM_PRJ.exists(), reason="TCU source not on this machine")
def test_tcu_profile_names_and_ids_match_firmware():
    """Every signal in the profile must exist in param_prj.h with the same id."""
    src = TCU_PARAM_PRJ.read_text()
    entries = dict((n, int(i)) for n, i in
                   re.findall(r"VALUE_ENTRY\((\w+),\s*[^,]+,\s*(\d+)\)", src))
    p = load_profile("tcu_8hp")
    for s in p.signals.values():
        assert s.name in entries, s.name
        assert entries[s.name] == s.id, s.name


def test_layout_typo_is_caught():
    with pytest.raises(ValueError):
        profile_from_dict({"signals": {"a": {}}, "layout": {"tiles": ["b"]}})


def test_merge_device_db():
    from openinverter_can_tool.paramdb import import_database_json
    db = import_database_json({
        "nIn": {"unit": "rpm", "isparam": False, "id": 2012},
        "gear": {"unit": "0=N, 1=First", "isparam": False, "id": 2003},
    })
    p = load_profile("tcu_8hp")
    missing = p.merge_device_db(db)
    assert p.signal("gear").enum[1] == "First"
    assert "shiftMs" in missing and "nIn" not in missing


def test_shifts_layout_roles_are_real_signals():
    p = load_profile("tcu_8hp")
    roles = p.layout["shifts"]
    assert {"n_in", "n_out", "gear", "target", "opmode", "zkzu", "tq_request"} <= set(roles)
    from oi_dash.shifts import ShiftSignals
    names = ShiftSignals.from_dict(roles).all_names()
    assert set(names) <= set(p.signals)
    with pytest.raises(ValueError):
        bad = {"signals": {"a": {"id": 1}}, "layout": {"shifts": {"n_in": "nope"}}}
        profile_from_dict(bad)


def test_shift_signals_poll_fast_only_while_shifting():
    p = load_profile("tcu_8hp")
    assert {"zkzu", "zkab", "pA", "imE", "mTq", "tqDelta"} <= set(p.shift_names)
    assert not set(p.shift_names) & set(p.slow_names)

"""Loading a device profile.

A profile is a small YAML file that says:
  * which values ("signals") the dashboard should read from the device,
    with their openinverter id number, unit and any text names for numbers
    (for example gear 3 = "3rd");
  * how the screen is laid out: which dials, bars, tiles and graphs to show.

Keeping this in a file means the same program works for the 8HP TCU, the
ZombieVerter or any other libopeninv device, just by picking a profile.
"""
from __future__ import annotations

import os
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Optional

import yaml

# Folder that ships with the program and holds the built-in profiles.
PROFILE_DIR = Path(__file__).parent / "profiles"


@dataclass
class Signal:
    """One value we read from the device (a spot value or a parameter)."""

    name: str                 # exact name used in the firmware (param_prj.h)
    id: Optional[int] = None  # openinverter parameter id (e.g. 2012 for nIn)
    unit: str = ""            # unit as the device reports it (e.g. "mV")
    label: str = ""           # friendly text shown on screen
    # Optional conversion for display only: shown = raw * scale.
    # Example: vbat arrives in millivolts, scale 0.001 shows volts.
    scale: float = 1.0
    display_unit: str = ""
    decimals: int = 0
    # Text names for numbers, e.g. {0: "N", 1: "1st"}.
    enum: Dict[int, str] = field(default_factory=dict)
    # "fast" signals are read every polling round, "slow" ones less often,
    # "shift" ones are slow normally but read every round while a shift runs.
    rate: str = "fast"
    # True for values that can never be negative (state numbers, flags).
    # Only matters when listening to CAN frames: a small field such as a
    # 4-bit gear is then read as 0..15 instead of -8..7 (so R = 9 is not -7).
    # Left out (None) = decide automatically, see is_unsigned.
    unsigned: Optional[bool] = None

    @property
    def is_unsigned(self) -> bool:
        """Read this signal's CAN field as unsigned?
        * "unsigned: true" or "unsigned: false" in the profile decides;
        * otherwise yes if it has text names (an enum such as
          "0=N, 1=1st ... 9=R") and none of them is a negative number.
          (The ZombieVerter's dir has -1=Reverse, so it stays signed.)"""
        if self.unsigned is not None:
            return self.unsigned
        return bool(self.enum) and min(self.enum) >= 0

    def shown(self, raw: Optional[float]) -> Optional[float]:
        """Convert a raw device number into the number shown on screen."""
        if raw is None:
            return None
        return raw * self.scale

    @property
    def shown_unit(self) -> str:
        return self.display_unit or self.unit

    def text(self, raw: Optional[float]) -> str:
        """Turn a raw device number into the text shown in a tile."""
        if raw is None:
            return "--"
        if self.enum:
            key = int(round(raw))
            return self.enum.get(key, str(key))
        value = self.shown(raw)
        return f"{value:.{self.decimals}f}"


@dataclass
class Profile:
    """Everything read from one profile file."""

    name: str
    node_id: int
    signals: Dict[str, Signal]
    layout: Dict[str, Any]
    demo: str = "generic"
    slow_every: int = 10   # read "slow" signals once every N rounds
    source_path: Optional[Path] = None

    def signal(self, name: str) -> Signal:
        return self.signals[name]

    @property
    def fast_names(self) -> List[str]:
        return [s.name for s in self.signals.values() if s.rate == "fast"]

    @property
    def slow_names(self) -> List[str]:
        return [s.name for s in self.signals.values() if s.rate not in ("fast", "shift")]

    @property
    def unsigned_names(self) -> List[str]:
        """Signals whose CAN map fields are read as unsigned (see Signal.is_unsigned)."""
        return [s.name for s in self.signals.values() if s.is_unsigned]

    @property
    def shift_names(self) -> List[str]:
        """Signals read every round while a shift is running (slow otherwise)."""
        return [s.name for s in self.signals.values() if s.rate == "shift"]

    def merge_device_db(self, db) -> List[str]:
        """Fill in ids, units and enum texts from the device's own database.

        The device database (downloaded and cached by openinverter_can_tool)
        is the truth for the firmware that is actually running, so it wins
        over what is typed in the profile. Returns the names of any profile
        signals the device does not have (for example an older firmware).
        """
        missing = []
        for sig in self.signals.values():
            try:
                var = db[sig.name]
            except KeyError:
                missing.append(sig.name)
                continue
            sig.id = var.id
            if getattr(var, "value_descriptions", None):
                sig.enum = {int(k): str(v) for k, v in var.value_descriptions.items()}
            if var.unit and "=" not in var.unit:
                sig.unit = var.unit
        return missing


def _parse_enum(raw: Any) -> Dict[int, str]:
    """Accept an enum either as a mapping or as an openinverter style
    string such as "0=Off, 1=On"."""
    if not raw:
        return {}
    if isinstance(raw, dict):
        return {int(k): str(v) for k, v in raw.items()}
    out = {}
    for item in str(raw).replace(",", " ").split():
        if "=" in item:
            key, text = item.split("=", 1)
            out[int(key)] = text
    return out


def find_profile(name_or_path: str) -> Path:
    """Find a profile by built-in name (e.g. "tcu_8hp") or by file path."""
    path = Path(os.path.expanduser(name_or_path))
    if path.is_file():
        return path
    for suffix in (".yaml", ".yml"):
        candidate = PROFILE_DIR / (name_or_path + suffix)
        if candidate.is_file():
            return candidate
    raise FileNotFoundError(
        f"No profile called '{name_or_path}'. Built-in profiles: "
        + ", ".join(list_profiles()))


def list_profiles() -> List[str]:
    return sorted(p.stem for p in PROFILE_DIR.glob("*.yaml"))


def load_profile(name_or_path: str) -> Profile:
    path = find_profile(name_or_path)
    with open(path, encoding="utf-8") as fh:
        doc = yaml.safe_load(fh)
    return profile_from_dict(doc, path)


def profile_from_dict(doc: Dict[str, Any], path: Optional[Path] = None) -> Profile:
    signals: Dict[str, Signal] = {}
    for name, spec in (doc.get("signals") or {}).items():
        spec = spec or {}
        signals[name] = Signal(
            name=name,
            id=spec.get("id"),
            unit=spec.get("unit", ""),
            label=spec.get("label", name),
            scale=float(spec.get("scale", 1.0)),
            display_unit=spec.get("display_unit", ""),
            decimals=int(spec.get("decimals", 0)),
            enum=_parse_enum(spec.get("enum")),
            rate=spec.get("rate", "fast"),
            unsigned=None if spec.get("unsigned") is None else bool(spec["unsigned"]),
        )
    layout = doc.get("layout") or {}
    _check_layout(layout, signals)
    return Profile(
        name=doc.get("name", path.stem if path else "device"),
        node_id=int(doc.get("node_id", 1)),
        signals=signals,
        layout=layout,
        demo=doc.get("demo", "generic"),
        slow_every=int(doc.get("slow_every", 10)),
        source_path=path,
    )


def _check_layout(layout: Dict[str, Any], signals: Dict[str, Signal]) -> None:
    """Catch typing mistakes early: every name used in the layout must be
    listed under signals."""
    used: List[str] = []
    for g in layout.get("gauges", []):
        used.append(g["signal"])
        if g.get("marker"):
            used.append(g["marker"])
    for b in layout.get("bars", {}).get("items", []):
        used.append(b["signal"])
        if b.get("measured"):
            used.append(b["measured"])
    used += layout.get("tiles", [])
    for row in layout.get("graphs", []):
        used += row.get("signals", [])
    gd = layout.get("gear_display") or {}
    used += [v for k, v in gd.items() if k in ("gear", "target", "selector") and v]
    sm = layout.get("shift_markers") or {}
    used += sm.get("trigger", [])
    gl = layout.get("gear_lever") or {}
    used += [v for k, v in gl.items() if k in ("gear", "selector", "result", "time") and v]
    # the Shifts view: every signal it names must exist too
    for key, val in (layout.get("shifts") or {}).items():
        if isinstance(val, str):
            used.append(val)
        elif isinstance(val, dict):
            used += [v for v in val.values() if isinstance(v, str)]
    unknown = sorted({u for u in used if u not in signals})
    if unknown:
        raise ValueError("Layout uses signals not listed under 'signals': "
                         + ", ".join(unknown))

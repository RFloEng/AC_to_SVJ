"""Writer for ``data/drivetrain.ini``.

Emits the canonical Kunos sections: ``HEADER``, ``TRACTION``,
``GEARBOX``, ``GEARS``, ``DIFFERENTIAL``, optional ``AUTOCLUTCH``,
``AUTOBLIP``, ``DOWNSHIFT_PROFILER``, ``DAMAGE``.

Sourcing order:

1. ``x_assettocorsa._ac_native["drivetrain"]`` (pass-through).
2. Canonical SVJ ``doc.powertrain``: ``layout`` (drive type),
   ``gearbox`` (ratios, change times, inertia), ``differentials[0]``
   (LSD power/coast/preload). ``x_assettocorsa.driver_aids`` carries
   autoclutch / autoblip / downshift_profiler when present.
"""

from __future__ import annotations

from pathlib import Path
from typing import Any

from svj_loader import SvjDoc

from . import (
    format_section,
    get_ac_native_ini,
    join_sections,
    render_sections_from_native,
    write_text,
)

FILENAME = "drivetrain.ini"

# SVJ powertrain.layout / vehicle_info.drive_type -> AC TRACTION.TYPE.
_LAYOUT_MAP = {
    "FF": "FWD", "FWD": "FWD",
    "FR": "RWD", "RWD": "RWD", "MR": "RWD", "RR": "RWD",
    "AWD": "AWD", "4WD": "AWD", "F4": "AWD", "M4": "AWD",
}


def write(doc: SvjDoc, out_dir: Path) -> Path:
    """Write ``out_dir / 'drivetrain.ini'``. Returns the file path."""
    return write_text(Path(out_dir) / FILENAME, _render(doc, out_dir=Path(out_dir)))


def _render(doc: SvjDoc, *, out_dir: Path | None = None) -> str:
    native = get_ac_native_ini(doc, "drivetrain")
    if native is not None:
        return render_sections_from_native(native)
    return _render_from_svj(doc, out_dir=out_dir)


def _render_from_svj(doc: SvjDoc, *, out_dir: Path | None = None) -> str:
    sections: list[str] = [format_section("HEADER", {"VERSION": 3})]
    pt = doc.powertrain
    ext = (doc.assetto.raw.get("drivetrain") if doc.assetto else None) or {}
    tc = pt.raw.get("transfer_case")
    tc = tc if isinstance(tc, dict) else {}
    diffs = [d for d in (pt.differentials or []) if isinstance(d, dict)]

    layout_raw = (pt.layout or doc.vehicle_info.drive_type or "RWD").upper()
    ac_layout = _LAYOUT_MAP.get(layout_raw, "RWD")
    coupling = tc.get("coupling") or tc.get("x_coupling")
    if ac_layout == "AWD" and tc.get("type") == "on_demand" and coupling:
        ac_layout = "AWD2"
    traction: dict[str, Any] = {"TYPE": ac_layout}
    if ac_layout == "RWD":
        traction["REAR_BIAS"] = 1.0
    elif ac_layout.startswith("AWD"):
        traction["REAR_BIAS"] = pt.raw.get("rear_bias")     # only when the file says it
    sections.append(format_section("TRACTION", traction))

    # [GEARBOX]: SVJ times are seconds, AC's milliseconds
    gbx = pt.gearbox or {}
    extra = ext.get("gearbox_extra") or {}
    up = _first(gbx.get("shift_up_time"), gbx.get("change_up_s"), gbx.get("shift_time"))
    down = _first(gbx.get("shift_down_time"), gbx.get("change_down_s"), gbx.get("shift_time"))
    sections.append(format_section("GEARBOX", {
        "CHANGE_UP_TIME": _to_ms(up),
        "CHANGE_DN_TIME": _to_ms(down),
        "AUTO_CUTOFF_TIME": _to_ms(_first(gbx.get("auto_cutoff_time"), gbx.get("auto_cutoff_s"))),
        "SUPPORTS_SHIFTER": _first(gbx.get("h_pattern_supported"), gbx.get("supports_shifter")),
        "VALID_SHIFT_RPM_WINDOW": _first(extra.get("valid_shift_window"), gbx.get("valid_shift_window")),
        "CONTROLS_WINDOW_GAIN": _first(extra.get("controls_gain"), gbx.get("controls_gain")),
        "INERTIA": gbx.get("inertia"),
    }))

    # [GEARS]
    ratios = gbx.get("ratios") or []
    gears_block: dict[str, Any] = {"COUNT": len(ratios)}
    reverse = _first(*(gbx.get("reverse_ratios") or []), gbx.get("reverse_ratio"))
    if reverse:
        gears_block["GEAR_R"] = -abs(float(reverse))           # AC writes it negative
    for i, r in enumerate(ratios, start=1):
        gears_block[f"GEAR_{i}"] = r
    gears_block["FINAL"] = gbx.get("final_drive", 3.5)
    sections.append(format_section("GEARS", gears_block))

    # [DIFFERENTIAL]
    by_place = {str(d.get("location", "")).lower(): d for d in diffs}
    main = by_place.get("rear") or (diffs[0] if diffs else {})
    diff = _diff_values(main)
    if ac_layout.startswith("AWD") and ext.get("differential"):
        diff.update({k: v for k, v in ext["differential"].items() if k in ("power", "coast", "preload")})
    block = {"TYPE": _diff_type(main), "POWER": diff["power"], "COAST": diff["coast"],
             "PRELOAD": diff["preload"]}
    for k, v in (ext.get("differential_extra") or {}).items():
        block.setdefault(k.upper(), v)
    sections.append(format_section("DIFFERENTIAL", block))

    # [AWD] / [AWD2], from the transfer case
    if ac_layout.startswith("AWD"):
        awd = _awd_section(ac_layout, tc, coupling, by_place, ext.get("awd") or {})
        if awd:
            sections.append(format_section(ac_layout, awd))
        else:
            _log_warning(out_dir, "all-wheel drive without a transfer case (torque split) and "
                                  "axle differentials: no [AWD] section written")

    clutch = pt.raw.get("clutch")
    if isinstance(clutch, dict) and clutch.get("max_torque"):
        sections.append(format_section("CLUTCH", {"MAX_TORQUE": clutch["max_torque"]}))

    # Optional driver-aid sections under x_assettocorsa.driver_aids.
    aids = (doc.assetto.driver_aids if doc.assetto else None) or {}
    if aids.get("autoclutch"):
        sections.append(format_section("AUTOCLUTCH", _aid_block(aids["autoclutch"])))
    if aids.get("autoblip"):
        sections.append(format_section("AUTOBLIP", _aid_block(aids["autoblip"])))
    sections.extend(_profile_sections(aids))
    for name in ("auto_shifter", "downshift_protection"):
        if ext.get(name):
            sections.append(format_section(name.upper(), _aid_block(ext[name])))

    # Damage (from x_assettocorsa.damage.drivetrain)
    damage = (
        (doc.assetto.damage.get("drivetrain") if doc.assetto else None) or {}
    )
    if damage:
        sections.append(
            format_section(
                "DAMAGE",
                {
                    "CLUTCH_TORQUE": damage.get("clutch_torque"),
                    "RPM_THRESHOLD": damage.get("rpm_threshold"),
                    "GEAR_DAMAGE_RATE": damage.get("gear_damage"),
                },
            )
        )

    return join_sections(sections)


def _first(*values: Any) -> Any:
    return next((v for v in values if v is not None), None)


def _diff_type(diff: dict[str, Any]) -> str:
    t = str(diff.get("type") or "lsd").lower()
    if t in ("spool", "locked"):
        return "SPOOL"
    return "OPEN" if t == "open" else "LSD"


def _diff_values(diff: dict[str, Any]) -> dict[str, Any]:
    """power / coast / preload of an SVJ differential (``lock_power`` / ``lock_coast``)."""
    kind = _diff_type(diff)
    lock = {"SPOOL": (1.0, 1.0), "OPEN": (0.0, 0.0)}.get(kind, (0.5, 0.3))
    return {
        "power": _first(diff.get("lock_power"), diff.get("power"), lock[0]),
        "coast": _first(diff.get("lock_coast"), diff.get("coast"), lock[1]),
        "preload": _first(diff.get("preload"), 0.0 if kind == "OPEN" else 50.0),
    }


def _awd_section(model: str, tc: dict, coupling: Any, by_place: dict, raw: dict) -> dict[str, Any]:
    front, rear = by_place.get("front"), by_place.get("rear")
    if not (front and rear):
        return {}
    block: dict[str, Any] = {}
    if model == "AWD":
        split = tc.get("torque_split")
        share = split[0] if split else raw.get("front_share")
        if share is None:
            return {}
        percent = round(float(share) * 100.0, 4)       # AC: percent; below 1 it reads a fraction
        block["FRONT_SHARE"] = percent if percent >= 1.0 or percent == 0 else float(share)
    for prefix, d in (("FRONT_DIFF", front), ("REAR_DIFF", rear)):
        v = _diff_values(d)
        block.update({f"{prefix}_{k.upper()}": v[k] for k in ("power", "coast", "preload")})
    if model == "AWD2":
        block["CENTRE_RAMP_TORQUE"] = coupling.get("ramp_torque")
        block["CENTRE_MAX_TORQUE"] = coupling.get("max_torque")
    elif tc.get("center_diff"):
        c = tc["center_diff"]
        block.update({f"CENTRE_DIFF_{k.upper()}": _first(c.get(f"lock_{k}"), c.get(k))
                      for k in ("power", "coast")})
        block["CENTRE_DIFF_PRELOAD"] = c.get("preload")
    return block


def _profile_sections(aids: dict[str, Any]) -> list[str]:
    """The shift-profile sections, each named as [AUTOCLUTCH] refers to it."""
    profiles = aids.get("shift_profiler") or aids.get("downshift_profiler")
    if not isinstance(profiles, dict) or not profiles:
        return []
    if not any(isinstance(v, dict) for v in profiles.values()):     # one flat profile
        return [format_section("DOWNSHIFT_PROFILER", _aid_block(profiles))]
    out: dict[str, str] = {}
    for p in profiles.values():
        if isinstance(p, dict) and p.get("name") and p.get("points"):
            name = str(p["name"]).upper()
            out[name] = format_section(name, _aid_block(p["points"]))
    return list(out.values())


def _log_warning(out_dir: Path | None, message: str) -> None:
    if out_dir is None:
        return
    try:
        with (Path(out_dir).parent / "conversion_log.txt").open("a", encoding="utf-8") as f:
            f.write(f"WARNING [drivetrain]: {message}\n")
    except OSError:
        pass


def _to_ms(seconds: Any) -> Any:
    """SVJ seconds to AC milliseconds; a value above 5 is already in ms (older files)."""
    if seconds is None:
        return None
    v = float(seconds)
    if v > 5.0:
        return v
    return int(round(v * 1000))


def _aid_block(d: dict[str, Any]) -> dict[str, Any]:
    """Pass the lower-case-keyed driver-aid block through with upper-cased keys."""
    return {k.upper(): v for k, v in d.items() if v is not None}


__all__ = ["FILENAME", "write"]

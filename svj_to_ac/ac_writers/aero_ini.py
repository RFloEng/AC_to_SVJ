"""Writer for ``data/aero.ini``.

Emits ``[BODY]`` (only when the file has whole-car figures), per-wing ``[WING_N]``
blocks with their ``.lut`` tables, and optional ``[DRS]``.

Sourcing order:

1. ``x_assettocorsa._ac_native["aero"]`` (pass-through).
2. ``x_assettocorsa.aero.wings`` (files converted from AC): each wing's own section
   and tables, under its own index; name and position follow the SVJ component.
3. SVJ ``aerodynamics.components[]``: one ``WING_N`` per component, with tables made
   from its maps or coefficients.

Coordinate notes: AC wing ``POSITION`` is AC-axis. If the SVJ source
provides ``position_ac`` we use it verbatim; otherwise ``position`` is
assumed to be in SVJ axes (X-forward, Y-right, Z-down) and is
transformed via :func:`coords.svj_to_ac_point`.
"""

from __future__ import annotations

import re
from pathlib import Path
from typing import Any, Mapping

import lut_writer
from coords import svj_to_ac_point
from svj_loader import SvjDoc

from . import (
    format_section,
    format_vec3,
    get_ac_native_ini,
    join_sections,
    render_sections_from_native,
    write_text,
)

FILENAME = "aero.ini"


def write(doc: SvjDoc, out_dir: Path) -> Path:
    luts: dict[str, list] = {}
    text = _render(doc, luts)
    out_dir = Path(out_dir)
    path = write_text(out_dir / FILENAME, text)
    for name, pairs in luts.items():
        lut_writer.write_lut(out_dir / name, pairs)
    return path


def _render(doc: SvjDoc, luts: dict[str, list]) -> str:
    native = get_ac_native_ini(doc, "aero")
    if native is not None:
        return render_sections_from_native(native)
    return _render_from_svj(doc, luts)


def _render_from_svj(doc: SvjDoc, luts: dict[str, list]) -> str:
    aero = doc.aerodynamics
    if aero is None:
        return join_sections([format_section("BODY", {"FRONTAL_AREA": 1.8, "CD": 0.3})])

    ref = aero.reference or {}
    glob = aero.global_coefficients or aero.coefficients or {}
    raw_ext = (doc.assetto.raw.get("aero") if doc.assetto else None) or {}
    from_ac = bool(doc.metadata) and doc.metadata.source_format == "AC"
    records = {r.get("component"): r for r in raw_ext.get("wings") or [] if isinstance(r, dict)}
    components = [c for c in aero.components or [] if isinstance(c, Mapping)]
    bodies = [c for c in components if _is_body(c)]

    sections: list[str] = []
    if bodies or not records:
        sections.append(format_section("BODY", {
            "FRONTAL_AREA": ref.get("frontal_area"),
            "CD": glob.get("Cd"),
            "FRONT": glob.get("Cl_front"),
            "REAR": glob.get("Cl_rear"),
            "WIND_MULT": raw_ext.get("wind_mult"),
            "DAMAGE_K": raw_ext.get("damage_k"),
        }))

    # AC's indices for the wings that came from AC, free ones for the others
    wings = _wing_components(components)
    taken = {records[c.get("name")]["index"] for c in wings if c.get("name") in records}
    free = (i for i in range(len(wings) + len(taken) + 1) if i not in taken)
    blocks: list[tuple[int, dict[str, Any]]] = []
    for comp in wings:
        record = records.get(comp.get("name"))
        if record is not None:
            blocks.append((int(record["index"]), _ac_wing_block(comp, record, luts)))
        else:
            idx = next(free)
            blocks.append((idx, _wing_block(idx, comp, ref, from_ac, luts)))
    for idx, block in sorted(blocks, key=lambda b: b[0]):
        sections.append(format_section(f"WING_{idx}", block))

    drs = raw_ext.get("drs")
    if drs:
        sections.append(format_section("DRS", {
            "ENABLED": drs.get("enabled"),
            "WING_INDEX": drs.get("wing_index"),
            "ACTIVE_SPEED_THRESHOLD": drs.get("zone_speed_threshold"),
        }))

    return join_sections(sections)


def _is_body(comp: Mapping[str, Any]) -> bool:
    """The whole-car figure AC_to_SVJ adds; an AC wing that is *named* BODY is a wing."""
    return str(comp.get("name", "")).lower() == "body" and comp.get("type") in (None, "fixed")


def _wing_components(components: list[Mapping[str, Any]]) -> list[Mapping[str, Any]]:
    """Filter out the body component; only proper wings go to WING_N."""
    return [c for c in components if not _is_body(c)]


def _lut_name(ref: Any) -> str | None:
    """A table reference from the file as a file inside ``data/``; None if it is not one."""
    parts = str(ref).strip().strip("\"'").replace("\\", "/").split("/")
    parts = [p for p in parts if p not in ("", ".")]
    if not parts or any(p == ".." or re.search(r'[<>:"|?*\x00-\x1f]', p) for p in parts):
        return None
    name = "/".join(parts)
    suffix = Path(name).suffix.lower()
    if suffix == ".lut":
        return name
    return name + ".lut" if not suffix else None


def _ac_wing_block(comp: Mapping[str, Any], record: Mapping[str, Any], luts: dict) -> dict[str, Any]:
    block = dict(record.get("section") or {})
    for key, ref in list(block.items()):
        pairs = (record.get("luts") or {}).get(str(ref).strip())
        name = _lut_name(ref) if pairs else None
        if name:
            luts[name] = pairs
            block[key] = name
    block["NAME"] = block.get("NAME", comp.get("name"))
    position = _wing_position_ac(comp)
    if position is not None:
        block["POSITION"] = format_vec3([round(v, 6) + 0.0 for v in position])
    return block


def _wing_block(idx: int, comp: Mapping[str, Any], ref: Mapping[str, Any],
                from_ac: bool, luts: dict) -> dict[str, Any]:
    coeffs = comp.get("coefficients") if isinstance(comp.get("coefficients"), Mapping) else {}
    maps = comp.get("maps") if isinstance(comp.get("maps"), Mapping) else {}
    own = comp.get("reference") if isinstance(comp.get("reference"), Mapping) else {}
    # without a size of its own, a component's coefficients are on the car's reference area
    chord, span = comp.get("chord"), comp.get("span")
    if not (chord and span):
        chord, span = 1.0, own.get("frontal_area") or comp.get("area") or ref.get("frontal_area") or 1.0
    angle = comp.get("angle")
    if angle is None:
        angle = (comp.get("adjustment_range") or {}).get("neutral_deg") or 0
    position = _wing_position_ac(comp)
    block = {
        "NAME": comp.get("name"),
        "POSITION": format_vec3(position) if position is not None else None,
        "CHORD": chord,
        "SPAN": span,
        "ANGLE": angle,
    }
    for axis, sign in (("CL", -1.0), ("CD", 1.0)):
        key = axis.title()
        points = [[p["x"], p["value"]] for p in (maps.get(f"{key}_vs_angle") or {}).get("values", [])
                  if isinstance(p, Mapping) and "x" in p and "value" in p]
        value = coeffs.get(key)
        if from_ac:            # older AC_to_SVJ files: the coefficient is AC's gain, the map its table
            gain, table = value, points
        else:                  # real coefficients: AC's lift is positive for downforce
            if not points and value is not None:
                points = [[-90.0, value], [90.0, value]]
            gain, table = (1.0 if points else None), [[x, sign * v + 0.0] for x, v in points]
        block[f"{axis}_GAIN"] = gain
        if table:
            name = f"wing_{idx}_aoa_{axis.lower()}.lut"
            luts[name] = table
            block[f"LUT_AOA_{axis}"] = name
    return block


def _wing_position_ac(comp: Mapping[str, Any]) -> list[float] | None:
    """Resolve a wing position in AC coordinates.

    ``position_ac`` is already AC-axis (used by SVJs converted from AC).
    ``position`` is SVJ-axis (used by SVJs from non-AC sources) and gets
    transformed via :func:`coords.svj_to_ac_point`.
    """
    if comp.get("position_ac") is not None:
        return list(comp["position_ac"])
    pos = comp.get("position")
    if pos is None or len(pos) != 3:
        return None
    return list(svj_to_ac_point(pos))


__all__ = ["FILENAME", "write"]

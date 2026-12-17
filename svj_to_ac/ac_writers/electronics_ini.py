"""Writer for ``data/electronics.ini``.

The test_car AC fixture has no ``electronics.ini`` -- on stock AC the
electronics live inside the per-controller ``ctrl_*.ini`` files. We
still emit a minimal ``electronics.ini`` when the SVJ carries a
``x_assettocorsa.driver_aids`` block describing TC/ESP/ABS presets,
mostly for Content Manager's UI.

Sourcing order:

1. ``x_assettocorsa._ac_native["electronics"]`` (pass-through).
2. Canonical SVJ ``doc.assetto.driver_aids``: ``abs``, ``tc``, ``esp``
   sub-blocks become ``[ABS]``, ``[TRACTION_CONTROL]``,
   ``[STABILITY_CONTROL]`` sections.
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

FILENAME = "electronics.ini"


def write(doc: SvjDoc, out_dir: Path) -> Path:
    """Write ``out_dir / 'electronics.ini'``. Returns the file path.  The level tables go beside it."""
    text, luts = _render_with_luts(doc)
    for name, pts in luts:
        write_text(Path(out_dir) / name, "".join(f"{i}|{v:g}\n" for i, v in pts))
    return write_text(Path(out_dir) / FILENAME, text)


def _render(doc: SvjDoc) -> str:
    return _render_with_luts(doc)[0]


def _render_with_luts(doc: SvjDoc) -> tuple[str, list]:
    native = get_ac_native_ini(doc, "electronics")
    if native is not None:
        return render_sections_from_native(native), []
    sections, luts = _aid_sections(doc)
    if sections:
        return join_sections([format_section("HEADER", {"VERSION": 1})] + sections), luts
    return _render_from_svj(doc), []


def _aid_sections(doc: SvjDoc) -> tuple[list[str], list]:
    """``[ABS]`` and ``[TRACTION_CONTROL]`` from the SVJ's ``brakes.abs`` and ``driver_controls.traction_control``
    (v0.118: ``levels[]`` become the ``CURVE`` file, written beside as ``abs_settings.lut`` / ``tc_settings.lut``),
    ``[EDL]`` and the keys SVJ has no field for from the carried ``x_assettocorsa.electronics_ini``."""
    raw = doc.raw or {}
    carried = ((doc.assetto.raw if doc.assetto and doc.assetto.raw else {}).get("electronics_ini")) or {}
    aids = (("ABS", (raw.get("brakes") or {}).get("abs"), "slip_target", "cycle_rate", "abs_settings.lut"),
            ("TRACTION_CONTROL", (raw.get("driver_controls") or {}).get("traction_control"), "slip_threshold",
             "update_rate", "tc_settings.lut"))
    out: list[str] = []
    luts: list = []
    for sec, aid, limit_key, rate_key, lut_name in aids:
        if not isinstance(aid, dict):
            continue
        kv = dict(carried.get(sec) or {})                 # the AC keys of the source, then what the SVJ says
        kv["PRESENT"] = 1 if aid.get("enabled", True) else 0
        kv.setdefault("ACTIVE", kv["PRESENT"])
        limit = aid.get(limit_key)
        limit = limit[0] if isinstance(limit, list) and limit else limit
        if limit is not None:
            kv["SLIP_RATIO_LIMIT"] = limit
        if aid.get(rate_key):
            kv["RATE_HZ"] = aid[rate_key]
        if aid.get("min_speed") is not None and sec == "TRACTION_CONTROL":
            kv["MIN_SPEED_KMH"] = round(float(aid["min_speed"]) * 3.6, 6)
        levels = aid.get("levels") or []
        pts = []
        for n, lv in enumerate(levels):
            w = lv.get("slip_target") if isinstance(lv, dict) else None
            if isinstance(w, list) and w:
                pts.append((n, w[0]))
        if len(pts) > 1:
            kv["CURVE"] = lut_name
            luts.append((lut_name, pts))
        elif "CURVE" not in carried.get(sec, {}):
            kv["CURVE"] = ""
        out.append(format_section(sec, kv))
    if out and isinstance(carried.get("EDL"), dict):
        out.append(format_section("EDL", dict(carried["EDL"])))
    return out, luts


def _render_from_svj(doc: SvjDoc) -> str:
    sections: list[str] = [format_section("HEADER", {"VERSION": 1})]
    aids = (doc.assetto.driver_aids if doc.assetto else None) or {}

    for svj_key, ac_section in (
        ("abs", "ABS"),
        ("tc", "TRACTION_CONTROL"),
        ("esp", "STABILITY_CONTROL"),
    ):
        block = aids.get(svj_key)
        if not block:
            continue
        sections.append(
            format_section(
                ac_section,
                {
                    "PRESENT": block.get("present", True),
                    "ACTIVE": block.get("active"),
                    "PRESETS": block.get("presets"),
                    "SLIP_THRESHOLD": block.get("slip_threshold"),
                    "DEFAULT_LEVEL": block.get("default_level"),
                },
            )
        )

    return join_sections(sections)


__all__ = ["FILENAME", "write"]

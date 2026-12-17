"""
AC → SVJ Converter  v0.99
Sub-module: AC-specific parsers for .ini, .lut, turbos, controllers, etc.

These helpers keep converter.py focused on SVJ assembly while isolating the
(often messy) AC file-format details here.
"""
from __future__ import annotations

import math
import re
from pathlib import Path
from typing import Optional


# ─── low-level parse helpers ──────────────────────────────────────────────────

def parse_ini(text: str) -> dict:
    """AC .ini → dict[SECTION][KEY]=str.  Keys upper-cased, `;` is comment."""
    obj: dict = {}
    section: Optional[str] = None
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line[0] in (";", "/", "#"):
            continue
        m = re.match(r"^\[([^\]]+)\]", line)
        if m:
            section = m.group(1).upper()
            obj.setdefault(section, {})
            continue
        if section and "=" in line:
            k, _, v = line.partition("=")
            # Strip trailing comments — `;` (Kunos convention) and `//` (some mods).
            obj[section][k.strip().upper()] = v.split(";")[0].split("//")[0].strip()
    return obj


def parse_lut(text: str) -> list[list[float]]:
    """
    AC .lut → list of [x, y] pairs.  Handles `|`, tabs, whitespace delimiters,
    comments with `;`, blank lines, and trailing commas.
    """
    pairs: list[list[float]] = []
    for raw in text.splitlines():
        line = raw.strip()
        if not line or line[0] in (";", "/", "#"):
            continue
        # strip trailing comment
        line = line.split(";")[0].strip()
        if not line:
            continue
        # unify delimiters
        line = line.replace("|", " ").replace("\t", " ").replace(",", " ")
        parts = [p for p in line.split(" ") if p]
        if len(parts) < 2:
            continue
        try:
            pairs.append([float(parts[0]), float(parts[1])])
        except ValueError:
            continue
    return pairs


_LEAD_NUM = re.compile(r"^\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)(?=\s|\(|$)")


_DOUBLE_DOT = re.compile(r"^\s*([-+]?\d+\.\d+)\.\d+\s*$")


def _num(v) -> Optional[float]:
    """
    float(v), tolerating a trailing annotation: AC authors write things like
    ``WHEELBASE=2.530      (2.52)``.  A bare float() rejects that and the caller
    falls back to its default (a wrong 2.6 m wheelbase).  Only a number followed
    by whitespace, a parenthesis or the end counts, so a vector such as ``1,2,3``
    is still rejected.  A typo with a second decimal point (``2.58.0``, ``0.59.0``)
    reads as its first two parts (2.58, 0.59).  None when v holds no usable number.
    """
    try:
        return float(v)
    except Exception:
        pass
    if isinstance(v, str):
        m = _LEAD_NUM.match(v)
        if m:
            return float(m.group(1))
        m = _DOUBLE_DOT.match(v)
        if m:
            return float(m.group(1))
    return None


def _f(v, default: float = 0.0) -> float:
    r = _num(v)
    return default if r is None else r


def _i(v, default: int = 0) -> int:
    r = _num(v)
    return default if r is None else int(r)


def _m(v) -> Optional[float]:
    return _num(v)


def _b(v) -> Optional[bool]:
    if v is None:
        return None
    s = str(v).strip().upper()
    if s in ("1", "TRUE", "YES", "ON"):
        return True
    if s in ("0", "FALSE", "NO", "OFF"):
        return False
    return None


def _camber_rad(sec) -> Optional[float]:
    """Static camber in rad: ``STATIC_CAMBER`` is in degrees (AC), ``CAMBER`` as written."""
    c = _m(sec.get("CAMBER"))
    if c is not None:
        return c
    d = _m(sec.get("STATIC_CAMBER"))
    return None if d is None else math.radians(d)


def _first_set(*vals):
    """The first value that is written at all (``0`` counts; ``None`` / empty do not)."""
    return next((v for v in vals if v is not None and str(v).strip() != ""), None)


def _first(*vals, default=None):
    for v in vals:
        r = _m(v)
        if r is not None:
            return r
    return default


# ─── engine.ini parsing (power.lut, coast, turbos, damage, throttle) ──────────

def parse_inline_lut(text: str) -> list[list[float]]:
    """CSP inline table ``(|x=y|x=y|)`` -> ``[[x, y], ...]``."""
    pairs: list[list[float]] = []
    for item in text.strip().strip("()").split("|"):
        a, sep, b = item.partition("=")
        if not sep:
            continue
        try:
            pairs.append([float(a), float(b)])
        except ValueError:
            continue
    return pairs


def _resolve_lut(data_dir: Path, ref: Optional[str]) -> Optional[list[list[float]]]:
    """Locate and read a .lut file (or an inline ``(|x=y|...)`` table) from an ini value."""
    if ref and ref.strip().startswith("(|"):
        return parse_inline_lut(ref) or None
    if not ref or not data_dir:
        return None
    ref = ref.strip().strip('"').strip("'").replace(chr(92), "/").lstrip("/")
    if not ref or ".." in ref.split("/"):
        return None                      # sub-folders are fine, leaving data/ is not
    candidate = data_dir / ref
    if not candidate.is_file():
        # AC sometimes stores extension-less references
        if (data_dir / (ref + ".lut")).is_file():
            candidate = data_dir / (ref + ".lut")
        else:
            return None
    try:
        return parse_lut(candidate.read_text(encoding="utf-8", errors="replace"))
    except OSError:
        return None


def parse_engine(ini: dict, data_dir: Optional[Path]) -> dict:
    """
    Parse engine.ini into a structured dict.
    Returns keys: version, idle_rpm, max_rpm, inertia, limiter_hz,
      altitude_sensitivity, torque_curve, coast_curve, coast_ref,
      turbos, bov, dynamic_turbo, throttle_response, damage,
      fuel_consumption_k, source_flags
    """
    hdr = ini.get("HEADER", {})
    eD = ini.get("ENGINE_DATA", {})
    d = ini.get("DAMAGE", {})
    tr = ini.get("THROTTLE_RESPONSE", {})
    bov = ini.get("BOV", ini.get("BLOWOFF", {}))
    dyn = ini.get("DYNAMIC_TURBO", {})
    coast_ref = ini.get("COAST_REF", ini.get("COAST_REFERENCE", {}))
    fuelcons = ini.get("FUEL_CONSUMPTION", ini.get("CONSUMPTION", {}))

    out: dict = {
        "version":          hdr.get("VERSION"),
        "idle_rpm":         (lambda v: v if v > 0 else 800.0)(_f(eD.get("MINIMUM"), 800.0)),  # a negative MINIMUM is a mod typo
        "max_rpm":          _f(eD.get("LIMITER"), 7000.0),
        "inertia":          _f(eD.get("INERTIA"), 0.09),
        "limiter_hz":       _m(eD.get("LIMITER_HZ")),
        "altitude_sensitivity": _m(eD.get("ALTITUDE_SENSITIVITY")),
        "throttle_response":_m(tr.get("CURVE") or eD.get("THROTTLE_RESPONSE")),
        "fuel_consumption_k": _m(fuelcons.get("K") or fuelcons.get("RATE")),
        "torque_curve":     None,
        "coast_curve":      None,
        "turbos":           [],
        "bov":              None,
        "dynamic_turbo":    None,
        "damage":           {},
        "source_flags":     {"power_lut": False, "coast_lut": False},
    }

    # Power & coast LUTs
    pc_ref = hdr.get("POWER_CURVE")
    cc_ref = hdr.get("COAST_CURVE")
    if data_dir:
        pc = _resolve_lut(data_dir, pc_ref) if pc_ref else None
        cc = _resolve_lut(data_dir, cc_ref) if cc_ref else None
        if pc:
            out["torque_curve"] = pc
            out["source_flags"]["power_lut"] = True
        if cc:
            out["coast_curve"] = cc
            out["source_flags"]["coast_lut"] = True

    # Inline coast reference (fallback)
    if out["coast_curve"] is None and coast_ref:
        rpm = _m(coast_ref.get("RPM"))
        nm = _m(coast_ref.get("TORQUE"))
        non_rpm = _m(coast_ref.get("NON_LINEARITY"))
        if rpm and nm:
            # model a simple exponent curve: T_coast(w) = -Nm * (w/Rpm)^(1+k)
            k = non_rpm or 0.0
            max_rpm = out["max_rpm"]
            pts = []
            for r in [0.0, out["idle_rpm"], 0.25 * max_rpm, 0.5 * max_rpm,
                      0.75 * max_rpm, max_rpm]:
                ratio = (r / rpm) if rpm else 0.0
                pts.append([round(r), round(-nm * (ratio ** (1 + k)), 2)])
            out["coast_curve"] = pts

    # Turbos
    for i in range(8):
        sec = ini.get(f"TURBO_{i}")
        if not sec:
            continue
        turbo = {
            "id":                f"turbo_{i}",
            "lag_up":            _m(sec.get("LAG_UP")),
            "lag_down":          _m(sec.get("LAG_DN") or sec.get("LAG_DOWN")),
            "max_boost":         _m(sec.get("MAX_BOOST")),
            "wastegate":         _m(sec.get("WASTEGATE")),
            "display_max_boost": _m(sec.get("DISPLAY_MAX_BOOST") or sec.get("MAX_BOOST")),
            "reference_rpm":     _m(sec.get("REFERENCE_RPM")),
            "gamma":             _m(sec.get("GAMMA")),
            "cockpit_adjustable": _b(sec.get("COCKPIT_ADJUSTABLE")),
        }
        # drop None
        turbo = {k: v for k, v in turbo.items() if v is not None}
        out["turbos"].append(turbo)

    # BOV
    if bov:
        out["bov"] = {
            "pressure_threshold": _m(bov.get("PRESSURE_THRESHOLD")),
            "closing_time":       _m(bov.get("CLOSING_TIME")),
        }
        out["bov"] = {k: v for k, v in out["bov"].items() if v is not None}
        if not out["bov"]:
            out["bov"] = None

    # Dynamic turbo (CSP)
    if dyn:
        out["dynamic_turbo"] = {k.lower(): _m(v) for k, v in dyn.items()
                                if _m(v) is not None}

    # Damage
    if d:
        out["damage"] = {
            "turbo_boost_threshold": _m(d.get("TURBO_BOOST_THRESHOLD")),
            "turbo_damage_k":        _m(d.get("TURBO_DAMAGE_K")),
            "rpm_threshold":         _m(d.get("RPM_THRESHOLD")),
            "rpm_damage_k":          _m(d.get("RPM_DAMAGE_K")),
        }
        out["damage"] = {k: v for k, v in out["damage"].items() if v is not None}

    return out


# ─── drivetrain.ini parsing (beyond ratios) ───────────────────────────────────

def _numdict(sec: Optional[dict]) -> dict:
    """{key.lower(): number-or-text} for a section; {} when absent."""
    out = {}
    for k, v in (sec or {}).items():
        n = _m(v)
        out[k.lower()] = n if n is not None else v
    return out


def _front_share(v) -> Optional[float]:
    """AC's FRONT_SHARE is a percentage in practice (47 = 47 %); a few cars write a
    fraction (0.4).  1 and above is percent - FRONT_SHARE=1 on the rear-biased GT-Rs and
    Lamborghinis means 1 %, not 100 % - and anything below 1 is a fraction."""
    x = _m(v)
    if x is None:
        return None
    return round(x / 100.0 if x >= 1.0 else x, 4)


def _axle_diff(sec: dict, prefix: str) -> dict:
    d = {"power": _m(sec.get(f"{prefix}_POWER")),
         "coast": _m(sec.get(f"{prefix}_COAST")),
         "preload": _m(sec.get(f"{prefix}_PRELOAD"))}
    return {k: v for k, v in d.items() if v is not None}


def _parse_awd(ini: dict, traction: str) -> Optional[dict]:
    """
    All-wheel-drive description.  AC uses ``[AWD]`` (a fixed split ``FRONT_SHARE``
    plus front / centre / rear diff lock settings) or, for ``TYPE=AWD2``,
    ``[AWD2]`` (front / rear diffs and a torque-limited centre coupling:
    ``CENTRE_RAMP_TORQUE`` / ``CENTRE_MAX_TORQUE``).  A few cars keep the ``[AWD]``
    keys inside ``[DIFFERENTIAL]``.  Returns
    ``{"model": "awd"|"awd2", "front_share"?, "front"?, "rear"?, "centre"?}`` or None.
    """
    t = traction.upper()
    if t not in ("AWD", "AWD2", "4WD"):       # a leftover [AWD] on a RWD/FWD car is not used
        return None
    sec, model = ini.get("AWD"), "awd"
    if t == "AWD2" and ini.get("AWD2"):
        sec, model = ini["AWD2"], "awd2"
    elif sec is None and t in ("AWD", "AWD2", "4WD"):
        dsec = ini.get("DIFFERENTIAL", {})
        if any(k.startswith(("FRONT_", "CENTRE_", "REAR_")) for k in dsec):
            sec = dsec
        elif ini.get("AWD2"):
            sec, model = ini["AWD2"], "awd2"
    if not sec:
        return None
    out: dict = {"model": model}
    fs = _front_share(sec.get("FRONT_SHARE"))
    if fs is not None:
        out["front_share"] = fs
    for loc, pre in (("front", "FRONT_DIFF"), ("rear", "REAR_DIFF")):
        d = _axle_diff(sec, pre)
        if d:
            out[loc] = d
    cen = _axle_diff(sec, "CENTRE_DIFF")
    for key, name in (("ramp_torque", "CENTRE_RAMP_TORQUE"), ("max_torque", "CENTRE_MAX_TORQUE")):
        v = _m(sec.get(name))
        if v is not None:
            cen[key] = v
    if cen:
        out["centre"] = cen
    return out if len(out) > 1 else None


def _shift_profiles(ini: dict, autoc: dict, legacy: dict) -> dict:
    """
    Autoclutch shift profiles.  The section holding a profile is named by the
    ``UPSHIFT_PROFILE`` / ``DOWNSHIFT_PROFILE`` value in ``[AUTOCLUTCH]`` (usually
    ``DOWNSHIFT_PROFILE``), not a fixed name.  ``NONE`` means no profile.
    """
    out: dict = {}
    for kind, key in (("upshift", "UPSHIFT_PROFILE"), ("downshift", "DOWNSHIFT_PROFILE")):
        name = str(autoc.get(key) or "").strip()
        if not name or name.upper() == "NONE":
            continue
        sec = ini.get(name.upper())
        pts = {k.lower(): _m(v) for k, v in (sec or {}).items() if _m(v) is not None}
        out[kind] = {"name": name, **({"points": pts} if pts else {})}
    if legacy and "downshift" not in out:       # older name some mods use
        pts = {k.lower(): _m(v) for k, v in legacy.items() if _m(v) is not None}
        if pts:
            out["downshift"] = {"name": "DOWNSHIFT_PROFILER", "points": pts}
    return out


def parse_drivetrain(ini: dict) -> dict:
    hdr = ini.get("HEADER", {})
    trac = ini.get("TRACTION", {})
    gbx = ini.get("GEARBOX", {})
    grs = ini.get("GEARS", {})
    diff = ini.get("DIFFERENTIAL", {})
    autoc = ini.get("AUTOCLUTCH", ini.get("AUTO_CLUTCH", {}))
    autob = ini.get("AUTOBLIP", {})
    dsp = ini.get("DOWNSHIFT_PROFILER", {})
    dmg = ini.get("DAMAGE", {})

    # Ratios
    count = _i(grs.get("COUNT"), 6)
    ratios: list[float] = []
    for i in range(1, count + 1):
        r = _m(grs.get(f"GEAR_{i}") or grs.get(f"RATIO_{i}"))
        if r:
            ratios.append(round(r, 4))

    out = {
        "version":     hdr.get("VERSION"),
        "layout_raw":  (trac.get("TYPE") or "RWD").upper().strip(),
        "rear_bias":   _m(trac.get("REAR_BIAS") or trac.get("REARBIASRATIO")),
        "gearbox": {
            "ratios":             ratios,
            "final_drive":        _f(grs.get("FINAL") or grs.get("FINAL_RATIO"), 3.5),
            "count":              count,
            "change_up_s":        _m(gbx.get("CHANGE_UP_TIME")),
            "change_down_s":      _m(gbx.get("CHANGE_DN_TIME") or gbx.get("CHANGE_DOWN_TIME")),
            "auto_cutoff_s":      _m(gbx.get("AUTO_CUTOFF_TIME")),
            "supports_shifter":   _b(gbx.get("SUPPORTS_SHIFTER")),
            "valid_shift_window": _m(gbx.get("VALID_SHIFT_RPM_WINDOW")),
            "controls_gain":      _m(gbx.get("CONTROLS_WINDOW_GAIN")),
            "inertia":            _m(gbx.get("INERTIA")),
        },
        "differential": {
            "type":    (diff.get("TYPE") or "LSD").upper(),
            "power":   _f(diff.get("POWER"), 0.5),
            "coast":   _f(diff.get("COAST"), 0.3),
            "preload": _f(diff.get("PRELOAD"), 50.0),
        },
        "autoclutch":     {k.lower(): _m(v) or _b(v) or v for k, v in autoc.items()} if autoc else None,
        "autoblip":       {k.lower(): _m(v) or _b(v) or v for k, v in autob.items()} if autob else None,
        "shift_profiler": _shift_profiles(ini, autoc, dsp) or None,
        "damage": {
            "clutch_torque": _m(dmg.get("CLUTCH_TORQUE")),
            "rpm_threshold": _m(dmg.get("RPM_THRESHOLD")),
            "gear_damage":   _m(dmg.get("GEAR_DAMAGE_RATE")),
        } if dmg else {},
    }
    # Reverse ratio (AC writes it negative), clutch, AWD description and the
    # smaller sections that used to be dropped.
    gr = _m(grs.get("GEAR_R") or grs.get("RATIO_R"))
    if gr:
        out["gearbox"]["reverse_ratio"] = round(abs(gr), 4)
    mt = _m(ini.get("CLUTCH", {}).get("MAX_TORQUE"))
    out["clutch"] = {"max_torque": mt} if mt else {}
    out["awd"] = _parse_awd(ini, out["layout_raw"])
    out["auto_shifter"] = _numdict(ini.get("AUTO_SHIFTER"))
    out["downshift_protection"] = _numdict(ini.get("DOWNSHIFT_PROTECTION"))
    out["differential_extra"] = {
        k.lower(): (_m(v) if _m(v) is not None else v)
        for k, v in diff.items()
        if k not in ("POWER", "COAST", "PRELOAD", "TYPE")
        and not k.startswith(("FRONT_", "CENTRE_", "REAR_"))}
    # Strip Nones from gearbox
    out["gearbox"] = {k: v for k, v in out["gearbox"].items() if v is not None}
    if out["damage"]:
        out["damage"] = {k: v for k, v in out["damage"].items() if v is not None}
    return out


# ─── suspensions.ini — geometry & bumpstops ───────────────────────────────────

HARDPOINT_KEYS = [
    # Double-wishbone / multi-link / MacPherson
    "WBCAR_TOP_FRONT", "WBCAR_TOP_REAR",
    "WBCAR_BOTTOM_FRONT", "WBCAR_BOTTOM_REAR",
    "WBCAR_STEER", "WBCAR_TIE",
    "WBTYRE_TOP", "WBTYRE_BOTTOM", "WBTYRE_STEER",
    "TIE_ROD_FRONT", "TIE_ROD_REAR",
    "TRACK_ROD", "STRUT_CAR", "STRUT_TYRE",
    "ROD_INBOARD", "ROD_OUTBOARD",
    # Solid-axle / live-axle trailing + lateral-location links
    "LINK_0_CAR", "LINK_0_AXLE",
    "LINK_1_CAR", "LINK_1_AXLE",
    "LINK_2_CAR", "LINK_2_AXLE",
    "LINK_3_CAR", "LINK_3_AXLE",
    "PANHARD_CAR", "PANHARD_AXLE",
    "WATTS_CAR",  "WATTS_AXLE",
    # TYPE=ML: five links, body end and wheel end (same frames as WBCAR_* / WBTYRE_*)
    *(f"JOINT{n}_{end}" for n in range(5) for end in ("CAR", "TYRE")),
    # Trailing-arm / semi-trailing-arm (rare in stock AC, present in mods)
    "TRAIL_CAR", "TRAIL_AXLE",
    "SEMI_TRAIL_CAR", "SEMI_TRAIL_AXLE",
]


def _parse_vec3(s: Optional[str]) -> Optional[list[float]]:
    """AC geometry values are comma or pipe separated triples, AC axes."""
    if not s:
        return None
    s = s.replace("|", ",").replace(";", ",")
    parts = [p.strip() for p in s.split(",") if p.strip()]
    try:
        if len(parts) >= 3:
            return [float(parts[0]), float(parts[1]), float(parts[2])]
    except ValueError:
        return None
    return None


def parse_suspension_axle(sec: dict) -> dict:
    """
    Extract geometry + bumpstops + damping characteristics for one axle.
    Returns dict with: hardpoints{AC axes}, bumpstops, rod_length, progressive,
    unsprung_mass, rates.
    """
    hp: dict[str, list[float]] = {}
    for k in HARDPOINT_KEYS:
        v = _parse_vec3(sec.get(k))
        if v is not None:
            hp[k] = v

    bumpstop = {
        "rate":  _m(sec.get("BUMPSTOP_RATE")),
        "up":    _m(sec.get("BUMPSTOP_UP")),
        "down":  _m(sec.get("BUMPSTOP_DN") or sec.get("BUMPSTOP_DOWN")),
    }
    bumpstop = {k: v for k, v in bumpstop.items() if v is not None}

    out = {
        "hardpoints_ac":  hp or None,  # AC axes, caller transforms
        "bumpstop":       bumpstop or None,
        "rod_length":     _m(sec.get("ROD_LENGTH")),
        "progressive":    _first(sec.get("PROGRESSIVE_SPRING_RATE"),
                                 sec.get("PROGRESSIVE_SPRING_FACTOR"), default=None),
        "unsprung_mass":  _first(sec.get("WHEEL_MASS"), sec.get("HUB_MASS"),
                                 sec.get("UNSPRUNG_MASS"), default=None),
        "spring_rate":    _m(sec.get("SPRING_RATE") or sec.get("SPRING")),
        "bump_rate":      _m(sec.get("BUMP") or sec.get("DAMP_BUMP")),
        "rebound_rate":   _m(sec.get("REBOUND") or sec.get("DAMP_REBOUND")),
        # the second slope of AC's damper: above the threshold speed (m/s) the force grows
        # with DAMP_FAST_* instead of DAMP_*
        "damp_fast_bump":        _m(sec.get("DAMP_FAST_BUMP")),
        "damp_fast_bump_thr":    _m(sec.get("DAMP_FAST_BUMPTHRESHOLD")),
        "damp_fast_rebound":     _m(sec.get("DAMP_FAST_REBOUND")),
        "damp_fast_rebound_thr": _m(sec.get("DAMP_FAST_REBOUNDTHRESHOLD")),
        "arb_rate":       _m(sec.get("ARB") or sec.get("ANTI_ROLL_K")),
        # AC's BASEY is *not* ride height — Kunos defines it as
        # "Distance of CG from the centre of the wheel; FrontWheelRadius+BASEY=front CoG".
        # We expose it as `basey` so the geometry transform can lift WBCAR_*
        # pickups into ground-relative SVJ coords. `ride_height` only falls back
        # to BASEY when no explicit RIDE_HEIGHT is present (and is then a poor
        # proxy — preserved for backward compat with v0.99-and-earlier consumers).
        "basey":          _m(sec.get("BASEY")),
        "ride_height":    _first(sec.get("RIDE_HEIGHT"), sec.get("BASEY"),
                                 default=None),
        # radians: STATIC_CAMBER is written in degrees by AC (-1.5 = 1.5 deg of negative camber)
        "camber":         _camber_rad(sec),
        "toe":            _first(sec.get("TOE"), sec.get("TOE_OUT"),
                                 sec.get("STATIC_TOE"), default=None),
        "caster":         _m(sec.get("CASTER")),
        "kpi":            _m(sec.get("KINGPIN")),
        "type":           sec.get("TYPE") or "0",
        "tyre_offset":    _m(sec.get("TYRE_STATIC_OFFSET")),
        # CSP extended physics: references to lookup tables (resolved by the caller)
        "bump_stop_lut":  (sec.get("BUMP_STOP_LUT") or "").strip() or None,
        "motion_ratio_lut": (sec.get("MOTION_RATIO") or "").strip() or None,
        "packer_range":   _m(sec.get("PACKER_RANGE")),
        "bump_stop_rate": _m(sec.get("BUMP_STOP_RATE")),
    }
    return out


# ─── CSP extended physics: damper and bump-stop tables ────────────────────────

_AXLE_SECTION = re.compile(r"^(FRONT|REAR)(?:_C(\d+))?$", re.IGNORECASE)
_TABLE_KEY = re.compile(r"^(BUMP|REBOUND)_(SLOW|FAST)_(\d+)$", re.IGNORECASE)


def parse_damper_tables(ini: dict, data_dir: Optional[Path]) -> dict:
    """
    ``dampers.ini`` (CSP, ``[_EXTENSION] DAMPER_LUTS=1``): the damper's force against
    speed as lookup tables instead of AC's scalar rates.

    Returns ``{"enabled": bool, "axles": {"FRONT": {"coilover": 0 | None,
    "tables": {"bump_slow": {index: [[speed, force], ...]}, "rebound_slow": ...,
    "bump_fast": ..., "rebound_fast": ...}}, "REAR": ...}}``.  Each axle keeps the
    section with the lowest coilover number (``[FRONT]`` / ``[FRONT_C0]`` ...).  An
    empty dict means no usable table.
    """
    if not ini:
        return {}
    enabled = _b((ini.get("HEADER") or {}).get("ENABLE"))
    axles: dict = {}
    for name, sec in ini.items():
        m = _AXLE_SECTION.match(name)
        if not m:
            continue
        axle = m.group(1).upper()
        coil = int(m.group(2)) if m.group(2) is not None else None
        tables: dict = {}
        for k, v in sec.items():
            km = _TABLE_KEY.match(k)
            if not km:
                continue
            lut = _resolve_lut(data_dir, v) if data_dir else None
            if lut and len(lut) >= 2:
                tables.setdefault(f"{km.group(1).lower()}_{km.group(2).lower()}",
                                  {})[int(km.group(3))] = lut
        if not tables:
            continue
        keep = axles.get(axle)
        if keep is None or (coil or 0) < (keep["coilover"] or 0):
            axles[axle] = {"coilover": coil, "tables": tables}
    if not axles or enabled is False:
        return {}
    return {"enabled": True, "axles": axles}


def parse_bumpstop_tables(ini: dict, data_dir: Optional[Path]) -> dict:
    """
    ``bumpstops.ini`` (CSP): bump-rubber force against deflection.

    Returns ``{"FRONT": {"coilover": 0 | None, "default": 0, "stack": 1,
    "luts": {index: [[deflection_m, force_N], ...]}}, "REAR": ...}`` (heave sections
    are left out).
    """
    if not ini or _b((ini.get("HEADER") or {}).get("ENABLE")) is False:
        return {}
    out: dict = {}
    for name, sec in ini.items():
        m = re.match(r"^(FRONT|REAR)(?:_C(\d+))?$", name, re.IGNORECASE)
        if not m:
            continue
        axle = m.group(1).upper()
        coil = int(m.group(2)) if m.group(2) is not None else None
        luts: dict = {}
        for sname, ssec in ini.items():
            sm = re.match(rf"^{re.escape(name)}_(\d+)$", sname, re.IGNORECASE)
            if sm and "LUT" in ssec:
                lut = _resolve_lut(data_dir, ssec["LUT"]) if data_dir else None
                if lut and len(lut) >= 2:
                    luts[int(sm.group(1))] = lut
        if not luts:
            continue
        keep = out.get(axle)
        if keep is None or (coil or 0) < (keep["coilover"] or 0):
            out[axle] = {"coilover": coil, "default": _i(sec.get("DEFAULT"), 0),
                         "stack": max(_i(sec.get("STACK"), 1), 1), "luts": luts}
    return out


# ─── suspensions.ini [AXLE]: the links of AC's solid axle ─────────────────────

def parse_solid_axle(ini: dict) -> dict:
    """``[AXLE]`` of a ``TYPE=AXLE`` car (AC has it at the rear): ``LINK_COUNT`` rigid rods
    ``J<n>_CAR`` -> ``J<n>_AXLE``, both ends measured from the middle of the axle (X from
    the centreline, Y from the wheel centre, Z forward).  Returns ``{"links": [...],
    "extra": {...}}``, or ``{}`` without a usable link."""
    sec = ini.get("AXLE") or {}
    links = []
    count = _m(sec.get("LINK_COUNT"))
    for n in range(int(count) if count and 0 < count <= 16 else 16):
        car, axle = _parse_vec3(sec.get(f"J{n}_CAR")), _parse_vec3(sec.get(f"J{n}_AXLE"))
        if car and axle:
            links.append({"n": n, "car": car, "axle": axle})
    if not links:
        return {}
    extra = {k.lower(): _m(sec.get(k)) for k in ("TORQUE_REACTION", "ATTACH_REL_POS", "LEAF_SPRING_LAT_K")}
    return {"links": links, "extra": {k: v for k, v in extra.items() if v is not None}}


# ─── brakes.ini additions ─────────────────────────────────────────────────────

def _handbrake(torque: Optional[float]) -> Optional[dict]:
    """SVJ ``brakes.handbrake`` (spec 12.7, v0.115): the torque of each braked wheel, and the axle.
    AC brakes the rear wheels; that its value is per wheel is an assumption, as for ``MAX_TORQUE``."""
    if not torque or torque <= 0:
        return None
    return {"torque": torque, "axle": "rear",
            "_note": "AC HANDBRAKE_TORQUE, taken as the torque of each rear wheel (not checked in the game)"}


PHYSICS_STEP = 1.0 / 333.0       # s: AC runs its physics at 333 Hz; the turbo LAG_UP / LAG_DN are per-step filter factors


def lag_to_time_constant(k: Optional[float]) -> Optional[float]:
    """First-order time constant (s) of a per-step filter factor ``k`` (0 < k < 1): ``-dt / ln k``.
    An assumption about how AC applies ``LAG_UP`` / ``LAG_DN`` (not checked in the game)."""
    import math
    return -PHYSICS_STEP / math.log(k) if k and 0.0 < k < 1.0 else None


def time_constant_to_lag(tau: Optional[float]) -> Optional[float]:
    import math
    return math.exp(-PHYSICS_STEP / tau) if tau and tau > 0 else None


def chargers_from_turbos(turbos: list, has_bov: bool, max_rpm: Optional[float] = None) -> Optional[dict]:
    """SVJ ``engine.aspiration`` (spec 10.3.2, ``boost`` of v0.116) from the ``[TURBO_n]`` sections: pressures in Pa
    (gauge), time constants from the AC lag factors."""
    chargers = []
    for t in turbos or []:
        boost: dict = {}
        if t.get("max_boost") is not None and t["max_boost"] >= 0:
            boost["max_pressure"] = t["max_boost"] * 1e5
        up, dn = lag_to_time_constant(t.get("lag_up")), lag_to_time_constant(t.get("lag_down"))
        if up:
            boost["spool_time_up"] = round(up, 4)
        if dn:
            boost["spool_time_down"] = round(dn, 4)
        if t.get("wastegate") is not None and t["wastegate"] >= 0 and t.get("max_boost"):
            boost["wastegate_pressure"] = min(t["wastegate"], t["max_boost"]) * 1e5   # AC lets it sit above MAX_BOOST, which caps the boost anyway
        if t.get("reference_rpm"):
            boost["active_rpm"] = [0.0, float(max_rpm or t["reference_rpm"])]
        c = {"id": t.get("id", "turbo"), "kind": "turbo", "blow_off": bool(has_bov)}
        if boost:
            c["boost"] = boost
        chargers.append(c)
    return {"type": "turbo", "chargers": chargers} if chargers else None


def parse_electronics(ini: dict, resolve_lut=None) -> dict:
    """``electronics.ini`` -> SVJ ``abs`` / ``tc`` aids (v0.118 ``levels[]``) and the raw sections (``raw``).

    AC states one slip-ratio limit per aid (``SLIP_RATIO_LIMIT``) and, optionally, a ``CURVE`` lookup table of
    ``level -> limit``.  SVJ asks for a slip window; a limit is a window of zero width ``[v, v]``.  With a CURVE the
    level whose limit is nearest to ``SLIP_RATIO_LIMIT`` is taken as the active one (AC does not say which it starts in).
    ``PRESENT`` is ``enabled``; ``ACTIVE`` (starts on or off) stays in ``raw``."""
    out: dict = {"raw": {k: dict(v) for k, v in ini.items()}}
    for sec, key in (("ABS", "abs"), ("TRACTION_CONTROL", "tc")):
        s = ini.get(sec)
        if not s:
            continue
        aid: dict = {"enabled": bool(_i(s.get("PRESENT"), 0))}
        limit = _num(s.get("SLIP_RATIO_LIMIT"))
        rate = _num(s.get("RATE_HZ"))
        min_kmh = _num(s.get("MIN_SPEED_KMH"))
        curve = resolve_lut(s.get("CURVE")) if (resolve_lut and s.get("CURVE")) else None
        levels = [{"name": f"level {int(i)}", "slip_target": [v, v]} for i, v in (curve or []) if v > 0]
        if levels:
            aid["levels"] = levels
            ref = limit if limit else levels[0]["slip_target"][0]
            aid["active_level"] = min(range(len(levels)), key=lambda n: abs(levels[n]["slip_target"][0] - ref))
            limit = levels[aid["active_level"]]["slip_target"][0]
        if limit and limit > 0:
            aid["slip_target" if key == "abs" else "slip_threshold"] = [limit, limit] if key == "abs" else limit
        if rate and rate > 0:
            aid["cycle_rate" if key == "abs" else "update_rate"] = rate
        if min_kmh and min_kmh > 0:
            aid["min_speed"] = min_kmh / 3.6
        out[key] = aid
    return out


def parse_brakes(ini: dict) -> dict:
    """AC writes one ``[DATA]`` section: ``MAX_TORQUE``, ``FRONT_SHARE`` (front fraction),
    ``HANDBRAKE_TORQUE``, ``COCKPIT_ADJUSTABLE``, ``ADJUST_STEP`` (percent).  The wheel torque
    of an axle is ``MAX_TORQUE`` times its share.  The old ``[FRONT]`` / ``[REAR]`` /
    ``[BRAKES]`` / ``[HANDBRAKE]`` layout is read when ``[DATA]`` is absent."""
    data = ini.get("DATA", {})
    f = ini.get("FRONT", {})
    r = ini.get("REAR", ini.get("BRAKES", {}))
    b = ini.get("BRAKES", {})
    hb = ini.get("HANDBRAKE", {})
    front = {k: _m(v) for k, v in f.items() if _m(v) is not None}
    rear = {k: _m(v) for k, v in r.items() if _m(v) is not None}
    bias = _f(_first_set(b.get("BIAS"), f.get("BIAS")), 0.6)
    adj = _b(b.get("COCKPIT_ADJUSTABLE"))
    step = _m(b.get("BIAS_STEP"))
    handbrake = _handbrake(_m(hb.get("MAX_TORQUE"))) if hb else None
    raw = {key: _m(data.get(name)) for key, name in (
        ("max_torque", "MAX_TORQUE"), ("front_share", "FRONT_SHARE"),
        ("handbrake_torque", "HANDBRAKE_TORQUE"), ("cockpit_adjustable", "COCKPIT_ADJUSTABLE"),
        ("adjust_step", "ADJUST_STEP")) if _m(data.get(name)) is not None}
    if "front_share" in raw:
        bias = raw["front_share"]
    if "max_torque" in raw:
        front["MAX_TORQUE"] = raw["max_torque"] * bias
        rear["MAX_TORQUE"] = raw["max_torque"] * (1.0 - bias)
    if "cockpit_adjustable" in raw:
        adj = bool(raw["cockpit_adjustable"])
    if "adjust_step" in raw:
        step = round(raw["adjust_step"] / 100.0, 6)
    if "handbrake_torque" in raw:
        handbrake = _handbrake(raw["handbrake_torque"])
    return {
        "front":          front,
        "rear":           rear,
        "bias":           bias,
        "cockpit_adj":    adj,
        "bias_step":      step,
        "bias_min":       _m(b.get("BIAS_MIN")),
        "bias_max":       _m(b.get("BIAS_MAX")),
        "handbrake":      handbrake,
        "data":           raw or None,
    }


# ─── aero.ini / wing.ini additions ────────────────────────────────────────────

def parse_aero(ini_aero: dict, ini_wing: Optional[dict], data_dir: Optional[Path]) -> dict:
    body = ini_aero.get("BODY", ini_aero.get("AERO", {}))
    drs  = ini_aero.get("DRS", {})
    out = {
        "frontal_area": _f(body.get("FRONTAL_AREA") or body.get("AREA"), 1.8),
        "cd":           _f(body.get("CD") or body.get("CD0"), 0.32),
        "cl_front":     _f(body.get("FRONT") or body.get("CL_FRONT"), 0.0),
        "cl_rear":      _f(body.get("REAR") or body.get("CL_REAR"), 0.0),
        "wind_mult":    _m(body.get("WIND_MULT")),
        "damage_k":     _m(body.get("DAMAGE_K")),
        "has_body":     bool(body),
        "wings":        [],
        "drs":          None,
    }
    # Wings from aero.ini
    for i in range(16):
        sec = ini_aero.get(f"WING_{i}")
        if not sec:
            continue
        w = {
            "id":      f"wing_{i}",
            "name":    sec.get("NAME"),
            "position_ac": _parse_vec3(sec.get("POSITION")),
            "chord":   _m(sec.get("CHORD")),
            "span":    _m(sec.get("SPAN")),
            "angle":   _m(sec.get("ANGLE")),
            "cl_gain": _m(sec.get("CL_GAIN")),
            "cd_gain": _m(sec.get("CD_GAIN")),
        }
        lut_cl = sec.get("LUT_AOA_CL")
        lut_cd = sec.get("LUT_AOA_CD")
        if data_dir and lut_cl:
            w["aoa_cl_curve"] = _resolve_lut(data_dir, lut_cl)
        if data_dir and lut_cd:
            w["aoa_cd_curve"] = _resolve_lut(data_dir, lut_cd)
        w = {k: v for k, v in w.items() if v is not None}
        # AC's own section and tables, to write the wing back as it is
        w["index"] = i
        w["section"] = dict(sec)
        w["luts"] = {}
        for key, ref in sec.items():
            if key.startswith("LUT_") and ref and not str(ref).strip().startswith("("):
                pairs = _resolve_lut(data_dir, ref) if data_dir else None
                if pairs:
                    w["luts"][str(ref).strip()] = [list(p) for p in pairs]
        out["wings"].append(w)

    # Separate wing.ini (CSP active aero)
    if ini_wing:
        out["active_aero"] = {k.lower(): dict(v) for k, v in ini_wing.items()}

    if drs:
        out["drs"] = {
            "enabled": _b(drs.get("ENABLED")),
            "wing_index": _m(drs.get("WING_INDEX")),
            "zone_speed_threshold": _m(drs.get("ACTIVE_SPEED_THRESHOLD")),
        }
        out["drs"] = {k: v for k, v in out["drs"].items() if v is not None}
    return out


# ─── tyres.ini additions (multi-compound, thermal, relaxation) ───────────────

COMPOUND_SUFFIXES = ["", "_1", "_2", "_3", "_4", "_5", "_6", "_7"]


def detect_tyre_compounds(ini: dict) -> list[tuple[str, str]]:
    """
    AC names compounds [FRONT]/[REAR], [FRONT_1]/[REAR_1], [FRONT_2]…; a few files
    number the first one [FRONT_0].  Returns list of (front_section_name,
    rear_section_name) pairs actually present, the first compound first.
    """
    pairs: list[tuple[str, str]] = []
    if ("FRONT" in ini or "REAR" in ini) and "FRONT_0" not in ini:
        pairs.append(("FRONT", "REAR"))
    for i in range(16):
        fn = f"FRONT_{i}"
        rn = f"REAR_{i}"
        if fn in ini or rn in ini:
            pairs.append((fn if fn in ini else "FRONT",
                          rn if rn in ini else "REAR"))
    return pairs


_MARKED_SIZE = re.compile(r"(?<![\d./])(\d{3})\s*/\s*(\d{2})\s*(?:Z?R|-)?\s*(\d{2})(?!\d)", re.I)


def _marked(text: str) -> Optional[tuple]:
    """(width mm, aspect %, rim in) of the first plausible tyre size in `text`."""
    for m in _MARKED_SIZE.finditer(text):
        w, a, r = int(m.group(1)), int(m.group(2)), int(m.group(3))
        if 125 <= w <= 425 and 20 <= a <= 95 and 10 <= r <= 30:
            return w, a, r
    return None


def parse_marked_tyre_sizes(raw: str) -> dict:
    """Tyre sizes a car's author wrote into tyres.ini (AC has no field for it).

    Two places: a section's ``NAME=Avon CR322 185/70R13`` (that section) and the comment
    lines ``;F 235/40ZR18 91 W, 8.0JX18 ...`` / ``;R 295/35ZR18 ...`` (front / rear axle).
    Returns ``{"sections": {"FRONT_1": (185, 70, 13), ...}, "F": ..., "R": ...}``; the axle
    entries are the fallback for a section without its own.
    """
    out: dict = {"sections": {}}
    sec = ""
    for line in (raw or "").splitlines():
        st = line.strip()
        m = re.match(r"\[(.+?)\]", st)
        if m:
            sec = m.group(1).strip().upper()
            continue
        if st.startswith(";"):
            m = re.match(r";\s*([FR])\b[\s:=-]*(.*)", st, re.I)
            if m and m.group(1).upper() not in out:
                size = _marked(m.group(2))
                if size:
                    out[m.group(1).upper()] = size
        elif sec and re.match(r"(FRONT|REAR)(_\d+)?$", sec) and re.match(r"NAME\s*=", st, re.I):
            size = _marked(st.split("=", 1)[1].split(";")[0])
            if size:
                out["sections"].setdefault(sec, size)
    return out


def marked_size_for(marked: dict, section: str) -> Optional[tuple]:
    """The marked size of a tyres.ini section: its own, else the plain axle section's, else the
    axle's comment line."""
    sec = section.upper()
    axle = "FRONT" if sec.startswith("FRONT") else "REAR"
    secs = marked.get("sections", {})
    return secs.get(sec) or secs.get(axle) or marked.get(axle[0])


def parse_tyre_extras(sec: dict) -> dict:
    """Capture tyres.ini fields beyond the Pacejka fit.

    Handles both vanilla AC and CSP Extended Physics sections.
    All values are SI units; PSI fields stay in PSI to match AC convention.
    """
    out = {
        # ── Structural ────────────────────────────────────────────────────────
        "relaxation_length_m":    _m(sec.get("RELAXATION_LENGTH")),
        "vertical_stiffness_n_m": _m(sec.get("RATE")),
        "vertical_damping_n_s_m": _m(sec.get("DAMP")),
        "angular_inertia_kg_m2":  _m(sec.get("ANGULAR_INERTIA")),
        "radius_angular_k":       _m(sec.get("RADIUS_ANGULAR_K")),

        # ── Friction shape ────────────────────────────────────────────────────
        "speed_sensitivity":      _m(sec.get("SPEED_SENSITIVITY")),
        "dcamber_0":              _m(sec.get("DCAMBER_0")),
        "dcamber_1":              _m(sec.get("DCAMBER_1")),
        "friction_limit_angle":   _m(sec.get("FRICTION_LIMIT_ANGLE")),

        # ── Rolling resistance ────────────────────────────────────────────────
        "rolling_resistance": {
            "k0":             _m(sec.get("ROLLING_RESISTANCE_0")),
            "k1":             _m(sec.get("ROLLING_RESISTANCE_1")),
            "k2":             _m(sec.get("ROLLING_RESISTANCE_SLIP") or sec.get("ROLLING_RESISTANCE_2")),
            "pressure_gain":  _m(sec.get("PRESSURE_RR_GAIN")),
        },

        # ── Pressure model ────────────────────────────────────────────────────
        "pressure_model": {
            "static_psi":     _m(sec.get("PRESSURE_STATIC")),
            "ideal_psi":      _m(sec.get("PRESSURE_IDEAL")),
            "d_gain":         _m(sec.get("PRESSURE_D_GAIN")),
            "flex_gain":      _m(sec.get("PRESSURE_FLEX_GAIN")),
            "spring_gain":    _m(sec.get("PRESSURE_SPRING_GAIN")),
        },
    }
    # clean nested Nones
    for nested in ("rolling_resistance", "pressure_model"):
        out[nested] = {k: v for k, v in out[nested].items() if v is not None}
        if not out[nested]:
            out[nested] = None
    return {k: v for k, v in out.items() if v is not None}


def parse_tyre_thermal(ini: dict, compound_suffix: str) -> Optional[dict]:
    """THERMAL_FRONT_N / THERMAL_REAR_N blocks."""
    out: dict = {}
    for side in ("FRONT", "REAR"):
        name = f"THERMAL_{side}{compound_suffix}"
        sec = ini.get(name) or ini.get(f"THERMAL_{side}")
        if not sec:
            continue
        out[side.lower()] = {
            "performance_curve": sec.get("PERFORMANCE_CURVE"),
            "core_transfer":     _m(sec.get("CORE_TRANSFER")),
            "surface_transfer":  _m(sec.get("SURFACE_TRANSFER")),
            "patch_transfer":    _m(sec.get("PATCH_TRANSFER")),
            "friction_k":        _m(sec.get("FRICTION_K")),
            "rolling_k":         _m(sec.get("ROLLING_K")),
            "ideal_temp_c":      _m(sec.get("IDEAL_TEMP")),
        }
        out[side.lower()] = {k: v for k, v in out[side.lower()].items() if v is not None}
    return out or None


# ─── car.ini additions (controls, info, pit, fuel tank) ───────────────────────

def parse_car_extras(ini: dict) -> dict:
    info = ini.get("INFO", {})
    ctrl = ini.get("CONTROLS", {})
    ft = ini.get("FUELTANK", {})
    rules = ini.get("RULES", {})
    pit = ini.get("PIT_STOP", {})
    return {
        "info":  {k.lower(): v for k, v in info.items()} if info else None,
        "controls": {
            "ffb_mult":     _m(ctrl.get("FFMULT")),
            "steer_lock":   _m(ctrl.get("STEER_LOCK")),
            "steer_ratio":  _m(ctrl.get("STEER_RATIO")),
            "steer_assist": _m(ctrl.get("STEER_ASSIST")),
        } if ctrl else None,
        "fuel_tank_position_ac": _parse_vec3(ft.get("POSITION")) if ft else None,
        "rules": {k.lower(): _m(v) or v for k, v in rules.items()} if rules else None,
        "pit_stop": {
            "tyre_change_time": _m(pit.get("TYRE_CHANGE_TIME_SEC")),
            "fuel_rate":        _m(pit.get("FUEL_LITER_SEC")),
            "engine_fix_rate":  _m(pit.get("ENGINE_REPAIR_RATE")),
            "body_fix_rate":    _m(pit.get("BODY_REPAIR_RATE")),
            "suspension_fix":   _m(pit.get("SUSPENSION_REPAIR_TIME")),
        } if pit else None,
    }


# ─── ctrl_*.ini electronics ───────────────────────────────────────────────────

def parse_controller_ini(text: str) -> dict:
    """
    AC controller files have a tabular control-curve syntax:

    [HEADER]
    VERSION=1
    [CONTROLLER_0]
    INPUT=RPM
    COMBINATOR=ADD
    LUT=(|500=0.00|4000=1.00|7000=0.50|)
    FILTER=0.95
    UP_LIMIT=1
    DOWN_LIMIT=0

    Returns a list of such controllers for use as an opaque block.
    """
    parsed = parse_ini(text)
    hdr = parsed.get("HEADER", {})
    out = {"version": hdr.get("VERSION"), "controllers": []}
    for i in range(16):
        sec = parsed.get(f"CONTROLLER_{i}")
        if not sec:
            continue
        c = {
            "id":         f"ctrl_{i}",
            "input":      sec.get("INPUT"),
            "combinator": sec.get("COMBINATOR"),
            "filter":     _m(sec.get("FILTER")),
            "up_limit":   _m(sec.get("UP_LIMIT")),
            "down_limit": _m(sec.get("DOWN_LIMIT")),
            "lut_raw":    sec.get("LUT"),
        }
        # Parse inline LUT of form (|x=y|x=y|)
        raw = (sec.get("LUT") or "")
        if raw and raw.strip().startswith("("):
            pairs = []
            for token in raw.strip("()").split("|"):
                if "=" in token:
                    xs, ys = token.split("=")
                    try:
                        pairs.append([float(xs), float(ys)])
                    except ValueError:
                        pass
            if pairs:
                c["lut"] = pairs
        out["controllers"].append({k: v for k, v in c.items() if v is not None})
    return out


def parse_setup_ranges(text: str) -> dict:
    """
    AC setup.ini defines adjustability RANGES, not current values. Each section
    has MIN, MAX, STEP, DEFAULT.  We keep the raw mapping for transparency.
    """
    parsed = parse_ini(text)
    return {sec_name.lower(): dict(sec) for sec_name, sec in parsed.items()
            if any(k in sec for k in ("MIN", "MAX", "STEP", "DEFAULT"))}


# --- analog_instruments.ini: the needles of the dashboard ----------------------

_GAUGE_SIGNALS = (("RPM", "rpm"), ("SPEED", "speed"), ("FUEL", "fuel"), ("WATER", "water_temp"),
                  ("OIL_TEMP", "oil_temp"), ("OIL_PRES", "oil_pressure"), ("TURBO", "boost"),
                  ("BOOST", "boost"), ("TEMP", "water_temp"), ("OIL", "oil_temp"))


def gauge_signal(section: str) -> Optional[str]:
    """The quantity a ``[SECTION]`` of analog_instruments.ini shows (``rpm``, ``speed``,
    ``fuel``, ``water_temp``, ``oil_temp``, ``oil_pressure``, ``boost``) or None."""
    s = section.upper()
    if s.startswith("PLACE_HOLDER"):
        return None
    for key, sig in _GAUGE_SIGNALS:
        if key in s:
            return sig
    return None


def parse_analog_instruments(text: str, data_dir: Optional[Path] = None) -> list[dict]:
    """The needles of ``data/analog_instruments.ini``.

    One dict per section with an ``OBJECT_NAME``: ``section``, ``signal`` (None when the
    section is not a known gauge), ``object_name`` (the KN5 node that turns),
    ``object_name_max`` (the node of the max-value marker, or ''), ``zero_deg``,
    ``step_deg`` (degrees per unit of the signal), ``min_value`` and ``lut`` (the
    value -> degrees table, or None).  Numbers an ini leaves out are 0 (STEP 1).
    """
    out: list[dict] = []
    for sec, kv in parse_ini(text).items():
        name = (kv.get("OBJECT_NAME") or "").strip()
        if not name:
            continue
        lut_ref = (kv.get("LUT") or "").strip()
        out.append({
            "section": sec, "signal": gauge_signal(sec), "object_name": name,
            "object_name_max": (kv.get("OBJECT_NAME_MAX") or kv.get("OBJECT_NAME_RPM_MAX") or "").strip(),
            "zero_deg": _f(kv.get("ZERO"), 0.0), "step_deg": _f(kv.get("STEP"), 1.0),
            "min_value": _f(kv.get("MIN_VALUE"), 0.0),
            "lut_file": lut_ref or None,
            "lut": (_resolve_lut(data_dir, lut_ref) if lut_ref and data_dir else None),
        })
    return out

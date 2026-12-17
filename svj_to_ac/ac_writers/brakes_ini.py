"""Writer for ``data/brakes.ini``.

Emits AC's layout: ``[HEADER]`` and one ``[DATA]`` section with ``MAX_TORQUE``,
``FRONT_SHARE``, ``HANDBRAKE_TORQUE``, ``COCKPIT_ADJUSTABLE`` and ``ADJUST_STEP``.

Sourcing order, per field:

1. ``x_assettocorsa._ac_native["brakes"]`` (pass-through).
2. ``x_assettocorsa.brakes``: AC's own values (from AC sources), kept while they
   agree with the SVJ fields; ``front`` / ``rear`` ``MAX_TORQUE`` overrides.
3. SVJ per-corner ``brake.max_torque_nm`` and ``brakes`` (bias, step, handbrake).
   ``MAX_TORQUE`` is the front wheel torque plus the rear one, ``FRONT_SHARE`` the
   bias.
4. Road-car defaults.
"""

from __future__ import annotations

from pathlib import Path

from svj_loader import SvjDoc

from . import (
    format_section,
    get_ac_native_ini,
    join_sections,
    render_sections_from_native,
    write_text,
)

FILENAME = "brakes.ini"

_DEFAULT_FRONT_TORQUE = 3000.0      # per wheel, Nm
_DEFAULT_REAR_TORQUE = 2200.0


def write(doc: SvjDoc, out_dir: Path) -> Path:
    """Write ``out_dir / 'brakes.ini'``. Returns the file path."""
    return write_text(Path(out_dir) / FILENAME, _render(doc))


def _render(doc: SvjDoc) -> str:
    native = get_ac_native_ini(doc, "brakes")
    if native is not None:
        return render_sections_from_native(native)
    return _render_from_svj(doc)


def _render_from_svj(doc: SvjDoc) -> str:
    brakes = doc.brakes
    ext = (doc.assetto.raw.get("brakes") if doc.assetto else None) or {}

    front = _axle_torque(doc, ("FL", "FR"), ext.get("front"), _DEFAULT_FRONT_TORQUE)
    rear = _axle_torque(doc, ("RL", "RR"), ext.get("rear"), _DEFAULT_REAR_TORQUE)
    total = front + rear
    share = brakes.bias
    if ext.get("front") or ext.get("rear"):      # the user's own wheel torques set the split
        share = None
    if not (share is not None and 0.0 < share < 1.0):
        share = front / total if total > 0 else 0.6
    # AC's own MAX_TORQUE, unless the torques in the file were edited since
    kept = ext.get("max_torque")
    if (kept is not None and abs(kept * share - front) < 0.5
            and abs(kept * (1.0 - share) - rear) < 0.5):
        total = kept

    hb = brakes.raw.get("handbrake") or {}
    handbrake = (hb.get("torque") if hb.get("torque") is not None else hb.get("max_torque")) \
        if isinstance(hb, dict) else None             # "max_torque": files before v0.115
    if handbrake is None:
        handbrake = ext.get("handbrake_torque", 0)

    step = brakes.raw.get("bias_step")
    step = step * 100.0 if step is not None else ext.get("adjust_step", 0.5)

    return join_sections([
        format_section("HEADER", {"VERSION": 1}),
        format_section("DATA", {
            "MAX_TORQUE": round(total, 2),
            "FRONT_SHARE": round(share, 4),
            "HANDBRAKE_TORQUE": handbrake,
            "COCKPIT_ADJUSTABLE": (brakes.bias_type or "").lower() == "adjustable",
            "ADJUST_STEP": round(step, 4),
        }),
    ])


def _axle_torque(doc: SvjDoc, corner_keys: tuple[str, ...], override, default: float) -> float:
    """Wheel brake torque of an axle: the override, else the mean of the corners'
    ``brake.max_torque_nm``."""
    for k, v in (override or {}).items():
        if k.upper() == "MAX_TORQUE":
            return float(v)
    torques: list[float] = []
    for ck in corner_keys:
        corner = doc.suspension.corners.get(ck)
        brake = corner.raw.get("brake") if corner is not None and isinstance(corner.raw, dict) else None
        if isinstance(brake, dict) and brake.get("max_torque_nm") is not None:
            torques.append(float(brake["max_torque_nm"]))
    return sum(torques) / len(torques) if torques else default


__all__ = ["FILENAME", "write"]

"""ABS and traction control with selectable levels (SVJ 0.118) <-> electronics.ini."""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "svj_to_ac"))

import ac_parsers as P                                           # noqa: E402
from ac_writers import electronics_ini as W                      # noqa: E402

INI = """[ABS]
SLIP_RATIO_LIMIT=0.12 ; limit
CURVE=abs_settings.lut
PRESENT=1
ACTIVE=1
RATE_HZ=80
[TRACTION_CONTROL]
SLIP_RATIO_LIMIT=0.21
CURVE=
PRESENT=0
ACTIVE=0
RATE_HZ=100
MIN_SPEED_KMH=40
[EDL]
PRESENT=0
BRAKE_TORQUE_POWER=50
"""
LUT = [[0.0, 0.08], [1.0, 0.10], [2.0, 0.12], [3.0, 0.14]]


def _parse():
    return P.parse_electronics(P.parse_ini(INI), lambda ref: LUT if ref == "abs_settings.lut" else None)


def test_levels_and_values_from_ac() -> None:
    e = _parse()
    a, t = e["abs"], e["tc"]
    assert a["enabled"] and a["cycle_rate"] == 80 and len(a["levels"]) == 4
    assert a["active_level"] == 2 and a["slip_target"] == [0.12, 0.12]
    assert t["enabled"] is False and t["slip_threshold"] == 0.21 and t["update_rate"] == 100
    assert t["min_speed"] == pytest.approx(40 / 3.6) and "levels" not in t
    assert e["raw"]["EDL"]["BRAKE_TORQUE_POWER"] == "50"


def test_back_to_electronics_ini(tmp_path) -> None:
    e = _parse()
    doc = SimpleNamespace(raw={"brakes": {"abs": e["abs"]}, "driver_controls": {"traction_control": e["tc"]}},
                          assetto=SimpleNamespace(raw={"electronics_ini": e["raw"]}))
    path = W.write(doc, tmp_path)
    back = P.parse_ini(path.read_text(encoding="utf-8"))
    assert back["ABS"]["CURVE"] == "abs_settings.lut" and float(back["ABS"]["SLIP_RATIO_LIMIT"]) == 0.12
    assert back["TRACTION_CONTROL"]["PRESENT"] == "0" and float(back["TRACTION_CONTROL"]["MIN_SPEED_KMH"]) == pytest.approx(40)
    assert back["EDL"]["BRAKE_TORQUE_POWER"] == "50"
    lut = P.parse_lut((tmp_path / "abs_settings.lut").read_text(encoding="utf-8"))
    assert lut == [[0.0, 0.08], [1.0, 0.10], [2.0, 0.12], [3.0, 0.14]]

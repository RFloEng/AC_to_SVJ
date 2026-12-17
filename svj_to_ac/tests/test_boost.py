"""Turbo boost (SVJ 0.116 ``chargers[].boost``) <-> ``[TURBO_n]`` of engine.ini."""
from __future__ import annotations

import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "svj_to_ac"))

import ac_parsers as P                                           # noqa: E402
from ac_writers import engine_ini as W                           # noqa: E402

TURBO = {"id": "turbo_0", "lag_up": 0.99, "lag_down": 0.965, "max_boost": 1.2, "wastegate": 1.0,
         "display_max_boost": 1.2, "reference_rpm": 5500.0, "gamma": 1.0, "cockpit_adjustable": False}


def test_chargers_from_the_ac_values() -> None:
    asp = P.chargers_from_turbos([TURBO], True, 7500)
    assert asp["type"] == "turbo"
    c = asp["chargers"][0]
    assert c["kind"] == "turbo" and c["blow_off"] is True
    b = c["boost"]
    assert b["max_pressure"] == pytest.approx(1.2e5) and b["wastegate_pressure"] == pytest.approx(1.0e5)
    assert b["spool_time_up"] == pytest.approx(0.2988, rel=0.01) and b["spool_time_down"] < b["spool_time_up"]
    assert P.chargers_from_turbos([], False) is None


def test_time_constant_and_lag_are_inverse() -> None:
    for k in (0.9, 0.99, 0.999):
        assert P.time_constant_to_lag(P.lag_to_time_constant(k)) == pytest.approx(k)
    assert P.lag_to_time_constant(1.0) is None and P.lag_to_time_constant(0) is None


def test_turbo_sections_keep_the_ac_values_or_convert() -> None:
    carried = "\n".join(W._turbo_sections({"turbos": [TURBO], "bov": {"pressure_threshold": 0.5, "closing_time": 0.1}}))
    secs = P.parse_ini(carried)
    assert float(secs["TURBO_0"]["LAG_UP"]) == 0.99 and float(secs["TURBO_0"]["MAX_BOOST"]) == 1.2
    assert float(secs["BOV"]["PRESSURE_THRESHOLD"]) == 0.5
    # a car from elsewhere: only the SVJ's boost block
    other = {"max_rpm": 7000, "aspiration": P.chargers_from_turbos([TURBO], False, 7000)}
    secs = P.parse_ini("\n".join(W._turbo_sections(other)))
    assert float(secs["TURBO_0"]["MAX_BOOST"]) == pytest.approx(1.2) and float(secs["TURBO_0"]["LAG_UP"]) == pytest.approx(0.99, abs=1e-3)
    assert "BOV" not in secs and W._turbo_sections({"max_rpm": 7000}) == []


def test_a_wastegate_above_max_boost_is_clamped_in_the_svj() -> None:
    b = P.chargers_from_turbos([{**TURBO, "max_boost": 1.0, "wastegate": 1.5}], False)["chargers"][0]["boost"]
    assert b["wastegate_pressure"] == pytest.approx(1.0e5)
    assert float(P.parse_ini("\n".join(W._turbo_sections({"turbos": [{**TURBO, "max_boost": 1.0, "wastegate": 1.5}]})))["TURBO_0"]["WASTEGATE"]) == 1.5

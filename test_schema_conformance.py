"""The converter's output against the SVJ standard's JSON schema (svj_migrate/svj.schema.json, v0.120)."""
from __future__ import annotations

import json
import sys
import tempfile
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

import ac_parsers as P
import converter as C

jsonschema = pytest.importorskip("jsonschema")
SCHEMA = Path(__file__).parent / "svj_migrate" / "svj.schema.json"


def _errors(doc: dict) -> list[str]:
    schema = json.loads(SCHEMA.read_text(encoding="utf-8"))
    validator = jsonschema.validators.validator_for(schema)(schema)
    return [f"{list(e.path)}: {e.message[:100]}" for e in validator.iter_errors(doc)]


def test_hand_brake_has_the_v0115_fields() -> None:
    hb = P.parse_brakes({"DATA": {"MAX_TORQUE": "3700", "FRONT_SHARE": "0.6", "HANDBRAKE_TORQUE": "2800"}})["handbrake"]
    assert hb["torque"] == 2800 and hb["axle"] == "rear"
    assert P.parse_brakes({"DATA": {"MAX_TORQUE": "3700", "HANDBRAKE_TORQUE": "0"}})["handbrake"] is None
    legacy = P.parse_brakes({"BRAKES": {"BIAS": "0.6"}, "HANDBRAKE": {"MAX_TORQUE": "900"}})["handbrake"]
    assert legacy["torque"] == 900 and legacy["axle"] == "rear"


def test_the_test_car_validates() -> None:
    car = Path(__file__).parent / "test_car"
    ini, cm, ctl, data = C.read_car_directory(car)
    with tempfile.TemporaryDirectory() as t:
        svj, _, _ = C.build_svj(ini, cm, data_dir=data, ctrl_files=ctl, glb_output_dir=Path(t), include_plots=False)
    svj = C._clean(svj)
    assert _errors(json.loads(json.dumps(svj))) == []


def test_a_file_with_the_old_hand_brake_fails_the_schema() -> None:
    doc = {"brakes": {"handbrake": {"max_torque": 2800}}}
    assert any("torque" in e for e in _errors(doc))

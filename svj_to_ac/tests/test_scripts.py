"""Lua scripts (SVJ 0.119) are not run by Assetto Corsa: the loader says so and keeps the declarative values."""
from __future__ import annotations

import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "svj_to_ac"))

import svj_loader as L                                           # noqa: E402


def test_scripts_are_named_as_ignored() -> None:
    data = {"controllers": [{"id": "esc", "kind": "stability", "script": {"language": "lua", "source": "return 1"},
                             "fallback": "driver_controls.esc"}, {"id": "plain", "kind": "launch"}],
            "tires": {"sets": {"slick": {"script": {"language": "lua", "source": "x"}}, "wet": {}}}}
    notes = L._ignored_scripts(data)
    assert len(notes) == 2
    assert "esc" in notes[0] and "driver_controls.esc" in notes[0]
    assert "slick" in notes[1] and "Magic Formula" in notes[1]
    assert L._ignored_scripts({}) == [] and L._ignored_scripts({"tires": {"sets": {}}}) == []

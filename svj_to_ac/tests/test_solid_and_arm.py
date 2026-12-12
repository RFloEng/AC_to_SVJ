"""AC's [AXLE] both ways, and a trailing arm written as the double wishbone with the same motion."""
from __future__ import annotations

import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "svj_to_ac"))

from ac_parsers import parse_ini, parse_solid_axle, parse_suspension_axle      # noqa: E402
from ac_writers import suspensions_ini as W                                    # noqa: E402
from ac_writers._axle_context import AxleContext                               # noqa: E402
from converter import build_corner                                             # noqa: E402

AXLE = """[REAR]
TYPE=AXLE
[AXLE]
LINK_COUNT=5
J0_CAR=0.38735,-0.105,0.481\t
J0_AXLE=0.4005,-0.105,0.0
J1_CAR=-0.38735,-0.105,0.481
J1_AXLE=-0.4005,-0.105,0.0
J2_CAR=0.38735,0.030,0.481
J2_AXLE=0.4005,0.030,0.0
J3_CAR=-0.38735,0.030,0.481
J3_AXLE=-0.4005,0.030,0.0
J4_CAR=0.435,0.020,-0.100
J4_AXLE=-0.435,0.020,-0.030
TORQUE_REACTION=-0.5
ATTACH_REL_POS=0.68
LEAF_SPRING_LAT_K=0
"""


def _rear_corners():
    ini = parse_ini(AXLE)
    sa = parse_suspension_axle(ini["REAR"])
    sa["solid_axle"] = parse_solid_axle(ini)
    out = {}
    for key in ("RL", "RR"):
        topo = build_corner(key, sa, 2.6, 1.5, 1.6, None, 0.15, 1000, 0.6, "t", rolling_radius=0.32)["topology"]
        hps = topo["upright"]["hardpoints"]
        for link in topo["links"]:
            link["outboard_point"] = hps[link["outboard_ref"].split(".")[1]]
        out[key] = SimpleNamespace(topology=topo)
    return ini, sa, out


def test_axle_links_go_to_the_corners_and_the_panhard_to_both() -> None:
    _, sa, c = _rear_corners()
    assert len(sa["solid_axle"]["links"]) == 5 and sa["solid_axle"]["extra"]["attach_rel_pos"] == 0.68
    for key, sign in (("RL", -1), ("RR", 1)):
        links = {link["name"]: link for link in c[key].topology["links"]}
        assert set(links) == {"lower_link", "upper_link", "panhard_rod"}
        assert links["lower_link"]["outboard_point"][1] * sign > 0
        assert links["lower_link"]["outboard_point"][2] > links["upper_link"]["outboard_point"][2]   # Z down


def test_axle_section_round_trips() -> None:
    ini, sa, corners = _rear_corners()
    doc = SimpleNamespace(suspension=SimpleNamespace(corners=corners),
                          assetto=SimpleNamespace(raw={"solid_axle": sa["solid_axle"]["extra"]}))
    ctx = AxleContext("REAR", 0.8, 0.32, "solid_axle", (-2.6, -0.8, -0.32))
    back = parse_ini(W._solid_axle_section(doc, ctx))["AXLE"]
    assert int(float(back["LINK_COUNT"])) == 5
    def rods(sec):                                  # the order is not kept
        return sorted([round(float(v), 3) for end in ("CAR", "AXLE") for v in sec[f"J{n}_{end}"].split(",")]
                      for n in range(5))
    for got, want in zip(rods(back), rods(ini["AXLE"])):
        assert got == pytest.approx(want, abs=2e-3)
    assert float(back["TORQUE_REACTION"]) == -0.5


@pytest.mark.parametrize("pivots", [[[-2.1, -0.55, -0.30]], [[-2.15, -0.25, -0.33], [-2.05, -0.60, -0.28]]])
def test_the_equivalent_wishbones_turn_about_the_arm_axis(pivots) -> None:
    wc = (-2.6, -0.75, -0.30)
    ctx = AxleContext("REAR", 0.75, 0.30, "semi_trailing_arm", wc)
    pickups: dict = {}
    W._emit_arm(pickups, {}, [{"name": "semi_trailing_arm", "inboard_points": pivots}], ctx, out_dir=None)

    def svj(key):                                       # the inverse of the pickup frame (left side)
        x, y, z = (float(v) for v in pickups[key].split(","))
        return np.array([wc[0] + z, wc[1] + x, wc[2] - y])

    pairs = [("WBCAR_TOP_FRONT", "WBTYRE_TOP"), ("WBCAR_TOP_REAR", "WBTYRE_TOP"),
             ("WBCAR_BOTTOM_FRONT", "WBTYRE_BOTTOM"), ("WBCAR_BOTTOM_REAR", "WBTYRE_BOTTOM"),
             ("WBCAR_STEER", "WBTYRE_STEER")]
    a = np.array(pivots[0])
    u = np.array([0.0, 1.0, 0.0]) if len(pivots) == 1 else np.array(pivots[1]) - a
    u = u / np.linalg.norm(u)
    for car, _ in pairs:
        assert np.linalg.norm(np.cross(svj(car) - a, u)) < 1e-4          # body side on the axis
    jac = []
    for car, wheel in pairs:
        p, q = svj(car), svj(wheel)
        d = (q - p) / np.linalg.norm(q - p)
        jac.append(np.concatenate([d, np.cross(q - np.array(wc), d)]))
    sv = np.linalg.svd(np.array(jac), compute_uv=False)
    assert sv[-1] > 5e-3                    # five independent rods: one freedom left, not two

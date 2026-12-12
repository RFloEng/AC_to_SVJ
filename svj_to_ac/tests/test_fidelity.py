"""Regression tests: AC -> SVJ -> AC keeps the car's values, and untrusted names stay put.

The AC car here is synthetic, written in the format of real ``data/`` folders.
"""
from __future__ import annotations

import json
import struct
import sys
import zipfile
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
sys.path.insert(0, str(HERE.parent))
sys.path.append(str(ROOT))

import batch_convert          # noqa: E402
import car_archives           # noqa: E402
import converter              # noqa: E402
import ksanim_writer          # noqa: E402
import mesh_scene             # noqa: E402
import pack_car               # noqa: E402
import svj_to_ac              # noqa: E402
from ac_parsers import parse_brakes, parse_ini, parse_lut   # noqa: E402
from ac_writers import ctrl_files   # noqa: E402
from svj_migrate import gltf2usd    # noqa: E402
from units import psi_to_pa       # noqa: E402

AXLE = """BASEY=-0.11
TRACK=1.60
HUB_MASS=50
SPRING_RATE=60000
DAMP_BUMP=5000
DAMP_REBOUND=8000
STATIC_CAMBER=-3.0
TOE_OUT=0.0
"""
STRUT = """TYPE=STRUT
STRUT_CAR=0.225,0.437,-0.093
STRUT_TYRE=0.014,-0.214,0.054
WBCAR_BOTTOM_FRONT=0.461,-0.18,-0.001
WBCAR_BOTTOM_REAR=0.46,-0.151,-0.281
WBTYRE_BOTTOM=0.014,-0.214,0.054
WBCAR_STEER=0.386,-0.098,-0.171
WBTYRE_STEER=0.045,-0.107,-0.084
"""
JOINTS = [((0.205, -0.05, 0.505), (0.177, 0.041, 0.123)), ((0.205, -0.05, 0.505), (0.176, -0.047, 0.139)),
          ((0.426, 0.078, 0.052), (0.092, 0.108, 0.035)), ((0.402, -0.078, 0.094), (0.142, -0.093, 0.093)),
          ((0.672, -0.086, -0.147), (0.074, -0.091, -0.084))]


def _ml() -> str:
    out = "TYPE=ML\n"
    for n, (car, tyre) in enumerate(JOINTS):
        out += f"JOINT{n}_CAR={','.join(map(str, car))}\nJOINT{n}_TYRE={','.join(map(str, tyre))}\n"
    return out


def _wing(i, name, z, cl_gain, cd_gain, angle) -> str:
    return (f"[WING_{i}]\nNAME={name}\nCHORD=0.5\nSPAN=1.8\nPOSITION=0,0.3,{z}\n"
            f"LUT_AOA_CL={name.lower()}_cl.lut\nLUT_GH_CL=gh.lut\nCL_GAIN={cl_gain}\n"
            f"LUT_AOA_CD={name.lower()}_cd.lut\nLUT_GH_CD=\nCD_GAIN={cd_gain}\nANGLE={angle}\n"
            f"ZONE_FRONT_CL=0.015\n")


TYRE = "NAME=Semislick\nWIDTH=0.245\nRADIUS={r}\nRIM_RADIUS={rim}\nPRESSURE_STATIC={p}\nDY0=1.4\nDX0=1.4\nFZ0=3000\n"

FILES = {
    "car.ini": "[INFO]\nSCREEN_NAME=Test Car\n[BASIC]\nTOTALMASS=1350\n"
               "[FUEL]\nFUEL=30.5\nMAX_FUEL=60\nCONSUMPTION=0.00195\n[FUELTANK]\nPOSITION=0.0,0.2,-1.5\n",
    "suspensions.ini": "[BASIC]\nWHEELBASE=2.6\nCG_LOCATION=0.45\n[ARB]\nFRONT=0\nREAR=18723\n"
                       "[FRONT]\n" + AXLE + STRUT + "[REAR]\n" + AXLE + _ml(),
    "tyres.ini": "[HEADER]\nVERSION=10\n[FRONT]\n" + TYRE.format(r=0.325, rim=0.283, p=23)
                 + "[REAR]\n" + TYRE.format(r=0.330, rim=0.27, p=26),
    "brakes.ini": "[HEADER]\nVERSION=1\n[DATA]\nMAX_TORQUE=3700\nFRONT_SHARE=0.60\n"
                  "HANDBRAKE_TORQUE=2800\nCOCKPIT_ADJUSTABLE=1\nADJUST_STEP=0.5\n",
    "drivetrain.ini": "[TRACTION]\nTYPE=AWD\n[GEARS]\nCOUNT=2\nGEAR_R=-3.818\nGEAR_1=3.0\nGEAR_2=2.0\nFINAL=4.1\n"
                      "[DIFFERENTIAL]\nPOWER=0\nCOAST=0\nPRELOAD=0\n"
                      "[AWD]\nFRONT_SHARE=40\nFRONT_DIFF_POWER=0.15\nFRONT_DIFF_COAST=0.1\nFRONT_DIFF_PRELOAD=10\n"
                      "CENTRE_DIFF_POWER=0.9\nCENTRE_DIFF_COAST=0.8\nCENTRE_DIFF_PRELOAD=10\n"
                      "REAR_DIFF_POWER=0.75\nREAR_DIFF_COAST=0.45\nREAR_DIFF_PRELOAD=15\n"
                      "[GEARBOX]\nCHANGE_UP_TIME=100\nCHANGE_DN_TIME=150\nAUTO_CUTOFF_TIME=130\nSUPPORTS_SHIFTER=0\n"
                      "VALID_SHIFT_RPM_WINDOW=800\nCONTROLS_WINDOW_GAIN=0.4\nINERTIA=0.018\n"
                      "[CLUTCH]\nMAX_TORQUE=750\n"
                      "[AUTOCLUTCH]\nUPSHIFT_PROFILE=NONE\nDOWNSHIFT_PROFILE=DOWNSHIFT_PROFILE\n"
                      "[DOWNSHIFT_PROFILE]\nPOINT_0=10\nPOINT_1=60\nPOINT_2=150\n",
    "aero.ini": "[HEADER]\nVERSION=2\n" + _wing(0, "BODY", -0.3, 0, 0.55, 0) + _wing(1, "REAR", -1.65, 1.6, 1.0, 6),
    "engine.ini": "[ENGINE_DATA]\nMINIMUM=900\nLIMITER=7000\nINERTIA=0.15\n",
    "power.lut": "1000|100\n7000|300\n",
    "body_cl.lut": "-10|0\n10|0\n", "body_cd.lut": "-10|0.9\n0|0.46\n10|0.6\n",
    "rear_cl.lut": "0|0.1\n10|0.3\n", "rear_cd.lut": "0|0.02\n10|0.12\n",
    "gh.lut": "0|1.2\n1|1.0\n",
}


@pytest.fixture(scope="module")
def trip(tmp_path_factory):
    """(svj, written data folder) of the synthetic car."""
    tmp = tmp_path_factory.mktemp("car")
    data = tmp / "testcar" / "data"
    data.mkdir(parents=True)
    for name, text in FILES.items():
        (data / name).write_text(text, encoding="utf-8")
    kn5, converter._KN5_AVAILABLE = converter._KN5_AVAILABLE, False
    try:
        ini, cm, ctl, data_dir = converter.read_car_directory(tmp / "testcar")
        svj = converter._clean(converter.build_svj(ini, cm, data_dir=data_dir, ctrl_files=ctl,
                                                   include_plots=False)[0])
    finally:
        converter._KN5_AVAILABLE = kn5
    path = tmp / "testcar.svj.json"
    path.write_text(json.dumps(svj), encoding="utf-8")
    result = svj_to_ac.convert_one(path, tmp / "ac", include_mesh=False)
    assert result.success, result.log
    out = next((tmp / "ac").rglob("car.ini")).parent
    return svj, out


def _ini(out: Path, name: str) -> dict:
    return parse_ini((out / name).read_text(encoding="utf-8"))


def _vec(text: str) -> list[float]:
    return [float(v) for v in text.split(",")]


def test_the_changed_sections_pass_the_schema(trip) -> None:
    """(The schema beside the project is older than the files written: only these sections.)"""
    jsonschema = pytest.importorskip("jsonschema")
    schema = ROOT.parent / "SVJ-standard-vehicle-json-main" / "schema" / "svj.schema.json"
    if not schema.is_file():
        pytest.skip("the standard's schema is not beside the project")
    errors = list(jsonschema.Draft7Validator(json.loads(schema.read_text(encoding="utf-8"))).iter_errors(trip[0]))
    errors = [e for e in errors if e.path and e.path[0] in ("brakes", "powertrain", "aerodynamics", "tires",
                                                             "x_assettocorsa")]
    assert not errors, [f"{list(e.path)}: {e.message[:120]}" for e in errors[:5]]


def test_brakes_data_section(trip) -> None:
    svj, out = trip
    assert svj["brakes"]["bias"] == 0.6 and svj["brakes"]["handbrake"]["max_torque"] == 2800
    assert svj["brakes"]["bias_step"] == pytest.approx(0.005)
    data = _ini(out, "brakes.ini")["DATA"]
    assert [float(data[k]) for k in ("MAX_TORQUE", "FRONT_SHARE", "HANDBRAKE_TORQUE", "COCKPIT_ADJUSTABLE",
                                     "ADJUST_STEP")] == [3700, 0.6, 2800, 1, 0.5]


def test_old_brake_layout_is_still_read() -> None:
    br = parse_brakes(parse_ini("[FRONT]\nMAX_TORQUE=3200\n[REAR]\nMAX_TORQUE=0\n[BRAKES]\nBIAS=0.58\n"))
    assert br["front"]["MAX_TORQUE"] == 3200 and br["rear"]["MAX_TORQUE"] == 0 and br["bias"] == 0.58


def test_total_mass(trip) -> None:
    svj, out = trip
    assert svj["chassis"]["mass_total"] == 1350
    assert svj["x_assettocorsa"]["mass"]["includes_driver"] is True
    assert float(_ini(out, "car.ini")["BASIC"]["TOTALMASS"]) == 1350


def test_fuel_and_tank(trip) -> None:
    car = _ini(trip[1], "car.ini")
    assert [float(car["FUEL"][k]) for k in ("FUEL", "MAX_FUEL", "CONSUMPTION")] == [30.5, 60, 0.00195]
    assert _vec(car["FUELTANK"]["POSITION"]) == pytest.approx([0.0, 0.2, -1.5])


def test_suspension_types_and_pickups(trip) -> None:
    sus = _ini(trip[1], "suspensions.ini")
    assert sus["FRONT"]["TYPE"] == "STRUT" and sus["REAR"]["TYPE"] == "ML"
    for n, (car, tyre) in enumerate(JOINTS):
        assert _vec(sus["REAR"][f"JOINT{n}_CAR"]) == pytest.approx(car, abs=1e-3)
        assert _vec(sus["REAR"][f"JOINT{n}_TYRE"]) == pytest.approx(tyre, abs=1e-3)
    assert _vec(sus["FRONT"]["STRUT_CAR"]) == pytest.approx([0.225, 0.437, -0.093], abs=1e-3)


def test_arb_zero_stays_zero(trip) -> None:
    svj, out = trip
    assert svj["x_assettocorsa"]["arb"] == {"front": 0.0}
    arb = _ini(out, "suspensions.ini")["ARB"]
    assert float(arb["FRONT"]) == 0 and float(arb["REAR"]) == 18723


def test_tyre_pressure_and_rim_radius(trip) -> None:
    svj, out = trip
    pressures = sorted(s["pressure"] for s in svj["tires"]["sets"].values())
    assert pressures == pytest.approx([psi_to_pa(23), psi_to_pa(26)], abs=1)
    tyres = _ini(out, "tyres.ini")
    assert [float(tyres[s]["PRESSURE_STATIC"]) for s in ("FRONT", "REAR")] == [23, 26]
    assert [float(tyres[s]["RIM_RADIUS"]) for s in ("FRONT", "REAR")] == [0.283, 0.27]


def test_drivetrain(trip) -> None:
    svj, out = trip
    box = svj["powertrain"]["gearbox"]
    assert box["shift_up_time"] == 0.1 and box["reverse_ratios"] == [3.818]
    dt = _ini(out, "drivetrain.ini")
    assert dt["TRACTION"]["TYPE"] == "AWD" and "REAR_BIAS" not in dt["TRACTION"]
    g = dt["GEARBOX"]
    assert [float(g[k]) for k in ("CHANGE_UP_TIME", "CHANGE_DN_TIME", "AUTO_CUTOFF_TIME", "SUPPORTS_SHIFTER",
                                  "VALID_SHIFT_RPM_WINDOW")] == [100, 150, 130, 0, 800]
    assert float(dt["GEARS"]["GEAR_R"]) == -3.818
    source = parse_ini(FILES["drivetrain.ini"])
    for section in ("AWD", "DIFFERENTIAL", "CLUTCH", "DOWNSHIFT_PROFILE"):
        for key, value in source[section].items():
            assert float(dt[section][key]) == pytest.approx(float(value)), (section, key)


def test_wings_keep_name_index_tables_and_size(trip) -> None:
    svj, out = trip
    aero, source = _ini(out, "aero.ini"), parse_ini(FILES["aero.ini"])
    assert "BODY" not in aero                     # the car has no [BODY]: none is invented
    for wing in ("WING_0", "WING_1"):
        for key in ("NAME", "CHORD", "SPAN", "ANGLE", "CL_GAIN", "CD_GAIN", "LUT_AOA_CL", "LUT_AOA_CD",
                    "LUT_GH_CL", "ZONE_FRONT_CL"):
            assert aero[wing][key] == source[wing][key], (wing, key)
        assert _vec(aero[wing]["POSITION"]) == pytest.approx(_vec(source[wing]["POSITION"]))
    for name in ("body_cd.lut", "rear_cl.lut", "gh.lut"):
        assert parse_lut((out / name).read_text()) == parse_lut(FILES[name])
    parts = {c["name"]: c for c in svj["aerodynamics"]["components"]}
    assert set(parts) == {"BODY", "REAR"}
    assert parts["BODY"]["coefficients"]["Cd"] == pytest.approx(0.55 * 0.46)      # gain x LUT(ANGLE)
    assert parts["REAR"]["coefficients"]["Cl"] == pytest.approx(-1.6 * 0.22)      # downforce is negative


def test_non_ac_wing_gets_tables(tmp_path) -> None:
    from ac_writers import aero_ini
    doc = SimpleNamespace(
        assetto=None, metadata=SimpleNamespace(source_format="other"),
        aerodynamics=SimpleNamespace(reference={"frontal_area": 2.0}, global_coefficients={"Cd": 0.3}, coefficients={},
                                     components=[{"name": "wing", "type": "wing", "position": [-2, 0, -1],
                                                  "coefficients": {"Cd": 0.02, "Cl": -0.3}}]))
    wing = parse_ini(aero_ini.write(doc, tmp_path).read_text())["WING_0"]
    assert float(wing["CHORD"]) * float(wing["SPAN"]) == 2.0
    assert parse_lut((tmp_path / wing["LUT_AOA_CL"]).read_text())[0][1] == 0.3


def test_wing_table_reference_cannot_leave_data() -> None:
    from ac_writers.aero_ini import _lut_name
    assert _lut_name("sub/a.lut") == "sub/a.lut" and _lut_name("a") == "a.lut"
    assert _lut_name("../a.lut") is None and _lut_name("C:/a.lut") is None and _lut_name("car.ini") is None


# ---- untrusted names ------------------------------------------------------ #

def test_animation_name_stays_in_animations(tmp_path, monkeypatch) -> None:
    monkeypatch.setattr(ksanim_writer, "movable_parts",
                        lambda doc: [{"node": "n", "body": "b", "animation": "../../evil"}])
    monkeypatch.setattr(ksanim_writer, "_frames", lambda *a, **k: np.zeros((2, 10), "f4"))
    out = tmp_path / "car" / "animations"
    files, _ = ksanim_writer.write(None, {"n": {"name": "N"}}, out, [0, 0, 0])
    assert [f.parent for f in files] == [out]
    assert [p for p in tmp_path.rglob("*.ksanim")] == files


@pytest.mark.parametrize("folder", ["..", "."])
def test_archive_car_named_dots_is_refused(tmp_path, folder) -> None:
    archive = tmp_path / "bad.zip"
    with zipfile.ZipFile(archive, "w") as zf:
        zf.writestr(f"x/{folder}/data/car.ini", "[BASIC]")
    assert car_archives.list_archive_cars(archive) == []
    car = car_archives.ArchiveCar(archive, f"x/{folder}/", folder, True, False)
    with pytest.raises(ValueError):
        car_archives.extract_car(car, tmp_path / "out" / "dest")
    assert not (tmp_path / "out" / "data").exists()


@pytest.mark.parametrize("uri", ["../secret.bin", "%2e%2e/secret.bin", "..\\secret.bin", "/etc/passwd",
                                 "file:///x", "C:/x"])
def test_asset_uris_stay_in_their_folder(tmp_path, uri) -> None:
    assert gltf2usd.local_path(tmp_path / "asset", uri) is None


def test_mesh_loaders_do_not_read_outside(tmp_path) -> None:
    (tmp_path / "secret.bin").write_bytes(struct.pack("<9f", *range(9)))
    asset = tmp_path / "asset"
    asset.mkdir()
    gltf = {"asset": {"version": "2.0"}, "buffers": [{"uri": "%2e%2e/secret.bin", "byteLength": 36}]}
    (asset / "m.gltf").write_text(json.dumps(gltf))
    with pytest.raises(mesh_scene.SceneError):
        mesh_scene.load_gltf(asset / "m.gltf")
    with pytest.raises(gltf2usd.ConvertError):
        gltf2usd._buffers(gltf, None, str(asset))
    (tmp_path / "out.glb").write_bytes(b"x")
    assert pack_car._mesh_candidates(SimpleNamespace(
        raw={"assets": {"meshes": [{"uri": "../out.glb"}]}}, source_path=asset / "a.svj.json")) == []


def test_controller_names_and_table_refs_are_bare(tmp_path) -> None:
    doc = SimpleNamespace(assetto=SimpleNamespace(controls={
        "../../x": {"controllers": [{"lut_ref": "../../evil.lut", "lut": [[0, 1]]}]}}, raw={}))
    out = tmp_path / "car" / "data"
    written = ctrl_files.write(doc, out)
    assert written and all(p.parent == out for p in written)


def test_locked_preview_does_not_fail_the_car(tmp_path, monkeypatch) -> None:
    car = tmp_path / "testcar"
    (car / "data").mkdir(parents=True)
    (car / "skins" / "a").mkdir(parents=True)
    (car / "skins" / "a" / "preview.jpg").write_bytes(b"jpg")
    for name, text in FILES.items():
        (car / "data" / name).write_text(text, encoding="utf-8")

    def locked(*a, **k):
        raise PermissionError(13, "Permission denied")
    monkeypatch.setattr(batch_convert.shutil, "copyfile", locked)
    monkeypatch.setattr(batch_convert.shutil, "copy2", locked)
    monkeypatch.setattr(converter, "_KN5_AVAILABLE", False)
    res = batch_convert.convert_one({"src": car, "car_out": tmp_path / "out", "include_plots": False,
                                     "convert_glb": False, "include_skins": False, "mesh_sub": "meshes",
                                     "include_damage": False, "highest_lod_only": True})
    assert res["status"] == "ok", res["error"]
    assert any("Thumbnail not copied" in line for line in res["ui"])


# ---- batch SVJ -> AC ------------------------------------------------------ #

def test_batch_keeps_same_named_files_apart_and_zips_each_once(tmp_path) -> None:
    mx5 = HERE.parent / "examples" / "mx5_nd_club.svj.json"
    src = tmp_path / "cars"
    for sub in ("one", "two"):
        (src / sub).mkdir(parents=True)
        (src / sub / "car.svj.json").write_bytes(mx5.read_bytes())
    result = svj_to_ac.convert_batch(src, tmp_path / "out", include_mesh=False)
    assert result.success and result.summary["succeeded"] == 2
    names = zipfile.ZipFile(result.zip_path).namelist()
    assert len(names) == len(set(names)) and not [n for n in names if n.endswith(".zip")]
    cars = [n for n in names if n.endswith("data/car.ini")]
    assert sorted(n.split("/")[1] for n in cars) == ["one__car", "two__car"]


# ---- suspension travel ---------------------------------------------------- #

def _susp(tmp_path, monkeypatch, limit: float):
    seen = []

    def poses(raw, sid, ts):
        if max(abs(ts)) > limit + 1e-9:
            raise ValueError("does not close")
        seen.append(list(ts))
        return {i: {"u": (np.eye(3), (0.0, 0.0, -float(t)))} for i, t in enumerate(ts)}
    monkeypatch.setattr(ksanim_writer, "_susp_poses", poses)
    monkeypatch.setattr(ksanim_writer, "suspension_parts",
                        lambda doc: [{"station": "FL", "corner": "LF", "body": "u", "node": "n", "name": "SUSP_LF"}])
    eye = np.eye(4)
    files, notes = ksanim_writer.write_suspension(SimpleNamespace(raw={}), {"n": {"name": "SUSP_LF", "world": eye,
                                                  "parent": eye}}, tmp_path, [0, 0, -0.4])
    return files, notes, seen


def test_suspension_animation_has_an_exact_static_frame(tmp_path, monkeypatch) -> None:
    files, _, seen = _susp(tmp_path, monkeypatch, 0.04)
    assert files and len(seen[-1]) == 101 and seen[-1][50] == 0.0


def test_suspension_range_is_reduced_not_dropped(tmp_path, monkeypatch) -> None:
    files, notes, seen = _susp(tmp_path, monkeypatch, 0.025)
    assert files and max(seen[-1]) == pytest.approx(0.024) and any("does not close" in n for n in notes)


# ---- glTF -> USD animation ------------------------------------------------ #

def test_cubicspline_rest_pose_and_matrix_nodes(tmp_path) -> None:
    pytest.importorskip("pxr")
    from pxr import Usd, UsdGeom
    times = struct.pack("<2f", 0.0, 1.0)
    keys = [(9, 9, 9), (1, 0, 0), (9, 9, 9), (9, 9, 9), (2, 0, 0), (9, 9, 9)]     # in, value, out
    values = b"".join(struct.pack("<3f", *k) for k in keys)
    (tmp_path / "a.bin").write_bytes(times + values)
    matrix = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 5, 6, 7, 1]
    gltf = {"asset": {"version": "2.0"}, "scene": 0, "scenes": [{"nodes": [0]}],
            "nodes": [{"name": "door", "matrix": matrix}],
            "buffers": [{"uri": "a.bin", "byteLength": 80}],
            "bufferViews": [{"buffer": 0, "byteOffset": 0, "byteLength": 8},
                            {"buffer": 0, "byteOffset": 8, "byteLength": 72}],
            "accessors": [{"bufferView": 0, "componentType": 5126, "count": 2, "type": "SCALAR"},
                          {"bufferView": 1, "componentType": 5126, "count": 6, "type": "VEC3"}],
            "animations": [{"samplers": [{"input": 0, "output": 1, "interpolation": "CUBICSPLINE"}],
                            "channels": [{"sampler": 0, "target": {"node": 0, "path": "translation"}}]}]}
    (tmp_path / "a.gltf").write_text(json.dumps(gltf))
    gltf2usd.convert(str(tmp_path / "a.gltf"), str(tmp_path / "a.usda"), animate={"door"})
    stage = Usd.Stage.Open(str(tmp_path / "a.usda"))
    op = UsdGeom.Xformable(stage.GetPrimAtPath("/Root/door")).GetOrderedXformOps()[0]
    assert tuple(op.Get()) == (5, 6, 7)                                    # default: the node's own pose
    assert [tuple(op.Get(t)) for t in (0, 30, 31)] == [(1, 0, 0), (2, 0, 0), (5, 6, 7)]


# ---- project configuration ------------------------------------------------ #

def test_pytest_from_the_root_searches_only_the_tests() -> None:
    ini = (ROOT / "pytest.ini").read_text(encoding="utf-8")
    assert "testpaths = test_*.py svj_to_ac/tests" in ini


def test_batch_output_is_ignored_and_sources_are_not() -> None:
    import subprocess
    paths = ["batch_failed_x.log", "batch_summary.csv", "some_car/some_car.svj.json",
             "svj_to_ac/new.py", "converter.py", "docs/new.md"]
    try:
        run = subprocess.run(["git", "-c", "safe.directory=*", "check-ignore", "--no-index", *paths],
                             cwd=ROOT, capture_output=True, text=True)
    except OSError:
        pytest.skip("git is not installed")
    if run.returncode not in (0, 1):
        pytest.skip("not a git checkout")
    assert run.stdout.split() == paths[:3]


def test_compounds_are_named_as_ac_names_them_and_keep_their_rim_radius(tmp_path) -> None:
    """[FRONT] then [FRONT_1]; a RIM_RADIUS far from the marked nominal rim is still AC's."""
    from ac_writers import tyres_ini
    sets = {f"tire_{axle}{s}": {"dimensions": {"section_width": 0.2, "overall_diameter": 0.62},
                                "rim": {"diameter": 0.4064}, "pressure": psi_to_pa(p)}
            for axle in ("front", "rear") for s, p in (("", 23), ("_1", 27))}
    ext = {k: {"rim_radius": 0.2413, "rim_diameter": 0.4064} for k in sets}
    doc = SimpleNamespace(assetto=SimpleNamespace(raw={"tyres": ext}), tires=SimpleNamespace(sets=sets),
                          chassis=SimpleNamespace(mass_total=None), suspension=SimpleNamespace(corners={}))
    data = tmp_path / "car" / "data"          # the writer logs beside data/
    data.mkdir(parents=True)
    ini = parse_ini(tyres_ini.write(doc, data).read_text())
    assert {"FRONT", "FRONT_1", "REAR", "REAR_1"} <= set(ini) and "FRONT_0" not in ini
    assert [float(ini[s]["PRESSURE_STATIC"]) for s in ("FRONT", "FRONT_1")] == [23, 27]
    assert float(ini["FRONT"]["RIM_RADIUS"]) == 0.2413


def test_the_first_compound_is_not_lost_beside_numbered_ones() -> None:
    from ac_parsers import detect_tyre_compounds
    assert detect_tyre_compounds({"FRONT": {}, "REAR": {}, "FRONT_1": {}, "REAR_1": {}}) == [
        ("FRONT", "REAR"), ("FRONT_1", "REAR_1")]
    assert detect_tyre_compounds({"FRONT_0": {}, "REAR_0": {}}) == [("FRONT_0", "REAR_0")]

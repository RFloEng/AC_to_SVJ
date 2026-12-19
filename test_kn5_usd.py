"""KN5 -> USD straight from the KN5 (synthetic files only, no AC content)."""
from __future__ import annotations

import sys
import tempfile
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parent))

pxr = pytest.importorskip("pxr")
from pxr import Usd, UsdGeom, UsdShade  # noqa: E402

import kn5_reader as K  # noqa: E402
import kn5_usd as U  # noqa: E402
import test_animations as TA  # noqa: E402
import test_kn5_export as T  # noqa: E402


def _stage(path: Path):
    return Usd.Stage.Open(str(path))


def _meshes(stage):
    return [p for p in stage.Traverse() if p.IsA(UsdGeom.Mesh)]


def test_usd_is_written_without_the_glb_exporter(monkeypatch):
    """The USD is its own conversion: it must not go through kn5_to_glb."""
    def boom(*a, **k):
        raise AssertionError("the USD export went through the GLB exporter")
    monkeypatch.setattr(K, "kn5_to_glb", boom)
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        kn5 = T._make_car(root, T._SKINS)
        rep: dict = {}
        out = U.kn5_to_usd(kn5, root / "car.usdz", skins=K._find_skins(root), report=rep)
        st = _stage(out)
        assert UsdGeom.GetStageUpAxis(st) == "Y" and UsdGeom.GetStageMetersPerUnit(st) == 1.0
        assert len(_meshes(st)) == 3 == rep["meshes"]
        assert rep["triangles"] == 4                      # 1 + 2 + 1


def test_same_mesh_counts_as_the_glb_route():
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        kn5 = T._make_car(root, T._SKINS)
        g: dict = {}
        K.kn5_to_glb(kn5, skins=K._find_skins(root), report=g)
        u: dict = {}
        U.kn5_to_usd(kn5, root / "car.usdc", skins=K._find_skins(root), report=u)
        for k in ("meshes", "triangles", "bbox_min", "bbox_max", "variants_dropped"):
            assert g[k] == u[k], k


def test_tangents_and_original_uvs_are_kept():
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        tree = T.N("ROOT", children=[T.N("BODY", "mesh", material=0)])
        kn5 = root / "car.kn5"
        kn5.write_bytes(T.make_kn5(tree, materials=[("M", "ksPerPixel_UVMult", {"diffuseMult": 4.0},
                                                      {"txDiffuse": "t.png"})],
                                   textures=[("t.png", T.noisy_png())]))
        U.kn5_to_usd(kn5, root / "car.usdc", default_skin="none")
        st = _stage(root / "car.usdc")
        mesh = UsdGeom.Mesh(_meshes(st)[0])
        pv = UsdGeom.PrimvarsAPI(mesh)
        tan = pv.GetPrimvar("tangents").Get()
        assert len(tan) == 3 and len(tan[0]) == 4 and tan[0][3] == 1.0       # xyz + handedness
        uv = pv.GetPrimvar("st").Get()
        assert [tuple(round(c, 4) for c in v) for v in uv] == [(0.0, 1.0), (1.0, 1.0), (0.0, 0.0)]
        # the tiling is a transform in the material, not baked into the numbers
        scale = [p for p in st.Traverse() if p.GetName().startswith("stScale_")]
        assert scale and tuple(UsdShade.Shader(scale[0]).GetInput("scale").Get()) == (4.0, 4.0)


def test_material_parameters_are_carried():
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        tree = T.N("ROOT", children=[T.N("BODY", "mesh", material=0)])
        kn5 = root / "car.kn5"
        kn5.write_bytes(T.make_kn5(tree, materials=[("PAINT", "ksPerPixel",
                                                      {"ksAmbient": 0.3, "sunSpecular": 20.0,
                                                       "fresnelMaxLevel": 0.6}, {})]))
        U.kn5_to_usd(kn5, root / "car.usdc")
        st = _stage(root / "car.usdc")
        mat = next(p for p in st.Traverse() if p.IsA(UsdShade.Material))
        assert mat.GetAttribute("ac:shader").Get() == "ksPerPixel"
        assert abs(mat.GetAttribute("ac:ksAmbient").Get() - 0.3) < 1e-6
        sh = UsdShade.Shader(mat.GetChild("Surface"))
        assert sh.GetInput("clearcoat").Get() == 1.0            # sunSpecular 20 -> full lacquer
        assert sh.GetInput("ior").Get() > 1.0                   # the Fresnel cap


def test_node_names_and_skin_variants():
    with tempfile.TemporaryDirectory() as t:
        root = Path(t)
        kn5 = T._make_car(root, T._SKINS)
        U.kn5_to_usd(kn5, root / "car.usdc", skins=K._find_skins(root),
                     node_names={"BODY": "SVJ::body::shell"})
        st = _stage(root / "car.usdc")
        node = next(p for p in st.Traverse() if p.GetName() == "SVJ__body__shell")
        assert node.GetAttribute("svj:node").Get() == "SVJ::body::shell"
        assert node.GetAttribute("ac:name").Get() == "BODY"
        paint = next(p for p in st.Traverse() if p.GetName() == "EXT_CARPAINT")
        vs = paint.GetVariantSets().GetVariantSet("skin")
        assert set(vs.GetVariantNames()) == {"default", "blue", "red"}


def test_animation_windows_are_time_samples():
    with tempfile.TemporaryDirectory() as t:
        car = TA._car_with_door(Path(t))
        anims = __import__("ksanim").load_car_animations(car)
        rep: dict = {}
        U.kn5_to_usd(car / "car.kn5", Path(t) / "door.usdc", animations=anims, report=rep)
        st = _stage(Path(t) / "door.usdc")
        door = next(p for p in st.Traverse() if p.GetName() == "DOOR")
        orient = [a for a in door.GetAttributes() if a.GetName().endswith("orient")][0]
        assert len(orient.GetTimeSamples()) > 2
        win = st.GetRootLayer().customLayerData["svj"]["animations"]
        assert "car_door" in win and win["car_door"]["start"] == 0
        assert rep["animations"] == {"car_door": ["DOOR"]}

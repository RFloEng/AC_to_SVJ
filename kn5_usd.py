"""
KN5 -> OpenUSD, straight from the parsed KN5 (not through a GLB).

A conversion always loses something, so the USD is built from the KN5 itself and never from
the glTF export: whatever the glTF model has no place for (the tangents, the original UVs, the
material's own parameters, the detail and damage textures) can still go into the USD.

What the file carries (SVJ spec 22.10):

* metersPerUnit = 1, upAxis = Y, the same frame as the GLB export (placement, ground alignment,
  the 180 degree turn that takes AC's axes to the export frame);
* one Xform per KN5 node with its matrix; a node renamed to ``SVJ::category::id`` becomes the
  prim ``SVJ__category__id`` with ``svj:node`` and, always, ``ac:name`` (the KN5 name);
* every mesh as a UsdGeomMesh: points, normals, the ORIGINAL UVs as ``st`` (the tiling the
  shader asks for goes into a UsdTransform2d, not into the numbers) and the tangents as the
  ``tangents`` primvar (xyz + handedness);
* each KN5 material as a UsdPreviewSurface (diffuse with the paint tint, normal map, roughness
  from the Blinn exponent, opacity or cut-out, clearcoat for paint, the Fresnel cap as ior) plus
  ``ac:*`` attributes with every parameter the KN5 holds, and the detail / damage textures as
  texture shaders nothing reads;
* the skins as a ``skin`` variant set on each material that changes with the livery;
* the doors, wipers and other animated nodes as time samples, one window per animation, listed
  in the layer's ``svj.animations``.

Needs ``usd-core`` (pip install usd-core).
"""

from __future__ import annotations

import io
import math
import os
import re
import shutil
import tempfile
from pathlib import Path
from typing import Optional

import numpy as np

from kn5_reader import (
    CHASSIS_GROUP, EncryptedKn5Error, ENCRYPTED_KN5_HELP, Kn5Material, Kn5Node,
    _CORNER_PREFIXES, _ac_to_three, _dds_to_png, _decompose_gltf_matrix, _export_frame,
    _find_skins, _is_uvmult_shader, _is_variant_name, _load_skin_tex, _mat4_ac_to_three,
    _resolve_placement, _walk_names, blinn_to_roughness, damage_texture_names, detail_tint,
    find_car_kn5_lods, has_crash_normal, is_encrypted_kn5, lowres_twins, parse_kn5,
    resolve_car_kn5,
)


def _safe(name: str, fallback: str = "x") -> str:
    s = re.sub(r"[^A-Za-z0-9_]", "_", name or "") or fallback
    return s if re.match(r"[A-Za-z_]", s) else "_" + s


def _unique(base: str, taken: set) -> str:
    cand, k = base, 2
    while cand in taken:
        cand, k = f"{base}_{k}", k + 1
    taken.add(cand)
    return cand


def _prim_name(name: str, fallback: str, taken: set) -> str:
    m = re.match(r"^SVJ::([a-z]+)::(.+)$", name or "")
    base = _safe(f"SVJ__{m.group(1)}__{m.group(2)}" if m else name, fallback)
    return _unique(base, taken)


def _drop_alpha(data: bytes) -> bytes:
    """PNG without its alpha channel (an opaque material often has an empty one, which some
    importers read as straight alpha and then lose the colour).  Unchanged without PIL."""
    try:
        from PIL import Image
        im = Image.open(io.BytesIO(data))
        if im.mode not in ("RGBA", "LA", "PA"):
            return data
        out = io.BytesIO()
        im.convert("RGB").save(out, "PNG")
        return out.getvalue()
    except Exception:                                           # noqa: BLE001
        return data


def kn5_to_usd(
    path: Path,
    output_path: Path,
    embed_textures: bool = True,
    skins: Optional[list] = None,
    keep_variants: bool = False,
    default_skin: Optional[str] = "first",
    node_names: Optional[dict] = None,
    include_damage_textures: bool = False,
    ground_align: bool = True,
    placement: Optional[dict] = None,
    report: Optional[dict] = None,
    animations: Optional[dict] = None,
    anim_fps: float = 30.0,
    root_name: str = "Car",
) -> Path:
    """Write ``path`` (a .kn5) as the USD file ``output_path`` (.usdz, .usdc, .usd or .usda).

    The parameters are those of :func:`kn5_reader.kn5_to_glb`.  Returns ``output_path``."""
    try:
        from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, UsdUtils, Vt
    except ImportError:
        raise ImportError("the KN5 -> USD export needs the usd-core library (pip install usd-core)")

    path, output_path = Path(path), Path(output_path)
    if is_encrypted_kn5(path):
        raise EncryptedKn5Error(f"{path.name}: " + ENCRYPTED_KN5_HELP)
    model = parse_kn5(path, geometry=True)
    placement_T, placement_pitch, placement_source, placement_info = _resolve_placement(model, placement)

    ext = output_path.suffix.lower()
    work = Path(tempfile.mkdtemp(prefix="kn5_usd_"))
    try:
        stage_path = work / (output_path.stem + (".usda" if ext == ".usda" else ".usdc"))
        if ext in (".usd", ".usdc", ".usda"):
            stage_path = output_path
        tex_dir = stage_path.parent / (stage_path.stem + "_tex")
        stage = Usd.Stage.CreateNew(str(stage_path))
        UsdGeom.SetStageMetersPerUnit(stage, 1.0)
        UsdGeom.SetStageUpAxis(stage, "Y")
        layer_svj: dict = {"converted_from": path.name, "tool": "kn5_usd.py"}
        stage.GetRootLayer().customLayerData = {"svj": layer_svj}
        root = UsdGeom.Xform.Define(stage, "/" + root_name)
        stage.SetDefaultPrim(root.GetPrim())
        mat_scope = UsdGeom.Scope.Define(stage, f"/{root_name}/Materials")

        stats = {"transforms": 0, "meshes": 0, "tris": 0, "bmin": None, "bmax": None, "nodes": 0}

        # ---- textures -------------------------------------------------------------------
        files: dict[str, Optional[str]] = {}       # key -> relative asset path
        bimodal: dict[str, bool] = {}              # key -> alpha is a cut-out mask
        used_files: set[str] = set()
        skip_tex = set() if include_damage_textures else damage_texture_names(model)
        damage_skipped = 0

        def write_image(key: str, raw: Optional[bytes], opaque: bool) -> Optional[str]:
            """The file (relative asset path) of image ``raw``; one file per (key, opaque)."""
            fk = f"{key}|{'o' if opaque else 'a'}"
            if fk in files:
                return files[fk]
            if not raw:
                files[fk] = None
                return None
            data, ext_ = raw, ".png"
            if raw[:4] == b"DDS ":
                try:
                    data, bim = _dds_to_png(raw)
                    if bim is not None:
                        bimodal[key] = bim
                except Exception:                                  # noqa: BLE001
                    files[fk] = None
                    return None
            elif raw[:3] == b"\xff\xd8\xff":
                ext_ = ".jpg"
            if opaque and ext_ == ".png":
                data = _drop_alpha(data)
            tex_dir.mkdir(parents=True, exist_ok=True)
            stem = _safe(os.path.splitext(key.replace("/", "_"))[0], "tex")
            name = _unique(stem, used_files) + ext_
            (tex_dir / name).write_bytes(data)
            files[fk] = "./" + tex_dir.name + "/" + name
            return files[fk]

        blobs = {t.name: t.data for t in model.textures}
        base_skin = None
        if embed_textures and skins and default_skin != "none":
            if default_skin in (None, "first"):
                base_skin = skins[0]
            else:
                base_skin = next((s for s in skins if s[0].lower() == default_skin.lower()), None)
                if base_skin is None:
                    raise ValueError(f"No skin {default_skin!r}; have: " + ", ".join(n for n, _ in skins))

        skin_tint_cache: dict = {}

        def paint(mat: Kn5Material, skin):
            """(diffuse key, raw bytes, tint) of a material under a skin (None = embedded)."""
            tx = mat.tx_diffuse
            sname, sdir = skin if skin else (None, None)
            key, raw = tx, (blobs.get(tx) if tx else None)
            if sdir is not None and tx:
                r = _load_skin_tex(sdir, tx)
                if r is not None:
                    key, raw = f"{sname}/{tx}", r
            tint = None
            td = mat.tx_detail
            if td and mat.use_detail:
                k = (sname, td)
                if k not in skin_tint_cache:
                    r = _load_skin_tex(sdir, td) if sdir is not None else None
                    skin_tint_cache[k] = detail_tint(r if r is not None else blobs.get(td))
                tint = skin_tint_cache[k]
            return key, raw, tint

        # ---- materials ------------------------------------------------------------------
        mat_prims: list = []
        mat_taken: set = set()
        mat_info: list = []                        # (diffuse reader prim, material, tint)

        def new_input(sh, name, typ, value):
            sh.CreateInput(name, typ).Set(value)

        def tex_shader(mat_path: str, tag: str, file: str, srgb: bool, st_name="st", scale_uv=None):
            """A UsdUVTexture fed by the ``st`` primvar (through a UsdTransform2d when the shader
            tiles the map); returns the texture shader."""
            st = UsdShade.Shader.Define(stage, f"{mat_path}/stReader_{tag}")
            st.CreateIdAttr("UsdPrimvarReader_float2")
            st.CreateInput("varname", Sdf.ValueTypeNames.String).Set(st_name)
            st.CreateOutput("result", Sdf.ValueTypeNames.Float2)
            src = st
            if scale_uv is not None and abs(scale_uv - 1.0) > 1e-6:
                tr = UsdShade.Shader.Define(stage, f"{mat_path}/stScale_{tag}")
                tr.CreateIdAttr("UsdTransform2d")
                tr.CreateInput("in", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
                tr.CreateInput("scale", Sdf.ValueTypeNames.Float2).Set(Gf.Vec2f(scale_uv, scale_uv))
                tr.CreateOutput("result", Sdf.ValueTypeNames.Float2)
                src = tr
            tx = UsdShade.Shader.Define(stage, f"{mat_path}/tex_{tag}")
            tx.CreateIdAttr("UsdUVTexture")
            tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(file))
            tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if srgb else "raw")
            tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set("repeat")
            tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set("repeat")
            tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(src.ConnectableAPI(), "result")
            return tx

        def custom(prim, name, typ, value):
            prim.CreateAttribute(name, typ, custom=True).Set(value)

        for mi, m in enumerate(model.materials):
            mname = _unique(_safe(m.name, f"mat_{mi}"), mat_taken)
            mpath = f"/{root_name}/Materials/{mname}"
            mat = UsdShade.Material.Define(stage, mpath)
            sh = UsdShade.Shader.Define(stage, f"{mpath}/Surface")
            sh.CreateIdAttr("UsdPreviewSurface")
            mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
            prim = mat.GetPrim()
            # the material as the KN5 has it
            for k, t, v in (("shader", Sdf.ValueTypeNames.String, m.shader),
                            ("blendMode", Sdf.ValueTypeNames.Int, int(m.blend_mode)),
                            ("ksAmbient", Sdf.ValueTypeNames.Float, float(m.ks_ambient)),
                            ("ksDiffuse", Sdf.ValueTypeNames.Float, float(m.ks_diffuse)),
                            ("ksSpecular", Sdf.ValueTypeNames.Float, float(m.ks_specular)),
                            ("ksSpecularEXP", Sdf.ValueTypeNames.Float, float(m.ks_specular_exp)),
                            ("diffuseMult", Sdf.ValueTypeNames.Float, float(m.diffuse_mult)),
                            ("useDetail", Sdf.ValueTypeNames.Bool, bool(m.use_detail)),
                            ("detailUVMultiplier", Sdf.ValueTypeNames.Float, float(m.detail_uv_mult)),
                            ("normalUVMultiplier", Sdf.ValueTypeNames.Float, float(m.normal_uv_mult)),
                            ("fresnelMaxLevel", Sdf.ValueTypeNames.Float, float(m.fresnel_max)),
                            ("sunSpecular", Sdf.ValueTypeNames.Float, float(m.sun_specular)),
                            ("sunSpecularEXP", Sdf.ValueTypeNames.Float, float(m.sun_specular_exp))):
                custom(prim, f"ac:{k}", t, v)
            for k, v in (("txDiffuse", m.tx_diffuse), ("txNormal", m.tx_normal), ("txDetail", m.tx_detail),
                         ("txNormalDetail", m.tx_normal_detail), ("txDamage", m.tx_damage),
                         ("txDamageMask", m.tx_damage_mask)):
                if v:
                    custom(prim, f"ac:{k}", Sdf.ValueTypeNames.String, v)

            key, raw, tint = paint(m, base_skin)
            has_tex = bool(embed_textures and raw)
            dfile = write_image(key, raw, opaque=m.blend_mode == 0) if has_tex else None
            alpha_mode = "OPAQUE"
            if m.blend_mode == 256:
                alpha_mode = "MASK"
            elif m.blend_mode == 1:
                alpha_mode = "MASK" if (dfile and bimodal.get(key, False)) else "BLEND"
            if dfile:
                factor = (list(tint) + [1.0]) if tint else [1.0, 1.0, 1.0, 1.0]
                uvs_ = float(m.diffuse_mult) if (_is_uvmult_shader(m.shader) and m.diffuse_mult > 1.0) else None
                tx = tex_shader(mpath, "diffuse", dfile, True, scale_uv=uvs_)
                if any(abs(c - 1.0) > 1e-6 for c in factor):
                    tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*[float(c) for c in factor]))
                out = tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
                sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).ConnectToSource(out)
                diffuse_reader = tx
            else:
                bright = 1.0 if _is_uvmult_shader(m.shader) else m.diffuse_mult
                v = max(0.05, m.ks_diffuse * bright)
                sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(v, v, v))
                diffuse_reader = None
            if alpha_mode == "OPAQUE":
                sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
            elif diffuse_reader is not None:
                sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).ConnectToSource(
                    diffuse_reader.CreateOutput("a", Sdf.ValueTypeNames.Float))
            else:
                sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0)
            if alpha_mode == "MASK":
                sh.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(0.5)
            sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(0.0)
            sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(
                round(blinn_to_roughness(m.ks_specular_exp, m.ks_specular), 4))
            if (embed_textures and m.tx_normal and m.tx_normal in blobs
                    and (include_damage_textures or not has_crash_normal(m))):
                nf = write_image(m.tx_normal, blobs[m.tx_normal], opaque=True)
                if nf:
                    nt = tex_shader(mpath, "normal", nf, False)
                    nt.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
                    nt.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
                    sh.CreateInput("normal", Sdf.ValueTypeNames.Normal3f).ConnectToSource(
                        nt.CreateOutput("rgb", Sdf.ValueTypeNames.Float3))
            if m.fresnel_max > 0.0:
                r = (0.04 * max(min(float(m.fresnel_max), 1.0), 0.0)) ** 0.5
                sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(round((1.0 + r) / (1.0 - r), 4))
            if m.sun_specular > 0.0:
                sx = max(m.sun_specular_exp, 1.0)
                sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(round(min(m.sun_specular / 20.0, 1.0), 4))
                sh.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(
                    round(min(max((2.0 / (sx + 2.0)) ** 0.5, 0.02), 1.0), 4))
            # the maps nothing in a preview surface reads: kept as texture shaders, wired to nothing
            if embed_textures:
                extras = [("detail", m.tx_detail if tint is None else None, "detailUV", float(m.detail_uv_mult)),
                          ("normalDetail", m.tx_normal_detail, None, float(m.normal_uv_mult))]
                if include_damage_textures:
                    extras += [("damage", m.tx_damage, None, 1.0), ("damageMask", m.tx_damage_mask, None, 1.0)]
                for tag, tname, _, uvm in extras:
                    if tname and tname in blobs and tname not in skip_tex:
                        f = write_image(tname, blobs[tname], opaque=False)
                        if f:
                            ex = tex_shader(mpath, f"ac_{tag}", f, False, scale_uv=uvm)
                            custom(ex.GetPrim(), "ac:role", Sdf.ValueTypeNames.String, tag)
            mat_prims.append(mat)
            mat_info.append((mat, sh, diffuse_reader, (key, tint), mpath))

        # skins: one `skin` variant set on every material the livery changes
        variants_made = 0
        if embed_textures and skins:
            for mi, m in enumerate(model.materials):
                mat, sh, reader, base_paint, mpath = mat_info[mi]
                if reader is None:
                    continue
                per_skin = {}
                for sname, sdir in skins:
                    key, raw, tint = paint(m, (sname, sdir))
                    if (key, tint) == base_paint or not raw:
                        continue
                    f = write_image(key, raw, opaque=m.blend_mode == 0)
                    if f:
                        per_skin[sname] = (f, tint)
                if not per_skin:
                    continue
                vs = mat.GetPrim().GetVariantSets().AddVariantSet("skin")
                vs.AddVariant("default")
                taken_v = {"default"}
                for sname, sdir in skins:
                    vname = _unique(_safe(sname, "skin"), taken_v)
                    vs.AddVariant(vname)
                    vs.SetVariantSelection(vname)
                    with vs.GetVariantEditContext():
                        f, tint = per_skin.get(sname, (None, None))
                        if f:
                            reader.GetInput("file").Set(Sdf.AssetPath(f))
                            fac = (list(tint) + [1.0]) if tint else [1.0, 1.0, 1.0, 1.0]
                            reader.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
                                Gf.Vec4f(*[float(c) for c in fac]))
                vs.SetVariantSelection("default")
                variants_made += 1

        # ---- scene ----------------------------------------------------------------------
        rename = dict(node_names or {})
        chassis_group = rename.pop(CHASSIS_GROUP, None)
        used_names: set[str] = set()
        lowres = (set() if keep_variants or model.root is None else lowres_twins(_walk_names(model.root)))
        dropped = 0
        windows: dict = {}
        cursor = 0
        anim_exported: dict[str, list[str]] = {}
        prim_of_ac: dict[str, str] = {}

        def usd_matrix(m_col: np.ndarray):
            """USD's row-vector matrix of a column-vector 4x4."""
            return Gf.Matrix4d(*[float(v) for v in m_col.T.reshape(-1)])

        def set_xform(x, m_col: np.ndarray):
            x.AddTransformOp().Set(usd_matrix(m_col))

        # the animation tracks, per KN5 node: translation / rotation / scale samples per window
        samples: dict[str, dict] = {}
        tracks_by_anim = animations or {}
        node_matrix = {}

        def collect_nodes(n: Kn5Node):
            if n.node_type == 1 and n.matrix:
                node_matrix.setdefault(n.name, n)
            for c in n.children:
                collect_nodes(c)
        if model.root is not None and tracks_by_anim:
            collect_nodes(model.root)
        for anim_name, tracks in tracks_by_anim.items():
            chans = []
            for nname, tr in tracks.items():
                n = node_matrix.get(nname)
                if n is None:
                    continue
                dec = _decompose_gltf_matrix(_mat4_ac_to_three(n.matrix))
                if dec is None:
                    continue
                quat = tr.quat * np.array([1.0, -1.0, -1.0, 1.0])
                quat = quat / np.linalg.norm(quat, axis=1, keepdims=True)
                for i in range(1, tr.frames):
                    if float(quat[i] @ quat[i - 1]) < 0:
                        quat[i] = -quat[i]
                pos = tr.pos * np.array([1.0, -1.0, -1.0])
                moving = []
                if np.ptp(quat, axis=0).max() > 1e-6:
                    moving.append(("rotation", quat))
                if np.ptp(pos, axis=0).max() > 1e-6:
                    moving.append(("translation", pos))
                if np.ptp(tr.scale, axis=0).max() > 1e-6:
                    moving.append(("scale", tr.scale))
                if moving:
                    chans.append((nname, dec, tr.frames, moving))
            if not chans:
                continue
            nfr = max(c[2] for c in chans) - 1
            for nname, dec, frames, moving in chans:
                d = samples.setdefault(nname, {"rest": dec, "rotation": [], "translation": [], "scale": []})
                for path_, arr in moving:
                    d[path_].extend((cursor + i, arr[i]) for i in range(frames))
                    rest = {"rotation": dec[1], "translation": dec[0], "scale": dec[2]}[path_]
                    d[path_].append((cursor + nfr + 1, rest))
            windows[anim_name] = {"start": cursor, "end": cursor + nfr}
            anim_exported[anim_name] = [c[0] for c in chans]
            cursor += nfr + 3

        chassis_path: list = []

        def process(n: Kn5Node, parent_path: str, taken: set, world: np.ndarray, top: bool = False):
            nonlocal dropped
            if not keep_variants and (_is_variant_name(n.name) or n.name in lowres):
                dropped += 1
                return
            new_name = rename.get(n.name)
            logical = None
            if new_name and new_name not in used_names:
                used_names.add(new_name)
                logical = new_name
            parent = parent_path
            if top and chassis_group and not (logical or n.name).startswith(_CORNER_PREFIXES):
                if not chassis_path:
                    gp = f"{parent_path}/{_prim_name(chassis_group, 'chassis', taken)}"
                    g = UsdGeom.Xform.Define(stage, gp)
                    custom(g.GetPrim(), "svj:node", Sdf.ValueTypeNames.String, chassis_group)
                    chassis_path.append(gp)
                    chassis_path.append(set())
                parent, taken = chassis_path[0], chassis_path[1]
            pname = _prim_name(logical or n.name, "node", taken)
            ppath = f"{parent}/{pname}"
            x = UsdGeom.Xform.Define(stage, ppath)
            prim = x.GetPrim()
            custom(prim, "ac:name", Sdf.ValueTypeNames.String, n.name)
            if logical:
                custom(prim, "svj:node", Sdf.ValueTypeNames.String, logical)
            prim_of_ac.setdefault(n.name, ppath)
            stats["nodes"] += 1
            world_here = world
            if n.node_type == 1 and n.matrix:
                m_col = np.array(_mat4_ac_to_three(n.matrix), dtype="f8").reshape(4, 4, order="F")
                world_here = world @ m_col
                stats["transforms"] += 1
                sm = samples.get(n.name)
                if sm:
                    t0, q0, s0 = sm["rest"]
                    top_, rop, sop = x.AddTranslateOp(), x.AddOrientOp(), x.AddScaleOp()
                    top_.Set(Gf.Vec3d(*[float(v) for v in t0]))
                    rop.Set(Gf.Quatf(float(q0[3]), float(q0[0]), float(q0[1]), float(q0[2])))
                    sop.Set(Gf.Vec3f(*[float(v) for v in s0]))
                    for tc, v in sm["translation"]:
                        top_.Set(Gf.Vec3d(*[float(c) for c in v]), tc)
                    for tc, v in sm["rotation"]:
                        rop.Set(Gf.Quatf(float(v[3]), float(v[0]), float(v[1]), float(v[2])), tc)
                    for tc, v in sm["scale"]:
                        sop.Set(Gf.Vec3f(*[float(c) for c in v]), tc)
                elif not np.allclose(m_col, np.eye(4)):
                    set_xform(x, m_col)
            elif n.node_type in (2, 3) and n.positions is not None:
                add_mesh(n, ppath, world)
            for c in n.children:
                process(c, ppath, set(), world_here, top=n is model.root)

        def add_mesh(n: Kn5Node, ppath: str, world: np.ndarray):
            pos = _ac_to_three(n.positions).astype("<f4")
            nrm = _ac_to_three(n.normals).astype("<f4")
            tan = np.concatenate([_ac_to_three(n.tangents[:, :3]), n.tangents[:, 3:4]], axis=1).astype("<f4")
            idx = n.indices.astype("<i4")
            ntri = len(idx) // 3
            stats["meshes"] += 1
            stats["tris"] += ntri
            if len(pos):
                wp = pos.astype("f8") @ world[:3, :3].T + world[:3, 3]
                lo, hi = wp.min(axis=0), wp.max(axis=0)
                stats["bmin"] = lo if stats["bmin"] is None else np.minimum(stats["bmin"], lo)
                stats["bmax"] = hi if stats["bmax"] is None else np.maximum(stats["bmax"], hi)
            mesh = UsdGeom.Mesh.Define(stage, f"{ppath}/mesh")
            mesh.CreatePointsAttr(Vt.Vec3fArray.FromNumpy(pos))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray.FromNumpy(np.full(ntri, 3, dtype="<i4")))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray.FromNumpy(idx[:ntri * 3]))
            mesh.CreateSubdivisionSchemeAttr("none")
            if len(pos):
                mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*[float(v) for v in pos.min(axis=0)]),
                                                     Gf.Vec3f(*[float(v) for v in pos.max(axis=0)])]))
            mesh.CreateNormalsAttr(Vt.Vec3fArray.FromNumpy(nrm))
            mesh.SetNormalsInterpolation("vertex")
            pv = UsdGeom.PrimvarsAPI(mesh)
            uv = n.uvs.astype("<f4").copy()
            uv[:, 1] = 1.0 - uv[:, 1]                       # KN5 / glTF V runs down, USD's up
            st = pv.CreatePrimvar("st", Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
            st.Set(Vt.Vec2fArray.FromNumpy(uv))
            tp = pv.CreatePrimvar("tangents", Sdf.ValueTypeNames.Float4Array, UsdGeom.Tokens.vertex)
            tp.Set(Vt.Vec4fArray.FromNumpy(tan))
            mid = n.material_id
            if 0 <= mid < len(mat_prims):
                UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat_prims[mid])

        if model.root is not None:
            rot = UsdGeom.Xform.Define(stage, f"/{root_name}/_ac_z_rotation")
            set_xform(rot, np.diag([-1.0, -1.0, 1.0, 1.0]))
            wt, ground_shift = _export_frame(model, lowres, keep_variants, ground_align,
                                             placement_T, placement_pitch)
            rpath = f"/{root_name}/_ac_z_rotation"
            w0 = np.diag([-1.0, -1.0, 1.0, 1.0])
            if any(abs(v) > 1e-9 for v in wt) or placement_pitch:
                wrap = UsdGeom.Xform.Define(stage, f"{rpath}/_ac_front_axle_align")
                cp_, sp_ = math.cos(placement_pitch), math.sin(placement_pitch)
                T = np.array([[1, 0, 0, wt[0]], [0, 1, 0, wt[1]], [0, 0, 1, wt[2]], [0, 0, 0, 1]], dtype="f8")
                R = np.array([[1, 0, 0, 0], [0, cp_, -sp_, 0], [0, sp_, cp_, 0], [0, 0, 0, 1]], dtype="f8")
                set_xform(wrap, T @ R)
                w0 = w0 @ T @ R
                rpath = f"{rpath}/_ac_front_axle_align"
            else:
                ground_shift = 0.0
            # the model root's children are the chassis-group candidates
            rn = model.root
            if not keep_variants and (_is_variant_name(rn.name) or rn.name in lowres):
                dropped += 1
            else:
                process(rn, rpath, set(), w0)
        else:
            ground_shift = 0.0

        if windows:
            stage.SetTimeCodesPerSecond(float(anim_fps))
            stage.SetStartTimeCode(0)
            stage.SetEndTimeCode(cursor)
            data = dict(stage.GetRootLayer().customLayerData)
            data["svj"] = {**data.get("svj", {}), "animations": windows}
            stage.GetRootLayer().customLayerData = data
        stage.GetRootLayer().Save()

        if ext == ".usdz":
            output_path.parent.mkdir(parents=True, exist_ok=True)
            if output_path.exists():
                output_path.unlink()
            UsdUtils.CreateNewUsdzPackage(str(stage_path), str(output_path))

        if report is not None:
            bmin = stats["bmin"] if stats["bmin"] is not None else np.zeros(3)
            bmax = stats["bmax"] if stats["bmax"] is not None else np.zeros(3)
            report.update({
                "nodes": stats["nodes"], "transforms": stats["transforms"], "meshes": stats["meshes"],
                "triangles": stats["tris"], "materials": len(mat_prims),
                "images": len({v for v in files.values() if v}),
                "variants_dropped": dropped, "skin_variants": variants_made,
                "ground_shift": round(-ground_shift, 4),
                "placement_mode": ("physics" if placement_T is not None
                                   else "tyre-contact" if ground_shift != 0.0 else "none"),
                "placement_source": placement_source if placement_T is not None else "",
                "pitch_deg": round(math.degrees(placement_pitch), 4),
                "wheels_moved": list(placement_info["wheels_moved"]),
                "wheels_skipped": list(placement_info["wheels_skipped"]),
                "wheel_deltas": dict(placement_info.get("wheel_deltas", {})),
                "animations": {k: list(v) for k, v in anim_exported.items()},
                "bbox_min": [round(float(v), 4) for v in bmin],
                "bbox_max": [round(float(v), 4) for v in bmax],
                "size": [round(float(v), 4) for v in (bmax - bmin)],
            })
        return output_path
    finally:
        # the textures of a .usdz are inside the package; a loose stage keeps its own folder
        shutil.rmtree(work, ignore_errors=True)


def kn5_all_lods_to_usds(
    car_path: Path,
    output_dir: Path,
    suffix: str = ".usdz",
    include_skins: bool = True,
    node_names: Optional[dict] = None,
    kn5_override: Optional[Path] = None,
    placement: Optional[dict] = None,
    reports: Optional[dict] = None,
    highest_lod_only: bool = False,
    include_animations: bool = True,
    animation_nodes: Optional[set] = None,
    **kw,
) -> dict:
    """One USD per LOD of an AC car folder, written straight from each KN5 (see
    :func:`kn5_reader.kn5_all_lods_to_glbs`, whose arguments these are).  ``{label: path}``."""
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    lods = find_car_kn5_lods(car_path, kn5_override)
    if not lods:
        raise EncryptedKn5Error(resolve_car_kn5(car_path, kn5_override).message)
    if highest_lod_only:
        lods = lods[:1]
    skins = _find_skins(car_path) if include_skins else []
    anims = None
    if include_animations:
        try:
            from ksanim import load_car_animations
            anims = load_car_animations(car_path) or None
            if anims and animation_nodes is not None:
                anims = {nm: {n: t for n, t in tr.items() if n in animation_nodes} for nm, tr in anims.items()}
                anims = {nm: tr for nm, tr in anims.items() if tr} or None
        except Exception:                                          # noqa: BLE001
            anims = None
    out: dict = {}
    for label, kn5_path in lods:
        dst = output_dir / f"{kn5_path.stem}{suffix}"
        kn5_to_usd(kn5_path, dst, skins=skins or None, node_names=node_names, placement=placement,
                   animations=anims, report=(reports.setdefault(label, {}) if reports is not None else None),
                   **kw)
        out[label] = dst
    return out

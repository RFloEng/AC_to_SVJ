# Vendored from RFloEng/SVJ-standard-vehicle-json, tools/gltf2usd.py (commit af68666, Apache-2.0).
# Changed: the import of mesh_check; textures are converted (base colour, normal, metallic-roughness, emissive, sampler wrap, as the standard's gltf2usd at a286bbd; its occlusion map is left out on purpose); animation of the nodes the caller names (derived from the SVJ joints, spec 22.10 rule 8); buffer and image URIs confined to the asset's folder; CUBICSPLINE keys, rest pose from the node's TRS or matrix.
#!/usr/bin/env python3
"""
glTF / GLB -> OpenUSD converter for SVJ assets (spec §22.10).

Writes a USD stage that follows the SVJ rules for USD assets:
  * metersPerUnit = 1, upAxis = Y (glTF's own axes; nothing is rotated or scaled),
  * the node hierarchy as Xform prims with the node transforms,
  * a node named `SVJ::category::id` becomes the prim `SVJ__category__id` carrying the attribute
    `svj:node = "SVJ::category::id"` (also taken from a node's `extras.svj_node`),
  * triangle meshes (modes 4, 5, 6) as UsdGeomMesh with normals and the first UV set,
  * the base colour, metallic and roughness factors as a UsdPreviewSurface material, with the base-colour and
    normal textures, the alpha mode (MASK -> opacityThreshold, BLEND -> opacity from the texture alpha),
    clearcoat and the specular cap (as ior).  AC's detail map (the glTF occlusionTexture) is left out:
    USD viewers apply `occlusion` far harder than glTF ones do and the tiled pattern shows through.

glTF animations are NOT carried over: animation, poses and solids in a USD asset may only be copies of data already in the
SVJ JSON (spec §22.10), so a converter must first put them in the JSON (joints, `poses[]`).

Needs the `usd-core` library: pip install usd-core.

Usage:
    python tools/gltf2usd.py car.glb car.usdc [--root Car]
    python tools/gltf2usd.py car.glb car.usda
"""

import base64
import json
import math
import os
import re
import struct
import sys

from . import mesh_check as mc                  # node transforms of glTF

_COMPONENT = {5120: ("b", 1), 5121: ("B", 1), 5122: ("h", 2), 5123: ("H", 2), 5125: ("I", 4), 5126: ("f", 4)}
_NCOMP = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT2": 4, "MAT3": 9, "MAT4": 16}
_NORM = {5120: 127.0, 5121: 255.0, 5122: 32767.0, 5123: 65535.0}


class ConvertError(ValueError):
    pass


def read_glb(path):
    """(glTF JSON dict, binary chunk bytes or None) of a .glb or .gltf file."""
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"glTF":
        return json.loads(data.decode("utf-8")), None
    offset, js, binary = 12, None, None
    while offset + 8 <= len(data):
        clen, ctype = struct.unpack("<II", data[offset:offset + 8])
        chunk = data[offset + 8:offset + 8 + clen]
        if ctype == 0x4E4F534A:
            js = json.loads(chunk.decode("utf-8"))
        elif ctype == 0x004E4942 and binary is None:
            binary = chunk
        offset += 8 + clen
    if js is None:
        raise ConvertError("GLB has no JSON chunk")
    return js, binary


def _node_trs(node):
    """``(translation, rotation xyzw, scale)`` of a node, from its TRS or from its ``matrix``."""
    m = node.get("matrix")
    if not (isinstance(m, list) and len(m) == 16):
        return (list(node.get("translation") or [0.0, 0.0, 0.0]), list(node.get("rotation") or [0.0, 0.0, 0.0, 1.0]),
                list(node.get("scale") or [1.0, 1.0, 1.0]))
    cols = [[float(m[j * 4 + i]) for i in range(3)] for j in range(3)]          # column-major
    scale = [math.sqrt(sum(c * c for c in col)) for col in cols]
    a, b, c = cols
    det = (a[0] * (b[1] * c[2] - b[2] * c[1]) - b[0] * (a[1] * c[2] - a[2] * c[1])
           + c[0] * (a[1] * b[2] - a[2] * b[1]))
    if det < 0:                                                                 # a mirrored node
        scale[0] = -scale[0]
    r = [[cols[j][i] / (scale[j] or 1.0) for j in range(3)] for i in range(3)]
    tr = r[0][0] + r[1][1] + r[2][2]
    if tr > 0:
        s = 2.0 * math.sqrt(tr + 1.0)
        q = [(r[2][1] - r[1][2]) / s, (r[0][2] - r[2][0]) / s, (r[1][0] - r[0][1]) / s, s / 4.0]
    else:
        i = max(range(3), key=lambda k: r[k][k])
        j, k = (i + 1) % 3, (i + 2) % 3
        s = 2.0 * math.sqrt(max(1.0 + r[i][i] - r[j][j] - r[k][k], 1e-12))
        q = [0.0, 0.0, 0.0, (r[k][j] - r[j][k]) / s]
        q[i], q[j], q[k] = s / 4.0, (r[j][i] + r[i][j]) / s, (r[k][i] + r[i][k]) / s
    return [float(m[12]), float(m[13]), float(m[14])], q, scale


def local_path(base_dir, uri):
    """The file a relative ``uri`` of an asset names, when it stays inside ``base_dir``; else None.
    The URI is URL-decoded first, so ``%2e%2e`` cannot slip through; schemes, drives and absolute
    paths are refused."""
    from pathlib import Path
    from urllib.parse import unquote
    rel = unquote(str(uri)).replace("\\", "/")
    if not rel or "\0" in rel or ":" in rel or rel.startswith("/"):
        return None
    base = Path(base_dir).resolve()
    path = (base / rel).resolve()
    return path if path.is_relative_to(base) else None


def _buffers(gltf, glb_bin, base_dir):
    out = []
    for i, b in enumerate(gltf.get("buffers") or []):
        uri = b.get("uri")
        if uri is None:
            if glb_bin is None:
                raise ConvertError(f"buffer {i} has no data (no GLB binary chunk)")
            out.append(glb_bin)
        elif uri.startswith("data:"):
            out.append(base64.b64decode(uri.split(",", 1)[1]))
        else:
            path = local_path(base_dir, uri)
            if path is None:
                raise ConvertError(f"buffer {i}: uri {uri!r} points outside the asset's folder")
            out.append(path.read_bytes())
    return out


def read_accessor(gltf, buffers, index):
    """The elements of an accessor as a list of tuples (a flat list of numbers for SCALAR)."""
    acc = gltf["accessors"][index]
    if acc.get("sparse"):
        raise ConvertError("sparse accessors are not supported")
    fmt, size = _COMPONENT[acc["componentType"]]
    n = _NCOMP[acc["type"]]
    count = acc["count"]
    if acc.get("bufferView") is None:
        return [tuple([0] * n)] * count if n > 1 else [0] * count
    bv = gltf["bufferViews"][acc["bufferView"]]
    base = bv.get("byteOffset", 0) + acc.get("byteOffset", 0)
    stride = bv.get("byteStride") or size * n
    buf = buffers[bv["buffer"]]
    norm = acc.get("normalized") and acc["componentType"] in _NORM
    out = []
    for i in range(count):
        vals = struct.unpack_from("<" + fmt * n, buf, base + i * stride)
        if norm:
            d = _NORM[acc["componentType"]]
            vals = tuple(max(v / d, -1.0) for v in vals)
        out.append(vals[0] if n == 1 else vals)
    return out


def _drop_alpha(data):
    """PNG bytes without the alpha channel.  A texture that nothing reads the alpha of (an opaque material,
    a normal map) often has it empty; Blender's USD importer loads it as straight alpha and then loses the RGB
    where alpha is 0, so the surface comes out black.  Left alone when PIL is missing or there is no alpha."""
    try:
        import io
        from PIL import Image
        im = Image.open(io.BytesIO(data))
        if im.mode not in ("RGBA", "LA", "PA"):
            return data
        out = io.BytesIO()
        im.convert("RGB").save(out, "PNG")
        return out.getvalue()
    except Exception:
        return data


def _prim_name(name, fallback, taken):
    """A legal prim name: letters, digits and underscore, not starting with a digit, unique among siblings."""
    m = re.match(r"^SVJ::([a-z]+)::(.+)$", name or "")
    base = f"SVJ__{m.group(1)}__{m.group(2)}" if m else re.sub(r"[^A-Za-z0-9_]", "_", name or "") or fallback
    if not re.match(r"^[A-Za-z_]", base):
        base = "_" + base
    cand, k = base, 2
    while cand in taken:
        cand, k = f"{base}_{k}", k + 1
    taken.add(cand)
    return cand


def convert(src, dst, root_name="Root", animate=None):
    """Convert `src` (.glb / .gltf) to the USD file `dst` (.usd, .usda, .usdc or .usdz). Returns a summary dict.

    `animate` is a set of glTF node names whose animation is carried over, as time samples of
    translate / orient / scale ops. The caller names the nodes of parts the SVJ JSON has a joint for
    (spec 22.10, rule 8: an animation in an asset must correspond to a joint of the file). Each glTF
    animation gets its own window of the timeline (30 time codes per second), followed by one sample
    that returns its nodes to the rest pose; the windows are listed in the layer's `svj.animations`."""
    from pxr import Gf, Sdf, Usd, UsdGeom, UsdShade, Vt
    gltf, glb_bin = read_glb(src)
    buffers = _buffers(gltf, glb_bin, os.path.dirname(os.path.abspath(src)))
    nodes = gltf.get("nodes") or []
    notes = []
    ext = os.path.splitext(dst)[1].lower()
    target = dst if ext != ".usdz" else dst[:-5] + ".usdc"
    stage = Usd.Stage.CreateNew(target)
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.SetStageUpAxis(stage, "Y")
    stage.GetRootLayer().customLayerData = {"svj": {"converted_from": os.path.basename(src), "tool": "tools/gltf2usd.py"}}
    root = UsdGeom.Xform.Define(stage, "/" + root_name)
    stage.SetDefaultPrim(root.GetPrim())
    materials, stats = {}, {"nodes": 0, "meshes": 0, "triangles": 0, "named": 0, "textures": 0, "animated": 0}
    tex_dir = os.path.splitext(target)[0] + "_tex"
    images = {}
    used_files = set()

    def image_file(tex_index, keep_alpha=True):
        """Write the image of glTF texture `tex_index` next to the stage; the asset path (relative)
        or None when it cannot be read."""
        tex = (gltf.get("textures") or [])[tex_index] if tex_index is not None else None
        src_i = tex.get("source") if tex else None
        if src_i is None or src_i >= len(gltf.get("images") or []):
            return None
        key = (src_i, keep_alpha)
        if key in images:
            return images[key]
        img = gltf["images"][src_i]
        data = None
        if img.get("bufferView") is not None:
            bv = gltf["bufferViews"][img["bufferView"]]
            off = bv.get("byteOffset", 0)
            data = buffers[bv["buffer"]][off:off + bv["byteLength"]]
        elif str(img.get("uri", "")).startswith("data:"):
            data = base64.b64decode(img["uri"].split(",", 1)[1])
        elif img.get("uri"):
            path = local_path(os.path.dirname(os.path.abspath(src)), img["uri"])
            if path is None:
                notes.append(f"image {src_i}: uri points outside the asset's folder; not read")
            else:
                data = path.read_bytes()
        if not data:
            images[key] = None
            return None
        if not keep_alpha:
            data = _drop_alpha(data)
        ext = ".png" if data[:4] == bytes([0x89]) + b"PNG" else ".jpg" if data[:3] == bytes([0xff, 0xd8, 0xff]) else ".png"
        os.makedirs(tex_dir, exist_ok=True)
        if not keep_alpha and data[:4] == bytes([0x89]) + b"PNG":
            ext = ".png"
        stem = re.sub(r"[^A-Za-z0-9_.-]", "_", os.path.splitext(str(img.get("name") or ""))[0]).strip("_") or f"tex_{src_i}"
        name, k = stem + ext, 2
        while name in used_files:                   # same image with and without alpha, or two with one name
            name, k = f"{stem}_{k}{ext}", k + 1
        used_files.add(name)
        with open(os.path.join(tex_dir, name), "wb") as f:
            f.write(data)
        images[key] = "./" + os.path.basename(tex_dir) + "/" + name
        stats["textures"] += 1
        return images[key]

    def uv_name(material_index, n):
        """Primvar name of TEXCOORD_n under a material (spec 22.11): the base colour's set is `st` and swaps places with set 0."""
        mats = gltf.get("materials") or []
        m = mats[material_index] if material_index is not None and 0 <= material_index < len(mats) else {}
        base = ((m.get("pbrMetallicRoughness") or {}).get("baseColorTexture") or {}).get("texCoord", 0)
        n = base if n == 0 else 0 if n == base else n
        return f"st{n}" if n else "st"

    def texture_network(mat, sh, input_name, tex_index, srgb, normal=False, primvar="st", channel=None, factor=None, keep_alpha=False):
        """A UsdUVTexture (reading the `st` primvar) feeding `input_name` of the surface shader."""
        path = image_file(tex_index, keep_alpha)
        if path is None:
            return False
        tag = input_name
        st = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/stReader_{tag}")
        st.CreateIdAttr("UsdPrimvarReader_float2")
        st.CreateInput("varname", Sdf.ValueTypeNames.String).Set(primvar)
        st.CreateOutput("result", Sdf.ValueTypeNames.Float2)
        tx = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/tex_{tag}")
        tx.CreateIdAttr("UsdUVTexture")
        tx.CreateInput("file", Sdf.ValueTypeNames.Asset).Set(Sdf.AssetPath(path))
        tx.CreateInput("sourceColorSpace", Sdf.ValueTypeNames.Token).Set("sRGB" if srgb else "raw")
        tex_ = (gltf.get("textures") or [])[tex_index]
        samplers = gltf.get("samplers") or []
        smp = samplers[tex_["sampler"]] if isinstance(tex_.get("sampler"), int) and tex_["sampler"] < len(samplers) else {}
        wrap = {33071: "clamp", 33648: "mirror"}
        tx.CreateInput("wrapS", Sdf.ValueTypeNames.Token).Set(wrap.get(smp.get("wrapS"), "repeat"))
        tx.CreateInput("wrapT", Sdf.ValueTypeNames.Token).Set(wrap.get(smp.get("wrapT"), "repeat"))
        tx.CreateInput("st", Sdf.ValueTypeNames.Float2).ConnectToSource(st.ConnectableAPI(), "result")
        if factor is not None and any(abs(c - 1.0) > 1e-6 for c in factor):
            tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(*[float(c) for c in factor]))   # glTF: colour = texture x factor
        if normal:                                  # tangent-space normal map: [0, 1] -> [-1, 1]
            tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(2, 2, 2, 1))
            tx.CreateInput("bias", Sdf.ValueTypeNames.Float4).Set(Gf.Vec4f(-1, -1, -1, 0))
        if channel:                                 # one channel into a scalar input (occlusion)
            out = tx.CreateOutput(channel, Sdf.ValueTypeNames.Float)
            sh.CreateInput(input_name, Sdf.ValueTypeNames.Float).ConnectToSource(out)
            return tx
        out = tx.CreateOutput("rgb", Sdf.ValueTypeNames.Float3)
        sh.CreateInput(input_name, Sdf.ValueTypeNames.Color3f if not normal else Sdf.ValueTypeNames.Normal3f
                       ).ConnectToSource(out)
        return tx

    def material(index):
        if index in materials:
            return materials[index]
        m = (gltf.get("materials") or [{}])[index] if index is not None and index < len(gltf.get("materials") or []) else {}
        pbr = m.get("pbrMetallicRoughness") or {}
        col = pbr.get("baseColorFactor") or [1.0, 1.0, 1.0, 1.0]
        mat = UsdShade.Material.Define(stage, f"/{root_name}/Materials/mat_{index if index is not None else 'default'}")
        sh = UsdShade.Shader.Define(stage, f"{mat.GetPath()}/Surface")
        sh.CreateIdAttr("UsdPreviewSurface")
        sh.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*col[:3]))
        alpha_mode = m.get("alphaMode", "OPAQUE")
        sh.CreateInput("opacity", Sdf.ValueTypeNames.Float).Set(1.0 if alpha_mode == "OPAQUE" else float(col[3]))
        sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).Set(float(pbr.get("metallicFactor", 1.0)))
        sh.CreateInput("roughness", Sdf.ValueTypeNames.Float).Set(float(pbr.get("roughnessFactor", 1.0)))
        if m.get("emissiveFactor"):
            sh.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*m["emissiveFactor"][:3]))
        mat.CreateSurfaceOutput().ConnectToSource(sh.ConnectableAPI(), "surface")
        bct = (pbr.get("baseColorTexture") or {}).get("index")
        if bct is not None:
            tx = texture_network(mat, sh, "diffuseColor", bct, True, primvar=uv_name(index, pbr["baseColorTexture"].get("texCoord", 0)), factor=col, keep_alpha=alpha_mode != "OPAQUE")
            if tx and alpha_mode != "OPAQUE":       # the texture's alpha drives the transparency
                sh.GetInput("opacity").ConnectToSource(tx.CreateOutput("a", Sdf.ValueTypeNames.Float))
        ext = m.get("extensions") or {}
        cc = ext.get("KHR_materials_clearcoat")
        if cc:                                      # lacquer over the paint
            sh.CreateInput("clearcoat", Sdf.ValueTypeNames.Float).Set(float(cc.get("clearcoatFactor", 0.0)))
            sh.CreateInput("clearcoatRoughness", Sdf.ValueTypeNames.Float).Set(float(cc.get("clearcoatRoughnessFactor", 0.0)))
        sp = ext.get("KHR_materials_specular")
        if sp and "specularFactor" in sp:           # cap on the reflectance: F0 = 0.04 * factor -> ior
            r = (0.04 * max(min(float(sp["specularFactor"]), 1.0), 0.0)) ** 0.5
            sh.CreateInput("ior", Sdf.ValueTypeNames.Float).Set(round((1.0 + r) / (1.0 - r), 4))
        if alpha_mode == "MASK":                    # cut-out: pixels below the cutoff are dropped
            sh.CreateInput("opacityThreshold", Sdf.ValueTypeNames.Float).Set(float(m.get("alphaCutoff", 0.5)))
        nt = (m.get("normalTexture") or {}).get("index")
        if nt is not None:
            texture_network(mat, sh, "normal", nt, False, normal=True, primvar=uv_name(index, m["normalTexture"].get("texCoord", 0)))
        mrt = (pbr.get("metallicRoughnessTexture") or {}).get("index")
        if mrt is not None:                         # glTF packs roughness in G and metallic in B, each times its factor
            tx = texture_network(mat, sh, "roughness", mrt, False, channel="g", primvar=uv_name(index, pbr["metallicRoughnessTexture"].get("texCoord", 0)))
            if tx:
                tx.CreateInput("scale", Sdf.ValueTypeNames.Float4).Set(
                    Gf.Vec4f(1.0, float(pbr.get("roughnessFactor", 1.0)), float(pbr.get("metallicFactor", 1.0)), 1.0))
                sh.CreateInput("metallic", Sdf.ValueTypeNames.Float).ConnectToSource(tx.CreateOutput("b", Sdf.ValueTypeNames.Float))
        et = (m.get("emissiveTexture") or {}).get("index")
        if et is not None:
            texture_network(mat, sh, "emissiveColor", et, True, primvar=uv_name(index, m["emissiveTexture"].get("texCoord", 0)), factor=[*(m.get("emissiveFactor") or [1.0, 1.0, 1.0])[:3], 1.0])
        for slot, info in (("baseColor", pbr.get("baseColorTexture")), ("normal", m.get("normalTexture")),
                           ("metallicRoughness", pbr.get("metallicRoughnessTexture")), ("emissive", m.get("emissiveTexture"))):
            if info and (info.get("extensions") or {}).get("KHR_texture_transform"):
                notes.append(f"texture '{slot}': KHR_texture_transform is not converted")
        materials[index] = (mat, col)
        return materials[index]

    def add_mesh(parent_path, mesh_index):
        for j, prim in enumerate((gltf.get("meshes") or [])[mesh_index].get("primitives") or []):
            mode = prim.get("mode", 4)
            attrs = prim.get("attributes") or {}
            if mode not in (4, 5, 6) or "POSITION" not in attrs:
                notes.append(f"mesh {mesh_index} primitive {j}: mode {mode} is not a triangle mode; skipped")
                continue
            pts = read_accessor(gltf, buffers, attrs["POSITION"])
            idx = read_accessor(gltf, buffers, prim["indices"]) if prim.get("indices") is not None else list(range(len(pts)))
            if mode == 5:
                idx = [t for i in range(len(idx) - 2) for t in ((idx[i], idx[i + 1], idx[i + 2]) if i % 2 == 0 else (idx[i + 1], idx[i], idx[i + 2]))]
            elif mode == 6:
                idx = [t for i in range(1, len(idx) - 1) for t in (idx[0], idx[i], idx[i + 1])]
            ntri = len(idx) // 3
            idx = [int(i) for i in idx[:ntri * 3]]
            nrm = read_accessor(gltf, buffers, attrs["NORMAL"]) if "NORMAL" in attrs else None
            uvs = {uv_name(prim.get("material"), int(k[9:])): read_accessor(gltf, buffers, attrs[k])
                   for k in sorted(attrs) if re.fullmatch(r"TEXCOORD_\d+", k)}          # every set (spec 22.11)
            used = sorted(set(idx))
            if len(used) < len(pts):                      # primitives often share one vertex buffer: keep only the vertices this one uses
                remap = {old: new for new, old in enumerate(used)}
                pts = [pts[i] for i in used]
                nrm = [nrm[i] for i in used] if nrm else None
                uvs = {name: [uv[i] for i in used] for name, uv in uvs.items()}
                idx = [remap[i] for i in idx]
            mesh = UsdGeom.Mesh.Define(stage, f"{parent_path}/mesh_{j}")
            mesh.CreatePointsAttr(Vt.Vec3fArray([Gf.Vec3f(*p) for p in pts]))
            mesh.CreateFaceVertexCountsAttr(Vt.IntArray([3] * ntri))
            mesh.CreateFaceVertexIndicesAttr(Vt.IntArray(idx))
            mesh.CreateSubdivisionSchemeAttr("none")
            lo = [min(p[k] for p in pts) for k in range(3)]
            hi = [max(p[k] for p in pts) for k in range(3)]
            mesh.CreateExtentAttr(Vt.Vec3fArray([Gf.Vec3f(*lo), Gf.Vec3f(*hi)]))
            if nrm:
                mesh.CreateNormalsAttr(Vt.Vec3fArray([Gf.Vec3f(*n) for n in nrm]))
                mesh.SetNormalsInterpolation("vertex")
            for name, uv in uvs.items():
                st = UsdGeom.PrimvarsAPI(mesh).CreatePrimvar(name, Sdf.ValueTypeNames.TexCoord2fArray, UsdGeom.Tokens.vertex)
                st.Set(Vt.Vec2fArray([Gf.Vec2f(u, 1.0 - v) for u, v in uv]))          # glTF's V runs down, USD's up (every set)
            mat, col = material(prim.get("material"))
            UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
            mesh.CreateDisplayColorAttr(Vt.Vec3fArray([Gf.Vec3f(*col[:3])]))
            stats["meshes"] += 1
            stats["triangles"] += ntri

    fps = 30.0
    anim_samples, windows, cursor = {}, {}, 0
    allowed = set(animate or ())
    skipped = 0
    for a in (gltf.get("animations") or []) if allowed else []:
        chans = []
        for ch in a.get("channels") or []:
            tgt = ch.get("target") or {}
            ni, pth = tgt.get("node"), tgt.get("path")
            if ni is None or pth not in ("translation", "rotation", "scale"):
                continue
            if (nodes[ni].get("name") or "") not in allowed:
                skipped += 1
                continue
            sm = a["samplers"][ch["sampler"]]
            times = read_accessor(gltf, buffers, sm["input"])
            vals = read_accessor(gltf, buffers, sm["output"])
            if sm.get("interpolation") == "CUBICSPLINE":    # in-tangent, value, out-tangent per key
                vals = vals[1::3]
            chans.append((ni, pth, times, vals))
        if not chans:
            continue
        n_frames = max(round(t * fps) for _, _, times, _ in chans for t in times)
        for ni, pth, times, vals in chans:
            lst = anim_samples.setdefault(ni, {}).setdefault(pth, [])
            lst.extend((cursor + round(t * fps), v) for t, v in zip(times, vals))
            rest = _node_trs(nodes[ni])[("translation", "rotation", "scale").index(pth)]
            lst.append((cursor + n_frames + 1, rest))                # back to the rest pose
        windows[a.get("name") or f"animation_{len(windows)}"] = {"start": cursor, "end": cursor + n_frames}
        cursor += n_frames + 3

    def add_node(i, parent_path, taken, depth=0):
        if depth > 64:
            raise ConvertError("node hierarchy too deep or cyclic")
        n = nodes[i]
        raw = n.get("name") if isinstance(n.get("name"), str) else None
        extras = (n.get("extras") or {}).get("svj_node") if isinstance(n.get("extras"), dict) else None
        logical = raw if raw and raw.startswith("SVJ::") else (extras if isinstance(extras, str) else None)
        name = _prim_name(raw if (raw and raw.startswith("SVJ::")) else (raw or ""), f"node_{i}", taken)
        path = f"{parent_path}/{name}"
        x = UsdGeom.Xform.Define(stage, path)
        m = mc._local(n)
        if i in anim_samples:
            tr, ro, sc = _node_trs(n)
            top, rop, sop = x.AddTranslateOp(), x.AddOrientOp(), x.AddScaleOp()
            top.Set(Gf.Vec3d(*tr))
            rop.Set(Gf.Quatf(ro[3], ro[0], ro[1], ro[2]))
            sop.Set(Gf.Vec3f(*sc))
            for tc, v in anim_samples[i].get("translation", []):
                top.Set(Gf.Vec3d(*v), tc)
            for tc, v in anim_samples[i].get("rotation", []):
                rop.Set(Gf.Quatf(v[3], v[0], v[1], v[2]), tc)
            for tc, v in anim_samples[i].get("scale", []):
                sop.Set(Gf.Vec3f(*v), tc)
            stats["animated"] += 1
        elif m != mc._ident():
            x.AddTransformOp().Set(Gf.Matrix4d([[m[j][k] for j in range(4)] for k in range(4)]))      # USD uses row vectors: transpose
        if logical:
            x.GetPrim().CreateAttribute("svj:node", Sdf.ValueTypeNames.String, custom=True).Set(logical)
            stats["named"] += 1
        stats["nodes"] += 1
        if isinstance(n.get("mesh"), int):
            add_mesh(path, n["mesh"])
        child_taken = set()
        for c in n.get("children") or []:
            add_node(c, path, child_taken, depth + 1)

    has_parent = {c for n in nodes for c in (n.get("children") or [])}
    scene = (gltf.get("scenes") or [{}])[gltf.get("scene", 0)] if gltf.get("scenes") else {}
    roots = [i for i in (scene.get("nodes") or []) if isinstance(i, int)] or [i for i in range(len(nodes)) if i not in has_parent]
    taken = set(["Materials"])
    for i in roots:
        add_node(i, "/" + root_name, taken)
    if windows:
        stage.SetTimeCodesPerSecond(fps)
        stage.SetStartTimeCode(0)
        stage.SetEndTimeCode(cursor)
        data = dict(stage.GetRootLayer().customLayerData)
        data["svj"] = {**data.get("svj", {}), "animations": windows}
        stage.GetRootLayer().customLayerData = data
    if gltf.get("animations"):
        notes.append(f"{len(windows)} glTF animation(s) carried over for the nodes named by the caller; the others "
                     f"({skipped} channel(s) of nodes without a joint in the SVJ) are not: spec 22.10, rule 8")
    stage.GetRootLayer().Save()
    if ext == ".usdz":
        from pxr import UsdUtils
        UsdUtils.CreateNewUsdzPackage(target, dst)       # the textures go inside the package
        os.remove(target)
        if os.path.isdir(tex_dir):
            import shutil
            shutil.rmtree(tex_dir)
    stats["notes"] = notes
    return stats


def main(argv):
    if len(argv) < 2:
        print(__doc__)
        return 2
    root = argv[argv.index("--root") + 1] if "--root" in argv else "Root"
    try:
        r = convert(argv[0], argv[1], root)
    except ImportError:
        print("error: this needs the usd-core library (pip install usd-core)")
        return 1
    except (ConvertError, OSError, KeyError, json.JSONDecodeError) as e:
        print(f"error: {e}")
        return 1
    print(f"{argv[1]}: {r['nodes']} nodes, {r['meshes']} meshes, {r['triangles']} triangles, "
          f"{r['named']} SVJ nodes, {r['textures']} textures, {r['animated']} animated nodes")
    for n in r["notes"]:
        print(f"  note: {n}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

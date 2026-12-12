"""Assemble a Content Manager-ready ``content/cars/<model>/`` folder
and emit a reproducible zip.

Layout produced (matches ``02_PROJECT_SPEC.md §4``)::

    content/cars/<model>/
    |-- data/
    |   |-- car.ini
    |   |-- suspensions.ini
    |   |-- tyres.ini
    |   |-- engine.ini
    |   |-- power.lut
    |   |-- coast_curve.lut       (if engine carried one)
    |   |-- drivetrain.ini
    |   |-- aero.ini
    |   |-- brakes.ini
    |   |-- electronics.ini
    |   |-- setup.ini
    |   |-- ctrl_*.ini            (plus matching .lut companions)
    |-- ui/
    |   |-- ui_car.json
    |   |-- badge.png             (placeholder)
    |   `-- preview.jpg           (placeholder)
    |-- sfx/
    |   `-- GUIDs.txt             (stub pointing at Kunos default bank)
    `-- conversion_log.txt        (if any warnings were raised)

Public entry points:

* :func:`assemble` -- write the full tree under ``base_dir``. Returns
  the absolute path to the car folder.
* :func:`zip_folder` -- byte-deterministic zip of a folder.
* :func:`convert` -- high-level wrapper: ``SvjDoc`` in, ``.zip`` out.

Reproducibility: ``zip_folder`` walks entries in sorted order and
stamps every ``ZipInfo`` with ``date_time=(1980, 1, 1, 0, 0, 0)`` so
two consecutive runs with the same SVJ input produce a byte-identical
zip (pitfalls doc §"Reproducible zips").
"""

from __future__ import annotations

import hashlib
import json
import shutil
import zipfile
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable

from svj_loader import SvjDoc

from ac_writers import (
    aero_ini,
    analog_instruments_ini,
    native_files_ini,
    brakes_ini,
    car_ini,
    ctrl_files,
    drivetrain_ini,
    electronics_ini,
    engine_ini,
    setup_ini,
    suspensions_ini,
    tyres_ini,
    ui_car_json,
)

ASSETS_DIR = Path(__file__).resolve().parent / "assets"
BADGE_PLACEHOLDER = ASSETS_DIR / "badge_placeholder.png"
PREVIEW_PLACEHOLDER = ASSETS_DIR / "preview_placeholder.jpg"

SFX_GUIDS_TEMPLATE = (
    "{{a234abcd-1234-5678-90ab-cdef12345678}} event:/cars/{model}/engine_ext\n"
    "{{b345bcde-2345-6789-01bc-def123456789}} event:/cars/{model}/engine_int\n"
)


@dataclass(frozen=True)
class AssembleResult:
    """Outcome of a single :func:`assemble` call."""

    car_dir: Path
    data_dir: Path
    ui_dir: Path
    sfx_dir: Path
    files: tuple[Path, ...]


def model_id(doc: SvjDoc) -> str:
    """Return the slug used as the ``content/cars/<model>/`` folder name; a variant (v0.112) adds its id."""
    base = _model_id(doc)
    var = (doc.metadata.raw.get("variant") if doc.metadata and doc.metadata.raw else None)
    return f"{base}_{_slugify(str(var))}" if var else base


def _model_id(doc: SvjDoc) -> str:
    ext = doc.assetto
    if ext and ext.info and ext.info.get("model_id"):
        return _slugify(str(ext.info["model_id"]))
    if doc.metadata and doc.metadata.raw.get("model_id"):
        return _slugify(str(doc.metadata.raw["model_id"]))
    vi = doc.vehicle_info
    if vi and vi.model:
        return _slugify(f"{vi.make}_{vi.model}".strip("_"))
    if doc.source_path is not None:                  # no name in the file: the file's
        return _slugify(doc.source_path.name.split(".")[0])
    return "unnamed_car"


def assemble(doc: SvjDoc, base_dir: Path, tyre_choice: dict | None = None,
             model_name: str | None = None, donor_car: Path | None = None,
             include_mesh: bool = True) -> AssembleResult:
    """Write the full ``content/cars/<model>/`` tree under ``base_dir``.

    ``base_dir`` is the parent of the eventual ``content/`` directory.
    ``model_name`` is the folder name (default: from the file); ``donor_car`` is the folder of an
    installed AC car whose 3D model (`*.kn5`, skins, textures, animations) is copied in, so the car
    can be driven before it has a model of its own: the physics are the SVJ's, the looks the donor's.
    ``include_mesh`` writes ``<model>.kn5`` from the glTF/GLB or USD/USDZ mesh the SVJ points at
    (``assets.meshes``), with a default skin, unless a ``donor_car`` supplies the model.
    ``tyre_choice`` takes the tyres from cars of an installed AC (see
    :func:`ac_writers.tyres_ini.write`) instead of fitting them.
    Returns an :class:`AssembleResult` enumerating every file written
    (deterministic order, suitable for reproducible zipping).
    """
    base_dir = Path(base_dir)
    name = _slugify(model_name) if model_name else model_id(doc)
    car_dir = base_dir / "content" / "cars" / name
    data_dir = car_dir / "data"
    ui_dir = car_dir / "ui"
    sfx_dir = car_dir / "sfx"
    for d in (data_dir, ui_dir, sfx_dir):
        d.mkdir(parents=True, exist_ok=True)

    files: list[Path] = []

    # data/*.ini and accompanying LUTs.
    files.append(car_ini.write(doc, data_dir))
    files.append(suspensions_ini.write(doc, data_dir))
    files.append(tyres_ini.write(doc, data_dir, tyre_choice))
    files.append(engine_ini.write(doc, data_dir))
    # engine_ini writes companion LUTs alongside; gather them up.
    for sibling in sorted(data_dir.glob("power*.lut")):
        files.append(sibling)
    for sibling in sorted(data_dir.glob("coast_curve.lut")):
        files.append(sibling)
    files.append(drivetrain_ini.write(doc, data_dir))
    files.append(aero_ini.write(doc, data_dir))
    files.append(brakes_ini.write(doc, data_dir))
    files.append(electronics_ini.write(doc, data_dir))
    files.extend(analog_instruments_ini.write(doc, data_dir))
    files.extend(native_files_ini.write(doc, data_dir))
    files.append(setup_ini.write(doc, data_dir))
    files.extend(ctrl_files.write(doc, data_dir))

    # ui/
    files.append(ui_car_json.write(doc, ui_dir))
    files.append(_copy_placeholder(BADGE_PLACEHOLDER, ui_dir / "badge.png"))
    files.append(_copy_placeholder(PREVIEW_PLACEHOLDER, ui_dir / "preview.jpg"))

    # sfx/GUIDs.txt
    sfx_text = SFX_GUIDS_TEMPLATE.format(model=name)
    sfx_path = sfx_dir / "GUIDs.txt"
    sfx_path.write_text(sfx_text, encoding="utf-8", newline="\n")
    files.append(sfx_path)

    if donor_car is not None:
        files.extend(copy_donor_model(Path(donor_car), car_dir))
        _note_to_log(car_dir, f"3D model borrowed from the installed car {Path(donor_car).name}: "
                              "the physics are this SVJ's, the looks and the wheel positions are not")

    elif include_mesh:
        files.extend(write_mesh(doc, car_dir, name))

    if doc.notes:                              # what the loader filled in or found odd
        log = car_dir / "conversion_log.txt"
        with log.open("a", encoding="utf-8") as f:
            for note in doc.notes:
                f.write(f"NOTE [loader]: {note}" + chr(10))

    return AssembleResult(
        car_dir=car_dir,
        data_dir=data_dir,
        ui_dir=ui_dir,
        sfx_dir=sfx_dir,
        files=tuple(sorted({f.resolve() for f in files})),
    )


_MESH_EXT = (".glb", ".gltf", ".usd", ".usda", ".usdc", ".usdz")


def _mesh_candidates(doc: SvjDoc) -> list[Path]:
    """Mesh files the SVJ points at (``assets.meshes[].uri``, then ``preview``), the one the chassis is
    bound to first; only files that exist next to the SVJ file."""
    base = doc.source_path.parent if doc.source_path else Path.cwd()
    meshes = ((doc.raw.get("assets") or {}).get("meshes") or [])
    bound = {b.get("visual", {}).get("mesh_ref") for b in (doc.raw.get("chassis") or {}).get("mass_bodies", [])
             if isinstance(b, dict) and b.get("visual")}
    meshes = sorted((m for m in meshes if isinstance(m, dict)), key=lambda m: 0 if m.get("id") in bound else 1)
    import mesh_scene

    out: list[Path] = []
    for m in meshes:
        for key in ("uri", "preview"):
            u = m.get(key)
            if isinstance(u, str):
                p = mesh_scene._local_path(base, u)           # only files next to the SVJ
                if p is not None and p.suffix.lower() in _MESH_EXT and p.is_file() and p not in out:
                    out.append(p)
    return out


def write_mesh(doc: SvjDoc, car_dir: Path, name: str) -> list[Path]:
    """``<name>.kn5`` and ``skins/default`` from the SVJ's mesh asset; nothing (and a note in the log)
    when there is none or it cannot be read."""
    import mesh_scene
    import kn5_writer
    import ksanim_writer

    cands = _mesh_candidates(doc)
    if not cands:
        if (doc.raw.get("assets") or {}).get("meshes"):
            _note_to_log(car_dir, "the SVJ lists a mesh but no glTF / USD file was found next to it: no 3D model written", "mesh")
        return []
    cg = doc.chassis.center_of_gravity
    if not (cg and len(cg) == 3):
        _note_to_log(car_dir, "no centre of gravity in the SVJ: the mesh cannot be placed, no 3D model written", "mesh")
        return []
    h_cg, d_f = -float(cg[2]), -float(cg[0])             # the loader's frame: SAE, origin under the front axle
    last_err = None
    for path in cands:
        try:
            scene = mesh_scene.load_scene(path)
            gauges = analog_instruments_ini.ac_object_names(doc)
            moving = ksanim_writer.movable_parts(doc)
            data, rep = kn5_writer.build_kn5(scene, name, h_cg, d_f,
                                             names={**ksanim_writer.suspension_node_names(doc),
                                                    **ksanim_writer.node_names(doc), **gauges},
                                             gauge_nodes=set(gauges),
                                             record={p["node"] for p in moving}
                                             | {p["node"] for p in ksanim_writer.suspension_parts(doc)})
        except Exception as exc:                          # a bad file: try the next candidate
            last_err = f"{path.name}: {type(exc).__name__}: {exc}"
            continue
        kn5 = car_dir / f"{name}.kn5"
        kn5.write_bytes(data)
        files = [kn5]
        skin = car_dir / "skins" / "default"
        skin.mkdir(parents=True, exist_ok=True)
        files.append(_copy_placeholder(PREVIEW_PLACEHOLDER, skin / "preview.jpg"))
        ui_skin = skin / "ui_skin.json"
        ui_skin.write_text(json.dumps({"skinname": "default", "drivername": "", "country": "", "team": "",
                                       "number": "0", "priority": 1}, indent=2) + chr(10),
                           encoding="utf-8", newline=chr(10))
        files.append(ui_skin)
        _note_to_log(car_dir, f"3D model from {path.name}: {rep.meshes} meshes, {rep.triangles} triangles, "
                              f"{rep.materials} materials, {rep.textures} textures; wheels {', '.join(rep.wheels) or 'none'}" +
                              (f"; needles {', '.join(rep.gauges)}" if rep.gauges else ""), "mesh")
        for n in rep.notes:
            _note_to_log(car_dir, n, "mesh")
        if moving:
            anims, anim_notes = ksanim_writer.write(doc, rep.frames, car_dir / "animations", (-d_f, 0.0, -h_cg))
            files.extend(anims)
            for n in anim_notes:
                _note_to_log(car_dir, n, "animation")
        try:
            susp, susp_notes = ksanim_writer.write_suspension(doc, rep.frames, car_dir / "animations", (-d_f, 0.0, -h_cg))
        except Exception as exc:                          # noqa: BLE001 (the model must not fail for an animation)
            susp, susp_notes = [], [f"suspension animation skipped: {type(exc).__name__}: {exc}"]
        files.extend(susp)
        for n in susp_notes:
            _note_to_log(car_dir, n, "animation")
        return files
    _note_to_log(car_dir, f"no 3D model written: {last_err}", "mesh")
    return []


_DONOR_SKIP = {"data", "data.acd", "ui", "unencrypted", "extension", "_setup", "setups",
               "ui_car.json", "readme.txt", "donate.url"}


def copy_donor_model(donor: Path, car_dir: Path) -> list[Path]:
    """Copy a donor car's visual files (kn5 models, skins, textures, animations, shadows) into
    `car_dir` (its sound bank too); its data, UI and CSP configuration are left behind."""
    import shutil

    copied: list[Path] = []
    for item in sorted(donor.iterdir()):
        if item.name.lower() in _DONOR_SKIP or item.suffix.lower() in (".txt", ".url"):
            continue
        dst = car_dir / item.name
        if item.is_dir():
            shutil.copytree(item, dst, dirs_exist_ok=True)
            copied.extend(p for p in dst.rglob("*") if p.is_file())
        else:
            shutil.copy2(item, dst)
            copied.append(dst)
    return copied


def _note_to_log(car_dir: Path, text: str, tag: str = "donor") -> None:
    with (car_dir / "conversion_log.txt").open("a", encoding="utf-8") as f:
        f.write(f"NOTE [{tag}]: {text}" + chr(10))


def zip_folder(
    folder: Path,
    out_zip: Path,
    *,
    arcname_base: str | None = None,
) -> Path:
    """Zip ``folder`` into ``out_zip`` byte-deterministically.

    All file mtimes inside the zip are stamped to ``1980-01-01 00:00:00``
    and entries are emitted in sorted order so two runs on the same
    inputs produce a byte-identical archive (verifiable via SHA-256).

    ``arcname_base`` becomes the top-level directory inside the zip. If
    ``None``, ``folder.name`` is used.
    """
    folder = Path(folder).resolve()
    out_zip = Path(out_zip)
    out_zip.parent.mkdir(parents=True, exist_ok=True)

    base = arcname_base or folder.name
    entries = sorted(p for p in folder.rglob("*") if p.is_file())

    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for path in entries:
            rel = path.relative_to(folder).as_posix()
            info = zipfile.ZipInfo(filename=f"{base}/{rel}")
            info.date_time = (1980, 1, 1, 0, 0, 0)
            info.compress_type = zipfile.ZIP_DEFLATED
            info.external_attr = (0o644 & 0xFFFF) << 16
            with path.open("rb") as f:
                zf.writestr(info, f.read())
    return out_zip


def merge_zips(parts: list[tuple[str, Path]], out_zip: Path) -> Path:
    """One byte-deterministic zip of several: ``(folder inside the zip, zip)`` pairs."""
    out_zip = Path(out_zip)
    out_zip.parent.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(out_zip, "w", compression=zipfile.ZIP_DEFLATED, compresslevel=6) as zf:
        for folder, part in sorted(parts, key=lambda p: (p[0], str(p[1]))):
            with zipfile.ZipFile(part) as src:
                for name in sorted(n for n in src.namelist() if not n.endswith("/")):
                    info = zipfile.ZipInfo(filename=f"{folder}/{name}")
                    info.date_time = (1980, 1, 1, 0, 0, 0)
                    info.compress_type = zipfile.ZIP_DEFLATED
                    info.external_attr = (0o644 & 0xFFFF) << 16
                    zf.writestr(info, src.read(name))
    return out_zip


def convert(doc: SvjDoc, out_dir: Path, *, zip_name: str | None = None, include_mesh: bool = True) -> Path:
    """High-level wrapper: assemble + zip in one call. Returns the zip path."""
    out_dir = Path(out_dir)
    out_dir.mkdir(parents=True, exist_ok=True)
    result = assemble(doc, out_dir, include_mesh=include_mesh)
    name = zip_name or f"{model_id(doc)}.zip"
    return zip_folder(result.car_dir, out_dir / name, arcname_base=model_id(doc))


def sha256_of(path: Path) -> str:
    """Helper for tests: SHA-256 of a file (hex string)."""
    h = hashlib.sha256()
    with Path(path).open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


# --------------------------------------------------------------------------- #
# Internals                                                                   #
# --------------------------------------------------------------------------- #


def _copy_placeholder(src: Path, dst: Path) -> Path:
    if not src.is_file():
        # Generate a 1x1 transparent PNG as last resort so the test can
        # still assert the file exists. The real placeholders ship in
        # the repo's assets/ folder.
        dst.write_bytes(_one_pixel_png())
        return dst
    shutil.copy2(src, dst)
    return dst


def _slugify(s: str) -> str:
    out = []
    for c in s.lower():
        if c.isalnum():
            out.append(c)
        elif c in (" ", "-", "_"):
            out.append("_")
    while "__" in (joined := "".join(out)):
        out = list(joined.replace("__", "_"))
    return "".join(out).strip("_") or "unnamed"


def _one_pixel_png() -> bytes:
    # 1x1 transparent PNG, fixed bytes — fallback only.
    return (
        b"\x89PNG\r\n\x1a\n\x00\x00\x00\rIHDR\x00\x00\x00\x01\x00\x00\x00\x01"
        b"\x08\x06\x00\x00\x00\x1f\x15\xc4\x89\x00\x00\x00\nIDAT\x78\x9cc\x00"
        b"\x01\x00\x00\x05\x00\x01\r\n-\xb4\x00\x00\x00\x00IEND\xaeB`\x82"
    )


__all__ = [
    "ASSETS_DIR",
    "AssembleResult",
    "assemble",
    "convert",
    "model_id",
    "sha256_of",
    "zip_folder",
]

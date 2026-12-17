<p align="center">
  <img src="docs/AC-to-svj logo.png" alt="AC to SVJ" width="180">
</p>

# AC → SVJ Converter  ·  beta 0.9.2

> **Repository:** https://github.com/RFloEng/AC_to_SVJ

Converts **Assetto Corsa** car data into the
[SVJ standard vehicle JSON](https://github.com/RFloEng/SVJ-standard-vehicle-json)
(v0.109 and later: ISO 8855 axes, SI units; SAE J670 files are still read) — runs a virtual Pacejka MF 6.2 bench on every
tyre section, and exports all KN5 mesh LODs as OpenUSD (`.usdz`, SVJ 0.105, with the movement of doors and wipers, the dashboard needles (`analog_instruments.ini`) and
the textures; needs `usd-core`), optionally with a glTF preview, or as plain `.glb`.

## Install

```bash
pip install -r requirements.txt
python gui.py
```

Opens a native desktop window. No browser required.

## SVJ → AC (`svj_to_ac/`)

The inverse converter lives in [`svj_to_ac/`](svj_to_ac/README.md): it takes an SVJ file
(v0.95 to v0.112, ISO 8855 or SAE J670 axes; a file's variants convert as cars of their own) and writes an Assetto Corsa `content/cars/<model>/`
folder (`data/*.ini`, `power.lut`, `ui`, and `<model>.kn5` with a default skin built from the
glTF / GLB or OpenUSD / USDZ mesh the SVJ points at), plus an optional FBX skeleton for KsEditor.
It reads the unified suspension of SVJ 0.100+ (`svj_to_ac/unified_view.py`) and the older corner
blocks, and brings the springs, dampers and anti-roll bars that other simulators define at the
element, as torsion bars or as force-length curves to AC's wheel-level values
(`svj_to_ac/wheel_rates.py`). It has been run on cars from Automobilista 2, Project CARS 1 and 2,
RBR, Race 07, Chrono and AC. The KN5 has not been tried in the game itself. Its tests run with
`python -m pytest svj_to_ac` from this folder, and `python svj_to_ac/smoke_test.py`; a bare
`python -m pytest` runs those and the converter tests (`pytest.ini`).

## Desktop GUI

`gui.py` is a standalone tkinter application with three tabs.

### 1 · Batch Conversion

Point at a `cars/` folder, click **Scan** to list every convertible car with
a tick-box, filter by name, uncheck what you don't need, then click
**▶ Convert selected**.

Output is written directly to a folder (auto-named sibling of the input, or
any folder you choose), one subfolder per car:

```
ac_svj_batch_YYYYMMDD_HHMMSS_convX.X.X_svjX.XX/
  {car_name}/
    {model}.svj.json           ← converted vehicle data
    conversion_log.txt         ← detailed per-car log with fit quality table
    {model}.tires_front_lateral.jpg
    {model}.tires_front_longitudinal.jpg
    {model}.tires_front_mu_vs_fz.jpg
    {model}.tires_front_mf62_camber.jpg
    {model}.tires_front_mf62_lateral.jpg
    {model}.thumbnail.jpg          (the car's AC preview.jpg, optional)
    meshes/{model}.glb         ← if KN5 → GLB enabled
  batch_summary.csv            ← fit quality for every axle/compound
  batch_run_TIMESTAMP.log      ← master log combining all cars
```

**Stop button** — cancels the run cleanly after the current car finishes.  
**Log window** — timestamped, colour-coded (green ✓ / red ✗ / orange ⚠);
**Save log** exports the full session to a `.log` file.

Cars with an encrypted `data.acd` are listed separately — unpack them via
Content Manager → Tools → Unpack Data and re-run.

### 2 · Tire Lab

Standalone Pacejka MF 5.2 / MF 6.2 bench — three input modes:

| Mode | How |
|---|---|
| **A · From car folder** | Paste any AC car path; reads `data/tyres.ini` automatically |
| **B · From tyres.ini file** | Browse to a bare `tyres.ini` |
| **C · Manual parameters** | Dial FZ0, DY0, DY1, DX0, DX1, LS_EXPY/X, camber, pressure, … by hand |

Displays five plots (MF 5.2 lateral / longitudinal / peak-μ-vs-Fz, MF 6.2
lateral+camber overlay, camber sensitivity & thrust) plus the full MF 5.2 and
MF 6.2 JSON blocks ready to paste into an SVJ file.

### 3 · Tyre Match

For a car that does not come from AC, the Pacejka coefficients can only be turned back into
AC's tyre parameters approximately. This tab does something better with your own library:

1. **Mark your cars.** Point it at `content/cars` (or press *Find it*: it looks in every Steam
   library). The folder is remembered and shared with the batch tab. *Scan tyres* describes
   every tyre section of every car by what it does (peak grip, cornering stiffness, load and
   camber sensitivity, how it falls off past the peak) using the approximate AC tyre model of `tire_lab.py` (our own, not checked against the game); the first scan
   takes about two minutes for 2,000 cars, later ones only read what changed.
2. **Pick the tyre to match:** a tyre set of an SVJ file (its Pacejka block, or the AC
   parameters it came from), or a tyre of another car.
3. **Choose what counts:** the axle and how much the size matters against the grip.
4. **Pick from the closest tyres** (match %, grip %, size %, compound, μ, Cα). *Compare curves*
   plots lateral and longitudinal force of the target against the candidate;
   *Copy tyres.ini section* / *Save section…* give you the candidate's own section.

`svj_to_ac` can write a `tyres.ini` from such a choice (`tyre_choice`, see
`svj_to_ac/ac_writers/tyres_ini.py`) instead of fitting the tyres.

## Conversion log detail

Every `conversion_log.txt` contains:

- Converter version, timestamp, full car path
- All parsing events (ini files found, ini keys resolved, defaults applied)
- Pacejka fit quality table (R², RMSE, Fz0, DY0, DX0 per axle/compound)
- Complete output file manifest

The master `batch_run_*.log` combines every car's log in one file for
post-hoc review or CI ingestion.

## Mesh pipeline (KN5 → GLB)

The converter reads the car's KN5 mesh files and exports one `.glb` per LOD
level (enable the checkbox in the Batch tab; requires `pygltflib`):

| LOD | Source file | GLB output |
|-----|-------------|------------|
| A (primary) | `{model}.kn5` | `{model}.glb` |
| B | `{model}_LOD_B.kn5` | `{model}_LOD_B.glb` |
| C | `{model}_LOD_C.kn5` | `{model}_LOD_C.glb` |
| D | `{model}_LOD_D.kn5` | `{model}_LOD_D.glb` |

The SVJ `assets.meshes` block lists every LOD that was found:

```json
"assets": {
  "meshes": [
    { "id": "lod_a", "uri": "meshes/car.glb",       "lod": "A" },
    { "id": "lod_b", "uri": "meshes/car_LOD_B.glb", "lod": "B" }
  ]
}
```

**Visual bindings (SVJ v0.99.2)**

The converter targets SVJ **0.100** and, when a KN5 is present, binds the parts
it can find to glTF nodes named `SVJ::<category>::<id>`. The exported GLB's
nodes are **renamed to match** (the original AC name is kept in the node's
`extras.ac_name`), so every binding resolves:

| AC node | SVJ `visual.node` | Carrier in the SVJ file |
|---------|-------------------|-------------------------|
| `BODY` (and aliases) | `SVJ::body::chassis` | `chassis.visual` |
| `SUSP_xx` / `UPRIGHT_xx` / `HUB_xx` | `SVJ::suspension::upright_fl` … | `suspension.<station>.visual` |
| `WHEEL_xx` | `SVJ::wheel::wheel_fl` … | `suspension.<station>.wheel.visual` |
| `DISC_xx` | `SVJ::brake::disc_fl` … | `suspension.<station>.brake.disc.visual` |

A part is bound only when the KN5 actually has a node for it. Not bound (no
reliable AC source, or no carrier object in the converter's output): wishbones
and other links (`placement: link_between_points`), steering wheel/rack,
calipers, springs and dampers.

**Mesh cleaning applied automatically:**

- **Runtime variants dropped** — blur-rim discs (`RIM_BLUR_*`,
  `rim blur lf/rf/lr/rr`) and damage panels (`*_DAMAGE`) are removed from the
  GLB (subtree and all) instead of being hidden, along with the low-res half of
  in-file LOD pairs (`COCKPIT_LR`, `STEER_LR` — only when the `_HR` twin exists,
  so `WHEEL_LR` = Left Rear is never touched). Cars no longer appear crashed,
  with spinning rims, or with doubled dashboards. Pass `keep_variants=True`
  (CLI: `--keep-variants`) to keep them.
- **Bimodal alpha detection** — materials with `blend_mode=1` are classified
  as hard-edge cutouts (`MASK`/`alphaCutoff=0.5`) or true transparency
  (`BLEND`) by inspecting the diffuse texture. Fixes grilles, belts, and
  licence-plate meshes that previously rendered as semi-transparent blobs.
- **Front-axle Z alignment** — the GLB root node is offset so the front axle
  sits at Three.js Z = 0, matching the SVJ physics skeleton without any
  manual offset.

**Materials and paint**

- **Livery colour** — on many Kunos cars the body diffuse is a shared grey
  sheet and the paint is a *flat* `txDetail` map that AC multiplies in. That
  colour is baked into `baseColorFactor`, resolved against the car's first skin
  (what AC loads by default; `default_skin=` / `--skin` to change).
- **Specular** — `ksSpecularEXP` × `ksSpecular` → roughness; `fresnelMaxLevel`
  → `KHR_materials_specular`; `sunSpecular` (car paint) →
  `KHR_materials_clearcoat`.
- **Robustness** — texture and skin names are matched case-insensitively, and
  meshes using vertex index 65535 are written with 32-bit indices.

**CLI**

```bash
python kn5_reader.py car.kn5 out.glb            # export + stats report
python kn5_reader.py car.kn5 --list-skins       # each skin and the colour it paints
python kn5_reader.py car.kn5 --skin none        # base = the KN5's embedded textures
```

The export prints node / triangle / material / image counts and the bounding
box (also available as `kn5_to_glb(..., report=dict)`).

Encrypted `data.acd` and CSP-protected KN5 files are refused and flagged, never
decrypted. If a car has an **unencrypted copy of its KN5 in a subfolder**, it is
detected and used automatically — see
[docs/ENCRYPTED_CARS.md](docs/ENCRYPTED_CARS.md) for how the folder should look.

### Skins / liveries (`KHR_materials_variants`)

When the **Embed skins** checkbox is enabled, all skin folders found under
`skins/` are embedded into each GLB via the
[`KHR_materials_variants`](https://github.com/KhronosGroup/glTF/tree/main/extensions/2.0/Khronos/KHR_materials_variants)
glTF extension — one variant per livery plus a **Default** variant:

```json
"KHR_materials_variants": {
  "variants": [
    { "name": "Default" },
    { "name": "red_bull" },
    { "name": "marlboro_1988" }
  ]
}
```

Each skin overrides only the diffuse textures that differ from the base car;
all other material properties (normals, roughness, alpha mode) are inherited.
Skins are embedded as full-resolution PNG/JPEG — no resolution reduction.

## Tyre model

### Vanilla AC (Pacejka MF 5.2)

`tyres.ini` sections containing `BY0`/`BX0`/`CY`/`CX` are processed with the
standard AC brush-tyre forward model and fitted to Pacejka MF 5.2 / MF 6.2
pure-slip coefficients via non-linear least squares.

### CSP Extended Physics tyres

Many cars — including all current Kunos DLC packs — use the
**CSP Extended Physics** tyre format, which replaces Pacejka slope coefficients
with a load-exponent / friction-falloff parameterisation.
The converter detects this automatically and maps each CSP parameter:

| `tyres.ini` key | Maps to | Notes |
|---|---|---|
| `DY0`, `DY1`, `LS_EXPY` | lateral friction model | direct |
| `DX0`, `DX1`, `LS_EXPX` | longitudinal friction model | direct |
| `FRICTION_LIMIT_ANGLE` | cornering stiffness `K_a` | `K_a = DY0·(1+FLEX·FZ0) / radians(FLA)` |
| `FALLOFF_LEVEL` | kinetic/peak ratio `KINETIC_RATIO` | direct |
| `FALLOFF_SPEED` | post-peak sharpness `sigma` | `sigma = 1.6 / sqrt(FS)` — higher = sharper |
| `CX_MULT` | longitudinal stiffness `K_k` | scales default by factor |

The fitted Pacejka blocks are identical in format to vanilla cars; the SVJ
`_source_params` field records which CSP values were used.

**Typical fit quality (CSP cars):**

| Car | Axle | Lateral R² | Long R² |
|---|---|---|---|
| Lancia Delta GRA `87` (rally, FS=2) | Front | 0.9981 | 0.9977 |
| Ferrari F2004 (F1 slick, FS=7) | Front | 0.9991 | 0.9882 |

The source tag in the conversion log reads `csp_extended` when all key
parameters were found, or `csp_mixed` when only some were present.

### Extended tyre data in SVJ

Beyond the Pacejka block, each tyre set in the SVJ carries additional
structural fields wherever the source `tyres.ini` provides them:

```json
"vertical_stiffness_n_m": 313466,
"vertical_damping_n_s_m": 593,
"angular_inertia_kg_m2":  1.6251,
"radius_angular_k":        0.0197,
"relaxation_length_m":     0.08957,
"speed_sensitivity":        0.003181,
"rolling_resistance": { "k0": 9, "k1": 0.00065, "k2": 5154, "pressure_gain": 0.51 },
"pressure_model": { "static_psi": 21, "ideal_psi": 30, "spring_gain": 7748, ... },
```

CSP-only values (`FALLOFF_*`, `DY_REF`, ...) are used by the fit and not written: they are not
part of the Pacejka model the SVJ carries.

## Coordinate system

AC uses `(X-right, Y-up, Z-forward)`. The converter writes SVJ 0.109 files in **ISO 8855**
(`X` forward, `Y` left, `Z` up, `_metadata.physics_frame: "ISO_8855"`): the model is built in SAE J670
`(X-forward, Y-right, Z-down)`, `svj = (ac.z, ac.x, -ac.y)`, and converted at the end with the
standard's rule (`[x, -y, -z]`, quaternions left-multiplied by `(1, 0, 0, 0)`, `Ixy`/`Ixz` negated).
`converter.build_svj(..., frame="SAE_J670")` still writes the old frame. Tyre sets carry
`pacejka.axis_system` and `reference_load_N`, so the standard's MF 6.2 evaluator runs them.

All suspension pickup keys (`WBCAR_*`, `WBTYRE_*`, `LINK_*_CAR`,
`PANHARD_CAR`, `WATTS_CAR`, `STRUT_CAR/TYRE`, `TRAIL_CAR`, `SEMI_TRAIL_CAR`)
share the same lateral convention: the AC X component is an
*inboard-positive* offset from the **wheel centre** — not from the car
centreline. Absolute lateral position = `half_track − X`.
Vertical shift: `chassis_z_offset = −rolling_radius`.

## Suspension type coverage

| AC `TYPE` read | SVJ `system_type` | Links | Written back as |
|---|---|---|---|
| `STRUT` / `0` | `macpherson` | strut, lower arm, tie rod / toe link | `STRUT` |
| `DWB` / `1` | `double_wishbone` | upper / lower wishbone, tie rod / toe link | `DWB` |
| `ML` | `multi_link` | five rods (`JOINT0`..`JOINT4`) | `ML` |
| `2` / `MULTILINK` | `multi_link` | arms plus synthesised lateral and toe links | `DWB` |
| `AXLE` / `3` | `solid_axle` | the rods of `[AXLE]` | `AXLE` + `[AXLE]` (rear; a front solid axle becomes `DWB`) |
| `4` / `5` | trailing / semi-trailing arm | arm pivot and outer | `DWB` with the arm's motion (note in the log) |

## What the AC round trip keeps

AC → SVJ → AC keeps `TOTALMASS`, the `[DATA]` brakes, gear ratios with reverse, shift times,
`[DIFFERENTIAL]` / `[AWD]` / `[AWD2]`, clutch, shift profiles, the wings (name, index, size, gains,
tables), fuel, consumption, tank position, `[ARB]` (also `0`), tyre pressure and `RIM_RADIUS`.
Values the SVJ has no field for are under `x_assettocorsa` (`mass`, `brakes`, `fuel`, `arb`,
`tyres`, `drivetrain`, `aero.wings`).

- `chassis.mass_total` is AC's `TOTALMASS` as written: it includes the driver and no fuel.
- Brake wheel torques are `MAX_TORQUE` x `FRONT_SHARE` (front) and x (1 - `FRONT_SHARE`) (rear);
  `MAX_TORQUE` written back is front plus rear, with `brakes.bias` as the share.
- SVJ shift times are in seconds (AC: milliseconds). A wing coefficient is its gain x table at
  `ANGLE`, on its own `CHORD` x `SPAN`; downforce is negative. Without a `[BODY]` section the
  global coefficients are the sum of the wings on 1.8 m2, an estimate. For wings from AC the
  stored section and tables are written back: editing a component's coefficients has no effect.
- Not kept: `TYPE=AXLE` and `COSMIC` geometry, compound names and the default compound.

## Files

| File | Purpose |
|---|---|
| `gui.py` | Standalone desktop GUI (tkinter) — main entry point |
| `converter.py` | SVJ assembly engine — pure conversion logic |
| `kn5_reader.py` | KN5 mesh reader → multi-LOD GLB exporter with skin embedding |
| `svj_migrate/` | Pieces vendored from the standard (axis frames, MF 6.2 evaluator, mesh check, suspension migration, loop-closure solver) and the USD writer |
| `svj_to_ac/` | The inverse converter: SVJ → AC folder, spring / damper / bar conversion, KN5 writer (see its README) |
| `tire_lab.py` | AC tyre forward model + MF 5.2 / MF 6.2 fitter + plots |
| `ac_parsers.py` | All `.ini` / `.lut` parsers |
| `acd_reader.py` | Car-data loader (`data/` or `data.acd` detection) |
| `smoke_test.py` | 62-check regression suite against `test_car/` |
| `test_*.py`, `svj_to_ac/tests/` | Converter tests (147) and SVJ → AC tests (267) |
| `test_car/` | Synthetic MX-5 ND2 with every field populated |
| `examples/` | Reference SVJ from real Kunos data (`ks_mazda_mx5_nd`) |
| `DEVELOPMENT.md` | Coordinate conventions, data-source map, contributor notes |
| `ROADMAP.md` | Planned improvements |
| `TIRE_LAB_ROADMAP.md` | Detailed Pacejka extension spec |

## Fit quality (test car)

| Axle | Lateral R² | Longitudinal R² |
|---|---|---|
| Front | ≥ 0.999 | ≥ 0.988 |
| Rear | ≥ 0.999 | ≥ 0.990 |

## Third-party notices

No third-party source code is bundled. Runtime Python dependencies
(`numpy`, `scipy`, `matplotlib`, `Pillow`, `pygltflib`, `usd-core`) are installed via
`pip` and are all permissively licensed. `tkinter` is part of the Python
standard library. See `THIRD_PARTY_NOTICES.md` for full credits.
The Pacejka MF 5.2 / MF 6.2 formulas are mathematical facts and not
copyrightable; the implementation is original.

## License

[MIT](LICENSE) — https://github.com/RFloEng/AC_to_SVJ

Intended for use with AC car data you have legally obtained.

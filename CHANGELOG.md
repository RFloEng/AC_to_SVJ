# Changelog

All notable changes are documented here.

## [Unreleased]

### SVJ 0.120

- Output is now declared SVJ **0.120** and passes the standard's schema and `tools/validate.py` (checked on two real cars; before, `brakes.handbrake` failed it:
  v0.115 wants `torque` per wheel and `axle`, the converter wrote `max_torque`). The hand brake is `{torque, axle: "rear"}`; AC's `HANDBRAKE_TORQUE` is taken as
  the torque of each rear wheel (not checked in the game). `svj_to_ac` reads both forms, and `SUPPORTED_VERSION` is 0.120: the fields of 0.113 to 0.120 that it
  does not use (cameras, scripts, ABS/TC levels, boost, clutch capacity, differential speed curve, tyre class) are ignored, with a note in the log.
- `svj_migrate/svj.schema.json` is the standard's schema (Apache-2.0); `test_schema_conformance.py` validates the converter's output against it.
- **ABS and traction control** (0.118): `electronics.ini` is read (it was not before, and the file written for AC had no `[ABS]` or `[TRACTION_CONTROL]`).
  `brakes.abs` and `driver_controls.traction_control` get `enabled` (`PRESENT`), the slip limit, `cycle_rate` / `update_rate` (`RATE_HZ`), `min_speed`, and
  `levels[]` + `active_level` from the `CURVE` table. AC gives a limit, not a window, so `slip_target` is `[v, v]`; the starting level is the one nearest to
  `SLIP_RATIO_LIMIT` (AC does not say). Back to AC the sections and the level table (`abs_settings.lut`, `tc_settings.lut`) are written; `[EDL]` is carried.
- **Turbo boost** (0.116): `[TURBO_n]` becomes `aspiration.chargers[].boost` (`max_pressure` and `wastegate_pressure` in Pa, `spool_time_up/down` from
  `LAG_UP/LAG_DN`). `LAG_*` are taken as per-step filter factors of AC's 333 Hz physics (`tau = -dt / ln k`), an assumption not checked in the game. The AC values
  stay in `engine.turbos`, and `[TURBO_n]` / `[BOV]` are now written back to `engine.ini` (before, a turbo car came back without its turbo).
- **`svj_migrate/` re-vendored from the standard's `svj-py/svj/`** (commit fa153f7, SVJ 0.120; the code left `tools/`): the loop solver (faster, same
  results), constraint algebra, multibody, setups, variants, frame, tyre model and the suspension migration. One local change: the wheel hinge axis follows the
  document's frame (the standard now assumes ISO 8855; the converter migrates in SAE J670), so the SVJ and the animations stay as they were; checked on five real
  cars (identical SVJ) and by the suite.
- **UV portability profile** (spec 22.11) in `gltf2usd.py`: every UV set is converted (`st`, `st1`, ...), the base colour's set is `st`, each texture reads the set
  it declares, and V is flipped on every set. Our URI confinement, texture handling and the omitted occlusion map are kept.
- **Lua scripts** (0.119): AC cannot run them, so `controllers[]` and a tyre set's `script` are named in the conversion notes and the declarative values (the
  `fallback`, the Magic Formula) are used. AC -> SVJ writes no script. `test_scripts.py`.
- **Batch check against the standard's `validate.py`** (44 real cars, every 45th of the install): all valid. It found two things, both fixed: a bump stop whose gap is
  longer than its spring gave a negative `free_length` (local change in `migrate_suspension.py`), and a turbo wastegate above `MAX_BOOST` (clamped in the SVJ; the AC value stays
  in `engine.turbos`). The only warning left is a torque curve that goes past `max_rpm`, which the cars' own `power.lut` do.
- **Driver camera** (0.117): `dash_cam.ini` (the eye point) is carried like the other game files and becomes `cameras[]` (`kind: "driver"`); an edited position is
  written back. AC's other cameras (`cameras.ini`) stay in `x_assettocorsa.native_files`. Needs the KN5 (the placement), as the other game files do.

### Solid axles and trailing arms

- `TYPE=AXLE`: the rods of `[AXLE]` are now read (they were not: the SVJ got links made from the unused `WBCAR_*` keys) and written back.
  Checked on 272 installed cars: all convert, and on 271 the rods, `TYPE` and the `[AXLE]` settings come back to within 2 mm; the other
  writes one rod twice and gets it back once. The rods may come back in another order. AC's X is
  taken as pointing left, as in the KN5; not confirmed in the game.
- A trailing or semi-trailing arm is written as the double wishbone whose body-side points are on the arm's pivot axis (same motion on a
  rear axle; a steered axle's steering is not reproduced). Not tried in the game.

### Safety and AC round-trip fidelity fixes

- Untrusted names stay in their folder: animation and controller names, table references, archive
  car folders, mesh / image / buffer `uri`. A locked `preview.jpg` no longer fails a car.
- `brakes.ini`: AC's `[DATA]` section is read and written (old layout still read).
- `TOTALMASS` is read and kept. `suspensions.ini` `TYPE` is written by name (`DWB`, `STRUT`, `ML`;
  `ML` is read); rear toe links are written; `[ARB]` 0 stays 0.
- `drivetrain.ini`: shift times (now seconds in the SVJ), reverse, clutch, diff locks,
  `[AWD]` / `[AWD2]`, shift profiles. No invented `REAR_BIAS` for AWD.
- `aero.ini`: wings named `BODY` are kept, with tables, size and gains; no invented body.
- Fuel tank axes, consumption (default 0.003, was 0.1), tyre pressure, `RIM_RADIUS`.
- The first tyre compound (`[FRONT]`) is no longer dropped beside `[FRONT_1]`; compounds are
  written as `[FRONT]`, `[FRONT_1]`, not `[FRONT_0]`.
- `gltf2usd`: CUBICSPLINE, rest pose from the node, animated `matrix` nodes.
- Suspension animation: 101 frames; a travel that does not close is narrowed, not dropped.
- SVJ -> AC batch: same-named files stay apart; the combined zip holds each car once.
- `pytest` runs from the root; batch output is in `.gitignore`.
- Tests: 147 converter, 267 SVJ -> AC.

### SVJ -> AC: suspension travel (`SUSP_xx`), native AC files, gltf2usd parity

- `ksanim_writer.write_suspension` names each wheel station's upright node `SUSP_LF/RF/LR/RR` and writes
  `animations/car_SUSP_<corner>.ksanim`: 100 frames, droop to bump over +-40 mm around the static pose (as Kunos' cars), solved with
  `svj_migrate/loop_solver.py` outward from the static pose; arms/links bound to a mesh node move too. A corner whose mechanism does not
  close is skipped with a log note. On the Murcielago all four corners are written (the node rises 80 mm over the frames). The travel
  range and node set are assumed, not read from AC; not run in the game.
- AC -> SVJ keeps `lights.ini`, `cameras.ini`, `damage.ini`, `ai.ini` in `x_assettocorsa.native_files` (`ac_native_files.py`; camera
  vectors converted to ISO 8855), and SVJ -> AC writes them back (`ac_writers/native_files_ini.py`).
- `svj_migrate/gltf2usd.py`: sampler wrap modes, metallicRoughness and emissive textures; KHR_texture_transform / texCoord are noted.
- Still not carried: `lights.ksanim`, flames/mirrors/colliders/dash_cam/driver3d/ambient_shadows positions.
- Tests: 147 converter, 237 SVJ -> AC.

### SVJ -> AC: door, bonnet, boot and wiper animations

- `svj_to_ac/ksanim_writer.py` writes `animations/*.ksanim` for the movable parts of the SVJ (a `revolute` / `translational` joint from the
  chassis to an `attachment` body that is not a needle, with the pose values): each frame turns the node's world matrix about the joint's
  axis through its pivot (any pivot, not only one at the node's origin) and gives the local transform below the parent. A part that came
  from AC keeps its node name and its animation name (`x_assettocorsa.moving_parts`), else the file is `car_<pose id>.ksanim`. An
  animation called `*wiper*` goes there and back. Checked on the Murcielago: the door and engine-bay animations end at the same
  quaternion and position as the originals (20 and 18 frames instead of 100, linear in angle); the wiper loop matches the rest pose.
- Still missing: which names the game itself looks for is unconfirmed (an animation under another name will not play from its triggers),
  nothing was run in the game, and the suspension travel (`SUSP_xx`), steering-wheel rotation, shifter and driver animations are not written.
- Tests: 146 converter, 230 SVJ -> AC.

### SVJ 0.112: variants

- `svj_to_ac` reads SVJ 0.112. A file's `variants[]` (alternative engines, parts, geometries: spec 29.5) are named in the log;
  `convert_one(path, out, variant="<id>")` applies one to the base before anything else (the standard's `variant_check.py` and
  `setup_check.py`, vendored in `svj_migrate/`) and writes it as its own car, folder `<model>_<id>` and name `<name> (<id>)`;
  `variant="all"` writes the base and every variant. The GUI's tab 2 has a "Variant" box for both. Checked on the standard's MX-5
  template: `turbo_kit` gives 266.5 N*m peak against 205 N*m, and `high_front_roll_centre` moves the upper front pivot 12 mm in
  `suspensions.ini`. A variant that does not apply is a load error naming the reason.
- AC -> SVJ writes no variants (AC has none); its output is unchanged and validates with the 0.112 tools (checked on the Murcielago, with its needles).

### Dashboard needles, both ways

- **AC -> SVJ.** `data/analog_instruments.ini` is read (`ac_parsers.parse_analog_instruments`) and each needle that exists in the
  KN5 becomes a hinged body like a door: the pivot is the node's origin, the axis its local Z (the normal of the flat pointer, signed
  to point into the dash, so a positive angle is clockwise from the driver's seat), the joint range runs from the angle at the
  signal's minimum to the one at its top reading (rpm limiter, `MAX_FUEL`, the speed LUT's last speed; 120 / 150 degrees C for water /
  oil temperature; 270 degrees when the data gives none, flagged `max_value_est`). The body carries `x_instrument` with the signal,
  the AC section and node name, ZERO / STEP / MIN_VALUE and the value-to-degrees table, and each needle has a pose `gauge_<signal>`.
  Tested on the Murcielago (rpm, speed, fuel, water). A table is read as degrees (a 0-270 dial), as Kunos' cars use it: inferred, not
  documented.
- **SVJ -> AC.** The bodies with `x_instrument` are written back as `data/analog_instruments.ini` (and their LUT files), and their KN5
  nodes get the AC names so the game finds them. Needles of an SVJ from another simulator have no such block and are not written.
- **KN5 node frames.** `car.kn5` now gives every part the frame the forward converter's files have for it (turned 180 degrees about X
  in the glTF, undone on the way back): a car that goes AC -> SVJ -> AC has its original wheel, steering and needle frames, which the
  game turns by. Before, they came back rotated 180 degrees about Z, so a wheel would have spun the wrong way. World positions are
  unchanged. Still not tried in the game; meshes made elsewhere are assumed to follow the same convention.
- Tests: 146 converter, 226 SVJ -> AC (230 with the animations).

### SVJ -> AC: current SVJ, other simulators' springs, 3D models

- `svj_to_ac` reads SVJ 0.95 to 0.111 (the version warning is only for files newer than 0.111).
- Springs, dampers and anti-roll bars of other simulators are brought to AC's wheel-level values (`svj_to_ac/wheel_rates.py`):
  a wheel-referenced rate as it is; an element rate times MR squared, with MR the file's own `motion_ratio`, else measured with the
  standard's loop-closure solver (vendored as `svj_migrate/loop_solver.py`; on the RBR files it reproduces the ratio their own files
  state), else a strut's vertical share; torsion bars through the lever of the bar; force-length curves through their slope at the
  reference pose; springs in parallel on a wheel are added, helper springs, stops and packers are not the main spring; a damper's scalar
  `damping` becomes a bump and rebound curve; bars use `wheel_rate_equiv`, else `bar_rate` over a lever squared (a `bar_rate` too stiff to
  be N*m/rad is read as a wheel rate). Stops given as one force-length curve give both gaps.
- 3D models: `car.kn5` is written from the mesh the SVJ points at (`assets.meshes`: glTF / GLB or OpenUSD / USDZ, `mesh_scene.py`,
  `kn5_writer.py`), with a default skin. Parts named `SVJ::wheel::wheel_fl`, `SVJ::brake::disc_fl`, `SVJ::steering::wheel` become `WHEEL_LF`,
  `DISC_LF`, `STEER_HR`; materials become `ksPerPixel`, `ksPerPixelNM`, `ksPerPixelAT` or `ksPerPixelAlpha` with the specular power from the
  roughness. The placement is the exact inverse of the KN5 reader (same bounds after going back through it; wheel x equals the original
  Murcielago's). Written for each of AMS2, Project CARS 1 and 2, RBR, Race 07, Chrono and AC cars; not tried in the game itself.
  New option "Write the 3D model" in the single and batch tabs; a file uploaded on its own has no mesh beside it.
- The forward converter now writes an AC anti-roll bar as `wheel_rate_equiv` (N/m at the wheel, the spec's field) and declares its damper
  curves as wheel-level, so a round trip through SVJ gives AC the values it started with.

### SVJ 0.109: ISO 8855 axes (X forward, Y left, Z up)

- `converter.py` writes ISO 8855 by default (`frame="ISO_8855"` parameter; `"SAE_J670"` still available). The model is
  built in SAE and converted at the end by `to_iso_frame()` using the standard's rule: vectors `[x, -y, -z]`,
  quaternions left-multiplied by `(1, 0, 0, 0)`, `Ixy`/`Ixz` negated. `_metadata.physics_frame` declares the frame.
  If the suspension cannot be written in unified form the file falls back to SAE, so it is never mislabelled.
- Tyres: Pacejka sets declare `axis_system` and carry `reference_load_N` so the standard's MF 6.2 evaluator
  (`svj.tiremodel`) runs them. AC's additive camber thrust is reproduced by `pKy6 = pVy3 = -CAMBER_GAIN`.
- Vendored from the standard: `svj_migrate/frame.py`, `tiremodel.py`, `mesh_check.py`, updated `migrate_suspension.py`.
- `svj_to_ac` normalises either frame to SAE when loading, so ISO and SAE files give identical AC output
  (`svj_to_ac/tests/test_frames.py`).
- Checked against the standard at v0.111 (reference pose, spring law, steering wheel checks): our files pass its validator once the
  version is read as 0.111, after two fixes. The wheel hinge axis now points to the vehicle left, so a positive coordinate is
  forward rolling (spec 24.4); wheels carry an estimated spin inertia (solid disc, flagged `_est_rotational_inertia`) because every
  body with mass needs a tensor. Files are still stamped 0.109; vendored `frame.py` updated for the `column_axis` key.
- Checked in the standard's viewer (v4.8): Sera and Murcielago in ISO load upright with wheels, axles and CG aligned to
  the mesh; the SAE variant of the same car loads to the same result.

### Batch output: AC thumbnail, JPEG tyre plots

- The batch writer copies the car's AC thumbnail (`preview.jpg` of the first skin, the one the game loads by default;
  the first skin that has one otherwise) to `<model>.thumbnail.jpg` next to the SVJ. New GUI option "Include AC
  thumbnail" (on by default); archives extract the `preview.jpg` files even without the skins.
- The tyre comparison plots are JPEG (`.jpg`, quality 85) instead of PNG: about a quarter smaller on the Murcielago.

### USD meshes keep their transparency

- Images of materials that do not read their alpha (opaque materials, normal maps) are written without the alpha channel.
  KN5 diffuse maps such as BODY_AO often have alpha 0 everywhere; Blender's USD importer treats the PNG as straight alpha and
  loses the RGB there, so the paint came out black (the glTF importer marks those images channel-packed, which is why the GLB
  was fine). Blended / cut-out materials keep their alpha.
- The texture files in the USDZ are named after the source image (`BODY_AO.png`), as in the GLB, instead of `tex_N`.

- The glTF base-colour factor now tints the base texture in the USD (`scale` on the `UsdUVTexture`). It was dropped, so
  paint whose colour is the factor times a grey texture (the Murcielago's yellow) came out grey/black in Blender.

- `gltf2usd` ignored the glTF `alphaMode`, so glass, headlights and cut-out grilles came out opaque.
  Now `BLEND` and `MASK` take the opacity from the base-colour texture's alpha, `MASK` also sets
  `opacityThreshold` from `alphaCutoff`, and `OPAQUE` forces opacity 1. Tests in `test_usd_alpha.py`.
- The USD material also takes the glTF clearcoat (`clearcoat`, `clearcoatRoughness`), the reflectance
  cap `KHR_materials_specular` (as `ior`, F0 = 0.04 x factor). AC's detail map is not carried: as
  `occlusion` USD viewers show the tiled pattern at full strength (Toyota Sera interior), unlike glTF's ambient-only AO.

### Test cars: SVJ from RBR, Project CARS 2 and Race07 into AC, with a borrowed model

- `assemble(..., model_name=, donor_car=)` copies the 3D model, skins, textures, animations and
  sound bank of an installed AC car into the new car (its data, UI and CSP configuration stay
  behind), so a converted car can be driven before it has a model of its own: the physics are the SVJ's,
  the looks and wheel positions the donor's, said in the log.
- Found by building a car from each: a file without `vehicle_info` is named after the file; a corner
  without `position` gives its wheel centre from the upright's hardpoints (Race07's origin is at the CG, not
  at the front axle, which had made every pickup and the CG share wrong); `BASEY` is the CG's z minus
  the wheel centre's z, true in any frame; tyres given per axle (`tires.front` / `tires.rear`) and
  the short magic formula (`B`, `C`, `D`, `E`, with `D` the friction coefficient) are read; one tyre set
  named "default" serves both axles, with the size from the wheel when the set has none.

### SVJ from other simulators: BeamNG, Forza, Project CARS, rFactor and the standard's examples

- Tried on 33 BeamNG files, one each of Forza Horizon, Project CARS and rFactor, and the 29
  vehicle examples of the standard: 51 convert, 14 are refused with a reason (12 have three or
  four axles, which an AC car cannot have; one is a tyre, not a vehicle; one more is missing its
  chassis). All 51 read back with AC_to_SVJ as four-wheel cars.
- **Missing sections are filled in** (the standard makes tyres, powertrain and brakes optional): a
  generic road tyre of the wheel's size, generic brakes and drivetrain, each said in
  `conversion_log.txt` as `NOTE [loader]`. A null year or mass no longer stops the loader.
- **Suspension types the standard has and AC does not** map to the closest AC type: de Dion and
  beam axle to the solid axle, torsion beam and leading arm to the trailing arm, swing and
  pendulum axle to the semi-trailing arm, Chapman strut to MacPherson, parallelogram to the
  double wishbone.
- **No suspension geometry** (BeamNG's corners hold a hub centre only): a typical double
  wishbone for the track is written, marked `PLACEHOLDER` in the file and in the log, so the car
  loads instead of failing.
- **The log says what looks wrong** in the source: a centre of gravity that puts 92 % of the weight
  on the front axle, a track that does not match the hub centres (both true of the BeamNG files).
- **The tyre fit works around the car's own wheel load**, from its mass and CG, instead of the
  reference load of the other simulator (17,100 N for a Skip Barber, whose wheels carry about 1,200 N);
  `FZ0` is that wheel load. `CX_MULT` is no longer written: the longitudinal stiffness of
  `tire_lab`'s AC model is scaled so oddly that the fit only hit its bound.

### SVJ from other simulators (tried on the Richard Burns Rally files)

- **Tyres without AC parameters.** An SVJ whose tyre set has only a Pacejka block (the standard's
  `pacejka`, MF 5.2 / 6.2) made `svj_to_ac` stop with `PacejkaInverseError`. The block is now
  fitted with AC's tyre model (as `tire_lab` has it) at five loads, giving `DY0` / `DY1` /
  `LS_EXPY`, `DX0` / `DX1` / `LS_EXPX`, `XMU`, `FRICTION_LIMIT_ANGLE` (the slip angle of the
  lateral peak) and `CX_MULT`, plus size, `RATE` and `DAMP` from the set; compounds get `NAME` and
  `SHORT_NAME` from the set's name and the file gets `[HEADER]` / `[COMPOUND_DEFAULT]`.
- **An arm given as one hinge.** A link joined to the chassis by a single revolute joint now
  gives AC its two pickups: two points of the hinge axis, 0.15 m either side of the joint (an
  estimate, marked `_est`). The main spring and damper are found among helper springs, packers
  and stops; a MacPherson spring's motion ratio is the vertical share of its axis; bump and
  rebound stops engage after the element's length at the reference pose minus the stop's free
  length, at the wheel (`BUMPSTOP_UP` / `_DN`, `BUMP_STOP_RATE`).
- On 67 RBR cars (SVJ 0.103) the conversion runs to the end. Converted back to SVJ with
  AC_to_SVJ, mass, wheelbase and track are exact, the front spring rate within 2 to 5 %, the
  front tyre's peak grip within 5 % and its cornering stiffness within 8 %. Not checked in AC
  itself.

### Tyre Match: pick the closest tyres of your own library

- New tab **3 · Tyre Match** (`gui_tyre_match.py`, logic in `tyre_match.py`). The user marks where
  their AC cars are (`ac_paths.py` also finds Steam libraries and remembers the folder), the
  library is scanned into a cache, and the tyres of any SVJ file or any car are ranked against it
  by behaviour (peak grip at three loads, cornering and longitudinal stiffness, slip of the
  peak, fall-off, camber thrust, from AC's own tyre model for the library and from the AC
  parameters or the Pacejka block for the target) and by size, with the weight of the size in
  the user's hands. A curve comparison plot and the chosen car's own `tyres.ini` section can be
  copied or saved. 560 tyre sections of 164 cars scan in 10 s.
- `svj_to_ac` writes a `tyres.ini` from such a choice: `tyres_ini.write(doc, out,
  {"cars_dir": ..., "front": {"car": ..., "section": ...}})`, keeping the converted car's width,
  radius and rim.

### SVJ → AC joins this repository

- The inverse converter (`RFloEng/SVJ_to_AC`, v0.1.0) is now `svj_to_ac/`, with its tests and
  smoke test; they find AC_to_SVJ's modules one folder up instead of a sibling clone.
- It read only the SVJ 0.95 corner blocks and failed on a file from this converter
  (`missing required section(s): suspension`). `unified_view.py` derives them from the
  bodies, joints and elements of SVJ 0.100+; wheel stations, links, the strut, springs,
  dampers, bump stops and anti-roll bars are read back.
- Pickups are measured from the wheel centre on all three axes (the old writer left the
  tyre radius on the vertical axis and the wheelbase on the rear axle's longitudinal one), so
  a file whose origin is not on the front axle comes out right. On the MX-5 converted from
  AC, the front and rear `WBCAR_*` / `WBTYRE_*` match the original `suspensions.ini`.
- `suspensions.ini` is written with AC's own keys: `DAMP_BUMP`, `DAMP_FAST_BUMP`,
  `DAMP_FAST_BUMPTHRESHOLD` (and rebound) from the damper curve, `BUMP_STOP_RATE`,
  `BUMPSTOP_UP` / `_DN`, `HUB_MASS` (both wheels), `STATIC_CAMBER` in degrees, `BASEY` from
  the CG height, `[BASIC] WHEELBASE` / `CG_LOCATION`, and the anti-roll bars in `[ARB]`. The old
  writer used keys the game does not read (`BUMP`, `REBOUND`, `CAMBER`, `WHEEL_MASS`).
- Tyre sets are read with `pacejka_mf52` beside `pacejka` (this converter's layout) as well as
  under `models`.
- Not done yet: the other `.ini` files are far from complete against a real car, the tyre fit for
  an SVJ that does not come from AC, and the 3D model.

### OpenUSD meshes, the default (SVJ 0.105 / 0.106, spec 22.10)

- **USD is now the mesh format; glTF is the second option.** `build_svj(mesh_format=...)` takes `"usd"` (the
  default: each LOD as a `.usdz` package), `"usd+glb"` (the same, with the GLB kept beside it as the
  entry's `preview`, for viewers that read glTF only; the file declares 0.106) or `"glb"` (as before).
  The batch tab's *Meshes* box offers the same three. The GLB is made as before and converted
  with the standard's `gltf2usd.py` (vendored as `svj_migrate/gltf2usd.py`, with the `mesh_check.py` it needs,
  commit af68666), extended to carry the textures (base colour and normal maps as `UsdUVTexture` into
  `UsdPreviewSurface`, packed in the USDZ) and the movement of parts. `usd-core` is in `requirements.txt`; without it,
  or if a file cannot be converted, the GLB is kept and the entry says `.glb`.
- **Animation (rule 8 of 22.10: only as a copy of the JSON).** The nodes of the parts the SVJ has a joint and a pose for
  (doors, wipers, shifter, headlight: the `SVJ::body::*` nodes of the movable parts) get their movement from the
  ksanim as translate / orient / scale time samples; each animation has its own window of the timeline
  (30 time codes per second, listed in the layer's `svj.animations`, one sample returning the node to its
  rest pose). The suspension's travel (hubs, arms, springs) is not carried: the SVJ has no joint for those
  nodes and the rule forbids kinematics the JSON lacks. The standard's `integrity_check.py --meshes` reads
  the doors' and wipers' animation and notes that the JSON wins.
- The binding names stay `SVJ::category::id` (prim `SVJ__category__id` with `svj:node`), entries carry
  `format: "usd"`. On the MX-5, 364 nodes, 154 meshes, 198k triangles, 23 textures and 11 animated nodes go across,
  12.6 MB against 21.5 MB for the GLB. Not carried: the other skins (only the default).
- A file with meshes declares the asset's axes, `_metadata.coordinate_system = {up: Y, forward: -Z, handedness:
  right}` (spec 22.4); the physics stay SAE J670.
- **Checked against the standard's mesh check (commit e4bc53f, which now reads `wheel_stations[]` and
  `constraints[]` and attributes animation to the nearest bound node):** USD, USD with preview and GLB
  outputs of the MX-5, the Touareg and the Escort give no warning, only the notes that the JSON wins over
  the door's and wipers' animation. The GLB no longer animates the suspension's travel either
  (`animation_nodes` of `kn5_all_lods_to_glbs`): the SVJ has no joint for those nodes, so the asset
  moves only the doors, wipers, shifter and headlight that it has.

### Dampers and bump stops of vanilla AC

- **Dampers are AC's own two slopes.** The bump and rebound curves were synthesised from one
  scalar with an invented shape, and the rebound scaled by 1.5; `DAMP_FAST_*` and the
  thresholds were ignored. Now, when the car gives `DAMP_BUMP` and `DAMP_REBOUND`, the curves
  are force against speed as AC applies it: `DAMP_*` up to `DAMP_FAST_*THRESHOLD`, then
  `DAMP_FAST_*` (a straight line without a second slope). Without damping in the file the old
  plausible shape is kept.
- **Bump stops were lost in the unified suspension.** For a car without CSP tables they were
  written under `damper.bumpstops`, which the migration does not read, and the parser looked
  for `BUMPSTOP_RATE` (AC's key is `BUMP_STOP_RATE`). They are now `bump_stop` (gap
  `BUMPSTOP_UP`) and `rebound_stop` (gap `BUMPSTOP_DN`) with `BUMP_STOP_RATE`, so the
  migration writes the stop springs of the standard; `PACKER_RANGE` goes to
  `static_setup.x_packer_range`. `PROGRESSIVE_SPRING_RATE` is read as well as the old name.
  Regenerate cars converted before this.

### Tyre size and CSP values

- **Marked tyre size.** AC stores `WIDTH`, `RADIUS` and `RIM_RADIUS` and nothing about the
  size on the sidewall; the converter derived a size code (`205/39R18`) from them. Where the
  car's author wrote the size in `tyres.ini` (a tyre section's `NAME=Avon CR322 185/70R13`, or
  the comment lines `;F 235/40ZR18 ...` / `;R ...`), the set now carries that size (`size_code`,
  `section_width`, `aspect_ratio`, `rim_diameter_code`, rim diameter) with
  `x_size_code_source`; the measured section height and overall diameter stay what the
  physics gives. A mark that contradicts the physics (rim off by more than an inch, width off
  by 25 %, aspect ratio by 20 %) is ignored and noted in `x_size_code_note`. In a large
  install 61 cars carry such a mark. Everything else is still derived and flagged `_est`.
- **CSP-only values are no longer written.** `tires.sets.<key>.csp` (`FALLOFF_LEVEL`,
  `FALLOFF_SPEED`, `DY_REF`, `DX_REF`, `CX_MULT`, `FLEX_GAIN`) is gone: the fit uses them, but
  they are not part of the Pacejka model the SVJ carries and meant nothing to a consumer.

### Suspension migration updated to the standard (commit 5561ab6)

- `svj_migrate/` is re-vendored from the standard's `tools/` (it was 045bb40). Two changes
  to the suspension as written: a **two-pivot arm** (wishbone, trailing, semi-trailing) is no
  longer collapsed into one revolute joint at its first pickup but written as **two
  `spherical` joints at the real pickups** (`ball_<arm>_inboard_1` / `_2`, each with its
  bushing); a MacPherson **strut top mount is `spherical`**, not `fixed` (a fixed top left the
  upright with no motion under wheel travel). On a MacPherson car the joints go from 10
  revolute, 12 spherical and 4 fixed to 6 revolute and 24 spherical, none fixed. The file still
  declares 0.100 and validates with the standard's validator, constraint and integrity checks.
- The standard's loop-closure solver (`tools/loop_solver.py`) reads the converted files. Its
  alignment check says the geometry gives 0 camber where `STATIC_CAMBER` declares some: AC
  applies static camber at the wheel and the hardpoints are at zero camber, so the difference
  is in the data.

### Fixes found checking `rw_gra8_ford_escort_gravel`

- **Suspension arms were exported as movable parts.** The `ARM_*` meshes that
  `car_susp_*.ksanim` moves with the hub became bodies hinged to the chassis (20 of them on
  this car, with `susp_lf` ... poses). An animation that turns a hub, wheel or steering node
  is the suspension (or the steering with its driver rig) travelling, so none of its nodes is
  a movable part now; the suspension model covers them. The GLB animation is unchanged: it is
  the ksanim as written (frame 0 full droop, the middle frame the rest pose, the last full
  bump, about +-16 cm on this car).
- **Static camber was in the wrong unit.** `STATIC_CAMBER` is written in degrees, but the
  number went into `alignment.camber` (rad) as it was: -2.0 meant -115 degrees. It is now
  converted (`CAMBER`, which AC does not use, is still taken as written). Affects every car
  that has a `STATIC_CAMBER`; regenerate.

### Movable parts follow the standard's vocabulary

- **Side and position from the hinge.** A door, window or seat is named `door_fl` / `door_fr`
  / `door_rl` / `door_rr` by where it hinges (left is -Y; the more forward hinge of a side is
  the front one), not by the `_L` / `_R` of the AC node (`door_l`). Wipers and other pairs
  keep `_l` / `_r`.
- **Trim and glass keep a body each.** Nodes that one animation turns together about the
  same axis (`DOOR_L001`, `DOOR_L002`, `EXT_DOOR_L`) are separate bodies, named after the
  door they move with: `door_fl_001`, `door_fl_ext`. The GLB keeps every node as it was.
- **Poses** are `door_fl_open` (the animation's one openable part) instead of the AC
  animation name (`car_door_l`); other animations lose the `car_` prefix (`wiper`, `shift`).
- On 1,943 installed cars: no error, 12 four-door cars get all four doors, 288 get
  `door_fl` / `door_fr`. The standard's integrity and constraints checks pass.

### The chassis is a group of the whole body

- `chassis.visual` used to point at the KN5 node `COCKPIT_HR` in about half of a large
  install (about 1,030 of 1,964 cars), which is only the interior; the body shell is a set of
  loose nodes next to it, and 442 cars had no recognised chassis node at all. The GLB now has
  a node `SVJ::body::chassis` (identity transform) holding every child of the model root
  that is not a wheel, upright or disc: body shell, interior, doors, lights. `COCKPIT_HR`
  and the like keep their own names inside it; wheels, uprights and discs stay beside it.
  Nothing moves on screen and the door / wiper animations are unchanged. Every car with a
  KN5 now has a chassis binding. GLBs made before this need regenerating.

### Side-view suspension geometry

- New `susp_geometry.py`, called from `build_corner`, derives from the static hardpoints of
  double-wishbone, multi-link and MacPherson corners what the standard's solver does not give:
  the side-view instant centre and **anti-dive** (front, braking, scaled by the front brake
  share) and **anti-squat** (rear, all drive force on the axle) in percent, left out beyond
  +-200 % where the centre is too close to the wheel to mean anything. Written to the wheel
  station's `alignment.x_geometry` with a note that it is an estimate.
- Caster, kingpin inclination, scrub radius, caster trail and roll centre are **not** written:
  the standard's `tools/loop_solver.py` derives them from the mechanism, and two sets that
  differ by centimetres are worse than one. (A first version wrote them from the static
  geometry; on a MacPherson car it put scrub at -17 mm where the solver said +12 mm. The
  cause was the solver, not the geometry: it reads the tyre radius from the wheel station
  and fell back to 0.3 m on a car with a 0.45 m wheel, which put its ground plane 15 cm off.)
- `wheel_stations[].wheel.loaded_radius` is now written (the tyre radius the wheel centre
  height is built from), so the solver's ground plane, scrub and trail are right. With it the
  solver and the first version agree to a few mm.

### Several cars at once

- The batch tab has a **Cars at once** box (default: half the CPUs, at most 3). Above 1,
  cars are converted in worker processes; a car's log lines appear when it finishes, the
  progress bar counts finished cars, and Stop cancels the cars not yet started. With 1 it
  works as before, one car at a time with live log lines.
- The per-car work moved from `gui.py` to `batch_convert.convert_one` (no tkinter). Output
  is identical either way: SVJ and GLBs compared on 6 real cars (the SVJ apart from its
  timestamp). 6 cars with GLBs took 18.6 s one at a time and 11.7 s with 3 workers; a
  longer batch gains more, since each worker starts once. Each worker holds one car's
  textures in memory, so lower the number on a machine short of RAM.

### Schema fixes

Found by validating installed cars against the standard's validator. All 1,956 cars in
the install were converted and checked: 1,941 validate, 15 cannot be read (encrypted
or no data), and the 2 invalid ones are fixed below.

- `assets.meshes[]` no longer carries a `lod` key (the schema forbids extra keys); the LOD
  stays in the entry's `description`. Mesh ids are cut to `[a-z0-9_]` (a name such as
  `uno_turbo_mk2_1.0.1` was rejected).
- A one-point aero curve (a constant in AC) is written as the same value at `x` and
  `x + 1`; the schema wants two points. An empty curve writes no map.
- A tyre with a sidewall taller than its width (odd mod data) gets no `size_code` and no
  `aspect_ratio`, and a rim that is not 10 to 30 inches no `rim_diameter_code`; the
  section heights stay in `dimensions`.
- A bump-stop table that repeats its last point (`rss_formula_hybrid_x_2026`) no longer
  gives a curve with equal x values; repeated points are dropped.
- A car with `TRACK=0` (`benz_motorwagen`, one front wheel) writes `track_front` 0.01 m
  with a warning in the log; the schema needs a positive value.
- Movable-part ids use the standard's canonical names (`hatch` becomes `tailgate`,
  `bonnet` becomes `hood`).

### Unified suspension (SVJ 0.100, spec 25)

- The corner-based `suspension` section is deprecated in the standard. `build_svj` now
  writes the suspension as bodies (`upright_fl`, `upper_wishbone_fl`, `rack`, `wheel_fl`,
  ...), `joint` constraints with stated types, `spring` / `damper` elements and
  `wheel_stations[]` (tyre set, brake, alignment, visual binding), plus
  `anti_roll_bars[]`. `build_svj(unified_suspension=False)` keeps the old section.
  The file declares 0.100; validation drops the deprecation warning.
- Done with the standard's own migration, bundled as `svj_migrate/` (Apache-2.0, see
  `THIRD_PARTY_NOTICES.md`) and run as the last step, so the rest of the converter is
  unchanged. Everything it creates is `x_derived`; what AC does not give (carrier and arm
  masses, steering-wheel ratio) is reported, not invented. Wheel-referenced rates are kept
  as quoted where there are no mounts.
- 40 random installed cars: no error comes from the suspension. Remaining validation
  errors are the known ones (`assets.meshes[].lod`, one-point aero maps, tyre size code).
  Axle-body cars with no link data warn that `axle_rear` is not connected.

### Doors, wipers and other moving parts

- New `ksanim.py` reads `animations/*.ksanim` (per node and frame: quaternion, position,
  scale, in the node's local frame; frame 0 is the rest pose, 30 fps assumed).
- **GLB:** the animations are exported as glTF animations (`car_door_l`, `car_wiper`,
  ...) on the matching nodes, so doors open and wipers sweep in any glTF viewer. An
  animated node switches from a matrix to TRS (same rest pose). Driver-rig bones and
  nodes that never move are left out. `kn5_all_lods_to_glbs(include_animations=False)` /
  `build_svj(include_animations=False)` turn it off; a car without animations exports
  exactly as before.
- **SVJ:** `x_assettocorsa.moving_parts` lists each animated node with its joint:
  `revolute` (hinge: `pivot`, `axis`, `axis_local`, `angle_rad`), `prismatic`
  (`travel_m`) or `general`, in the parent node's frame and composed to the KN5 model
  frame (`pivot_model`, `axis_model`; before GRAPHICS_OFFSET). For example the
  doors of one car turn 70 degrees about the node's local X axis through its origin.
- **SVJ movable parts (spec 24, now declared as SVJ 0.100):** each hinge or slide becomes a
  `chassis.mass_bodies[]` entry (`x_derived`, mass 0 because AC gives no mass; `visual`
  bound to the GLB node `SVJ::body::<id>`), a marker on the chassis and on the body at
  the pivot (marker +Z = the axis, in the SVJ frame, placed exactly as the mesh is), a
  `revolute` / `translational` joint `hinge_<part>` / `slide_<part>` ranging from the rest
  pose to the end of the animation, and one pose per animation (`closed` plus
  `car_door_l`, ...). Ids follow the naming convention (`DOOR_LF` is `door_fl`). The SVJ
  validator and the binding check pass; its only new warning is the missing mass.
  Suspension, hub, wheel and steering animations are not movable parts and stay in
  `x_assettocorsa.moving_parts`. The KN5 model has X to the left (`WHEEL_LF` is +X), the
  SVJ frame has Y to the right.

### Speed

Output is unchanged (GLBs byte-identical, SVJ identical apart from the timestamp).

- **Tire plots are only rendered when wanted.** They were drawn (about 2 s per car)
  even with "Include tire comparison PNGs" unticked; `build_svj(include_plots=False)` /
  `run_bench(plots=False)` skip them: 2 s to 0.2 s per car for the SVJ part.
- **Uncompressed DDS textures decode about 14x faster** (numpy instead of Pillow's
  per-pixel Python loop; verified byte-identical on 217 textures and synthetic masks).
- **DDS to PNG results are cached** by content, so the LODs and skins of a car that
  share a texture convert it once.

### Numbers with a stray second decimal point

- `WHEELBASE=2.58.0`, `CG_LOCATION=0.59.0`, `RADIUS=0.281.5` ... (typos in some mods;
  AC itself reads the leading number) were rejected, so the converter fell back to a
  2.6 m wheelbase / 50 % weight split and the mesh was displaced from the physics
  frame (gr2_simca_rallye2: wheels 0.22 to 0.25 m off). They now read as 2.58, 0.59,
  0.281. About 20 cars in a large install carry such values (suspensions.ini,
  tyres.ini); regenerate them.

### Crash normal maps no longer baked into the intact car

- Many mods (about 45 % of the damage-shader materials in a large install) put the
  dent normal map (`DAMAGE_NM.dds`, `normaldamage.dds`, `DAMAMGE_NM.dds`...) in the
  `txNormal` slot of the `*_damage*` body-paint shader; the game fades it in with the
  damage mask, but the exported GLB showed the dents on the intact car. Such a normal
  map is now skipped (and left out of the GLB) unless "Include crash/damage textures"
  is ticked. `nodamage_NM`-style names are the intact normal map and are kept.
  Cars converted before this need their GLBs regenerated.

### Audit reads decrypt logs

- The cars-folder audit now reads `unencrypted/decrypt_log.txt` (written by a KN5
  decrypt tool): new `decrypt_log` column (`failed` / `recovered` / `plain` /
  `no_log`) and a `cars_kn5_decrypt_failed_*.txt` list of cars whose protected KN5
  was not recovered. Text files only, so it is fast (no KN5 reading).

### SVJ v0.99.2 alignment

- **Target version** `0.97` → `0.99.2`.
- **Visual bindings** extended to the v0.99.2 categories: wheels
  (`SVJ::wheel::wheel_fl`) and brake discs (`SVJ::brake::disc_fl`) are bound
  alongside the chassis and uprights, and uprights now use the preferred
  `SVJ::suspension::upright_fl` form (the legacy `SVJ::body::upright_fl` is
  still valid in the standard). New `map_ac_nodes_to_svj_parts()`; the old
  `map_ac_nodes_to_svj()` is unchanged.
- **GLB nodes are renamed to the bound names** (`kn5_to_glb(node_names=...)`,
  original AC name kept in `extras.ac_name`). Previously the SVJ file named
  `SVJ::body::chassis` etc. but the exported GLB still used raw AC names
  (`BODY`, `WHEEL_LF`), so the bindings pointed at nodes that did not exist.
- **`vehicle_info.drive_type`** is now `FWD` / `RWD` (derived from the layout
  code) instead of the invalid `FR`; the layout code stays in
  `powertrain.layout`.
- `smoke_test.py`: the stale `version == "0.95"` check now compares against the
  converter's `SVJ_VERSION`, and the Pacejka checks read the tyre-set layout the
  converter actually emits.
- Known gap: `suspension.<station>.wheel.rim_width` is required by the schema
  but AC does not store a rim width, so the converter still omits it (4 schema
  errors on any car).

### Audit a big cars folder: which cars need unpacking or repair

"Audit…" (batch tab) classifies every car folder, and every car inside the `.zip` /
`.rar` / `.7z` files next to them: `data` is `unpacked`, `needs_unpack` (only an encrypted
`data.acd`) or `no_data`; with "also check KN5 encryption" (reads the model files, slow)
`kn5` is `clean`, `encrypted_copy_found`, `encrypted_no_copy` or `no_kn5`. It writes
`cars_audit_<stamp>.csv` with every car and plain lists, one name per line, of the cars
that need attention (`cars_need_unpack_*.txt`, `cars_kn5_encrypted_*.txt`,
`cars_unreadable_archives_*.txt`) to the output folder (the cars folder's parent when
none is set). Detection only; nothing is decrypted. New `car_audit.py`, `test_audit.py`.

### Second log: failed cars only

A batch with failures now also writes `batch_failed_<stamp>.log` (a summary line per
failed car, then the full traceback of each) and `batch_failed_<stamp>.txt` (one car
name per line) beside the master log. Nothing is written when no car failed.

### Option: skip cars already in the output folder

"Skip cars already in the output folder" (off by default) leaves out a car whose output
folder already holds its `.svj.json` (and a GLB when GLBs are requested), so an
interrupted batch can be resumed. The scan also shows how many cars the output folder
already has. It is off by default because a re-run is how fixes reach existing files.

### CSP extended-physics switches kept

Every `[_EXTENSION*]` section of the data files (`TORQUE_MODE_EX`, `FIX_PROGRESSIVE_RATE`,
`USE_DWB2`, tyre rays and rolling-resistance options, `USE_ADVANCED_SYSTEM` for the brakes,
`CLUTCH_LUT`, flex) and the turbo `EXT_*` keys are now stored as written under
`x_assettocorsa.csp_physics`, so none of the 423 cars that use them loses an option.

### CSP COSMIC suspension geometry

`TYPE=COSMIC` axles (11 installed cars, 23 axles) were left without links. They are a
small multibody model (bodies, distance / ball / hinge joints, sliders, coilovers) and
are now reduced to the SVJ's chassis-to-upright links by the new `cosmic.py`:

- **Setup adjusters** (a slider plus a distance joint on the same two bodies and
  points, used for camber / caster / toe) and **bushings** (a slider with a spring or
  damper) merge the two bodies into one rigid body.
- **Rods** (a distance joint or the steer joint from the chassis to the hub) become rod
  links; two rods ending at the same hub point become one A-arm. A body held by two ball
  joints and joined to the hub by a third is an A-arm; a body held by one ball joint
  and sliding on the hub is a strut. The result is `double_wishbone`, `macpherson` or
  `multi_link`.
- **Springs and dampers:** COSMIC rates are per component, not wheel rates. The
  coilover's mounts give the damper axis, its motion ratio comes from the geometry (strut
  inclination, or the lever of the lower arm about its pivot axis), and the wheel rate is
  `rate x ratio^2`, plus the one-metre vertical "virtual" springs these cars use for
  pure wheel rate. The damper tables of `dampers.ini` are damper-level and now carry the
  real ratio and mounts.
- Anything not recognised (for example the BRM Type 25 de Dion with a Watts linkage) is
  listed in `topology._note` and left out, not guessed. The motion ratio assumes the
  wheel travel equals the lower ball joint's vertical travel, so it is approximate.
- Also fixed: a negative engine `MINIMUM` (a mod typo, `-9000`) is no longer taken as the
  idle speed.

### CSP motion-ratio tables, and anti-roll bars that were never read

- **`MOTION_RATIO`** (CSP DWB2, 4 cars): the deflection | ratio table (a file or an
  inline `(|x=y|...)` table) is kept as `x_motion_ratio_curve` on the spring and the
  damper, and its value at the zero point becomes the scalar `motion_ratio`. The spring
  `rate` stays the wheel rate. CSP applies the ratio to damper tables, so damper tables
  on such a car are now `reference: "damper"` with that ratio (synthesised wheel-level
  dampers keep ratio 1 and only carry the curve).
- **Fix: anti-roll bars.** The converter looked for the bar in the axle sections, but
  AC keeps it in the global `[ARB]` section (`FRONT`, `REAR`; CSP `EXTEND=1` adds
  `FRONT_MOTION_RATIO` / `REAR_MOTION_RATIO`). Every car therefore got the placeholder
  8000 / 6000. The real values are now read; `arb.motion_ratio` is set when given. The
  number is written as AC gives it (documented as N/m); it is not converted to the
  SVJ's Nm/rad, and the corner says so in `arb._note`. Cars without an `[ARB]` section
  keep the flagged placeholder.
- A bump-stop table that does not start at 0 | 0 and grow with the deflection is
  ignored (one car writes a three-point table of 1 / 0 / 1).

### CSP extended physics: real damper and bump-stop tables

Cars that use Custom Shaders Patch extended physics ship lookup tables instead of
AC's scalar rates. They were ignored, and the damper curves were synthesised.

- **`dampers.ini`** (24 installed cars): force against speed for the bump and rebound
  of each axle, with slow-speed tables continued by the fast-speed ones. They replace
  the synthesised `bump_curve` / `rebound_curve`, and the damper is no longer flagged
  `_est`. The setting used is the `DEFAULT` of the matching `setup.ini` damper entry
  (lowest otherwise); all available settings are listed in `damper.x_settings`.
  Sub-folder references (`\dampers_asymmetric\...`) are resolved, and never outside
  `data/`.
- **Which level the curves are at:** wishbone cars without a motion-ratio table
  are wheel level (`damper.reference = "wheel"`, motion ratio 1). COSMIC coilover cars
  (`[FRONT_C0]` sections) are component level (`reference = "damper"`); their geometry
  is not converted yet, so no motion ratio is derived for them.
- **Bump stops** (`bumpstops.ini`, or the older `BUMP_STOP_LUT`): the rubber's force
  against deflection becomes `bump_stop.rate_curve`, with `PACKER_RANGE` as the gap
  (the CSP meaning for corner springs). `stack` multiplies the force. When no usable
  gap exists the curve is kept in `static_setup.x_bump_stop_curve`.
- Not yet: motion-ratio tables (`MOTION_RATIO`), COSMIC geometry, the other
  `[_EXTENSION]` flags.

### Cars straight from .zip / .rar / .7z files (no installation)

`.rar` and `.7z` are read through the 7-Zip command line (install 7-Zip; `7z.exe` is
found on PATH or in its default folder; nothing is bundled). A password-protected
archive or a missing 7-Zip is reported in the log instead of failing silently.

Point "AC cars folder" at a folder of downloaded mods: the archives directly inside
it are scanned and each car found shows as `<zip>::<car folder>` next to the installed
ones. A zip may hold several cars and the car folder may sit at any depth
(`content/cars/<car>/...`) or at the zip root (then it is named after the zip). Only
what the converter reads is unpacked into a scratch folder, per car, and deleted right
after: `data/`, `ui/`, the `.kn5` models (including an `unencrypted/` copy and LODs)
and skin images; sound banks, animations and `extension/` are skipped. Entries that
would land outside the scratch folder are ignored and size limits apply. New `car_archives.py`, `test_archives.py`.

### Option: highest-quality LOD only

`highest_lod_only` (GUI: "Highest LOD only"; `build_svj` / `kn5_all_lods_to_glbs`)
exports only LOD A and leaves out LOD B-D, in the GLBs and in `assets.meshes`.

### Targets SVJ v0.99.4 (strut ends, mount names) and two schema fixes

- **Strut:** the strut link now ends at `hardpoints.strut_lower` (the lower clamp
  on the upright, `STRUT_TYRE`); `strut_top` is the body-side end (`STRUT_CAR`).
  Before, both ends were the same hardpoint family and the link had no usable length.
- **Spring / damper mounts:** only `inboard_mount` / `outboard_mount` are written;
  `inboard_point` / `outboard_point` are now documented misspellings and are gone.
- **`wheel.rim_width`** (required by the schema, absent from AC): estimated as
  0.8 x the tyre section width and flagged `_est_rim_width`.
- **`static_setup.ride_height`**: AC's `BASEY` is a wheel-centre offset, not a ride
  height, and is negative, which the schema rejects. Omitted unless positive.
- Cars with simple geometry (for example a double-wishbone / solid-axle one) now
  pass the SVJ validator with no errors.

### Suspension topology that a kinematic solver can use

Found by reading all 1,398 converted files with an independent suspension solver.

- **Solid axles** (`TYPE=AXLE`, 91 rear axles): were two wishbone-style arms plus a
  toe link under a `solid_axle` label, which over-constrains the axle. Now one
  `upper_link` and one `lower_link` rod per side (chassis end = midpoint of the two
  AC pivots, flagged `_est`), `topology.axle_body` shared by both sides, no toe link.
- **MacPherson** (`TYPE=STRUT`): the `strut` link is now type `strut` ending at
  `hardpoints.strut_top`, and a stray upper arm from boilerplate `WBCAR_TOP_*` keys
  is dropped. The spring and damper use the strut's real mounts
  (`STRUT_CAR` -> `STRUT_TYRE`); the motion ratio is the strut's vertical share
  (0.81-1.00 on the installed cars) and the damper curves are converted to the
  strut (`v * MR`, `F / MR`).
- **`STRUT_*` on a wishbone axle** is no longer a `damper_link` rod (a damper does
  not locate the wheel); the points are kept in `damper.x_ac_strut`.
- **Corners without geometry** (`COSMIC`, `ML` and `AXLE` without pickups; 35
  corners) no longer get a made-up `virtual` link: `links` is empty with a
  `_note`. The schema asks for at least one link, so these corners fail that one
  rule until the standard allows an empty list.
- A missing steering tie rod or rear toe link is reported in `topology._note`
  (for example an unreadable `WBTYRE_STEER` value).
- Spring and damper mounts are written as `inboard_mount` / `outboard_mount`
  (spec 9.3 / 9.4); the old `inboard_point` / `outboard_point` stay for now.

### Targets SVJ v0.99.3 (differential control)

The standard adopted the proposal, so the extension keys became real fields:
`center_diff.lock_control` (was `x_lock_control`) and `transfer_case.coupling`
(was `x_coupling`, now only `ramp_torque` / `max_torque`; no `type`). AC's `FILTER`
is a smoothing coefficient, not seconds, so it is kept as `x_filter` per stage
instead of `filter_time_constant`. Stages without a usable curve are dropped. All
1,398 installed cars still give a schema-valid powertrain block (v0.99.3 schema).

### Engine layout: MR / RR instead of FR for every rear-driven car

AC has no engine position, so every RWD car came out as `FR`. The layout is now
inferred from the static front weight (`CG_LOCATION`): below 46 % on the front axle
-> `MR`; known rear-engined families (Porsche 911 line, RUF, Singer, Fiat 126,
Alpine A110) -> `RR`. Heuristic: the log says when it was applied and why.

### Drivetrain: AWD structure and the settings that were dropped

Audited against the 1,398 installed cars. Before, an AWD car came out with one
`diff_front` carrying the generic `[DIFFERENTIAL]` values and nothing else.

- **AWD is now described.** `[AWD]` (459 cars) gives a `front` and a `rear`
  differential (own lock under power / coast and preload), a `transfer_case`
  (`full_time`) with `torque_split = [front, 1 - front]` and a `center_diff`.
  `FRONT_SHARE` is read as a percentage (47) or a fraction (0.4). A leftover
  `[AWD]` section on a RWD/FWD car is ignored.
- **`TYPE=AWD2`** (35 cars, previously labelled FR/RWD): layout `AWD`,
  `transfer_case.type = on_demand`, no fixed split; the torque-limited centre
  coupling (`CENTRE_RAMP_TORQUE` / `CENTRE_MAX_TORQUE`) goes to
  `transfer_case.x_coupling`.
- **Clutch `MAX_TORQUE`** -> `powertrain.clutch.max_torque`; **reverse ratio**
  (`GEAR_R`, stored positive) -> `gearbox.reverse_ratios`.
- **Autoclutch shift profiles** are found by the name `[AUTOCLUTCH]` gives them
  (they were looked up under a fixed name and lost on 1,370 cars):
  `driver_aids.shift_profiler.{upshift,downshift}`.
- **AWD centre-diff controllers** (`ctr_awd_center_lock.ini`, 102 cars) are kept
  with their LUT curves: `x_assettocorsa.drivetrain.controllers`, and as
  `center_diff.x_lock_control` in the shape proposed for the standard. Also kept:
  `auto_shifter`, `downshift_protection`, extra `[DIFFERENTIAL]` keys.
- Diff type names now use the schema's `lsd_torsen` / `lsd_viscous`.
- All 1,398 cars produce a schema-valid powertrain block (checked against the
  SVJ v0.99.2 schema).
- **What the SVJ cannot express yet** (dynamic differential lock, centre
  coupling): see `proposals/svj_differential_control_proposal.md` in the standard
  repository. The converter already writes those two as `x_lock_control` and
  `x_coupling`, so adopting the proposal is a key rename.
- New `test_drivetrain.py`, run by `smoke_test.py`.

### Exact mesh placement from AC's physics link, and CG fixes

- **Mesh placement uses AC's own link between model and physics**: `car.ini`
  `[BASIC] GRAPHICS_OFFSET` maps the KN5 model into the physics frame (origin at
  the CG). The body is translated by `GRAPHICS_OFFSET` + the physics-origin to
  ground/front-axle shift, and each wheel (with its `SUSP`/`HUB`/`UPRIGHT`/`DISC`
  nodes) is placed individually at its physics wheel centre, as the game does at
  runtime. A wheel whose node is more than 0.15 m from its physics position (a
  model that disagrees with its physics) is left alone and reported.
- **Wheel mesh centre = physics wheel centre.** The tyre mesh keeps its own
  radius, so a tyre slightly larger than the physics radius sinks a little into
  the ground (the loaded-tyre look) instead of being forced to touch at y = 0.
  Without a usable `GRAPHICS_OFFSET` the wheel centres are matched the same way;
  the older tyre-contact alignment below is now only a last resort (no wheel
  centres at all).
- **`GRAPHICS_PITCH_ROTATION` researched, recorded, not applied by default.**
  Fitted on ~700 installed cars: the unit is degrees and a positive value lowers
  the nose (`y' = y - pitch * z`, about the CG) - applying it with the opposite sign
  is clearly worse. But it compensates the **rake** of AC's physics frame (the body
  is tilted against the ground: `lf_punto_abarth` has front/rear ground heights 8 cm
  apart, ~1.8 deg, and pitch 1.5), whereas the SVJ frame is level. Measured as the
  front/rear wheel-height mismatch between the model and the SVJ wheel centres
  (all cars, RMS): not applied 1.35 cm, pitch applied 2.13 cm; for |pitch| >= 1:
  2.38 cm vs 4.94 cm. So the model is left un-rotated; the value is kept in
  `x_assettocorsa.graphics.pitch_rotation_deg`. `build_svj(apply_graphics_pitch=True)`
  rotates the body about the CG (wheels are still placed individually) for anyone
  who wants AC's tilted attitude. The log also shows how far each model's own wheel
  positions were from the physics.
- **Fix: centre-of-gravity position was mirrored.** `center_of_gravity[0]` put the
  CG `front_weight x wheelbase` behind the front axle; it is
  `rear_weight x wheelbase` (a front-heavy car's CG is nearer the front axle),
  as the KN5 + `GRAPHICS_OFFSET` geometry of installed cars confirms.
- **Fix: CG height was the constant 0.42 m for every car.** It is now derived
  from the car's data: `tyre radius - BASEY` per axle, interpolated at the CG
  (an explicit `CG_HEIGHT` still wins; the old default remains only when neither
  exists, and is logged as a default).
- **Fix: numbers with a trailing annotation were rejected** (`WHEELBASE=2.530
  (2.52)` fell back to the 2.6 m default, moving the rear axle and the CG). The
  numeric parsers now accept a leading number followed by whitespace, a
  parenthesis or the end.
- The conversion log reports the placement mode, wheels placed/skipped and the
  mesh's lowest point and height.

### Mesh height: wheels floating or sunk

- **Fix: wheels floating above (or sunk below) the ground when the GLB is
  loaded with the SVJ.** AC models carry an arbitrary vertical offset, while the
  SVJ physics has its ground at z = 0 with each wheel centre one tyre radius
  above it. The exporter only aligned the front axle front-to-back. It now also
  moves the mesh vertically so the lowest tyre vertex (under the `WHEEL_xx`
  nodes; blur discs and other dropped variants ignored) sits on y = 0.
  Measured on installed cars: `av_fiat_punto_s1600` floated 9.0 cm,
  `S2000_Fiat_Punto` sat 12.1 cm low, `lf_punto_abarth` 16.6 cm low.
  Cars without `WHEEL_xx` nodes are left as they are.
- Opt out with `ground_align=False` / `--no-ground-align`. The export report
  shows how far the mesh was moved.

### Output files

- **Fix: conversion failed at the very end for cars whose display name holds
  characters Windows forbids in file names** (e.g. `3.2 (E36) "Regional Rally"`
  -> `OSError: Invalid argument`). Output stems are now filesystem-safe
  (`<>:"/\|?*` and control characters removed, trailing dots/spaces trimmed,
  reserved names such as `CON` rejected, falling back to the folder name); names
  that were already safe are unchanged.
- **Meshes next to the JSON** — new `meshes_subdir` option on `build_svj`
  (default `"meshes"`; `""` puts the GLBs in the same folder as the JSON and
  writes bare `assets.meshes[].uri` values such as `car.glb`) and a GUI checkbox
  "Meshes next to the JSON (no meshes/ folder)".

### Crash / damage textures

- The crashed-state textures (`txDamage`, `txDamageMask` of AC's `*_damage` /
  `*_damage_dirt` shaders, and damage-named maps nothing visible uses) are now
  **left out of the GLB by default**: a static model never shows them, and they
  were being embedded as unreferenced images. A texture that is also used as the
  diffuse (`txDamage` often points at the same file) is kept. Opt back in with
  `include_damage_textures=True` / `--include-damage-textures`. The export
  report says how many were left out. (Damage *meshes* were already dropped,
  see `*_DAMAGE` above.)

### Encrypted KN5s and model detection

- **Encrypted KN5s are detected** (CSP marker; detection only) and never
  exported: `kn5_to_glb` and `list_skins` refuse them with a clear message.
  Before, such a file parsed fine but produced a GLB with placeholder textures
  and meshes.
- **Automatic model selection for any car** — `resolve_car_kn5()` searches the
  top level and subfolders (not `extension/`, `skins/`, `texture/`, …). With an
  encrypted KN5 present, an unencrypted copy of the **same** model (≥ 50 % node
  overlap) is used instead; otherwise the car is refused with an explanation.
  Without one, the previous rule applies (file named like the folder, else the
  largest). LODs and skins follow the chosen file (`skins/` is found from the
  car root even when the KN5 sits in a subfolder).
- `kn5_override` on `build_svj` / `kn5_all_lods_to_glbs`; `kn5_reader.py`
  accepts a car folder. The converter log reports which file was used and which
  were skipped.
- New `docs/ENCRYPTED_CARS.md` explaining the expected folder layout.

### KN5 → GLB exporter (`kn5_reader.py`)

- **Variants** — runtime-variant meshes are now *dropped* (subtree and all)
  instead of being made transparent. Rules are exact: a node is a blur/damage
  variant when a name token is exactly `blur` or `damage` (so `RIM_BLUR_LF`,
  `BODY_DAMAGE` go; `UNDAMAGED_PANEL`, `BENTLEY_BADGE` stay). The low-res
  half of an in-file LOD pair (`COCKPIT_LR`, `STEER_LR`) is dropped **only when
  its `_HR` twin exists**, so `_LR` = Left Rear (`WHEEL_LR`, `SUSP_LR`, …) is
  never touched. New `keep_variants` option on `kn5_to_glb` /
  `kn5_all_lods_to_glbs` and `--keep-variants` on the `kn5_reader.py` CLI.
  Ideas adapted from semiloker/assetto-corsa-gltf (MIT) — see
  `THIRD_PARTY_NOTICES.md`.
- **Livery paint** — the GLB now opens in the colour the game would show. A
  flat `txDetail` map (with `useDetail` set) is the paint on many Kunos cars:
  AC multiplies it into a shared grey diffuse as `diffuse * detail * 2`, so it
  is baked into `baseColorFactor` (doubled in gamma space, clamped, then
  linearised). Base materials resolve against AC's default skin (the first;
  `default_skin="first"|<name>|"none"`), and every skin is still a
  `KHR_materials_variants` entry, now including skins that differ only by
  detail colour. A flat detail map is no longer also exported as AO; patterned
  detail maps keep the `TEXCOORD_1` AO path.
  `list_skins(kn5)` / `python kn5_reader.py car.kn5 --list-skins` print each
  skin and the colour it paints (bodywork first, rims/glass ranked after).
  `kn5_reader.py` CLI is now argparse-based (`--skin`, `--no-skins`,
  `--scan-nodes`, `--keep-variants`, `--list-skins`).
- **Materials** — roughness now comes from the Blinn exponent and intensity
  (`sqrt(2 / (ksSpecularEXP * ksSpecular + 2))`, clamped) instead of
  `1 - ksSpecular`. `fresnelMaxLevel` maps to `KHR_materials_specular`
  (`specularFactor`); materials with `sunSpecular` (car paint) get
  `KHR_materials_clearcoat` from `sunSpecular` / `sunSpecularEXP`. Not done:
  per-pixel roughness from the `txMaps` texture.
- **Robustness** — texture-table entries that differ only in case are folded
  (largest blob wins) and material slots re-pointed, so exports no longer name
  an image that exists only under another capitalisation. Car folder, `skins/`,
  skin texture and LOD file lookups are case-insensitive (Linux/macOS).
  Meshes that use vertex index 65535 (more than 65,535 vertices) are written
  with `UNSIGNED_INT` indices — 65535 is the reserved restart value for
  `UNSIGNED_SHORT` and made such files invalid.
- **Export report** — `kn5_to_glb(report=dict, verbose=bool)` collects node,
  mesh, triangle, material and image counts, dropped-variant count and the
  world-space bounding box/size (final glTF axes, including the axis-fix and
  front-axle nodes). `format_export_report()` renders it; the
  `kn5_reader.py` CLI prints it after every export.
- New `test_kn5_export.py` (synthetic KN5 encoder; no AC content), run first by
  `smoke_test.py`.

## [0.9.1] — 2026-05-07

### SVJ target: 0.97

The converter now targets SVJ standard **v0.97**. The schema enum no longer
accepts `"0.95"`; valid values are `"0.96"` and `"0.97"`. All existing physics
output is fully backward-compatible — no fields removed or renamed.

### New: KN5 → GLB conversion (`kn5_reader.py`)

A new module, `kn5_reader.py`, parses the Assetto Corsa binary `.kn5` 3-D
model format and exports it as a **GLB** (binary glTF) file in the
**SAE J670** coordinate frame (X-forward, Y-right, Z-down) — the same
frame used for all physics data.

Key details:

- Pure-Python parser; no external C tools required.  Uses `pygltflib>=1.15`
  (added to `requirements.txt`).
- Reads node tree, geometry (positions, normals, UVs, indices), textures,
  and materials.  Supports KN5 versions 5 and 6.
- Coordinate transform matches `ac_to_svj()` exactly:
  `SAE = (AC.Z, AC.X, −AC.Y)`.  Triangle winding is reversed to preserve
  front-face orientation when switching from left-handed (AC) to
  right-handed (SAE J670).
- Node-name heuristic maps AC node names (`BODY`, `WHEEL_LF`, `UPRIGHT_LF`, …)
  to SVJ body IDs (`chassis`, `upright_fl`, …).
- DDS textures are converted to PNG on the fly via Pillow before embedding.
- KN5 materials are mapped to glTF PBR:
  `ksAmbient/ksDiffuse` → `baseColorFactor`, `ksSpecular` → `roughnessFactor`.
- `find_car_kn5()` locates the primary LOD (largest `.kn5` whose stem matches
  the car folder name; falls back to any `.kn5` in the car root).

Public API:

```python
from kn5_reader import parse_kn5, scan_kn5_nodes, map_ac_nodes_to_svj, \
                       kn5_to_glb, find_car_kn5
```

### New: `assets.meshes` + `visual` bindings (SVJ 0.97)

When a KN5 file is detected alongside the car data, `build_svj()` now emits:

- **`assets.meshes`** — manifest block referencing the GLB URI
  (`meshes/<car>.glb`).
- **`chassis.visual`** — `{mesh_ref, node: "SVJ::body::chassis"}`.
- **`suspension.<corner>.visual`** — per-corner upright bindings using
  `SVJ::body::upright_fl/fr/rl/rr` naming.

All fields are optional in the schema; if no KN5 is present, the SVJ is
still fully valid.

### Desktop GUI (tkinter)

- Standalone two-tab tkinter application (`gui.py`); no browser required.
- **Batch tab**: scan a `cars/` folder, tick-list selection, **▶ Convert
  selected** and **■ Stop** button, colour-coded log pane with **Save log**
  export.
- Output written to a folder (not a ZIP): one subfolder per car with
  `{model}.svj.json`, `conversion_log.txt`, Pacejka PNG plots, and
  `meshes/{model}.glb` when KN5→GLB is enabled.
- New checkbox *"Convert KN5 → GLB"* in the Batch tab.
- **Tire Lab tab**: three input modes (car folder, bare `tyres.ini`, manual
  parameters); displays five MF 5.2 / MF 6.2 plots plus copy-ready JSON
  blocks.

### Other

- `_metadata.version` bumped to `"0.97"`.
- `pygltflib>=1.15` added to `requirements.txt`.
- README: SVJ version reference updated to 0.97.

---

## [0.9.0-beta] — 2026-05-02

Initial public beta release.

### Suspension geometry
- All six AC suspension `TYPE` codes covered: MacPherson, double-wishbone,
  multi-link, solid-axle, trailing-arm, semi-trailing-arm.
- Correct lateral coordinate convention for chassis-side pickups (`WBCAR_*`,
  `LINK_*_CAR`, `PANHARD_CAR`, `WATTS_CAR`, `TRAIL_CAR`, `SEMI_TRAIL_CAR`):
  the AC X component is an inboard-positive offset from the wheel centre —
  the same convention as `WBTYRE_*`. Verified against MX-5 ND (DWB V-shape,
  strut inclination 14.9° on Audi TT Cup, F2004 keel geometry).
- Correct vertical (Z) reference: `chassis_z_offset = -rolling_radius`.

### Powertrain & vehicle
- Real `power.lut` / `coast_curve.lut` parsing.
- Turbos, BOV, engine damage, driver aids (autoblip, autoclutch, ABS, TC).
- Wheelbase from `suspensions.ini [BASIC]`; CG from `CG_LOCATION` fraction.

### Tyres
- Pacejka MF 5.2 fitter per axle/compound with R² / RMSE metrics.
- Multi-compound `[FRONT_N]/[REAR_N]`, thermal blocks, pressure model,
  relaxation length, rolling resistance, camber thrust, speed sensitivity.

### Aero
- `aerodynamics.components[]` per SVJ 0.95; wing AoA-CL/CD LUTs; DRS.

### UI (tkinter)
- Standalone two-tab tkinter desktop app (`gui.py`).
- **Batch tab**: scan folder → tick-list of cars → convert selected.
  Output folder named `ac_svj_batch_<date>_conv<ver>_svj<ver>/`.
- **Tire Lab tab**: standalone MF 5.2 / MF 6.2 bench.

### Quality
- `smoke_test.py` with 62 structural checks including DWB V-shape geometry.
- `examples/mx5_nd_club.svj.json` reference output from real Kunos car data.

## Context

See proposal.md for the motivation. The current state that shapes the approach:

- **`hardware/parametric-reference-parts/`** (spec `parametric-reference-parts`): one build123d file per part in `aecert-hexapod-v1/parts/`, group helpers in `_<group>.py`, discovered without a registry and scanned against an import allowlist so that no part reads its mesh. `build.py` runs the gates (`gates.py`: one valid closed solid, volume 0.5 %, two-way surface deviation maximum 0.20 mm and 95th percentile 0.05 mm, bounding box 0.15 mm), exports STEP through a staging folder (`export.py`), re-reads it, and runs the FreeCAD and solidcraft import checks (`import_check.py`, `freecad_import.py`). `test_coxa.py`, `test_femur.py` and `test_feet.py` hold the parametric behaviour tests (the coxa comparison, the femur's axis-to-axis length, the feet's shared flexure).
- **On `main`:** the frame, coxa, femur, feet and tibia groups (19 parts), all under the global limits with no exception. The tibia group landed with `parametric-tibia-group` (archived 2026-11-30): the gate meshes at an absolute 0.005 mm deflection (`gates.solid_mesh`, with a unit test), and Tibia Left and Tibia Right are two part files over `_tibia.py` (a glide reflection, not a mirrored pair), with Tibia Support and `test_tibia.py`.
- **`tools/mitcad.sh`** is on `main` (from `electronics-mount-v2`, whose OpenSpec change is not yet archived).
- **`hardware/spooder-assembly/geometry.py`** places every part by `frames(src_origin, src_x, src_z, dst_origin, dst_x, dst_z)`: a frame on the part (in its STL's coordinates) put onto a frame of the group it moves with. Those source frames are exactly the mount frames this change adds, so the module is the oracle for them while it exists (`mitcad-assembly` retires it).
- **MitCad 0.77.0.** What this design relies on was checked on 2026-11-30 against the AppImage (`/home/meki/appimages/mitcad/mitcad`, `mitcad-cli 0.77.0`), with scratch scripts outside the repository, and against the reference the MCP tool `model_reference` serves. See "MitCad capabilities" below.
- **`electronics-mount-v2`** adds `tools/mitcad.sh` (the 0.77.0 AppImage by release URL and SHA-256 `086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5`, cached in `build/tools/`, `MITCAD` override, version check) and the pattern this change follows: a committed JSON script as the model, `export-script --check` as the round trip, the built `.mitcad` not committed.

## Goals / Non-Goals

**Goals:**
- Every part the assembly places is a native, parametric MitCad part: named parameters, sketches at dof 0, features on the model's own geometry.
- The parts are checked against the same STLs with the same tolerances as today.
- Each part exposes named mount frames that reproduce today's placements exactly.

**Non-Goals:**
- Changing any measured value: the port reproduces the build123d models' constants, each with its measurement comment.
- Editing the parts interactively as the source: the GUI is for exploring; lasting changes are written back to the scripts.
- CI: `cad-reference` stays outside CI, as now.

## Decisions

### One MitCad design per group, each part a component

Each group (frame, coxa, femur, feet, tibia) is one design, built from `aecert-hexapod-v1/<group>.json`. Each part is a component named exactly as its STL (`Frame Top`, `Tibia Right`), holding one body of the same name, in the STL's coordinates (the component at the identity).

- **Why:** a group's shared dimensions (the feet's flexure path and beam widths, the tibia plates' outline, the coxa plates' thickness) are then ordinary design parameters that every part of the group uses, as the `_<group>.py` helpers are today. Foot Right is built from Foot Left's body (`derive`, then `mirror` and `move` by named parameters) inside the same design, so the spec's "changing one changes both" holds by construction.
- **Alternative: one design per part,** sharing a group's parameters through a common parameter file. Rejected: a script cannot include another, so the shared block would be copied into each script or generated, and Foot Right could not derive from Foot Left's body.
- **Alternative: the whole Aecert source in one design.** Rejected: one slow recompute and one large script for any change; groups are the unit the README, the checks and the tests already use.

### The committed script is the source; the round trip is the gate

As `electronics-mount-v2` does for the mount: `mitcad cli run <group>.json --save build/cad/groups/<group>.mitcad` rebuilds the design, `mitcad cli export-script <design> build/cad/replay/<group>.json --check` (a scratch file, never the committed script) must exit 0 and print no line starting with "Omitted" or "Skipped", as `electronics-mount-v2`'s `check.py` requires (without a file, `--check` prints no "Omitted" line even when the export omits something: see "Spike findings"). Interactive work (the GUI, or the MCP server with the app running) edits a built design; `export-script <design> <group>.json` writes the script back, ending with its own expectations of each body's volume and face count, which stay as the regression baseline. The built designs are not committed.

The parametric behaviour checks are separate scripts, `aecert-hexapod-v1/checks/<group>.json`, run with `run checks/<group>.json --open` on a copy of the built design (`build/cad/checks/<group>.mitcad`, copied before each run), because `export-script` rewrites the model script and would drop hand-written checks. They hold `set_parameter` steps and expectations: the femur's bore axes the axis-to-axis length apart before and after a change (`measure` between the bores' axes in a `query` expectation), both feet's volumes changing with a beam width, both tibia plates changing with a shared outline parameter and only Tibia Right with its insert hole, the coxa comparison's values. Where a bound rather than a value is needed, the wrapper reads the answer instead. The `set_parameter` steps change the design they run on, so the checks never open `build/cad/groups/<group>.mitcad`, which the export, the per-part designs and the frame and material checks read; whether `run --open` saves does not matter then. No step writes to the group design after `run --save` builds it: every script run on a built design opens a copy.

### The script contract

`discovery.py` is rewritten for scripts. A source is a folder here with group scripts (each `*.json` beside a `checks/` folder, other than `exceptions.json`); a part is a component whose name is an STL name in the source's reference folder (`hardware/aecert-hexapod-v1/stl/`). Before MitCad runs, each script is parsed and refused, naming the script and the step index, if it holds any of `import_file`, `insert_component`, `import_parameters_csv`, `import_table_csv`, `sketch.import_points`, `paste_new`, `mesh_convert` or other mesh features (`mesh_*`), or a `base` feature. After the run, `info --json`'s timeline must hold no `base` feature, and every sketch's dof must be 0 (the spike picked each sketch feature's `dof` in `info --json`'s timeline, see "Spike findings"). Fixed planes and points (`{"origin", "normal"}`, `{"point"}`, `definition.type` `fixed`) are refused as sketch planes, feature placements and frame geometry.

So a part cannot be made from its mesh by mistake or habit, as the allowlist scan ensures today; deliberate obfuscation stays a review matter.

A group's check script expects every part of the group by its own `body` expectation (one per part, not a count), so removing a part's component fails the build naming it, and adding one needs no edit to the check script.

Gate exceptions, declared today in the build123d part files, move to `aecert-hexapod-v1/exceptions.json`, keyed by part name, in the existing exception format (`{gate: {"limit", "feature", "reason"}}`, `discovery.py`'s declaration today). It is empty while no part has one. The wrapper refuses an entry whose part is not discovered, and applies `discovery.py`'s other rules (see "Answers to the plan review").

### Gates re-based on the MitCad export, with the same code and tolerances

The gates' input changes, not the gates: each part is exported (`mitcad cli export <group design> staging/<name>.step --bodies <name> --schema ap242`), read back with build123d (`import_step`) as the solid `gates.check` takes, and checked against its STL exactly as now, with the absolute-deflection mesh that `parametric-tibia-group` adds to `gates.solid_mesh`. The tolerances, the sampling, the seeds, the exception format and the chord-error justification stay. The re-read check compares the STEP's solid with the body that `info --json` reports for the same name (volume within 0.1 %, each bounding-box face within 0.05 mm).

- **Why not MitCad's own comparison:** `compare-step` compares a design with a STEP file, not with an STL, and MitCad has no two-way deviation with the stated sampling bound. The gates are tested and justified; only their input moves.
- **build123d and trimesh stay** in `build.py`'s inline pins, as the gates' reader and measurer, no longer as a modeller.

### Porting oracle, then retirement of the build123d models

During the port, each MitCad part is also compared with its build123d model's committed STEP (`mitcad cli compare-step <group design> <old step> --body <name>`): volume within 0.1 % and maximum deviation within 0.01 mm, or the difference explained and recorded. When a group passes the gates and the oracle, its build123d files are deleted in the same commit.

- **Why retire:** two parametric models of one part would drift, and a later edit would have to be made twice. The STL is the reference the gates measure; the build123d model was a means to it. The constants and their measurement comments move into the scripts' parameter comments, so nothing measured is lost.
- **Alternative: keep build123d as the source and import its STEP into MitCad.** Rejected by the user's decision: imported bodies have no history, no parameters and no frames that follow the model.
- **What stays recoverable:** the build123d models at the last commit before their deletion, and at `v1.0.0`.

### Named mount frames

Each mate that `geometry.py` defines with `frames(...)` becomes a mount frame on each mating part (`joint_origin` with `mount`), on the part's parametric geometry: a bore's cylindrical face or rim for an axis, a face for a seat, a parametric construction point or plane where the frame's origin is not on a face (the servo cradle's origin on the shaft axis in the ring's mid-plane). The `frame_override` sets only axis directions where the geometry does not give them; origins come from geometry. Frames are named by the mate, not by the part: the cradle frame `cradle` on each Servo Mount, `seat` on the Bearing Axle Mount and the Hubcap, the coxa link's `coxa_axis`, the femur plates' `hip` and `knee`, the tibia plates' `knee`, the feet's `foot` and the tip's `tip`, and Frame Top's `coxa_cradle_0` to `coxa_cradle_5` and `leg_0` to `leg_5` (the leg frames at the pivots). The full table is written in task 3.1 and kept in the source README.

- **Both sides of every mate the assembly makes.** The table is derived from `mitcad-assembly`'s mates (its design, "Mates and the joint chain"), not only from `frames(...)` calls that place a reference part: it also holds Frame Top's `body` (the Electronics Mount's mate) and Frame Bottom's mate to Frame Top, the frames on the coxa and femur parts where a servo's `cradle` and `horn` meet them (the hip and knee cradles, `hip_cradle_in_leg` and `knee_cradle_in_knee`), and Foot Right's `foot`, which `geometry.py` places by `foot_right_in_knee` (a mirror chain, not `frames(...)`).
- **Convention:** frames are oriented so that each rigid mate is a joint with offset 0 and angle 0, turned over (`flip`) where two faces meet. A revolute mate's two frames have their z axes on the joint's axis; its zero angle and sign are chosen by `mitcad-assembly` (its design, "Convention"). All of a mate's geometry is then in the parts, and the assembly's joints carry only the Pose drives and the revolute zeros.
- **Check while `geometry.py` exists:** the build reads each part's frames in its own coordinates (headless MCP `model_query` `mount_frames`), on the group design and on the per-part design, and compares each with the frame `geometry.py` gives for it: origin within 10⁻⁶ mm, axes within 10⁻⁹. For the part being placed this is the source frame of its `frames(...)` mate. For a frame on the receiving side it is the composition of `geometry.py`'s placements in that part's coordinates: Frame Top's `leg_N` is `leg_placement(N)` (the pivot `PIVOTS[N]` turned by `leg_angle(N)`) brought into Frame Top's coordinates through the inverse of Frame Top's body placement, and its `coxa_cradle_N` is `leg_N` composed with `coxa_cradle_in_leg()`. Each row of the README's frame table names the `geometry.py` expression; the wrapper parses the table, so the map from frame to source is the documentation the spec already requires, not a separate parts list. The source frames use the same measured constants, so agreement is expected to rounding. `mitcad-assembly` removes this check with `geometry.py`.
- **Why mount frames rather than plain joint origins:** a linked design keeps only its mount frames (`insert_component`: "the design's frames become joint origins of the new component … named `mount:<name>`"), and they are what the assembly links.

### Per-part designs for the assembly

Before the publish (and in `--check` too), the build writes each part as a design of its own, `build/cad/parts/<name>.mitcad`, with a generated script of `activate_component` and `save_component_as_design` steps run with `--open` on a copy of the built group design (`build/cad/save/<group>.mitcad`), never on the group design itself. The saved design keeps the component's features, the parameters they use, its frames and its material. References outside the component (Foot Right's `derive` of Foot Left) are frozen at their current geometry in the saved file; the group design stays the parametric source. `mitcad-assembly` links these files, so the frame and material checks also run on each of them (opened through the headless MCP server), not only on the group design.

### Materials

Each group script creates the two materials (`create_material`, density 1.27 g/cm³, appearance based on `filament_black` or `filament_orange` with the base colour `#e2551d`, `filament` PETG) and sets each body's (`set_body_material`). Linked and copied components show the materials of their source design, so the colour travels with the part to the assembly. The accent set is today's (`hardware/spooder-assembly/finish.py`): the Servo Mount, the Femur Support, the Tibia Support, Foot Left, Foot Right and the Hubcap. The orange is the one `electronics-mount-v2` fixes for the whole robot. The material check reads each part's material name, density and base colour, and fails on any of the three that differs.

### Import checks: build123d and solidcraft

The STEP files' consumers after this change are the assembly guide (build123d), the FreeCAD assembly until `mitcad-assembly` retires it, and anyone importing the files elsewhere. MitCad is now their producer, so a MitCad import check would test MitCad against itself. The checks are therefore the gates' build123d re-read (one closed valid solid, volume within 0.1 % of MitCad's body) and solidcraft-cli, as now. FreeCAD's check is removed with `freecad_import.py`: the FreeCAD assembly's own build (`mise run cad-assembly`, task 6.1) loads the published STEP files of 16 parts (`STEP_PARTS`) and checks the assembly, which tests FreeCAD's reading of the MitCad exports where FreeCAD consumes them. It loads Tibia Left, Tibia Right and Tibia Support from their STLs (`STL_PARTS`), so no FreeCAD consumer reads those three STEP files, and build123d and solidcraft check them.

### Build flow

```mermaid
flowchart LR
    S[group scripts] -->|contract scan| R[mitcad cli run --save]
    R --> D[build/cad/groups/*.mitcad]
    D -->|export-script --check| RT[round trip]
    D -->|copy, run checks/*.json --open| C[parametric checks]
    D -->|copy, save_component_as_design| PD[build/cad/parts/*.mitcad]
    D -->|mount_frames, materials via headless MCP| F[frame and material checks]
    PD -->|mount_frames, materials via headless MCP| F
    D -->|export --bodies| ST[staging/*.step]
    ST -->|build123d re-read| G[gates vs STL]
    F -->|all pass| P
    G -->|all pass| P[step/ replaced]
    P --> I[import checks: build123d, solidcraft]
```

`mise run cad-reference` runs `build.py --test` (the wrapper's unit tests, no MitCad), then `build.py`: resolve MitCad through `tools/mitcad.sh` and check the version, scan, run, round trip, checks, per-part designs, frames and materials (on the group designs and the per-part designs), export, gates, publish, import checks. `--check` runs everything before the publish, the per-part designs and their checks included, and publishes nothing in `step/`.

### MitCad capabilities

Confirmed on 0.77.0 (scratch runs on 2026-11-30, or the reference text where marked):
- `run` with `--save` and `--json`; expectations (`bodies`, `body`, `parameter`, `query` with `result`/`none`/`some`, `sketch` with `dof` (reference)).
- `add_parameter` with `group`; expressions with `acos`, `atan2`, `sqrt`, `degrees`, `round` (run).
- `construction_plane` (`offset` by a parameter), `construction_point` (`three_planes`), `joint_origin` with `mount` on that point; the `mount_frames` query lists them with their frames (run).
- `create_component`, `activate_component`, `save_component_as_design` in a script, writing a design that keeps the component's features and frame (run).
- `export --bodies <body> --schema ap242` writes one body's STEP (run).
- `export-script --check` (help); exit 5 for designs it cannot replay (run, on a design with a linked component).
- The headless MCP server (`mitcad cli mcp --workspace DIR --read-only`): `document_open`, then `model_query` with the document handle for `mount_frames`, `parameters` and `interference` (run).
- `derive`, `mirror`, `move`, `create_material`, `set_body_material`, `compare-step` (reference text and help).

Left to the spike (task 1.2, answered in "Spike findings" below): Foot Right by `derive`, `mirror` and `move` in the feet design, and its saved per-part design; dof 0 on the feet's serpentine and any spline outline; whether `export` is byte-repeatable (else the publish compares geometry, not bytes); what a STEP file's header holds (the originating system and whether it names MitCad's version); whether the export carries colour or material data; the base colour MitCad reports for the `filament_black` appearance, which the material check compares PETG Black with; the sketch-dof check's mechanism; and that a saved per-part design keeps its material.

#### Spike findings (task 1.2, 2026-12-10)

The spike ported `_feet.py` to a scratch feet design in `build/spike/` (not committed): a generator wrote the run script (38 features, 10 sketches, 46 named design parameters, against the 385 that MitCad's round trip counts with the dimensions' and features' own), MitCad 0.77.0 (`tools/mitcad.sh`) built it, and the headless MCP server answered the queries. Results:

- **Geometry.** Foot Left matches its build123d model's STEP exactly (`compare-step`: volume 3314.562 mm³ both, maximum deviation 0.000000 mm). Both feet's exports pass `gates.check` against their STLs under the global limits: volume 0.037 % off, deviation maximum 0.035 mm, 95th percentile 0.0020 mm (Foot Left) and 0.0021 mm (Foot Right), bounding box within 0.001 mm.
- **Foot Right from Foot Left works.** In the Foot Right component: `derive` of Foot Left's body (link `{"source": "O1", "target": "O2"}`), a construction plane offset from `yz` by `MIRROR_X`, `mirror` (`combine` false), `remove_body` of the derived copy, and `move` (`translate_xyz`, `y` = `RIGHT_OFFSET_Y`). The bounding box is the STL's.
- **Sketch dof 0 is reachable on the serpentine.** All 10 sketches report dof 0: the plate outline (block, the two r 4 rounds and their tangent, the first and last cuts, the boss with its two side arcs), the 17 cuts between the beams in one sketch, the two chamfer outlines, the channel, pocket, hole and post sections. No spline was needed. What works: points held by expression coordinates (signed `horizontal_distance` and `vertical_distance` from the sketch's fixed origin point, the value a parameter expression). A point that a geometry relation fixes is left free and held by `tangent` constraints (line and arc, arc and arc, arc and construction circle), `coincident` (a point on an arc) and `radius` dimensions. A free point held only by a position relation at a tangency (an arc's end with `horizontal_points` to a line tangent there) leaves the solve singular: MitCad reports the dimensions as redundant and the point as free. Hold such ends with `tangent`.
- **The dof check.** `info --json` gives each sketch feature's `dof` in its `timeline.features` entry, so the wrapper reads it there. It reports `dof` 1 for a sketch with one point left free, and `dof` 1 for the singular case above (an arc's end held by `horizontal_points` at a tangency). The `{"expect": {"sketch": "<uid>", "dof": n}}` step was run only against a sketch at dof 0 with n = 1, where it fails with `expected F1 to have 1 degrees of freedom, got 0`. The wrapper uses `info --json`.
- **Scripts take no entry references.** `run` refuses `"as"` and `{"ref": …}` (an MCP command-array feature only), and an extrusion's profile picked by `point` (`unknown field point, expected sketch or region`). A script names sketch entities by id and profiles by region key (the `sketch` query's `regions`), as `export-script` writes them. A sketch is best written as the `sketch` feature's definition (`entities`, `constraints`, `dimensions`), the form `export-script` writes.
- **Plane frames.** A sketch on `xz` maps (u, v) to world (u, 0, −v), normal +y. On `yz` it maps (u, v) to (0, v, −u), normal +x. A construction plane offset from either keeps its frame.
- **Frames.** A `joint_origin` with `mount` on a sketch circle (origin its centre, z the sketch normal, x the model X) works, and `mount_frames` (from the root) lists each with its frame. Foot Right's frame cannot be on its own body's edge: the edge's name runs through Foot Left's history (`E{F34:inst1(F32:inst1(F27:side(c3)))|…#8)}`), and `save_component_as_design` then refuses the component (`copy of foot: edge …: feature F27 does not exist`). A sketch of Foot Right's own component, its circle at (`2 * MIRROR_X - HOLE_X`, `HOLE_Y + RIGHT_OFFSET_Y`), carries the frame and saves. That sketch repeats the mirror and the move by hand, so a later edit of either moves the body without the frame. Its axes are Foot Left's (x +X, z +Z), although the body is mirrored. The frame conventions (x towards the post, the mirror side's axes) are task 3.1's, and task 3.1 adds a check that Foot Right's frame lies on its hole's axis, which stays when `geometry.py` goes.
- **Materials.** `create_material` (density 1.27, `class` `fdm_plastic`, `filament` `{"filament_type": "PETG"}`, `appearance` `filament_black`, or `petg_orange`: `create_appearance` based on `filament_orange` with base colour `#e2551d`) and `set_body_material` work. `info --json` gives each body's `material` and `appearance`, and the `materials` query each material's density. MitCad reports `filament_black`'s base colour as [0.12156862745098039, 0.12549019607843137, 0.13333333333333333] (#1f2022).
- **Per-part designs.** `save_component_as_design`, run with `--open` on a copy, writes `Foot Left.mitcad` and `Foot Right.mitcad`, and the group design stays byte-identical. Each keeps its frame (`mount_frames`) and its material and appearance. Foot Right's design holds Foot Left's body frozen as a `base` feature (`Base1`) with a hidden body `Foot Left (2)` (`visible: false` in `info --json`, where a visible body has no `visible` key), which its `derive` reads. So the per-part frame and material checks (tasks 3.1 and 3.2) take only the visible bodies, a missing `visible` key counting as visible. `mitcad-assembly` must know that a linked Foot Right brings this hidden body with it (mass, interference). Whether the spec's base-feature rule covers these designs is open decision 3.
- **STEP export.** `export --bodies <uid> --schema ap242` writes one body. Two exports of the same design, and an export after a rebuild from the script, differ in one line only, the timestamp in `FILE_NAME` (`'2026-12-10T10:40:24'` against `'2026-12-10T10:40:27'`). The header names Open CASCADE, not MitCad: `FILE_NAME('Open CASCADE Shape Model','<time>',('Author'),('Open CASCADE'),'Open CASCADE STEP processor 8.0','Open CASCADE 8.0','Unknown')`. The file carries no colour or material data (no `COLOUR_RGB`, `STYLED_ITEM` or `MATERIAL` entities).
- **The round trip.** `export-script --check` exits 0 (`Round trip: 38 features, 385 parameters, 2 bodies and 506 faces the same`) and, without an output file, prints no "Omitted" line, but `export-script` with a file (with or without `--check`) lists `Omitted: appearances (1)`, `Omitted: bodies' visibility, materials and appearances (2)` and `Omitted: materials (2)`. So `--check` without a file cannot find an omission: the wrapper runs `export-script <design> <file> --check` and fails on its "Omitted" and "Skipped" lines. And materials created in a group script are omitted from the export.

#### Open decisions from the spike (2026-12-10)

The spike stops here, as task 1.2 says, with these decisions for the user:

1. **Unchanged STEP files.** The exports differ in bytes and the header does not name MitCad's version: the stop condition of "Answers to the plan review" ("Unchanged STEP files"). The evidence above shows the only difference is `FILE_NAME`'s timestamp. Option (a): the wrapper writes a fixed timestamp into `FILE_NAME` after each export, as `export.py` pins build123d's (`STEP_TIMESTAMP`). Exports are then byte-identical, and the publish compares bytes instead of geometry. A MitCad pin change then replaces only the files whose bytes change, so this option also needs a spec delta: the requirement "STEP export written only after re-reading" keeps a matching file only when the same MitCad version wrote it, and replaces a file another version wrote. Task 2.2's keep-rule tests change with it. Option (b): as (a), and the originating system in `FILE_NAME` rewritten to name `MitCad 0.77.0`. The header then records the producer and its version, and the spec's keep rule stays as written. Either option rewrites the exported file's header, which the spec does not settle.
2. **Materials against the round trip.** The spec's "Built with the pinned MitCad" requirement fails the build "when the export omits anything", and this design's "Materials" puts `create_material` and `set_body_material` in each group script, which `export-script` omits. The repository's precedent is `electronics-mount-v2`'s `finish.json`, a hand-written script that adds what the export leaves out after the model script is built. Assumed resolution, pending the user: each group's materials move to a committed finish script (`aecert-hexapod-v1/finish/<group>.json`), run with `--open` on the built model design to write the group design. The round trip checks the model design, whose export omits nothing. The contract scan covers the finish scripts too and allows in them only material and appearance commands (`create_appearance`, `create_material`, `set_body_material`). This needs a spec delta: "Built with the pinned MitCad" names the design whose export must omit nothing, the model design, and "Parts built from named dimensions" names the finish scripts beside the group scripts.
3. **Base features in the per-part designs.** The spec's "Parts built from named dimensions" fails the build "when the built design holds a base feature", with no limit to the group designs. `save_component_as_design` freezes Foot Left's body in Foot Right's own design as a `base` feature, so that rule, applied to the per-part designs, always fails on Foot Right. Assumed resolution, pending the user: a spec delta limits the rule to the group designs and allows the frozen references of the per-part designs.

## Risks / Trade-offs

- **[A feature-based MitCad part misses a gate the build123d model passed]** → The oracle comparison shows where the two differ before the gates run; MitCad's kernel and build123d's are both OCCT-based, so equal features give equal solids up to volume integration.
- **[Freeform features at dof 0]** The feet's serpentine flexure and any spline outline must be fully constrained. → The spike tries the hardest one first (Foot Left); a spline is constrained through its fit points, each dimensioned from named parameters.
- **[Gate run time]** Unchanged code; exporting and re-reading adds seconds per part. The frame group's `--check` already takes about ten minutes.
- **[Losing the build123d history]** → The constants move with their comments; the old files stay in history and at `v1.0.0`.
- **[A precondition missing on `main`]** This change depends on `parametric-tibia-group`'s gate fix and tibia constants, and on `tools/mitcad.sh`. Both are on `main` now. → Task 1.1 confirms them before any work.
- **[Young release]** 0.77.0 was published on 2026-11-29. The user waived the seven-day wait for this pin (2026-11-30). The checksum is verified against GitHub's published digest.

## Migration Plan

1. With `parametric-tibia-group` and `tools/mitcad.sh` on `main`, on a delivery branch: the spike, the script contract and wrapper, then one group at a time (frame, coxa, femur, feet, tibia), each passing the gates and the oracle before its build123d files are deleted.
2. Frames and materials, checked against `geometry.py` and `finish.py`.
3. Documentation, then merge, before `mitcad-assembly`.
4. **Rollback:** revert the merge; the build123d models and the FreeCAD import check come back.

## Answers to the plan review (2026-12-10)

The plan review (the code-review skill, as Codex could not authenticate) found these gaps. The answers are assumptions made without the user, recorded here:

- **The assembly guide changes with the port.** The oracle lets a part differ from its old STEP by up to 0.01 mm, and `tools/assembly-page/extract.py` rounds outline points to 0.001 mm, so `docs/assembly/index.html` cannot be required unchanged. An automated comparison of the two pages cannot hold either: `extract.py`'s layers and outline points depend on each STEP producer's face topology, edge splits and seams, and its 0.05 mm simplification is coarser than the parts' differences. **User decision (2026-12-10):** the regenerated page is accepted by a reviewed visual diff, not an automated comparison. The gate on the geometry is each part's 0.01 mm porting oracle against its old STEP (task group 4). Task 5.3 regenerates and commits the page, renders before and after screenshots of every guide stage at the same size and state (from the page committed before the port and from the regenerated page), attaches them to the review, and the reviewer accepts the page once. `mitcad-assembly` task 6.2 then compares against the page this change commits.
- **README checks outlive the deleted tests.** `test_coxa.py` and `test_feet.py` check the source README (the coxa comparison's recorded column and disagreement marks, the author's-awareness line, each foot exception against `chord_error.measure` and its amount). A MitCad check script cannot read a README, so the README checks move into the wrapper. The coxa comparison's model column is compared in `build.py` with the values measured on the live built design (the coxa check script's answers from `run --json`), to 0.01 mm, on every build; `test_build.py` tests that comparison and the other README checks on recorded answers, each failing on a mutated README or answer.
- **Unchanged STEP files.** If the spike finds MitCad's export not byte-repeatable, the publish keeps the committed file of a part whose staged solid matches it (volume within 0.001 %, maximum deviation within 0.001 mm by `compare-step`) and whose STEP header names MitCad at the pinned version as its originating system (and, if the export carries colour or material data, whose data match), so a second run leaves `git status` clean, and the port's first run, or a run after a MitCad pin change, replaces every file another producer or another MitCad version wrote. The spike (task 1.2) records what the header holds. If the export is not byte-repeatable and the header does not name MitCad's version, the keep rule cannot tell the versions apart: the spike stops and surfaces this to the user, since every other record of the producer would need a decision the spec does not settle.
- **The frame table's completeness is checked against `geometry.py`.** The wrapper derives the required frames from `geometry.py`: the placing frame of every part its placement tree places, Frame Top's `leg_N` and `coxa_cradle_N` for each of its `PIVOTS`, and the receiving frames of `coxa_cradle_in_leg`, `hip_cradle_in_leg` and `knee_cradle_in_knee`. A required frame missing from the table or from the part fails the build. When `mitcad-assembly` deletes `geometry.py`, it must also remove this completeness check, the frame check against `geometry.py` and the frame table's `geometry.py` column, or `mise run cad-reference` fails. This change edits `mitcad-assembly`'s task 6.3 to include their removal.
- **Exceptions in `exceptions.json`** keep `discovery.py`'s rules (`check_exceptions`): a known gate (`gates.EXCEPTION_GATES`), exactly the keys `limit`, `feature` and `reason`, a positive number as the limit (not a boolean), `feature` and `reason` as non-empty text, and a discovered part. A refused entry is named by its part and gate (an entry has no script step).
- **PETG Black's colour** is MitCad's `filament_black` base colour unchanged; the material check compares it with the value MitCad reports for that appearance (recorded by the spike). Densities are compared in g/cm³ to 0.001.
- **REVIEW.md.** Its bug class about `discovery.py` describes the Python source scan; task 5.3 rewrites it for the script contract (refused commands in any nesting or spelling, fixed references).

## Decisions with the user (2026-11-30)

- `parametric-tibia-group` is finished and landed first; `mitcad-reference-parts` ports its tibia models.
- The assembly design is written to `build/cad/spooder.mitcad` (generated, not committed); the user's own import in `hardware/spooder-assembly/` is left alone.
- The parts own the colours: PETG Black and PETG Orange live in each part's design, and the assembly's linked parts show them.

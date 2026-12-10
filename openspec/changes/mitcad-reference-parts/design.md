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

As `electronics-mount-v2` does for the mount: `mitcad cli run <group>.json --save build/cad/groups/<group>.mitcad` rebuilds the design, and `mitcad cli export-script <design> --check` must exit 0, with nothing listed as "Omitted". Interactive work (the GUI, or the MCP server with the app running) edits a built design; `export-script <design> <group>.json` writes the script back, ending with its own expectations of each body's volume and face count, which stay as the regression baseline. The built designs are not committed.

The parametric behaviour checks are separate scripts, `aecert-hexapod-v1/checks/<group>.json`, run with `run checks/<group>.json --open` on a copy of the built design (`build/cad/checks/<group>.mitcad`, copied before each run), because `export-script` rewrites the model script and would drop hand-written checks. They hold `set_parameter` steps and expectations: the femur's bore axes the axis-to-axis length apart before and after a change (`measure` between the bores' axes in a `query` expectation), both feet's volumes changing with a beam width, both tibia plates changing with a shared outline parameter and only Tibia Right with its insert hole, the coxa comparison's values. Where a bound rather than a value is needed, the wrapper reads the answer instead. The `set_parameter` steps change the design they run on, so the checks never open `build/cad/groups/<group>.mitcad`, which the export, the per-part designs and the frame and material checks read; whether `run --open` saves does not matter then. No step writes to the group design after `run --save` builds it: every script run on a built design opens a copy.

### The script contract

`discovery.py` is rewritten for scripts. A source is a folder here with group scripts (each `*.json` beside a `checks/` folder, other than `exceptions.json`); a part is a component whose name is an STL name in the source's reference folder (`hardware/aecert-hexapod-v1/stl/`). Before MitCad runs, each script is parsed and refused, naming the script and the step index, if it holds any of `import_file`, `insert_component`, `import_parameters_csv`, `import_table_csv`, `sketch.import_points`, `paste_new`, `mesh_convert` or other mesh features (`mesh_*`), or a `base` feature. After the run, `info --json`'s timeline must hold no `base` feature, and every sketch's dof must be 0 (the `sketch` expectation's `dof`, generated per sketch by the wrapper into a check script, or the `sketch` query; the spike picks). Fixed planes and points (`{"origin", "normal"}`, `{"point"}`, `definition.type` `fixed`) are refused as sketch planes, feature placements and frame geometry.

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

Left to the spike (task 1.2): Foot Right by `derive`, `mirror` and `move` in the feet design, and its saved per-part design; dof 0 on the feet's serpentine and any spline outline; whether `export` is byte-repeatable (else the publish compares geometry, not bytes); what a STEP file's header holds (the originating system and whether it names MitCad's version); whether the export carries colour or material data; the base colour MitCad reports for the `filament_black` appearance, which the material check compares PETG Black with; the sketch-dof check's mechanism; and that a saved per-part design keeps its material.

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

## Context

See proposal.md for the motivation. The current state that shapes the approach:

- **The FreeCAD assembly** (`hardware/spooder-assembly/`): `build.py` reads the v1 mount's part copies from `layout.py` with build123d, then runs `assembly.py` in FreeCAD's GUI under `xvfb-run`. `assembly.py` loads each source part once, places it by `App::Link`s in nested groups (Leg n → Coxa → Femur → Tibia) whose placements are expressions on a `Pose` sheet, checks solids, the tree against `geometry.py` to 10⁻⁶ mm, pairwise interference against `geometry.EXPECTED_OVERLAPS`, finishes and the view, and saves `spooder.FCStd` (git-ignored).
- **`geometry.py`** (plain Python) holds every placement as `frames(src_origin, src_x, src_z, dst_origin, dst_x, dst_z)`: a frame on a part in its file's coordinates put onto a frame of the group it moves with; the joint chain (`leg_world`, `knee_offset`, `HIP_X`); the default pose (`solve_leg`, from the stance 190 mm out and 120 mm below); and `EXPECTED_OVERLAPS`. `finish.py` holds the colour table.
- **The assembly guide** (`tools/assembly-page/extract.py`, `solve.py`, run by `mise run assembly-page`, which CI does not run) imports `geometry.py` for `leg_world` at the default pose, `PIVOTS`, `leg_angle`, `HIP_X`, `FEMUR_LENGTH`, `tibia_length()`, `STANCE_DISTANCE`, `STANCE_Z` and `FRAME_TOP_Z`, and reads the parts' STEP and STL files with build123d. `electronics-mount-v2` switches its mount input to `layout.json` and `step/`.
- **`mitcad-reference-parts`** (lands before this change) turns every Aecert part the assembly places into a MitCad design with named parameters, mount frames that reproduce `geometry.py`'s source frames, and its PETG material, and writes each part as `build/cad/parts/<name>.mitcad`. It commits no exported geometry (user decision, 2026-12-10), and leaves the 19 STEP files the build123d models wrote in `hardware/parametric-reference-parts/aecert-hexapod-v1/step/` frozen, because the guide reads 16 of them; this change deletes them. A per-part design can hold hidden bodies: Foot Right's holds Foot Left's body frozen as a `base` feature with the hidden body `Foot Left (2)` (`visible: false`).
- **`electronics-mount-v2`** (lands before this change) adds `tools/mitcad.sh`, publishes the mount's `step/` (in the frame top's coordinates, each part with its inlay solids, body names kept) and `layout.json` (schema 1), and retires the FreeCAD `cad-assembly` task.
- **No spec covers the assembly today.** `assembly-guide` requires figures from "the parts and placements of `hardware/spooder-assembly/`", which this change keeps true through the placement export.
- **The hand-made `hardware/spooder-assembly/spooder.mitcad`** (untracked, the user's own import of the FreeCAD document) is left alone: this change writes its design to `build/cad/`, not there.

## Goals / Non-Goals

**Goals:**
- MitCad computes every placement from mates between the parts' named frames, and the pose is live in MitCad.
- The same robot as today, shown once to agree with `geometry.py` to 10⁻⁶ mm before that module goes.
- One source of placements for both the design and the assembly guide, and one source of the parts' geometry (their MitCad scripts), with nothing exported from the parts committed.

**Non-Goals:**
- Writing GUI edits back to the sources (MitCad cannot export a script from a design with linked components).
- Running MitCad on CI.

## Decisions

### Parts are linked designs, placed by occurrences

Each reference part is linked once (`insert_component` with `path` under `build/cad/parts/` and `base` the design's folder), then placed again with `copy_occurrence`, so all its occurrences share one definition. (Linking the same file twice makes two components, as a scratch run showed; copies avoid that.) A linked component keeps the part's bodies, its material and its mount frames, as joint origins named `mount:<name>`. The design is written to `build/cad/spooder.mitcad`, so the links to `build/cad/parts/` stay inside the design's folder and are followed when it is opened again.

- **The servo** is not a reference part. `servo.json` builds `build/cad/parts/MG996R.mitcad`: it imports `hardware/mg996r/MG996R.step` (a vendor model, the one import in the robot's parts), adds its mount frames `cradle` (on the shaft axis, its ears on the pads) and `horn` (the output) as joint origins on fixed planes at the measured constants that `geometry.servo_in_cradle` uses today, and gives the body the servo colour without a material. Fixed frames are acceptable here because the servo is not parametric; its README entry says so.
- **Alternative: copy the parts in (`link: false`).** Rejected: the parts' history would be duplicated into the assembly, a second source, and the copies would not follow a rebuilt part.

### Mates and the joint chain

```mermaid
flowchart TD
    R[Root] --> FR["Frame Top:1 (grounded), Frame Bottom:1"]
    R --> EM["Electronics Mount:1 (rigid to Frame Top mount:body)"]
    R --> FX["Fixed:1..6 (rigid: Servo Mount mount:cradle to Frame Top mount:coxa_cradle_N)"]
    R --> CX[Coxa:1..6]
    R --> FE[Femur:1..6]
    R --> TI[Tibia:1..6]
    FX -.revolute rz = legN_coxa: coxa servo mount:horn.-> CX
    CX -.revolute rz = legN_femur: femur servo mount:horn.-> FE
    FE -.revolute rz = legN_tibia: knee bore mount:knee.-> TI
    G[Group components Fixed, Coxa, Femur, Tibia] -.rigid joints between part frames, inside each group.-> G
```

- **Group components** `Fixed`, `Coxa`, `Femur` and `Tibia` each hold their parts' occurrences, placed by rigid joints between the parts' frames inside the group (solved in the group's coordinates, as a scratch run confirmed). Each group is defined once and placed six times.
- **The leg joints are in the root**, between top-level occurrences, through paths into the groups (`Coxa:3/Coxa Horn Connector:1`): a path below a top-level occurrence only locates geometry, and the joint moves the whole group occurrence. So six occurrences of one group take six different poses without six copies of the group. (A scratch run with two group occurrences, each driven by its own parameter, confirmed it.)
- **Frame Top is grounded.** Frame Bottom, the `Fixed` groups and the `Electronics Mount` component are joined to it by rigid joints between frames.
- **Convention:** every rigid mate has offset 0 and angle 0 (turned over where two faces meet), because `mitcad-reference-parts` puts the mate's geometry in the frames. Each revolute joint's `angle` (its zero) and sign are chosen once so that 0 is the spec's geometric zero; MitCad turns right-handed about frame `b`'s z (confirmed: 30° about −y gave the expected rotation).
- **No fixed placements.** Every occurrence except Frame Top and the mount's copies is placed by a joint. `check.py` fails a design in which any other occurrence is placed by a transform (the `joints` query's `moved` and `dof`) or any joint fails. If the joints cannot reproduce the tree or will not follow the parameters, the change blocks and the evidence goes to the user (task 1.2); there is no fallback.

### The script: generated from a mate table

`spooder.json` is the committed script `mitcad cli run` replays. MitCad's joints take a frame by its feature id (`"F12"`), not by its name (a scratch run refused `"mount:base"`), and `run` scripts have no references between steps (`as`/`ref` are refused by `insert_component`). Writing 100-odd joints with ids by hand would be fragile, so a generator writes them:

```mermaid
flowchart LR
    MT[mates.json] --> GEN[generate.py]
    LJ[mount layout.json] --> GEN
    PF[part designs' frames: names to feature ids] --> GEN
    GEN --> J[spooder.json, committed]
    J -->|mitcad cli run --save| D[build/cad/spooder.mitcad]
    D -->|headless MCP queries| C[check.py]
    C -->|all pass| PJ[placements.json, committed]
    D -->|render --view Home| PNG[build/cad/preview.png]
```

- **`mates.json`** is the hand-edited source: the parts each group holds and, for each part, the frame pairs it mates by; the leg joints (which frames, which `Pose` parameter, the joint's zero and sign); the parameters (`Pose` and the stance, with their expressions); the Home view. It holds no transform.
- **`generate.py`** (stdlib-only uv script) resolves frame names to feature ids from a first MitCad pass that only links the parts (the ids follow the order of the links, so the pass is deterministic), then writes the script: links and copies, group components and their rigid joints, the root's joints, the parameters, the mount group from `layout.json`, materials for the mount parts, the Home view and the script's expectations (every feature `ok`, the body and instance counts). Output is deterministic (fixed number formatting, stable order, repository-relative paths).
- **Freshness.** `build.py` regenerates the script and fails, naming the first differing line, when the committed file differs; `generate.py --write` updates it.
- **Alternative: `export-script` from an edited design, as the mount uses.** Not possible: `export-script` refuses a design with linked components (exit 5, confirmed on 0.77.0). Lasting changes therefore go into `mates.json`, the parts' scripts or the mount; the README says so.
- **Alternative: keep `geometry.py` as the placement source** (the plan before 2026-11-30). Rejected by the user's decision: MitCad would then only replay numbers.

### The `Pose` parameters and the default pose

18 user parameters, `leg0_coxa` … `leg5_tibia`, in degrees, in the group `Pose`, each the `position.rz` of its joint (confirmed: a parameter as `position.rz` drives the joint, and `set_parameter` moves it). Their defaults are expressions:
- `stance_distance` 190 mm and `stance_z` −120 mm (group `Stance`);
- `hip_x`, `femur_length` and `tibia_length`, the link lengths (group `Robot`), each the distance between two frames of the design;
- `stance_coxa`, `stance_femur`, `stance_tibia`: the two-link solution of `geometry.solve_leg` written as a MitCad expression (`acos`, `atan2`, `sqrt` and `round(…; 2)` in degrees, all confirmed in 0.77.0);
- each `legN_*` defaults to the matching `stance_*`.

How the link lengths become parameters is left to the spike (task 1.2): the preferred way is a driven dimension's reference parameter measured between the frames inside each group (pose-independent, so no cycle with the pose). If that cannot be done, each link length is a number in `mates.json` and `check.py` fails when it differs from the distance between its two frames (headless `mount_frames`) by more than 10⁻⁶ mm, so the number cannot drift from the parts. Either way the pose follows the design's lengths, and the default-pose check (each foot's `tip` frame 190 mm out from and 120 mm below its pivot frame, within 0.1 mm, the margin for rounding to 0.01°) holds it.

Other poses are a parameter edit in the GUI, or a script of `set_parameter` steps replayed with `run pose.json --open build/cad/spooder.mitcad --save …`.

### Acceptance against `geometry.py`, then its removal

Before `geometry.py` goes, `check.py --acceptance` compares every occurrence's world transform (the `components` query) with `geometry.leg_world` and the body placements, at the default pose and with every joint of every leg changed by 20° (a pose script), to 10⁻⁶ mm on origins and 10⁻⁹ on axes. The result is recorded in the README with its date. Then `geometry.py`, `test_geometry.py`, `finish.py` and `test_finish.py` are deleted, and `EXPECTED_OVERLAPS` moves to `overlaps.json` unchanged. If the acceptance fails, the work stops and the largest deviations go to the user.

The mates `test_geometry.py` checks today (holes on holes, faces on faces) are held by construction: each is a rigid joint between two frames on the mating features, and a joint that does not hold fails the build.

### Placements for the assembly guide

**Decision:** the guide reads one committed export of the built design, `hardware/spooder-assembly/placements.json`, written by `check.py` after every check passes.

- **Content:** `schema: 1`; `mitcad` (version); `script_sha256` (of the committed `spooder.json`); `parts_sha256` (the reference parts' source stamp, `build/cad/parts/sources.json`, that the design was built from); `pose` (the 18 values); `lengths` (`hip_x`, `femur_length`, `tibia_length`, `stance_distance`, `stance_z`, and `frame_top_z` measured on Frame Top); `body` (each frame part's transform); `legs` (per leg its pivot frame from Frame Top's `leg_N` frame, its angle, and each part's 3 × 4 transform keyed `group/part`, as `extract.py` builds them today); `mount` (each mount part's placements, from the design). Sorted keys, fixed formatting.
- **One source:** MitCad computes every number; the guide and anyone else only read them. `extract.py` and `solve.py` drop `import geometry` and read the file; the reference parts' geometry comes from STEP files exported from their MitCad designs into `build/` when the guide runs (next section), the servo's from its vendor STEP and the mount's from its `step/`.
- **Checks that the guide matches the design:**
  - `cad-assembly` fails when the committed export differs from what the built design gives (`--check` writes nothing and reports the first difference);
  - `extract.py` fails when `script_sha256` differs from the committed `spooder.json`'s SHA-256, or `parts_sha256` from the committed reference scripts' digests, before it reads any part geometry, so a script or a part changed without rebuilding the export fails `mise run assembly-page`;
  - `build.py` and the guide's export step fail, naming `mise run cad-reference`, when `build/cad/parts/sources.json` is missing or differs from the committed reference scripts' digests, so neither reads stale per-part designs;
  - the guide's existing determinism (`git status` clean after `mise run assembly-page`) catches a page not regenerated after the export changed.
- **Alternative: the guide reads the placements from the built design** (`info --json`). Rejected: the guide would have to rebuild the whole assembly on every run, and the committed export makes every placement change visible in review. (Before 2026-12-10 the reason was also that the guide built without MitCad; it now needs MitCad for the parts' geometry, and CI does not run it.)
- **Alternative: a shared parameter file read by both.** Rejected: the placements are the joint solver's results, not parameters, so the guide would have to repeat the chain maths, a second source.

### The guide's part geometry: temporary exports

`mitcad-reference-parts` commits no exported geometry (user decision, 2026-12-10), and this change deletes the frozen STEP files the guide reads today. So the guide exports what it needs when it runs:

```mermaid
flowchart LR
    CR[mise run cad-reference] --> PD[build/cad/parts/*.mitcad]
    PD -->|export --bodies, pinned MitCad| TS[build/assembly-page/step/*.step]
    TS --> EX[extract.py]
    PJ[placements.json, committed] --> EX
    STL[tibia STLs, servo STEP, mount step/] --> EX
    EX --> PG[docs/assembly/index.html]
```

The diagram shows the guide's inputs after this change. The per-part designs come only from `mise run cad-reference`. The export step reads them and writes the temporary STEP files, which only `extract.py` reads. `extract.py` also reads the committed placements and the files it reads today for the tibia, the servo and the mount. No arrow leads back into a committed file except the page.

- **The export step** (a uv script in `tools/assembly-page/`, run first by `mise run assembly-page`) resolves MitCad through `tools/mitcad.sh`, checks that `build/cad/parts/` holds a design for each of the 16 parts `extract.py` reads from STEP (`STEP_PARTS`), failing with the missing names and "run `mise run cad-reference` first" otherwise, and exports each part's visible body (`export <design> build/assembly-page/step/<name>.step --bodies <its visible body> --schema ap242`), clearing that folder first. Nothing it writes is committed.
- **Same parts as today:** the 16 parts move from the frozen STEP files to the exports; the tibia parts stay on their STLs, the servo on `hardware/mg996r/MG996R.step`, the mount on its `step/`. Switching the tibia parts to MitCad exports too would change the guide beyond this change's scope.
- **Determinism:** MitCad's exports differ only in `FILE_NAME`'s timestamp (`mitcad-reference-parts`' spike), and `extract.py` reads the geometry, so the same scripts give the same page byte for byte.
- **The page changes once.** The exports match the frozen files within `mitcad-reference-parts`' porting acceptance (0.01 mm), but `extract.py`'s layers and outline points depend on each producer's face topology, so the page cannot be required unchanged and no automated comparison holds. The regenerated page is accepted once by a reviewed visual diff: before and after screenshots of every guide stage, at the same viewport size and in the same state, from the page committed before the switch and from the regenerated page (user decision, 2026-12-10, moved here from `mitcad-reference-parts`).
- **Stale designs refused:** the export step compares `build/cad/parts/sources.json` with the committed reference scripts' digests and fails, naming the script and `mise run cad-reference`, when the stamp is missing or differs.
- **Then the frozen STEP files go**, in the commit that deletes `assembly.py`: no code reads them any more.

### Checks: expectations where they fit, a stdlib wrapper for the rest

| Check | Where it runs |
|---|---|
| The script replays: every feature `ok`, body and instance counts | `run` (exit 1 on a failed expectation) |
| Every joint holds; no occurrence placed other than by a joint (except Frame Top and the mount's copies); dof 18, each driven | `check.py` on the `joints` query |
| Every source one valid closed solid (a mount part 1 + its inlay solids, matched by body name) | `check.py` on `info --json` bodies |
| Default pose: each foot's tip 190 mm out, 120 mm below its pivot, within 0.1 mm | `check.py` on `mount_frames` |
| Link lengths equal the frames' distances (only if the spike keeps them as numbers) | `check.py` on `mount_frames` |
| Interference over bounding-box-overlapping pairs against `overlaps.json` and the same-joint rule | `check.py` on the `interference` query with explicit `bodies` |
| Finish: printed bodies PETG Black or PETG Orange, the servo's appearance | `check.py` on the bodies' material and appearance |
| Home view isometric, the robot in frame | `check.py` on the `named_views` query; `render --view Home` as the visual check |
| Acceptance against `geometry.py` (once) | `check.py --acceptance` on the `components` query |

- **Hidden bodies:** a linked per-part design can bring hidden bodies (Foot Right's frozen `Foot Left (2)`, `visible: false` in `info --json`, where a visible body has no `visible` key). The source-solid, interference and finish checks take only visible bodies.
- **Transport:** query answers come from the headless MCP server, `mitcad cli mcp --workspace build/cad --read-only`, over stdio: `document_open`, then `model_query` with the returned document handle. A scratch run on 0.77.0 answered `mount_frames`, `parameters` and `interference` (with occurrence paths and volumes) on a design with linked parts.
- **`check.py`** is a stdlib-only uv script; `test_check.py` feeds it recorded answers and shows each check failing: a failed joint, an occurrence placed by a transform, a part with two solids, a foot 0.2 mm off, an unexpected 5 mm³ clash, an expected Servo Mount fit at 180 mm³ against its 175 mm³ bound, a servo overlapping a part of another leg, a missing material, a view along another direction, an export that differs.
- **Budget.** About 175 placements give about 15 000 pairs; MitCad warns over 1 000 pairs per query, and about 100 bodies took 159 s upstream. Candidate pairs come from the placed bounding boxes (`info --json` instances), asked per leg against the body in batches under 1 000 pairs. The spike measures the time; the build should stay within about 10 minutes.

### Black and orange PETG

- The reference parts' materials come from their own designs (`mitcad-reference-parts`); linked components show them.
- The servo design gives its body the servo colour (0.08, 0.08, 0.09) as an appearance, without a material, so the servos have no mass of PETG.
- The script creates the two materials once for the mount parts (density 1.27 g/cm³, appearances based on `filament_black` and `filament_orange`, the orange `#e2551d`), and sets each mount body's material from `layout.json` by body name: the part's own solid by `colour`, each inlay entry's solids by its `colour`. Any colour other than `black` or `orange` fails the generator.

### The electronics mount: v2's outputs

As before: from each `layout.json` part (`schema` 1), the generator uses `name`, `step`, `colour`, `inlays` (`body`, `colour`, `solids`) and `placements` (3 × 4 matrices, the identity first). Each part's STEP is imported once into an `Electronics Mount` component and placed by occurrences at its placements, unchanged: these are the mount's published copy placements, not computed here. The `Electronics Mount` occurrence is joined rigidly to Frame Top's `body` frame by a joint origin on its own origin, so the mount follows the frame. The generator refuses another `schema`, a missing field, a non-positive `solids` and a colour other than black or orange, naming the part and the field. `check.py` fails a mount part whose solid count is not 1 + the sum of its entries' `solids`, or whose solid names do not match. Inserting the mount's built design was rejected before and still is: it would bring the mount's reference component and couple the assembly to its internals.

### MitCad pin, shared with the mount

`tools/mitcad.sh`, from `electronics-mount-v2`, is the one way to get MitCad: the release URL, the SHA-256 `086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5` (equal to GitHub's published digest for `Mitcad-0.77.0-x86_64.AppImage`, 324 934 136 bytes), `build/tools/` as the cache, `MITCAD` to point at an existing copy, and `mitcad cli --version` printing `mitcad-cli 0.77.0`. This change adds nothing to it. The release was published on 2026-11-29; the user waived the seven-day wait (2026-11-30).

### Build flow and commands

`mise run cad-assembly` (dir `hardware/spooder-assembly`) runs `build.py --test`, then `build.py`:
1. resolve MitCad through `tools/mitcad.sh` and check the version;
2. check that `build/cad/parts/` holds every part design `mates.json` names (built by `mise run cad-reference`), and build `MG996R.mitcad` from `servo.json`;
3. check that `spooder.json` is fresh;
4. `mitcad cli run spooder.json --save build/cad/spooder.new.mitcad --json`;
5. `check.py`;
6. render `--view Home` to `build/cad/preview.png`;
7. only when every check passed (not with `--check`): move the design to `build/cad/spooder.mitcad` and write `placements.json`.

### MitCad capabilities

Confirmed on 0.77.0 (scratch runs on 2026-11-30):
- `insert_component` linked, with `base`; a linked part keeps its mount frames as joint origins `mount:<name>`; two inserts of one file make two components; `copy_occurrence` shares the definition.
- `create_component`, `activate_component`, `copy_occurrence` into the active component; rigid joints inside a group component; root revolute joints through paths into group occurrences, each group occurrence posed independently.
- `add_joint` with `position.rz` a parameter; `set_parameter` moves the joint; `ground_occurrence`.
- `export-script` refuses a design with linked components (exit 5).
- Joint geometry takes feature ids, not frame names; `run` scripts have no `as`/`ref`.
- The headless MCP server answers `mount_frames`, `parameters` and `interference` (with `document`).
- `info --json` gives `bodies`, `components` (with each occurrence's `world`), `instances` and `timeline`.
- Parameter expressions with `acos`, `atan2`, `sqrt`, `degrees`, `round`.

Documented but not run: `import_file` and `--properties`, `create_material`, `set_body_material`, `create_appearance`, `add_named_view`, `render --view`, the `joints` and `named_views` queries.

Left to the spike (task 1.2): link lengths as reference parameters of driven dimensions across linked occurrences; whether every joint origin of a linked part resolves to the 10⁻⁶ mm the acceptance needs; the joints' zeros and signs against the spec's geometric angles; the interference query's time over one leg against the frame; and whether `run` resolves `insert_component` paths relative to `base` when run from the repository root.

## Risks / Trade-offs

- **[The joint chain does not reproduce `geometry.py` to 10⁻⁶ mm]** Frames resolved from B-rep geometry could differ from the module's constants by kernel rounding. → The spike measures one leg first; a larger deviation blocks the change and goes to the user with the numbers, since the user ruled out fixed placements.
- **[Link lengths cannot be measured into parameters]** → The numeric fallback with a frame-distance check keeps one source in effect (the parts), at the cost of three numbers to update by hand when a link length changes; the build names them.
- **[No round trip for GUI edits]** → The mate table is short and reviewable; the README states where each kind of change goes.
- **[Feature ids in the committed script]** A reordered link list renumbers every frame. → The generator owns the ids; a hand edit of `spooder.json` fails the freshness gate.
- **[Interference is slow]** → Bounding-box candidates in batches; the spike measures.
- **[The guide needs MitCad and the parts' designs]** `mise run assembly-page` now fails without `tools/mitcad.sh` or before `mise run cad-reference` has run. → The export step names the missing designs and the command to run; CI does not run the guide.
- **[Generated file churn]** `spooder.json` and `placements.json` change with any part or mate change. → Deterministic formatting keeps diffs to the changed numbers; they are reviewed like `docs/assembly/index.html`.
- **[Weaker validity check]** MitCad's reports give `kind` and volume; no B-rep validity flag was found. → Use validity wherever MitCad exposes it; otherwise the README states the gap.

## Migration Plan

1. After `electronics-mount-v2` and `mitcad-reference-parts` have landed, on a delivery branch: the spike on one leg, then the servo design, the mate table and generator, the checks, the full robot, the mount group, the acceptance against `geometry.py`, the guide's switch to `placements.json` and to temporary STEP exports (accepted by the visual diff), and only then the removal of `geometry.py`, `finish.py`, the FreeCAD files and the reference parts' frozen STEP files.
2. Put `cad-assembly` back in `mise.toml`, building in MitCad, with its gate entry in `CLAUDE.md`.
3. **Rollback:** revert the merge. The FreeCAD sources, `geometry.py` and the frozen STEP files come back; the guide reads `geometry.py` and the frozen files again; the v1 assembly stays reachable at `v1.0.0`.

## Decisions with the user (2026-11-30)

- `parametric-tibia-group` is finished and landed first; `mitcad-reference-parts` ports its tibia models.
- The assembly design is written to `build/cad/spooder.mitcad` (generated, not committed); the user's own import in `hardware/spooder-assembly/` is left alone.
- The parts own the colours: PETG Black and PETG Orange live in each part's design, and the assembly's linked parts show them.

## Open Questions

- **A whole-robot STEP for other tools** (`mitcad cli export spooder.mitcad spooder.step`) is a small addition if someone without MitCad needs the assembly. Not planned.

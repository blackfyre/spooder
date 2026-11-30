## Context

See proposal.md for the motivation. The current state that shapes the approach:

- **The FreeCAD assembly** (`hardware/spooder-assembly/`):
  - `build.py` reads the electronics mount's part copies from `layout.py` with build123d, then runs `assembly.py` in FreeCAD's GUI under `xvfb-run`.
  - `assembly.py` loads each source part once into a hidden `Library` group. The STEP files are read with `Part.read`, and the tibia STLs are sewn into solids at 0.05 mm. Each part is placed by `App::Link`s in nested `App::Part` groups (Leg n → Coxa → Femur → Tibia), whose placements are expressions on the `Pose` sheet.
  - It checks:
    - every source is one valid closed solid;
    - no source keeps a placement of its own;
    - the tree matches `geometry.py` to 10⁻⁶ mm;
    - bounding-box-filtered pairwise `common()` volumes against `geometry.EXPECTED_OVERLAPS`;
    - every part has its finish;
    - the saved view is isometric.

    It then saves `spooder.FCStd` (git-ignored).
- **`geometry.py`** is plain Python with no dependencies. It holds every transform, the joint chain (`leg_world`, `knee_offset`, `HIP_X`), the default pose and `EXPECTED_OVERLAPS`. `test_geometry.py` tests it without FreeCAD. **The assembly guide** (`tools/assembly-page/extract.py`, `solve.py`) imports `geometry.py` and reads the same STEP and STL files with build123d. It never opens `spooder.FCStd`, so the port does not touch the guide's behaviour. Two of its docstrings name the FreeCAD assembly and `assembly.py`.
- **No spec covers the assembly today.** `assembly-guide` refers to "the parts and placements of `hardware/spooder-assembly/`", which stay.
- **MitCad 0.77.0.** The CLI's help is the primary evidence. The command reference (`core/model-api/src/commands.md` and `commands-2.md`) is not shipped as files, but its text is embedded in the `mitcad-cli` binary. It was read from the binary's strings for this design, so a few symbols are lost and its details are to be confirmed. What it and a scratch run of the CLI established:
  - `run` replays a JSON array of commands, comments and expectations. `info --json` and `run --json` report:
    - every body with `kind` (`solid` or `mesh`), volume, bounding box and face count;
    - the components with each occurrence's `world` 4 × 4 transform;
    - every placed instance with its transform and placed bounding box.

    It was confirmed by importing `Coxa Horn Connector.step` and `Tibia Left.stl` in a script.
  - `import_file` (STEP → one base feature with a solid body per part, wrapped in a component named after the file; STL → one mesh body). The connector's stored placement came in as part of its geometry: its bounding box sits at x 81.5–138.2 mm with an identity occurrence.
  - `mesh_convert` with `"mode": "faceted"` turns a closed mesh (up to 500 000 triangles; the tibia STLs are about 6 000) into one solid of planar faces. It fails if the volume drifts beyond tolerance × area.
  - Components and occurrences: `create_component`, `copy_occurrence`, `set_occurrence_transform`, `reparent_occurrence`.
  - `add_parameter` with a unit and a `group`.
  - `revolute` joints whose `position.rz` is a value or expression, so that a parameter drives the joint (`drive_joint` with `{"rz": "crank_angle"}` is the documented example). Origins are frames on an occurrence's geometry, with `frame_override`.
  - The `interference` query: every placement checked where the design places it, with `bodies` given as `{"body", "occurrence"}` and `min_volume`. Its answer is `pairs` with volumes and occurrence paths. It also exists as a kept analysis (`"type": "interference"`). Over more than 1000 pairs it warns, and about 100 bodies (4 950 pairs) took 159 s upstream.
  - Script expectations: counts, a body's volume, bounding box and centre, an occurrence's placed body, parameters, and `query` with `result`, `none` or `some` (containment only, with no inequality). So a bound on an overlap's volume cannot be an expectation.
  - Materials (`create_material` with `density`, `appearance` and `filament`; `set_body_material`) and appearances (`create_appearance`, based on the library's `filament_black` and `filament_orange`).
  - A `Home` named view (`add_named_view`), and `render --view`.
  - `export-script` leaves base features (imported bodies) out, and `--check` exits with 5 for such a design. Every part of the assembly is imported, so the round trip that `electronics-mount-v2` relies on does not apply here.
- **The pin:**
  - The AppImage's SHA-256 `086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5` equals the digest GitHub publishes for the release asset `Mitcad-0.77.0-x86_64.AppImage` (324 934 136 bytes).
  - The release was published on 2026-11-29.
- **`electronics-mount-v2`** lands first (the delivery order is decided: that change, then this one). When it lands:
  - it adds `tools/mitcad.sh` with the same URL and checksum;
  - it exports each distinct mount part once to `step/` in the frame top's coordinates, the part's solid first, then each `inlays` entry's solids in list order (an inlay group may export as many disconnected solids);
  - it writes `layout.json` (schema 1, its design's "`layout.json` schema") for the guide and the assembly;
  - it removes `layout.py`, which the FreeCAD `build.py` imports, and so retires the FreeCAD assembly build: the `cad-assembly` task leaves `mise.toml` and its gate entry leaves `CLAUDE.md`. The FreeCAD sources stay in `hardware/spooder-assembly/`, unbuilt, until this change replaces them.

## Goals / Non-Goals

**Goals:**
- The same robot, placed by the same maths, checked at least as strictly as today, built and opened with one pinned MitCad.
- A source that reviews as text: a placement change shows as a diff of numbers.
- No FreeCAD anywhere in the repository's tooling.

**Non-Goals:**
- Modelling inside MitCad: no part is drawn or edited there, and the design is an assembly of imported solids.
- Round-tripping edits made in MitCad back into the sources.
- Running MitCad on CI.

## Decisions

### Python owns the placements; MitCad composes them

`geometry.py` stays the single source of every placement and of the joint chain, unchanged. A new generator, `generate.py` (plain Python, no dependencies), imports `geometry.py` and `finish.py` and writes the JSON script. MitCad receives transforms as 3 × 4 rows and joint frames as points and axes. It composes them and drives the joints, and computes nothing that `geometry.py` does not already define.

- **Why:** the assembly guide already depends on `geometry.py`, and `test_geometry.py` checks the mating features without any CAD program. Moving the maths into MitCad parameters and expressions would leave two sources: one for the guide and one for the design. It would also lose the unit tests.
- **Alternative:** a MitCad-native assembly with mates on features (joints on faces and holes, as `joint` origins allow). Rejected: every frame would have to be found again by topological face names on imported bodies, which no test checks today. The measured constants and their sources stay in one Python file instead.

### Source of truth: a committed generated script, not a committed design

```mermaid
flowchart LR
    G[geometry.py] --> GEN[generate.py]
    F[finish.py] --> GEN
    M[mount step/ + layout.json] --> GEN
    GEN --> J[spooder.json, committed]
    J -->|mitcad cli run --save| D[build/spooder-assembly/spooder.mitcad]
    D -->|info --json, interference query| C[check.py]
    C -->|all pass| P[hardware/spooder-assembly/spooder.mitcad, git-ignored]
    D -->|render --view Home| PNG[build/spooder-assembly/preview.png]
```

- **`spooder.json` is committed.** It is deterministic: fixed number formatting, sorted where order is free, and paths relative to the repository root. A reviewer sees a placement change as changed numbers. Anyone with MitCad can rebuild the design without Python (`mitcad cli run hardware/spooder-assembly/spooder.json --save …`, run from the repository root).
- **Freshness gate.** `build.py` regenerates the script in memory and fails, naming the first differing line, if the committed file differs. `generate.py --write` updates it. The unit tests check the same, so `build.py --test` catches a stale script without MitCad.
- **`spooder.mitcad` is not committed**, as `spooder.FCStd` is not. It embeds every part's B-rep and would churn megabytes on every change, as a second source that can drift from the script.
- **Alternative: commit the `.mitcad` and diff it** (`mitcad cli diff`). Rejected for the reasons above.
- **Alternative: generate the script at build time and commit nothing.** Rejected: placement changes would then be invisible in review except through `geometry.py`'s constants, and MitCad users would need uv.
- **Alternative: `export-script --check` as the round trip, as the mount uses.** Not possible: the assembly's bodies are all base features, which the export omits (exit 5). The freshness gate plays its part: the script is the generator's output, not an export of an edited design.
- **Interactive work.** The design can be opened, posed and inspected in the GUI or through the MCP server. Changes that should last go into `geometry.py` or `finish.py` and are regenerated. The README says so.

### The design's structure

```mermaid
flowchart TD
    R[Root] --> B[Body]
    B --> FT[Frame Top:1, Frame Bottom:1]
    B --> E[Electronics Mount: one occurrence per mount part copy]
    R --> L[Leg 0 ... Leg 5: one component each, placed by leg_placement]
    L --> FX[Fixed: coxa servo, its Servo Mount, Bearing Axle Mount, Hubcap]
    L --> CX[Coxa:1]
    L --> FE[Femur:1]
    L --> TI[Tibia:1]
    L -.revolute, rz = legN_coxa.-> CX
    CX -.revolute, rz = legN_femur.-> FE
    FE -.revolute, rz = legN_tibia.-> TI
    S[Source components: one per part, imported once] -.occurrences.-> FX
    S -.occurrences.-> CX
    S -.occurrences.-> FE
    S -.occurrences.-> TI
    S -.occurrences.-> FT
```

- **One source component per part.** Each file is imported once (`import_file`, wrapped in a component named after the part), and the part is then placed by occurrences. The source component's own first occurrence is reparented to a real place, so no hidden "Library" group is needed. Materials and appearances are set once, on the source body, and every occurrence shows them.
- **Group components are shared.** `Fixed`, `Coxa`, `Femur` and `Tibia` each hold their parts' occurrences at `geometry.py`'s group-local placements (`fixed_parts()`, `coxa_parts()`, `femur_parts()`, `tibia_parts()`), defined once.
- **Each leg is its own component** (`Leg 0` … `Leg 5`), placed at `leg_placement(n)`. Each holds one occurrence of each group component and three revolute joints, as sibling top-level occurrences. MitCad's joints move top-level occurrences of the joint's component, and a component's joints are shared by all its occurrences. So six leg components, each with its own joints, are what lets each leg take its own pose. The duplication is generated, not hand-written.
- **The joints:**
  - Coxa to the leg's own geometry: the origin, about +z.
  - Femur to Coxa: at `(HIP_X, 0, 0)`, about −y.
  - Tibia to Femur: at `knee_offset()`, about −y.

  Each origin is the component's origin with a `frame_override` (origin, z axis and x axis in that component's coordinates), so no frame depends on a topological face name. The axes and signs reproduce `geometry.joint` and `leg_world`. The spike (task 1.2) confirms the sign convention of `Rz` and `flip` against `leg_world` before the generator is written.
- **Fallback if joints cannot reproduce the tree to 10⁻⁶ mm or will not drive from parameters.** The generator places the groups with `set_occurrence_transform` at the default pose. The `Pose` parameters would then not move the legs, which changes the spec's "Pose parameters drive the legs" requirement, so that case is surfaced to the user, not taken silently.

### The `Pose` spreadsheet becomes parameters

There are 18 user parameters, `leg0_coxa` … `leg5_tibia`, in degrees (`unit: "deg"`), in the parameter group `Pose`. Each holds the default pose rounded to 0.01°, as the sheet does, and the checked placements use the same rounded values. Each is the `position.rz` of its joint.

- **Other poses** are a parameter edit in the GUI, or a script of `set_parameter` steps replayed with `run pose.json --open spooder.mitcad --save …`. The help shows `--set` only on the import commands, not on `run`, so the build has no `--set`.
- **Only the default pose is checked**, as now. Joint limits are not modelled (non-goal).

### The tibia STLs become faceted solids

Each tibia STL is imported as a mesh body, then `mesh_convert` with `"mode": "faceted"` makes one solid of planar faces. The tolerance starts at 0.01 mm and the angle at 0.5°, the application's defaults, tuned in the spike if the meshes need more. FreeCAD sewed at 0.05 mm, so 0.05 is the upper limit before this is surfaced. The conversion itself fails if the solid's volume drifts from the mesh's. `check.py` then checks that each converted body is the only `solid` of its source component, and that the mesh body is hidden.

### Checks: expectations where they fit, a stdlib wrapper for the rest

| Check | Where it runs |
|---|---|
| The script replays: every feature `ok`, the expected body count | `run` (exit 1 on a failed expectation) and `timeline` in `run --json` |
| Every source is one `solid` (a mount part its solids), with positive volume, and valid where MitCad reports validity | `check.py` on `info --json` bodies |
| Aecert STEP parts in their files' coordinates: bounding box within 0.15 mm of the STL's on every face | `check.py`. It reads the STL's bounding box itself, from a small binary-STL reader using `struct`, and the body's from `info --json`. |
| Tree: each occurrence's `world` against `geometry.py`, origin and unit axes within 10⁻⁶ mm | `check.py` on `info --json`'s occurrences, using `geometry.py` directly |
| Interference over bounding-box-overlapping pairs, with expected overlaps against `EXPECTED_OVERLAPS` and the same-joint rule | `check.py`. It takes candidate pairs from the placed bounding boxes of `info --json`'s instances, and asks MitCad's `interference` query for their volumes. |
| Finish: each printed body's material (PETG Black or PETG Orange) and each servo's appearance | `check.py` on the bodies' `material` and `appearance` (from `info --properties --json`, or the `bodies` query; the spike picks) |
| Home view isometric, whole robot in frame | `check.py` reads the view from the design. The render to `preview.png` is the visual check. |

- **`check.py`** is a uv script with no third-party dependencies (Python 3.12, pinned inline and locked as the other scripts are). It holds the logic, and `test_check.py` feeds it recorded JSON: a misplaced occurrence, an unexpected overlap, an expected overlap over its bound, a part with two solids, a missing material. Each check is shown failing on bad input without MitCad.
- **How `check.py` gets the interference answer.** The `run` report carries no query answers, so the wrapper has to ask:
  - **Planned:** the headless MCP server, `mitcad cli mcp --workspace build/spooder-assembly --read-only`, over stdio, sending `model_query` with `interference` and explicit `bodies`.
  - **Fallback**, if that channel proves unworkable in the spike: generated `query` expectations. One expectation per candidate pair asserts that the pair is absent with `none`, and a separate count of expected pairs is checked. Expected overlaps' bounds then move to a second pass that measures each expected pair alone.
  - **Last resort:** booleans on per-part STEP exports, as `tools/assembly-page/solve.py` already computes them with build123d.

  The spike decides between these.
- **Budget.** About 175 placements give about 15 000 pairs in all. Only pairs whose bounding boxes overlap are candidates, as in the FreeCAD build (`pairs_tested`, whose count was not recorded for this design). Asking per candidate pair (or per small batch) keeps each query under its 1 000-pair warning. The whole build should stay within about 10 minutes. The spike measures the candidate count and the time.

### Black and orange PETG

- **The script defines two appearances and two materials:**
  - `petg_black`: based on `filament_black`;
  - `petg_orange`: based on `filament_orange`, with the base colour set to the robot's orange;
  - materials `PETG Black` and `PETG Orange`: density 1.27 g/cm³ (solid PETG, as the FreeCAD cards had), the matching appearance, and `filament: {"filament_type": "PETG"}`.
- **`finish.py`** keeps the per-part table: the same accent parts as today, keyed `black` and `orange`. It holds the materials' ids, names, density and sRGB colours, and the servo's colour (0.08, 0.08, 0.09) as an appearance without a material. MitCad then gives the servos no mass, which is right: their mass is not the PETG's.
- **The robot's orange** is the one `electronics-mount-v2` fixes for both changes: the Blackfyre accent `#e2551d` (sRGB 0.886, 0.333, 0.114). `finish.py` holds it with that source.
- **Mount parts** take their colours from `layout.json`: the part's own solid takes `colour`, and each run of `solids` following solids takes the `colour` of its `inlays` entry, entry by entry in list order. Each is mapped black → PETG Black and orange → PETG Orange. Any other colour fails the build, so a renamed colour cannot silently fall back to a default.
- **Alternative: appearances only, without materials.** Rejected: the spec keeps the material and its density, as the FreeCAD cards did. MitCad's Physical Properties then give an upper-bound mass for the printed parts, with no infill.

### The electronics mount: v2's outputs, not v1

The assembly reads the mount through the outputs `electronics-mount-v2` publishes, as its design defines them ("Coordinate frame: the frame top's" and "`layout.json` schema"):
- `hardware/spooder-electronics-mount/step/<part>.step`: each distinct part once, in the frame top's coordinates, exported with its inlay bodies, so the file's solids are the part's own first, then each inlay entry's `solids` solids in list order;
- `hardware/spooder-electronics-mount/layout.json`, schema 1.

From each entry of `layout.json`'s `parts`, the generator uses these fields:
- `name`;
- `step`, relative to the mount's folder;
- `colour`, for the part's own solid;
- `inlays`, each `{"body", "colour", "solids"}`: `solids` is how many solids the entry exported as (the cover's inlay group is many disconnected solids), and the entries' solids follow the part's own in the STEP file in list order; The assembly colours by the body names the STEP file keeps, not by position: the part's solid by the part's name, each inlay solid by its entry's `body`; `solids` is the cross-check that each entry's named solids are all there.
- `placements`: 3 × 4 row-major matrices, the identity first (the exported copy), then each further copy.

The generator does not use `print`, `held`, `terminals` or `routes`, which are for the assembly guide.

- **One schema.** This change does not define a schema of its own. The generator refuses a `schema` other than 1, a missing field, and a colour other than `black` or `orange`, naming the part and the field. `check.py` fails a mount part whose imported solid count is not 1 + the sum of its `inlays` entries' `solids`, so a STEP file exported without its inlays, or with a different split, fails rather than coming in miscoloured. A missing or non-positive `solids` is refused like any missing field.
- Frame Top sits at the identity in the robot's Body, so each exported mount part is placed at the identity in `Electronics Mount`, and each further copy at its placement.
- **Alternative: insert the mount's built design** (`insert_component` of `mount.mitcad`, linked or copied). Rejected:
  - it brings the mount's reference component (held parts, zones, terminals), which would have to be hidden and excluded from every check;
  - a link to a design in a sibling build folder is not followed outside a project;
  - it couples the assembly to the mount's internal structure rather than its published outputs.
- **v1 is not ported.** v1's copies come from `layout.py`, which v2 removes. Freezing them into a JSON file once, so that the port could land before v2, would be work thrown away when v2 lands. The robot is being rebuilt for v2. The FreeCAD assembly with the v1 mount stays recoverable at `v1.0.0` (`spooder.FCStd` is built from that tag with the FreeCAD then current).

### MitCad pin, shared with the mount

`tools/mitcad.sh` is the one way to get MitCad. Its contract is the one `electronics-mount-v2` specifies:
- the release URL;
- the SHA-256 above;
- `build/tools/` as the cache;
- `MITCAD` to point at an existing copy, checksum-checked;
- `mitcad cli --version` must print `mitcad-cli 0.77.0`.

`electronics-mount-v2` adds the script, and this change reuses it. This change adds one mode: `--locate` finds a checksum-matching copy (from `MITCAD` or the cache) without downloading, and exits non-zero with the reason otherwise. The reference parts' import check needs it to report `SKIPPED` rather than fetch.

### The reference parts' import check moves from FreeCAD to MitCad

The FreeCAD import check existed because FreeCAD was those STEP files' consumer. After the port, MitCad is, so the check follows the consumer:
- `freecad_import.py` is removed;
- `import_check.py`'s FreeCAD half becomes a MitCad half: `mitcad cli import <file.step> --json` per file, from `tools/mitcad.sh --locate`.

The MitCad half checks:
- one body;
- `kind` `solid`;
- volume within 0.1 % of the built part's;
- validity, where MitCad reports it;
- MitCad's version in each result line.

It reports `SKIPPED` with the reason when MitCad is absent or not the pin. The solidcraft half is unchanged. `test_build.py`'s FreeCAD cases become MitCad cases on recorded JSON.
- **Alternative: drop the FreeCAD check without replacement.** Rejected: it would leave solidcraft as the only consumer check, and solidcraft is not the tool that consumes the files.
- **Not in this change:** porting the reference parts' build123d models to MitCad (Open Questions).

### Build flow and commands

`mise run cad-assembly` (dir `hardware/spooder-assembly`) runs `build.py --test`, then `build.py`. `build.py`:
1. resolves MitCad through `tools/mitcad.sh` (fetching it if needed) and checks the version;
2. checks that `spooder.json` is fresh;
3. runs `mitcad cli run spooder.json --save build/spooder-assembly/spooder.mitcad --json` from the repository root;
4. runs `check.py`;
5. renders `--view Home` to `build/spooder-assembly/preview.png`;
6. moves the design to `hardware/spooder-assembly/spooder.mitcad`, only when every check passed (not with `--check`).

The build no longer needs build123d (`layout.json` is plain JSON), so `build.py.lock` goes and `build.py` becomes a dependency-free uv script.

## Risks / Trade-offs

- **[Command reference read from binary strings]** Some fields may be misread, and the reference is not a published contract. → Task 1 runs a spike that exercises every command and query the generator and wrapper use, on 0.77.0, before the generator is written. The pin keeps the vocabulary fixed.
- **[Joints do not reproduce the tree, or will not follow parameters]** → The spike checks one leg's chain against `leg_world` to 10⁻⁶ mm at the default pose and at a changed pose. If it fails, the fallback (fixed transforms, no live pose) is surfaced to the user, because it changes a requirement.
- **[Interference is slow or unreachable from the wrapper]** → Candidate pairs come from bounding boxes, and the transport has two fallbacks (above). The spike measures time.
- **[Weaker validity check]** MitCad's reports give `kind` and volume but no B-rep validity flag that was found, whereas FreeCAD gave `isValid()`. → The checks use validity wherever MitCad exposes it (the spike looks). Otherwise, closedness rests on `kind: solid` with matching volume, and the README states the gap.
- **[Faceted tibia]** Planar faces approximate the STLs' curves exactly as the mesh does, so this is not worse than FreeCAD's sewn mesh. Faceted solids are larger and slower in booleans. → Only three source parts, each placed six times, are faceted.
- **[Mount schema drift]** A later mount change could rename a field or drop the inlays from the STEP files. → The generator refuses an unknown `schema` and names any missing field. The solid-count check catches missing inlays.
- **[Young release]** 0.77.0 was published on 2026-11-29. The project prefers releases at least seven days old, unless the update is a security fix. → The pin commit lands no earlier than 2026-12-06 unless the user waives the wait. The checksum is verified against GitHub's published digest.
- **[Generated file churn]** `spooder.json` changes whenever a constant does, and may be a few hundred kilobytes. → Deterministic formatting keeps diffs to the changed numbers. The file is reviewed like `docs/assembly/index.html`, which is also generated and committed.

## Migration Plan

1. Implement on a delivery branch:
   - the spike;
   - the pin (or reuse `electronics-mount-v2`'s `tools/mitcad.sh`);
   - the generator;
   - the legs and frame;
   - the checks;
   - the colours;
   - the reference parts' import check.

   None of these needs the v2 mount, so their work can start while `electronics-mount-v2` is in progress. Until that change lands, a spike or a test may use any matching `layout.json` written by hand in `build/`.
2. After `electronics-mount-v2` has landed, add the mount group from its committed `step/` and `layout.json`, and put `cad-assembly` back in `mise.toml`, now building in MitCad, with its gate entry in `CLAUDE.md`.
3. Remove FreeCAD: `assembly.py`, the cards, `freecad_import.py`, the `.gitignore` line and the docs.
4. Merge after `electronics-mount-v2`. That change does not edit the FreeCAD assembly's sources. It retires only the FreeCAD `cad-assembly` task and gate entry, because `build.py` imports the `layout.py` it removes. So from its merge until this one, the repository has no assembly build. The robot's black and orange and the v2 mount's place in the assembly are this change's (group 5). No FreeCAD work is done only to be discarded.
5. **Rollback:** revert the merge. The FreeCAD assembly comes back with its sources, and the v1 mount assembly stays reachable at `v1.0.0`.

## Open Questions

- **Porting the parametric reference parts to MitCad.** The user did not name them. They stay build123d models that export STEP, which the assembly imports, so nothing here depends on the answer.
- **A whole-robot STEP for other tools.** MitCad can export the design as a STEP assembly (`mitcad cli export spooder.mitcad spooder.step`). Writing one is a small addition to the build if someone without MitCad needs the assembly. It is not planned.
- **Waiving the seven-day wait** for the 0.77.0 pin, if the work starts before 2026-12-06.

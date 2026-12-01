## Context

See proposal.md for the motivation. The current state that shapes the approach:

- **v1** (`add-electronics-mount`, merged, not archived, released as `v1.0.0`) lives in `hardware/spooder-electronics-mount/`.
  - It is a part set of a generator (`build.py`), a model and helpers (`model.py`), a layout (`layout.py`), measurements (`measurements.py`), about thirty checks (`checks.py`), an export, previews and their tests.
  - It holds a T-Display on a portal holder over an LM2596, the SZBK07, the XT60 in a cradle and the fuse.
  - Its cover is a 130 × 124 × 45.6 mm faceted shell with yellow inlays and four yellow slide-on bumpers.
  - Its open hardware tasks (1.1 measurements, 7.2 test prints, 7.3 fit check) are still open.
- **Paths elsewhere** that name `hardware/spooder-electronics-mount/`:
  - `mise.toml` (`cad`, `cad-preview`);
  - `hardware/spooder-assembly/build.py` (imports `layout.py`) and `finish.py`;
  - `tools/assembly-page/extract.py` and `wiring.mjs`;
  - `REVIEW.md`, `CLAUDE.md`, `docs/wiring.md`, `docs/bom.md`, `docs/development.md` and the hardware-check and printed-parts skills.
- **The CAD tool:** the user has moved parametric CAD from build123d to MitCad (0.77.0, AppImage, scriptable through `mitcad-cli`). v1 was built in build123d.
- **The colour scheme:** `hardware/spooder-assembly/finish.py` maps the legs' accent parts (Servo Mount, Femur and Tibia Supports, the feet, the Hubcap) and the mount's non-black parts to `PETG-Red`. The assembly guide tints them (`--sp-red-*` in `page.css`, "in red" in `content.mjs`).
- **The keep-clear region:** r ≤ 78.8 mm above the frame top, plus the tabs. It bounds the cover's footprint, and with it the room for a 47 mm deep switch, a 92.44 × 61 mm bridge board and the servo converter (60 × 54 × 28 mm nominal). The largest octagon whose corners stay within r ≤ 78.8 is about 145 mm across its flats; v1's cover is 130 × 124 mm.
- **Brief items with no reference file at the time of the brief:**
  - the XT60E-M's flange 27.10 × 12.10 mm, its screw holes 20.50 mm apart, contact pitch 7.20 mm, overall 16.70 mm, solder tails 5.00 mm (datasheet of the XT60E1-M);
  - the KCD4's 30 × 22 mm snap-in body, with clips gripping about 1 mm and 47 mm behind the panel;
  - the WAGO 221-420's outline (not on the reseller's page; since supplied by the user as WAGO's STEP model in `hardware/wago-221-420/`, see "Before apply").
- **The bridge board** is the Waveshare ESP32-S3-Touch-LCD-3.5 (replacing the 2.8). Its dimension drawing (`ESP32-S3-Touch-LCD-3.5.pdf` in Waveshare's 2D/3D zip, which also holds a STEP model) gives:
  - the cover glass 92.44 × 61 mm with R6 corners, 1.10 mm thick, and 11.50 mm overall from the glass to the back;
  - the active area 73.44 × 48.96 mm (±0.15), centred on the glass (9.50 mm from each long side, 6.02 mm from each short side);
  - four M2 holes on a 72.00 × 48.50 mm rectangle, centred on the glass (10.22 mm and 6.25 mm in from its edges);
  - seen from the back, the PWR, RESET and BOOT buttons on one long edge, 11.00 mm from the nearer hole and then 8.50 mm apart, actuated from the edge;
  - the TF slot at the same edge's other end, the USB-C port on a short edge, and the 2×16 female 2.54 mm header (J8) along the opposite long edge. Its connections are named by signal only (5 V (VBUS), GPIO17 TX, GPIO18 RX, GND): the pinout image and the Rev 2.0 schematic number the pins differently.

  Waveshare's own drawing is a reference, not a measurement; task 2.3 confirms it on the board. The header takes Dupont male jumpers that stand straight out behind the board, so the space behind it sets the lid's height (task 2.6).

## Goals / Non-Goals

**Goals:**
- A layout that a footprint study shows can fit before any detailing is done.
- Every style element from the inspiration translated into a rule that the existing printability checks can enforce.
- One mount in the repository, with v1 recoverable from git.

**Non-Goals:**
- Choosing the divider's values. They come from `telemetry-v5`; its input is decided (J6's A2, GPIO28, pin 8, with GND on pin 16), and the mount holds and routes it there.
- Redrawing Aecert's printed parts. Only their accent colour changes in the assembly.
- Touch-specific features. Touch is optional for the bridge, and the bezel only keeps the active area uncovered.

## Decisions

### v2 replaces v1 in place

The v2 mount is built in `hardware/spooder-electronics-mount/`, replacing v1's layout and generated files, rather than in a new folder beside it.

- **History is kept anyway.** v1 is tagged `v1.0.0`, and its print, STEP and image files are committed there, so `git checkout v1.0.0 -- hardware/spooder-electronics-mount` recovers it whole.
- **One robot, one mount.** The capability describes the mount that is fitted. Two folders would need either a spec covering two mounts or a frozen v1 that no gate builds.
  - A frozen v1 rots: its lock files, the build123d pin and its tests would stay in the gates while describing hardware the documents no longer show.
- **Every consumer keeps its path:**
  - the mise tasks;
  - the assembly's mount path (in `mitcad-assembly`'s generator once it lands);
  - the assembly page's extractor;
  - the review rules and the docs.

  A side-by-side folder would make each of them choose a mount, or grow a selector, for no lasting gain.
- **The tool changes too.** v2 is built in MitCad, not build123d (next decision). v1's Python (`build.py`, `model.py`, `layout.py`, `checks.py`, `export.py`, `preview.py`, `reference_check.py`, `measurements.py`, their tests and lock files) is removed from the folder. What carries over is the check catalogue, the rules and the mesh-based check code (the ray casts, triangle sampling and overhang rule), ported into the wrapper that reads MitCad's exports. v1 stays whole at `v1.0.0`.
- **Alternative:** `hardware/spooder-electronics-mount-v2/` beside v1. It was rejected for the reasons above. Its only advantage, that both stay printable from `main`, is met by the tag.

### Built in MitCad

The user has decided that parametric CAD is now done in MitCad (`mitcad-cli` 0.77.0, an AppImage). The v2 mount is built with it. The evidence is the CLI's help and MitCad's command reference (`core/model-api/src/commands.md`), whose text is embedded in the `mitcad-cli` binary. It was read here from the binary's strings (a few symbols are lost there), so the details below are to be confirmed. Task 1.0 is a spike that reads the reference locally from the binary, cross-checks the symbols against the v0.77.0 tag upstream, and proves the chain end to end before any part is modelled.

What the reference establishes for the checks:
- **Expectations** (`{"expect": …}` in a script): body counts; a body's volume, area, face and edge counts, named faces present or absent, bounding box, centre and smallest face area; an occurrence's placed body; a feature's status; a parameter's value; and `query` with `result` (contains, numbers within a relative tolerance), `none` or `some`. They are equalities and containments: there is no inequality, so a minimum or maximum cannot be an expectation and goes to the wrapper.
- **Parameters:** `add_parameter` (value or expression, unit, group) and `set_parameter`; the `parameter` expectation checks a value.
- **Queries** the checks use: `measure` (one or two selections; with two, `between`, including the closest distance), `interference` (pairs and their overlap volumes, each body where an occurrence places it), `section` (a plane through bodies: areas and lengths), `print_overhangs` (triangles whose outward normal is within 45° of the print direction, from a `down` vector or a `bed_face`), `print_thickness` (the thinnest wall and the thin triangles under a minimum, 0.8 mm by default) and `build_volume` (bodies outside the printer's bed).
- **Plates:** `place_on_plate` puts bodies on named print plates with a `bed_face` per piece; the 3MF export then prints each piece on that face.
- **Design checks** (a lint) include `overhang`, `thin-wall`, `outside-build-volume` and `min-gap`, built on the same queries.
- **Booleans** were not found in the strings by name; overlaps do not need them, because the `interference` query measures them.

**Source of truth: committed scripts, not a committed design file.**
- `mount.json` is the model: a JSON command script that `mitcad cli run mount.json --save build/spooder-electronics-mount/mount.mitcad` replays on an empty document. It holds the parameters (the named measurements), the features, the components and the named views. It is reviewable and diffable in git, and replays the same design on every machine with the pinned MitCad.
- Interactive work (the GUI, or the user's MitCad MCP server through `mitcad cli mcp --connect` with the app running) edits a working copy built from it, `build/spooder-electronics-mount/mount.mitcad`. The gate never writes that file: it builds into `build/spooder-electronics-mount/gate/mount.mitcad`, which interactive work never opens, so running `mise run cad` before exporting cannot overwrite an unexported edit. `mitcad cli export-script <design> mount.json` writes the script back, and `export-script --check` replays it on a new document and compares features, parameters, bodies, volumes and face names. The gate fails when it exits non-zero, or when the export lists anything as "Omitted" (a replay that would not rebuild the design by itself).
- `checks.json` is a second, hand-written script of expectations, run on the built design with `run checks.json --open build/.../mount.mitcad`. It is kept apart from `mount.json` because `export-script` rewrites the model script, ending it with its own expectations of each body's volume and face count; hand-written checks in the same file would be lost at the next export. The exported volume and face-count expectations stay in `mount.json` as the regression baseline.
- The built `.mitcad` is not committed. A committed design beside its script would be a second source that can drift, and `diff` of two `.mitcad` files is possible but not needed when the script is the history. Alternative considered: committing the `.mitcad` and checking it against the script with `export-script --check`. Rejected because it doubles every edit for no information the script lacks.
- No MitCad project (`mitcad cli project init`) is made in the repository. Its version history is a second git workflow; the repository's own git is the history.

**Named measurements.** `measurements.json` replaces `measurements.py`: each named value with its value, unit, source and measured status (value and source as before, so the README's "Measure before printing" table can be checked against it). The wrapper requires every measurement to equal the parameter of the same name in `mount.json`, and every parameter that sizes a bought part to have an entry. A measurement is changed by changing the parameter in MitCad (GUI, MCP or a `set_parameter`-style command, name confirmed in task 1.0), re-exporting the script and updating the entry; the gate catches a mismatch.

**Held parts, zones and terminals in the design.** The boards, converters, connectors, wires' routes, the air channel, the switch's clear space, the access envelopes and the keep-clear region are bodies in a `reference` component of the design, named by a convention (`held/…`, `zone/…`, `terminal/…`). They are hidden in renders and left out of the print exports. The checks find them by name.

**How the checks map onto MitCad.** The spec's "Generated and checked parts" and the printed-parts skill's catalogue split three ways:

| Check | Where it runs |
|---|---|
| The design rebuilds; every feature computes (no failed or suppressed feature) | `run` (exit status 1 on a failed expectation) and `info --json` (each feature's status) |
| The script replays to the same design | `export-script --check` |
| Regression of every body's volume and face count | the expectations `export-script` writes at the end of `mount.json` |
| One solid per part; distinct names; body count | `bodies` and per-body `faces` expectations in `checks.json`; `info --json` read by the wrapper for distinct names |
| Bed size and print orientation | each part on a plate (`place_on_plate`) with its `bed_face`; a P1P profile (256 mm bed) for the `build_volume` query, asserted with a `query` expectation that `outside` lists nothing |
| Named distances: the panel's 1.0 mm wall at the clip edges, the screen's depth below the lid (`BEZEL_DEPTH`), the lid's gap over the glass, insert-hole diameters, the M2 pilots, plug travel | a designed exact value: a `query` expectation on `measure` (`between.distance`, `circle.radius`) within a tolerance; a minimum or maximum: the wrapper on `measure --json` |
| Overlaps between printed parts and held parts; zones kept clear (routes, air channel, switch depth, access envelopes, keep-clear region) | the `interference` query over the declared pairs, asserted with `query` expectations that its `pairs` contain `none` of them (zero overlap); declared allowed overlaps (an inline part in its own route) read and bounded by the wrapper, since an overlap's volume cannot be bounded by an expectation |
| Overhangs and the bridge rule; teardrops; nothing raised on bed faces | `print_overhangs` per part with its `bed_face` returns the overhanging triangles at 45°; MitCad has no bridge rule, so the wrapper drops the triangles in planar regions at most 3 mm wide that hang from material within 3 mm (v1's rule) and fails on any left. A curved downward face is never a bridge, so horizontal holes must be teardrops |
| Ray checks: enclosure, screwdriver paths, guard rays, bezel visibility, bumpers' reach, captive parts, the BOOT plunger's travel, the cover lifting off | the wrapper, on the exported meshes (v1's `ray_hits` and sampling, ported) |
| Markings' stroke widths; the panel's walls | `print_thickness` with `minimum` 0.8 on the inlay bodies and the panel (the wrapper reads `thinnest`); engravings at most 3 mm wide on bed faces from `section` across them, in the wrapper |
| Splitter polarity; routes ending at the right terminal | the wrapper, from the named `terminal/…` bodies and the declared polarity of each splitter block |
| Air channel cross-section | the wrapper, from `section` queries across the `zone/air…` bodies |
| Export round trip | `compare-step` of each written STEP file against the design's body (volume, deviation, bounding box), and a re-read of each STL and 3MF |
| Measurements agree with parameters; the README's tables | the wrapper |

The wrapper is `check.py`, a uv script with numpy and trimesh pinned inline and locked (`check.py.lock`), as v1's scripts were. It reads `info --json`, `measure --json`, the query answers (from `run --json`'s report where it carries them, else the headless MCP server `mitcad cli mcp --workspace … --read-only`, as `mitcad-assembly` plans; the spike picks) and the meshes exported to a staging folder, and prints every failure. The ray checks (enclosure, screwdriver paths, guard rays, bezel visibility, bumpers' reach, captive parts, the plunger's travel, lift-off) have no MitCad query and stay in the wrapper on the meshes. Each check is first shown failing on a deliberately bad design: a small script in `test/` that `run` builds (a wall 0.6 mm thick, a 50° overhang, a body in a route), as v1's tests did on bad shapes.

Mesh checks are approximate where v1's were exact on B-rep faces: a curved face is its triangles. The export's triangulation is set with `--deviation` and `--angle` for the check meshes (0.01 mm and 5°, to be tuned in task 1.0), finer than the print exports need.

**Exports.**
- Print files: `mitcad cli export build/.../mount.mitcad print/<part>.stl --bodies <part>` per single-colour part. The cover and the power panel each go to a 3MF with their body and inlay bodies (`--bodies cover,cover-inlays`): MitCad's 3MF holds the listed bodies as parts of one object, with names and colours, which is what v1 built by hand for the AMS.
- CAD files: `export … step/<part>.step --bodies <part>[,<inlay bodies>] --schema ap242`, body names kept: a part with inlays (the cover, the power panel) is exported with its inlay bodies after its own. The STEP file holds the part's own solid first, then each inlay entry's solids, in the order of `layout.json`'s `inlays` list. One inlay entry usually exports as many disconnected solids (letters, the bezel line, the stripes), so each entry records how many (`solids`), and the file holds 1 + the sum of the entries' `solids`. `mitcad-assembly` colours each run of solids from its entry. `check.py` re-reads each STEP file and fails, naming the part, when its solid count differs from that sum. `compare-step` checks every body of the file, in the frame top's coordinates (below). Every exported solid carries its body's name (the part's, or its inlay entry's `body`); `check.py` re-reads each STEP file and fails, naming the part, if a solid's name is neither, if an entry's named solids number other than its `solids`, or if the solids are not in that order (the part's own first, then each entry's run in list order). The producer guarantees both the order, which `mitcad-assembly`'s spec ("Source parts as valid solids in their own coordinates") reads, and the names, by which its generator also accepts another order; neither is optional on this side.
- The build writes into a staging folder, re-reads and compares (`compare-step`, mesh re-read, one file per distinct part) and only then replaces `print/` and `step/`, as v1 did. Byte-for-byte repeatability is checked in task 1.0; if MitCad's exports carry timestamps or vary, the gate compares geometry instead of bytes.
- `layout.json`: the wrapper also writes the mount's published description, the interface its consumers read instead of a Python layout (schema below).

**Coordinate frame: the frame top's.** Every exported part, and every coordinate in `layout.json`, is in the coordinates of Frame Top's own files: `hardware/aecert-hexapod-v1/stl/Frame Top.stl` and its parametric STEP, which agree within 0.20 mm. That is millimetres, +y forward, +z up, the ring's top at z 25.75, the floor at z 20 and the underside at z 16, as v1 and the printed-parts skill use. The assembly's `geometry.py` places Frame Top at the identity in the robot's Body (as `assembly.py` links it today, and as `mitcad-assembly` keeps it), so the assembly places each exported mount part at the identity in the same Body, and each further copy at its placement from `layout.json`. "Robot frame" in v1's README means this same frame; this change uses only "the frame top's coordinates" for it.

**`layout.json` schema.** One JSON object, deterministic (sorted keys, fixed number formatting), written by `check.py` from the built design after every check passes:

```json
{
  "schema": 1,
  "frame": "frame-top",
  "units": "mm",
  "parts": [
    {
      "name": "bumper",
      "step": "step/bumper.step",
      "print": "print/bumper.stl",
      "colour": "orange",
      "inlays": [],
      "placements": [
        [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]],
        [[0, -1, 0, 0], [1, 0, 0, 0], [0, 0, 1, 0]]
      ]
    },
    {
      "name": "cover",
      "step": "step/cover.step",
      "print": "print/cover.3mf",
      "colour": "black",
      "inlays": [{"body": "cover-inlays", "colour": "orange", "solids": 23}],
      "placements": [[[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]]
    }
  ],
  "held": [{"name": "servo2040", "box": [[-31, -21, 29], [31, 21, 41]]}],
  "terminals": [{"name": "s2040/ext", "at": [0, 0, 0], "wire_side": "+x", "polarity": null}],
  "routes": [{"name": "buck-out-to-j6", "boxes": [[[0, 0, 0], [1, 1, 1]]], "ends": ["buck/out+", "s2040/j6-5v"], "inline": ["schottky"]}]
}
```

(The numbers are illustrative.)
- **`parts`**: every printed part, each distinct part once. `name` is the body's name in the design and the file stem; `step` and `print` are paths relative to the mount's folder; `colour` is `black` or `orange` and nothing else; `inlays` lists each inlay entry (a body or body group in the design) with its colour and `solids`, the number of STEP solids that entry exports, counted by the build from the exported design; the STEP file holds the part's own solid first, then each entry's solids in list order, so it holds 1 + the sum of `solids` (1 for a part without inlays); `placements` are 3 × 4 row-major matrices (rotation and translation, mm) applied to the exported part's geometry, the identity first (the exported copy), then each further copy.
- **`held`**: each held part's box (min and max corners) by name, for the assembly page's wiring figure and extractor.
- **`terminals`**: each terminal's point, the side its wires enter from, and the splitter block's polarity (`"+"`, `"−"`) where it is a splitter clamp.
- **`routes`**: each reserved route's boxes, the terminals it ends at and the inline parts it carries.
- A consumer must refuse a `schema` it does not know and a colour other than `black` or `orange`. A test in `check.py --test` writes the file for a small design and checks it against this schema.

**Renders replace `cad-preview`.** `mise run cad-preview` runs `mitcad cli render` on the built design for named views kept in `mount.json` (open from above, closed iso, the power panel, the underside), at a fixed `--size` and `--samples`. Per-part print-orientation images use MitCad's plates (`place_on_plate`, which `run` reports) or one render per part with the others hidden; task 1.0 picks whichever the command vocabulary supports. Path-traced renders are not byte-repeatable, so the images are regenerated on demand and not gated.

**Pinning.**
- MitCad has no mise plugin. `tools/mitcad.sh` fetches the AppImage from `https://github.com/mitcad/Mitcad/releases/download/v0.77.0/Mitcad-0.77.0-x86_64.AppImage` into `build/tools/` (git-ignored), checks its SHA-256 (`086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5`, of the copy at `/home/meki/appimages/mitcad/mitcad`), marks it executable and prints its path. `MITCAD=/path/to/AppImage` may point at an existing copy; it is checksum-checked the same way.
- Every mise task that runs MitCad first runs `tools/mitcad.sh` and checks that `mitcad cli --version` prints `mitcad-cli 0.77.0`, as `tools/lint.sh` checks the clang tools' versions, and fails otherwise. A newer MitCad is a reviewed pin change (version and checksum together, after reading its changelog), like every other dependency.
- The SHA-256 is the one `mitcad-assembly` uses, and equals the digest GitHub publishes for the release asset. 0.77.0 was published on 2026-11-29; the project's rule prefers releases at least seven days old, and the user waived the wait for this pin on 2026-11-30. `tools/mitcad.sh` is shared: whichever change lands first adds it, and the other reuses it (`mitcad-assembly` adds a `--locate` mode).

**CI:** none. `mise run cad` is already outside CI, and an AppImage with a render worker is not worth running on the runner.

**Consumers of the mount's outputs.**
- **The assembly.** One order is agreed: this change lands first, then `mitcad-assembly`, whose tasks group 5 adds the v2 mount from `step/` and `layout.json` as defined above. This change does not edit the FreeCAD assembly (`hardware/spooder-assembly/`); its colours and the v2 mount's place in it belong to `mitcad-assembly`. The FreeCAD `build.py` imports the mount's `layout.py`, which this change removes, so this change retires the FreeCAD assembly build:
  - the `cad-assembly` task leaves `mise.toml` and its gate entry leaves `CLAUDE.md`;
  - the FreeCAD assembly stays recoverable from `v1.0.0`;
  - `mitcad-assembly` reintroduces the assembly build in MitCad;
  - the parametric reference parts' FreeCAD import check is untouched.

  The retirement stays conditional (task 9.1): should `mitcad-assembly` have landed first against the agreed order, there is nothing to retire. `build.py` is not ported to `layout.json`.
- **The assembly page's extractor** (`tools/assembly-page/extract.py`) imports `layout.py` and the mount's STEP files. It switches to `layout.json` and `step/` here, and stays on build123d for reading STEP: build123d remains a dependency of the assembly page and the reference parts, just not of the mount.

**The printed-parts skill.** `spooder-printed-parts` is written around build123d. This change rewrites it for MitCad: the toolchain (the AppImage, `tools/mitcad.sh`, the scripts, the MCP server for interactive work), the loop (edit, export-script, `--check`, run the checks, render, review), the source-of-truth rule, the naming convention for held parts and zones, the check catalogue with where each check runs (the table above), and MitCad's pitfalls in place of build123d's, collected during the work (the "Omitted" list, export triangulation, script expectations lost on re-export). The printing, fit and wiring rules are tool-independent and stay. The build123d section moves to the reference parts' README, which still uses it.

**Retiring build123d for the mount.** build123d and the mount's build Python go with their lock files; only the check wrapper stays in Python (uv, numpy, trimesh, no CAD kernel). v1 is recoverable from `v1.0.0`. build123d stays for `hardware/parametric-reference-parts/` and `tools/assembly-page/`. Porting the reference parts is not in this change (Open Questions).

#### What the spike found (task 1.0)

Run on 2026-11-30 with the pinned AppImage, unattended. The command reference was read from MitCad's own MCP server (`model_reference`, which serves 0.77.0's whole reference, `commands.md` included), not from the binary's strings, so no symbols were lost and the v0.77.0 tag was not needed for a cross-check. A test design (a plate with a horizontal hole made a teardrop by a `combine` cut, a 45° chamfer and a flush inlay body) was built by `run --save`, replayed by `export-script --check` (exit 0, "Round trip: 9 features, 15 parameters, 2 bodies and 22 faces the same"), read by `info --json` and `measure --json`, exported as STL, as a 3MF of two bodies and as STEP AP242, compared by `compare-step` (largest deviation 1.9e-13 mm) and rendered.

What MitCad expresses directly, confirmed:
- `add_parameter` (value or expression, unit, `group`), `set_parameter`, and the `parameter` expectation; `query` expectations with `result`, `none` and `some`; a failed expectation exits 1.
- The queries `measure` (CLI and MCP; a face's `plane` with its outward normal, and with an `occurrence` where a component places the body several times), `interference` (pairs with `names`, `occurrence_names` and `volume`, over every placement), `section`, `print_overhangs` (`down` or `bed_face`; bodies by uid), `print_thickness` and `build_volume`.
- `place_on_plate`, `set_print_bed_face` (a body's bed face, read back by the `bodies` query), `set_body_visible`, `create_component` and `copy_occurrence` (copies as occurrences, read back by the `instances` query with their transforms), `add_named_view` and `render` of a named view.
- Booleans exist: `combine` (`join`, `cut`, `intersect`, `keep_tools`).

What falls to the wrapper (`check.py`), and the pitfalls that decide how the design is written:
- **Query answers** come from the headless MCP server (`mitcad cli mcp --workspace DIR --read-only`): `run --json` reports bodies and features, not queries. Queries take body uids (`F2.b0`), not names.
- **A failed feature does not fail `run`** (exit 0), and `export` writes the file anyway, naming the failure in its report. `check.py` fails on any failed or suppressed feature (`info --json`) and on any export report with an error.
- **`export-script` leaves out** appearances, bodies' appearances and visibility, and named views (listed as "Omitted"), and drops print bed faces without listing them (`--check` does not compare them). They go in a second hand-written script, `finish.json`, run on the design built from `mount.json`; `export-script --check` runs on the design before it, so the "nothing Omitted" gate holds. It also turns plain numbers into named model parameters (`d1 = 40 mm`), so `mount.json` is kept in the exported form.
- **Imported bodies** (Frame Top's STEP through `import_file`) are "Omitted" and make `--check` exit 5. The frame top's reference in `mount.json` is therefore its named measurements (the levels, the eight insert positions, the keep-clear region) and two construction planes in the `reference` component (`frame-ring-top`, `frame-floor`); a check that needs the frame's own mesh reads it from `hardware/aecert-hexapod-v1/` or the reference parts' STEP.
- **STEP names:** STEP keeps body names, but a body placed by a `move` feature is written as an assembly node carrying the name over a solid named `SOLID` (`COMPOUND` for several solids). Part and inlay bodies are therefore made in place (on construction planes), never moved; `check.py` fails a file holding such a solid, naming the part and the name. A body of several solids is several solids of its name (`compare-step` lists `cover-inlays`, `cover-inlays (2)`), which is how an inlay entry's `solids` is counted.
- **Placed copies:** a body in a component placed several times exports every placement unless `--occurrence` names one, and hidden bodies are exported unless `--bodies` lists the bodies: every export names both. `compare-step` compares in the bodies' component coordinates, so a placed part is compared through a second export in component coordinates, and its written file is read back by `import --json` and matched to the first copy's box and volume.
- **Body names are distinct by construction:** `rename_body` refuses a name another body has ("a body is already named …"), so `check.py` needs no duplicate check of its own beyond the printed parts'. **Solids are counted by MitCad, not from meshes:** two solids sharing only an edge share mesh vertices, and a sealed void is a second mesh shell, so `check.py` counts a part's solids as its STEP export's (`compare-step`'s `step_bodies`), as it does for inlay entries.
- **The keep-clear region is not convex** (the disc joined to the front and rear tabs), so `check.py` tests every mesh edge against it exactly (each edge's parameter intervals in the disc and in the tabs must cover it), not only the vertices: an edge between two vertices inside can leave it.
- **`print_thickness`** measures an inlay's depth as well as its strokes (a 0.6 mm deep inlay reports 0.6), so the markings check of task 4.4 reads strokes from `section` or inlays at least 0.8 mm deep. **`build_volume`** reports nothing outside without a print profile (`printer: null`); the P1P profile comes with the first part, and until then the bed check is the wrapper's.
- **Overhangs:** the wrapper computes the steep triangles itself from the check meshes and the part's bed face (one code path for the 45° rule and v1's bridge rule); `print_overhangs` agrees and stays available.

Numbers chosen: check meshes at `--deviation 0.01 --angle 5` (a Ø154 disc meshes in about 200 segments); print files at MitCad's default refinement. STL and 3MF exports are byte-repeatable; STEP files differ only in the timestamp of their `FILE_NAME` header, so the gate compares geometry, not bytes. 0.77.0 was published on 2026-11-29T11:37:43Z, and GitHub's digest of the asset equals the pinned SHA-256.

Conventions `check.py` reads (decided in task 1.2, recorded here):
- A body's role is its name: `held/...`, `zone/...`, `terminal/...` (and every body in the `reference` component must carry one), `<part>-inlays` or `<part>-inlays-<x>` (an inlay entry of `<part>`, entries in name order), and any other body a printed part. A part's colour is its appearance, `petg-black` or `petg-orange` (both made by `finish.json`); its print orientation is its print bed face; its copies are the occurrences of its component, the first one exported. The deck is the part named `deck`.
- The named measurements are the parameters of the group `measurements`.
- `mise run cad` runs `check.py --test`, then `check.py`, which runs each MitCad step itself (`run mount.json`, `export-script --check`, `run finish.json`, `run checks.json`, the checks, the staged export and its re-read) so that the write happens only after all of them. `mise run cad-preview` is `check.py --preview`.

**Decision (seven-day rule).** The user waived the wait on 2026-11-30 ("we're not waiting on bugfixes"): the pin is committed and merges to `main` with this change.

**Between task groups 1 and 9:** removing `layout.py` breaks `mise run cad-assembly` (the FreeCAD `build.py` imports it) and `mise run assembly-page` (`extract.py` imports it) on the delivery branch until tasks 9.1 and 9.2. The other documents that still describe v1's build (`REVIEW.md`, `CLAUDE.md`, the printed-parts skill, `docs/`) follow in task 10.3.

### Feasibility first: a footprint budget

Before any part is detailed (task group 3), a footprint study places the held parts' boxes, the switch's 47 mm clear space and the mated plug inside the keep-clear region. The parts are:
- the Servo 2040;
- the Waveshare 3.5" board;
- the servo converter;
- the buck;
- the two WAGO 221-420s, + and − (and two 221-413s if the layout uses them);
- the fuse;
- the switch and the inlet.

The study is run as a check of the new layout with nominal sizes and rendered for the user. It also fixes which wall carries the power panel:
- the mated XT60 plug needs about 20 mm outside the inlet's face, plus its lead's bend, so the panel must sit recessed from r = 78.8;
- the switch's 47 mm depth runs inward from the panel, across the deck.

The 3.5" board makes this harder than with the 2.8: its glass alone is 92.44 × 61 mm, over 70 % of v1's lid width (130 mm) and about half its depth, and its jumpers need depth behind it. The screen's window is an opening in the lid, so the board must not sit over the servo converter (whose heatsinks are live), which leaves it over the Servo 2040, the buck and the splitter. The board is screwed through its M2 holes to standoffs on a holder that bridges over the parts below it, stiff enough for touches on the screen.

If the parts do not fit under one lid, the study says so before the cover is drawn. The fallback order is:
1. grow the cover's plan towards the keep-clear limit (corners at r ≤ 78.8, about 145 mm across the flats), keeping the corner faces wide enough for the bumpers;
2. raise the cover, so that the board's holder clears the Servo 2040 (whose USB-C must still be reachable with the cover off) and the jumpers' bent wires;
3. turn the board so that its long axis runs along whichever axis leaves the servo converter uncovered;
4. turn the switch so that its depth runs along the longer axis;
5. stack the buck above the servo converter's input end.

#### The footprint study (task 3.1)

Run on 2026-11-30, unattended. The study is the first v2 `mount.json`: each held part and reserved space is a named box in the `reference` component at its nominal size, placed by the `layout` group of parameters, and `check.py` runs the fit (keep-clear region and frame floor), overlap and plug checks on it, plus a new cover-budget check: every held part inside the octagon the cover's walls leave (`INNER_X`, `INNER_DIAG`). The board and the converter split the plan between them (61 + 54 of its depth), so the converter goes across one wall and the board in front of it. A packing search over the other parts' boxes (both orientations, 2 mm steps, 1 mm gaps, the panel on a side wall or on the front wall opposite the converter, both rocker orientations, J8 on either long edge) then found no arrangement with the board raised and the inside grown to |x| + |y| ≤ 95.7, 99 or 100, and none at 101 with the buck on the deck; at 101 with the buck off the deck it found the arrangement below. So three fallbacks are taken, in the design's order (the review of the group then moved the panel's face 4.5 mm back for the wire's thickness in the plug's bend, started the switch's clear space at the panel's inner face, and raised the board 1.3 mm over the recess's roof; the arrangement still fits, with the switch's clear space 1.8 mm in front of the servo converter):

1. **The plan grows** (fallback 1) to an outer octagon 132 mm across its side faces (`COVER_X` 66) with |x| + |y| ≤ 104.82 at its corner faces (`COVER_DIAG`): corners at r 76.6, inside the keep-clear radius of 78.8 by 2.2 mm, corner faces 38.4 mm wide. Inside the walls a held part reaches |x|, |y| ≤ 63.3 and |x| + |y| ≤ 101.0. Assumption: the corner bumpers (task 8.1) fit on these corner faces within r 78.8 (the faces' middles are at 74.1); task 8.1's keep-clear check decides.
2. **The cover rises** (fallback 2): the board's glass top is at z 77.8 (`BOARD_TOP_Z`), so its back (z 66.3) clears the switch (top 61.2), the servo plugs (59.45) and, by `FIT`, the roof over the panel's recess: the recess's open space ends at z 63.6 and its roof is a wall thick (to 66.0), and the board overhangs the recess by 12.2 mm. J8's jumpers end at z 45.2. The lid's top is at 81.8 (`BEZEL_DEPTH` above the glass), 53.0 above the deck; v1's cover stood 45.6. A check fails any held part whose top comes within `FIT` of the lid's underside (`LID_UNDER_Z`, 79.4; the buck's top is at 77.55).
3. Fallbacks 3 and 4 (turning the board, turning the switch) were in the search and do not help: the board turned does not fit beside the converter, and the switch's 47 mm clear space runs from the recessed panel to near the body's centre whichever way its rocker turns.
4. **The buck is stacked** (fallback 5) on a shelf above the servo converter's input end (`BUCK_Z0`: one wall thick, `FIT` above the converter). Risk: the shelf covers 23 of the converter's 60 mm, over its heatsinks; the cooling checks (task 7.4) decide whether the air channel still serves it.

The layout, in the frame top's coordinates (+y forward):
- **Rear:** the servo converter across the rear wall (x −30…30, y −63.3…−9.3), input end +x, output end −x, with 10 mm reserved beyond each end's terminal (`zone/servo-converter-in-wires`, `-out-wires`) and the air above it up to the lid (`zone/servo-converter-air`), which keeps the board off it.
- **Board:** the Waveshare board glass up, long axis along x (x −47.2…45.2, y −8.3…52.7), its rear edge 1 mm in front of the converter, J8 along that rear edge (`zone/ws35-jumpers`) and the buttons on the front edge. Its sharp-cornered box fits the plan (|x| + |y| ≤ 99.9), so the glass's R6 corners are not modelled.
- **Under the board:** the Servo 2040 unturned on the left (x −55.4…6.6, y 3.6…45.6) on v1's 9 mm standoffs over the IMU, its servo plugs (`zone/servo-plugs`) along its front edge, its rear edge 1 mm clear of J8's jumpers.
- **Power panel on the front wall** inside the front tab: the inlet's mating face at y 40.5 (`PANEL_FACE_Y`), the inlet at x 13.7 with its housing upright, the mated plug and its first bend to the wire's outer side (20 + 13.5 + 4.5, `XT60_PLUG_LENGTH + WIRE_12AWG_BEND_R + WIRE_12AWG_OD`) ending at y 78.5, inside the tab (|x| ≤ 24, |y| ≤ 79); the switch beside it, rocker upright, its 47 mm clear space measured from the panel's inner face at the cut-out (the 1 mm clip wall, `KCD4_CLIP_GRIP`) and running back to y −7.5. The recess in the cover's front wall in front of the panel is reserved (`zone/power-panel-recess`).
  - Assumption: `PANEL_FACE_Y` is the panel's outer face as well as the inlet's mating face: the inlet is fitted from behind, its flange on the panel's inner face and its housing through the cut-out, its mating face flush with the outer face. That holds when the housing stands proud of the flange by the panel's thickness at the inlet (`XT60E_HOUSING_PROUD`, assumed `WALL`, measured in task 2.2; task 6.1 sets the panel's thickness there to it). If the housing stands prouder, or the flange has to sit on the outer face (the mating face then stands `XT60E_FLANGE_THICKNESS` + `XT60E_HOUSING_PROUD` proud), the panel moves back by the excess, so that the plug still ends inside the tab. The switch's clear space has 1.8 mm of slack to the servo converter's and the buck's front faces (both at y −9.3, overlapping the switch in x and z); an excess beyond that has to be found in the layout.
  - Assumption: the battery lead's first bend turns up or down, in the plane of the plug's axis and z, so its footprint across the plug stays the housing's width and only its reach along the axis (the bend's inner radius plus the wire's diameter) counts against the keep-clear region. A lead bent sideways would reach about 18 mm past the front tab's |x| ≤ 24 and leave the region.
  - The recess's opening reaches x 43.95, past the front face (|x| ≤ 38.82 on the cover's outline): it opens about 7.3 mm of the front-right corner face's 38.4 mm (its zone's outer corner lies at r 79.3, in the air outside the cover). Task 8.1 places that corner's bumper on the remaining 31 mm, or moves the panel left once the Servo 2040's place allows it.
- **Splitters and fuse:** the + splitter beside the converter's input end (x 42…60.3, y −40…−10.2), the fuse along y on the right beside the switch (x 46…60, y 0…35), and the − splitter in the rear-left corner (x −63…−44.7, y −38…−8.2).

Where the study departs from the decisions above, recorded for the tasks that detail it:
- **The splitters are apart, not side by side.** No place holds two 221-420 pockets with a wall between them near the inlet; the − block sits the converter's width from the + block, which keeps them apart more surely than a wall (task 4.3a's wall check then has nothing between adjacent pockets to measure; it is kept for the 221-413s if used). The − block's runs are long: the inlet's negative crosses the front of the converter to it, and it feeds the converter's input across the rear. "Short heavy runs" holds for the + side only (inlet, fuse, + splitter, switch, converter input on the right).
- **The gaps are 1 mm** (`HELD_GAP`) between held boxes. Holders, pocket walls, standoffs and the panel itself are not drawn yet (tasks 5.1, 5.2, 6.1), so the detailing may push parts apart; the plan has no slack at the Servo 2040's front-left corner on the corner face (|x| + |y| 101.000 against `INNER_DIAG` 101.002; 7.9 mm to the side wall in x) and none along the converter's front edge.
- **The switch's clear space is part of its held box** (`held/kcd4-switch`, the cut-out's outline by 47 mm plus the clip wall). The spec lets the switch's own wires' route enter that space, so task 5.3, which draws the routes, splits it into the switch's body and a `zone/` clear space that its route may enter.
- **Routes are not reserved yet** (task 5.3): the servo leads leave the Servo 2040's front edge at x −55…7 and must reach the legs past the panel's recess; the J6 wires leave its rear edge under J8's jumpers.

The renders sent with the study are `images/footprint-study-top.png` and `images/footprint-study-side.png` (held parts coloured; the converter's air, the recess and the terminal spaces hidden).

#### What task group 5 found: the study leaves no room for some routes

Recorded on 2026-11-30, unattended, before any of group 5 was modelled. The study packed the held boxes with 1 mm gaps and reserved no routes. Checking the routes that task 5.3 must draw against its boxes (`layout.json`'s `held`, and the Servo 2040's drawing in `hardware/pimoroni-servo2040/`) shows runs that cannot be drawn in this layout. Group 5 stopped for the user rather than redraw the layout unasked.

- **The servo converter's output to the EXT terminal.** EXT is on the Servo 2040's right edge, 3.90 mm in and 14.00 mm down from its front edge: at (2.7, 31.6) in the frame top's coordinates, its wires entering from +x (v1's `S2040_EXT_WIRE_SIDE`). The inlet's held box starts at x 7.65 over y 18.8 to 40.5 and z 31.0 to 58.1, so 1.05 mm of free space lies between the board's edge (x 6.6) and the inlet over the EXT's whole y span. A 12 AWG wire (`WIRE_12AWG_OD` 4.5) turning at `WIRE_12AWG_BEND_R` (13.5) needs about 18 mm beyond the board's edge, in x, in y or in z. Turning down, 10.6 mm lies between the EXT's height and the deck. Turning up, the inlet's box lies in the way. The output end of the converter is also on the far side (−x, at x −30), and the band in front of the converter is 12.9 mm deep.
- **The buck's pads.** The XL4005-M (54 mm long, along y) stands on its shelf from the rear wall's inside (y −63.3, `FIT` from the wall) to y −9.3. Its pads are at its two short ends, so one pair faces the wall across 0.3 mm. Its top is 1.85 mm below the lid's underside (77.55 against 79.4), so no wire leaves those pads upwards. Moving the buck forward puts it into the board (y ≥ −8.3 from z 66.3) and into J8's jumper space.
- **The buck's shelf.** The shelf spans the converter's input end. Its supports would stand in gaps of 1 to 2 mm: between the converter's input wire space (to x 40) and the + splitter (from x 42), and between the converter (to y −9.3) and the switch's clear space (from y −7.5).

A layout that carries the routes involves choices that this design does not settle. Some candidate moves, each with a cost:
- swap the servo converter's ends, so that its output faces the + splitter's side;
- seat the Servo 2040 lower and further back (on standoffs of about 3.5 mm, under J8's jumper space), with the IMU moved out from under it. That gives up v1's 9 mm standoffs over the IMU;
- turn the buck or move it, at a cost to the converter's air;
- take the converter's output as 14 AWG with a radius of its own (now held to the 12 AWG radius, "The new checks (task group 4)", Routes).

The task 3.1 study should be rerun with the routes reserved as boxes, together with the held parts: `check.py`'s route table, and each terminal's wire side (EXT and the sensor header +x, J6 −y, the buck's and the converter's terminals at both ends). Tasks 5.1 and 5.3 wait for that rerun, and task 5.2 waits for `waveshare-bridge` task 8.1.

### Layout follows the power flow

As in v1, parts sit by their connections, now along the new chain:

```mermaid
flowchart LR
    PACK["2S pack<br/>(bay)"] --> XT["XT60E-M inlet<br/>(power panel)"]
    XT --> FUSE["Inline fuse 15 A"]
    FUSE --> WAGO["WAGO 221-420<br/>+ splitter"]
    WAGO --> SW["KCD4 switch<br/>(power panel)"]
    SW --> BEC["Servo converter<br/>20 A, 6 V"]
    BEC --> EXT["Servo 2040<br/>EXT terminal"]
    WAGO --> BUCK
    BUCK["5 V buck<br/>XL4005-M"] --> D1["Schottky"] --> J6["J6 pin 17"]
    BUCK --> VBUS["Bridge 5 V (VBUS)<br/>via a disconnect plug"]
    WAGO --> DIV["Divider<br/>(telemetry-v5 values)"] --> SENS["J6 pin 8, A2 (GPIO28)<br/>GND: J6 pin 16"]
    NEG["WAGO 221-420<br/>− splitter"] --> BEC
    XT -- "−" --> NEG
    BUCK -- "IN− and OUT−" --> LGND["J6 logic GND"]
```

- **Short heavy runs:** the panel, the fuse, the two splitters and the servo converter's input end lie together, so the 12–14 AWG runs stay short and their bends are drawn at the documented radius.
- **The servo converter's output end** faces the Servo 2040's EXT terminal, as in v1.
- **The buck** sits between the splitters and the two boards it feeds. Its output runs to J6 through the diode, and to the bridge's header.
- **The divider** sits on its lead near J6, tied down like v1's diode, and its lead ends at J6 pin 8 (A2, GPIO28, read directly by the RP2040's ADC) with its ground on J6 pin 16. All six analogue sensor inputs on the sensor header stay free for the six end-stops. J6 also carries the planned I²C sensors (an IMU and a distance sensor on I²C1, GPIO26/27, pins 10/9) with their interrupt on GPIO19 (pin 12). Its high-impedance node then stays short and away from the servo converter's switching node.

### Power panel: a bulkhead on the deck, printed face down

- **On the deck, not the cover.** The panel is a separate orange part screwed to the deck, standing as a bulkhead. Its face fills an opening in the cover's wall with a sliding fit. This keeps the v1 rule that everything electrical stays on the deck and the cover lifts off with nothing to unplug.
  - Mounting the inlet and the switch in the cover would tie the cover to the deck by 12 AWG wires.
- **Printed face down.** The panel's cut-outs then lie in the printer's XY plane, its most accurate axis, which matters for a snap-in fit. Its labels print as flush first-layer inlays: black on orange, a small purge.
  - The KCD4's cut-out starts at 30.2 × 22.2 mm (`KCD4_CUTOUT`), confirmed by a test print.
  - The 1 mm wall that the clips need is a pocket from the back face. The back face is up as printed, so the pocket is an open recess and prints without support. The rest of the panel keeps the 2.4 mm wall.
- **The inlet** is screwed through its flange. Screw size and cut-out are pending measurements (task 2.2). Until then they are nominal constants: an M2.5 pilot at the datasheet's 20.50 mm spacing, and a cut-out of the housing plus `FIT`.
  - The screws are fit-once, so they are self-tapping into PETG, or go into nuts if the measured screw is M3. That follows the skill's rule for screws that are not undone in service.
- **A clamp** behind the inlet is a printed bar screwed to the panel's back across both wires, over a rubber or heat-shrink pad. A pull on the wires then stops at the clamp, not at the solder tails. A check requires the clamp's span to cross both wires' routes within 15 mm of the tails.
- **The guard:** two 45° cheeks either side of the rocker, standing proud of it, so that a flat plate meets them first (the "knock on the power panel" scenario). A check casts rays inwards across the panel and requires every ray that would reach the rocker to meet a guard or a bumper first.
- **Recessed:** the panel's face sits back from the cover's outline by the mated plug's length plus its lead's bend to the wire's outer side (the bend radius plus the wire's diameter), as needed for the keep-clear region. The check uses `XT60_PLUG_LENGTH`, the 12 AWG bend radius and `WIRE_12AWG_OD`.
- **The bend radius:** `WIRE_12AWG_BEND_R`, starting at 3 × the wire's outer diameter (silicone 12 AWG is about 4.5 mm across, so about 13.5 mm), confirmed when the switch's pigtail is measured. This is a rule of thumb, not a datasheet value.

### Power chain details

- **The fuse stays.** The brief's chain (inlet → Wago → switch → BEC) names no fuse. The memory and the v1 BOM call the inline fuse essential, because the 100C pack can deliver hundreds of amps into a short and the firmware cannot catch a short. The design keeps v1's inline 15 A ATO fuse (on hand) between the inlet and the + splitter, so that it protects every branch, including the buck and the divider. Dropping it is a user decision; task 0.1 records the answer ("Before apply").
- **The splitters: one WAGO 221-420 per polarity.** WAGO lists the 221-420 as ten conductors with one potential: all ten clamps are common, whatever the 2 × 5 layout suggests. One block carrying both polarities would short the pack through the fuse. So the two ordered blocks are used one per polarity, and a continuity check before the first wiring confirms each block's ten clamps are common (spec, "Splitter polarity").
  - **+ splitter:** in from the fuse; out to the switch (and on to the BEC), the buck's input and the divider's top resistor; six spare.
  - **− splitter:** in from the inlet's negative; out to the BEC's input only; eight spare (see "One ground path" below for why the buck's negative does not land here).
  - **Keeping them apart:**
    - two pockets, each seating its block only with its levers towards the access side (a rib or wall matched to the block's lever side, chosen once the block is measured);
    - a printed wall between the pockets, at least as high as the blocks, so a stray strand or a dropped tool cannot bridge them;
    - each pocket on the side of the inlet's terminal of the same polarity, marked on the deck by an engraved `+` and `−` (the deck stays a single-colour black part, so its marks are engravings, not orange inlays), and an orange paint or tape mark on the + block itself;
    - the layout declares each block's polarity, and a check fails if a positive route ends at the − block or the reverse.
  - A tie-down crosses each block's wires behind the levers.
  - With both blocks in use there is no spare 221-420. The two WAGO 221-413s (three-way) are for small taps (for example the fans' supply), used only if a tap cannot land on a spare clamp of the right block, each in a pocket of its own.
- **One ground path (v1's rule kept).** The Servo 2040's schematic (`hardware/pimoroni-servo2040/`, sheet 2) has the screw terminal's negative reach the board's ground through the reverse-polarity FET Q2, and the servo connectors' ground reach it through the 3 mΩ shunt R10; J6's GND pins are the board's ground. The servo converter (SZBK07) and the XL4005-M are non-isolated bucks, each with its input and output negatives common. Landing the buck's input negative on the − splitter would join the pack's negative to the board's ground a second time, through the buck and the J6 ground wire, in parallel with the servo converter, the terminal and Q2: part of the servo return current (up to the fuse's 15 A) would then flow through the thin J6 ground wire and the link's ground reference. So, as in v1 (`docs/wiring.md`, "One ground point"), the buck's input and output negatives, the bridge's GND and the divider's ground all go to J6 logic GND, the fans' negatives go to the buck's OUT− (as in v1), and the pack's negative reaches the board only through the − splitter, the servo converter and the screw terminals. The buck's input current returns through J6, the board's ground, Q2 and the servo converter, which stays under 1 A. J6 has five logic GND pins (1, 3, 5, 11, 16; `docs/wiring.md`, "J6 header"), and each takes at most two soldered wires, so the routes name their pins: the buck's IN− on pin 1 and OUT− on pin 3; the bridge's GND (`waveshare-bridge`) and the divider's ground (`telemetry-v5`) on pin 16; the I²C sensors' ground on pin 5 (`add-body-sensing`'s proposal names pin 16, which would be a third wire there; every J6 GND pin is the same board ground, so pin 5 changes nothing electrically, and that change adopts it when it resumes); pin 11 spare. A check fails when any route other than the inlet's negative and the servo converter's input ends at the − splitter, or when more than two routes end at one J6 pin, and the fit check confirms with a meter that the − splitter has no continuity to J6 GND with the servo converter's input wires out of it.
- **Switch off: Q2's body diode.** Sheet 2 of the schematic gates Q2 from SERVO_POWER, the screw terminal's positive. With the switch off the servo converter has no input, SERVO_POWER is near 0 V and Q2 is off, so the logic return current (under 1 A) reaches the pack's negative through Q2's body diode, and J6 GND sits about 0.5–0.7 V above it. The divider reads the pack against J6 GND, so with the switch off the reported pack voltage reads low by that drop: `low-battery-shutdown` would act early (at a real pack of about 7.6 V for its 7.00 V level), which errs on the safe side but breaks `telemetry-v5`'s 2 % accuracy in that state. With the switch on, Q2 conducts and the offset is gone. The mount keeps the one-ground-path rule (a second path would put servo return current on the J6 wire); the fit check (task 11.3) measures the offset with the switch off, the documentation states it, and a remedy is an open question for the user.
- **Back-feed.** v1's Schottky diode stays on the buck's feed to J6 pin 17. It stops a computer on the Servo 2040's USB from back-feeding the buck's output through the board's 5 V rail.
  - On the 3.5" board, nothing blocks back-feed into its USB-C: D3 is a bidirectional TVS diode to ground, not a series diode, and the USB-C VBUS joins the board's VBUS through the ferrite bead L9 only (`waveshare-bridge` design, "Contradictions with the notes"). 5 V fed into the header therefore reaches a computer on the USB-C port, and a diode in the buck's feed would not prevent it.
  - **Rule:** the bridge's 5 V feed is disconnected, by an inline connector on that route, before the USB-C port goes to a computer. This matches `waveshare-bridge`'s plan of flashing with the feed disconnected. J8 is on the board's back, facing the holder, so its own Dupont jumper is not a usable disconnect point: pulling and refitting it blind under the board risks landing 5 V on the neighbouring BAT pin. The 5 V lead therefore carries a single-way inline connector (a Dupont housing pair, or a keyed connector), held at a tie point outside the board's footprint and labelled, with the header end never unplugged in service. The layout declares it as a `terminal/` body with a `zone/` access envelope, and a check fails when a part enters that envelope. A hardware remedy that removes the need to disconnect is an open question.
- **The fans** stay on the buck's output before the diode, with their negatives on the buck's OUT−, as in v1; their supply and return are routes of their own.

### The buck: XL4005-M

The buck is the XL4005-M module (two ordered): 5–32 V in, 5 A, solder pads and no USB connector, with a trimmer. Before it is fitted, it is set to 5.0 V on the bench and the trimmer is sealed (a dab of varnish or hot glue), so that vibration cannot move it.

It is held against v1's criteria:
- input covering a 2S pack from full (8.4 V) to below `low-battery-shutdown`'s threshold: met by its 5–32 V range on paper;
- at least 2 A continuous: met by its 5 A rating. The load is the Servo 2040's logic, the 3.5" board with backlight and WiFi peaks, and up to two 0.1 A fans, under 1 A expected;
- solder pads and no USB: met.

Still unknown, so they are measurement tasks (1.4):
- its dropout at 6 V in, measured at the expected load (about 1 A). The aim is at most 1 V; the LM2596's 1.5 V was v1's documented weakness. Acceptance (task 2.4): at 1 A the output stays at or above 4.75 V with 6.0 V in (3.0 V per cell, the pack's floor). If it does not, the lowest input at which it holds 4.75 V is recorded; that input must be at most 7.00 V (`low-battery-shutdown`'s shutdown level), and the hardware-check skill states it. If it is above 7.00 V, the module is not fitted and a different buck is surfaced to the user;
- its outline;
- its mounting holes. If it has none, a printed clamp holds it by its board's edges.

### The bridge board, its screen and its buttons

- **Supports:** the board's four M2 holes lie under the cover glass (10.22 mm and 6.25 mm in from its edges), so no screw can be driven from the screen side. The board is screwed from behind: four M2 screws go up through the holder's standoffs into the board's holes, with the holder off the deck, and the holder is then screwed to the deck from above, outside the board's footprint. This assumes the holes take a screw from the back (threaded, or with nuts fitted by Waveshare); task 2.3 confirms it on the board, and if they do not, the holder is not modelled until the user chooses another fixing. The standoffs bear only round the holes. The "pressing the screen" scenario is checked by the support check (the board moved 1 mm meets its holder), and the holder's stiffness under a press on the screen's centre is a test-print item.
- **The bezel:**
  - the window's opening is the active area plus 0.5 mm per side at the screen's face;
  - the opening widens at 45° up to the lid's top. The cover prints lid-down, so the bezel is a 45° bevel from the bed face, never a flat-bottomed recess;
  - the screen's depth below the lid's top, `BEZEL_DEPTH`, starts at 4 mm;
  - the lid's underside comes within `FIT` of the glass's border outside the active area (9.50 mm at the sides, 6.02 mm at the ends), without pressing on it: the screws locate the board.
- **The BOOT button:** the bridge's only button in normal use. It enters setup mode and changes pages.
  - On the 3.5" board BOOT is one of three buttons on a long edge, pressed from the edge, 8.50 mm from RESET, which is 8.50 mm from PWR.
  - A printed plunger slides horizontally through the cover's wall, captive by a 45° shoulder, its end over BOOT only. As printed lid-down its bore is horizontal, so it is a teardrop.
  - A check moves the plunger through its travel and requires it to meet BOOT before its stop, to clear it at rest, and to stay at least 3 mm from RESET and PWR along the edge.
  - RESET and PWR get no plunger. They are pressable with the cover off.
  - The positions come from Waveshare's drawing until task 2.3 confirms them.
- **The bridge's USB-C and TF slot** must face a side clear of other parts, reachable with the cover off. Its speaker and camera connectors stay unused, with nothing plugged in. The route checks reserve a USB-C plug's envelope (v1's `USB_C_PLUG`) and a TF card's withdrawal path.

### Style rules from the inspiration

The 21 images in `legendary-winner/resources/inspiration/` share a vocabulary:
- rugged handhelds and radios: `9028382e`, `854b4741`, `51c864b8`, `13519656`, `0845ca9a`, `7f433c66`;
- chamfered and octagonal panels: `b001319d`, `7a1b4a14`, `58e1d988`;
- decal sheets: `c7522b2e`, `300e3240`, `783491d2`;
- orange accents on dark or grey: `ccc63567`, `d3442722`, `1edc6141`, `f4b895e1`, `c644c90f`.

Each element becomes a rule for FDM in PETG, enforced by the existing checks where it can be:

| Element (images) | Printable rule |
|---|---|
| **Octagonal, chamfered shell** (`b001319d`, `7a1b4a14`, `51c864b8`) | The plan is an octagon: 45° corner faces in plan, about 20 mm across, wide enough for a bumper. They are vertical, so they print freely. The lid's top edge has a 4 mm 45° chamfer: lid-down, it is a 45° face off the bed, which is the overhang limit and passes. No fillets on bed faces: a round edge on the bed face lifts. |
| **Corner bumpers with screws** (`9028382e`, `51c864b8`, `854b4741`) | Orange corner guards, hollow (3 walls, no infill) so they give, sliding down onto v1-style dovetail rails until they stop on 45° wedges. Each is held by one visible M3 button head through its face into a heat-set insert in the cover's corner. The insert hole is horizontal as printed: it is the tapered M3 × 4.6 × 4.0 cavity of the spec's "Heat-set insert holes" (not v1's straight `M3_INSERT`), drawn as a teardrop and declared as an insert cavity, as the skill requires for screws undone in service. V-groove ridges run across each bumper's face, as in v1. They replace v1's snap detents: a screw is positive, serviceable and part of the look. |
| **Visible screws on the face** (`854b4741`, `9028382e`, `7a1b4a14`) | The lid is screwed at its four corners with M3 ISO 7380 button heads into heat-set inserts in deck posts. Each head sits in a conical recess whose walls rise at 45° from the lid's face. The head's seat is a 1.5 mm ring between the Ø3.4 hole and the Ø6.4 recess floor. That ring is planar, at most 3 mm wide and hangs from the cone, so it passes as a bridge. Lid-down, a flat-bottomed counterbore would be a flat recess on the bed face. |
| **Deep-bezel recessed screen** (`9028382e`, `0845ca9a`, `854b4741`) | A 45° bevel down to the screen, at least 4 mm deep (`BEZEL_DEPTH`), with an orange inlay line 1.2 mm wide round its outer edge. No flat step inside the bezel: every face from the lid's top to the screen is the 45° bevel. |
| **Panel lines** (`58e1d988`, `b001319d`, `f4b895e1`) | Engraved grooves 1.0 mm wide and 0.6 mm deep on the lid. Lid-down they are on the bed face, and under 3 mm wide they bridge. On the walls, 0.8 mm horizontal grooves, a bridge of 0.8 mm as printed. Raised armour plates on the walls, 1.2–1.6 mm proud, with 45° edges all round, as in v1. Nothing raised on the lid. |
| **Connectors as features** (`9028382e`, `854b4741`, `13519656`) | The power panel is an orange bulkhead with the inlet and the switch as its only features, each framed by a black inlay rectangle and labelled. The switch's 45° guard cheeks double as the frame on that side. The cover's wall opening round the panel has a 45° chamfered edge, so the panel reads as set in. |
| **Stencil labels** (`854b4741`, `9028382e`, `c7522b2e`) | Letters stay as rectangles on a grid, as in v1's `LETTERS`, so no font file and no new dependency. The stencil look comes from 0.8 mm gaps where a stencil would bridge (inside A, B, D, O, P, R and the like). Strokes are 1.6–2.0 mm, at least 0.8 mm (two 0.4 mm lines), and letters are at least 6 mm tall. The labels are `SPOODER`, `2S LIPO`, `+` and `−` at the inlet, `SERVO` with `ON` and `OFF` at the switch, and a short model line (for example `UNIT-06 // HEXAPOD`). Flush inlays 0.6 mm deep (three layers) on the lid and the panel's face, both bed faces. |
| **Warning stripes** (`c7522b2e`, `300e3240`) | A hazard band beside the power panel on the lid's edge: 45° stripes 2.0 mm wide at a 5 mm pitch, orange inlay on black, as in v1's `HAZARD_BAND`. A small lightning-triangle inlay (strokes at least 0.8 mm) beside the inlet's polarity marks. |
| **Grip and knurl** (`13519656`, `ccc63567`) | V-ridges on the bumpers (above). No knurled knobs: there is no knob. |
| **Colour blocking** (`9028382e`, `ccc63567`, `d3442722`, `1edc6141`) | Black body, orange on the functional parts the operator touches or must notice: the bumpers, the power panel, the hazard band and the labels. The small inside parts are black: they show only with the cover off, and black keeps the inside from reading as decoration. |

Rejected: raised lettering, raised logos and greebles on the lid (they keep the lid off the bed); fake screws (every screw shown holds something); transparent windows (PETG is not clear enough to be worth an AMS colour); and big decorative cut-outs in the walls (they break enclosure and the air channel's design).

### Colours for the whole robot

- **The assembly:** the robot's black and orange in the assembly (the legs' accent parts, the materials and appearances) belong to `mitcad-assembly`. This change gives it the mount's colours through `layout.json` and the one orange both use: the Blackfyre accent `#e2551d` (sRGB 0.886, 0.333, 0.114) until a filament is named, as `mitcad-assembly`'s `finish.py` takes it.
- **The assembly guide:**
  - its tint variables become orange-derived;
  - the leg figure's note says orange;
  - the wiring figure (fig 4) is redrawn for v2's power chain and the Waveshare board.

  The page's Blackfyre accent (`--bf-accent: #e2551d`) is already an orange.
- **The orange filament** is unnamed. The accent card's colour is a representative PETG orange chosen to sit with the Blackfyre accent, recorded with its source.

### Checks: what changes

Where each check runs is in "Built in MitCad". Against v1's catalogue:

- **Kept (ported):**
  - one solid;
  - fit and keep-clear, and the deck's eight clear M3 holes on the frame top's measured insert positions;
  - the frame inserts' holes (v1's `M3_INSERT`); the M3 × 4.6 × 4.0 insert cavities get a new check (below);
  - overlaps;
  - routes and route ends (now allowing two or three inline parts, each in its own route);
  - frame clearance;
  - the sensor provisions;
  - overhangs;
  - screwdriver paths;
  - the air channel and the fans;
  - captive parts;
  - the cover.
- **Changed:**
  - enclosure (the exposed faces: screen, BOOT plunger, inlet face, rocker);
  - bumpers (screw retention replaces the detents: lifted 0.5 mm, a bumper meets its screw; with the screw out it lifts off with the cover in place);
  - support (the Waveshare board).
- **New:**
  - the panel's wall: 1.0 ± 0.05 mm across the cut-out's clip edges, and the full wall elsewhere;
  - the switch's clear space (47 mm);
  - the mated plug and its bend inside the keep-clear region;
  - the 12 AWG bend radius along heavy routes;
  - the clamp across the inlet's wires;
  - the guard rays;
  - the bezel (active area visible, `BEZEL_DEPTH`);
  - the BOOT plunger's travel;
  - the USB-C and TF access envelopes;
  - the heat-set insert cavities (taper, relief hole, no mouth chamfer, 2.0 mm of material round the cavity and below the relief hole's end, teardrop when horizontal). Each cavity is declared by a `zone/insert/<name>` body (its axis, mouth and depth), and each screw position that takes such an insert names its cavity, so a hole drawn in another shape, or not declared, fails instead of going unexamined;
  - at most two wires on any J6 pin;
  - the bridge's 5 V disconnect connector's access envelope;
  - the route ends of the link wires (the bridge's GPIO17 TX at J6 pin 13, GPIO21, the robot's RX; GPIO18 RX at pin 14, GPIO20, TX; GND at pin 16), of the sense lead and of the end-stop wires, and the − splitter taking only the inlet's negative and the servo converter's input;
  - the markings' stroke widths: each inlay's and engraving's narrowest section is at least 0.8 mm, and on bed faces engravings are at most 3 mm wide.

  Each new check is first shown failing on a deliberately bad design, as the skill requires.
- **Removed with their parts:** the T-Display's holder and support, the LM2596's standoffs, and the XT60 cradle. The fan holders, the IMU pad and the spacers stay if the new layout keeps them.

#### The new checks (task group 4)

Built on 2026-11-30, unattended. Each check runs when the bodies it reads are in the design, so the footprint study, which has none of them yet, passes; each is shown failing on its own bad design in `test/` and passing on a good one (`check.py --test`). The checks read these conventions, which the parts' tasks (5 to 8) follow:

- **Power panel (task 4.1):** the part `power-panel`, the cut-out's declared space `zone/kcd4-cutout` and the clear space `zone/kcd4-clear`; the inward axis is the horizontal axis from the cut-out to the clear space (the panel stands square to x or y). Rays along it through the panel and its inlays (each mesh's crossings paired on its own, touching runs joined) give the wall, read from the run that holds the panel's outer face at the cut-out (where `zone/kcd4-cutout` starts: the zone spans the panel from that face), or else the first run behind it, so neither a visor standing off the face nor a rib behind it is taken for the wall: `KCD4_CLIP_GRIP` ± 0.05 at 28 points 0.5 mm outside the cut-out's four edges (whichever edges the clips use, task 2.2 not having measured them), at least that within `POCKET_REACH` (5 mm, chosen) of the cut-out, and `WALL` elsewhere. The clear space starts at the panel's inner face at the cut-out (the clip rays' exits), reaches `KCD4_CLEAR_DEPTH` behind it and covers the cut-out. The guard is checked as the spec's flat surface and straight edge rather than single rays (a single ray straight at an exposed rocker always reaches it): a flat plate pressed on the panel, square to the inward axis or tilted up to 60° all round, and a straight edge 1 mm wide (a ruler's edge, chosen), square or tilted 30° all round, turned every 15° and moved across the rocker in 0.5 mm steps, each meet the panel or a bumper at least 0.5 mm (chosen) before the rocker, which is the part of `held/kcd4-switch`'s box outside the panel's face. Two ribs either side of the rocker pass the plate and fail the edge laid along them. The clamp is the part `inlet-clamp`, one bar across both inlet wires: the two routes leave the tails (`terminal/inlet/+`, `-`) side by side, each along the axis on which its box runs on past its tail on one side only, and somewhere in the 15 mm beyond the tails' ends rays out of each box's own face (between the boxes, from the farther face, where the bar need only be met, so a bar stepped to wires of two heights passes), at nine points across both boxes and the gap between them (along the axis they lie apart on), all meet the clamp's mesh within 2 mm (a pad, chosen).
- **Routes (task 4.2):** a route is one or more axis-aligned boxes `zone/route/<run>` or `zone/route/<run>/<n>`, connected; it ends at every terminal whose box shares volume with one of its boxes. `ROUTES` in `check.py` lists every run of the spec's "Cable routes" with its ends, its polarity at a splitter, whether it is heavy (12 AWG) and its inline parts; the terminals' names are in it (`j6/<pin>`, `buck/out+`, `ws35/gpio17-tx`, …; a splitter clamp is `wago-221-420-plus` or `-minus`, or that name `/<clamp>`). A route that ends elsewhere fails naming the route; a J6 pin with more than two routes fails naming the pin (one route is one wire at a pin); an inline part (`held/schottky`, `held/divider`) may enter only its own route and must lie wholly inside one of its boxes. A heavy route's terminals lie at its boxes' ends (within a box's width of its end face along its run), not on their sides, where the wire would turn inside the box; at every turn of a heavy route (two touching boxes along different axes), the quarter annulus of inner radius `WIRE_12AWG_BEND_R` and width `WIRE_12AWG_OD`, square to the outer corner the boxes make, must lie in the two boxes: a corridor turning at 90° needs about `WIRE_12AWG_OD` + 0.29 × `WIRE_12AWG_BEND_R` (8.5 mm) of width. Assumption: every heavy run (the inlet, fuse, splitters, switch, servo converter and EXT runs) is 12 AWG; the converter's output may be 14 AWG, and is held to the 12 AWG radius. The bridge's 5 V route is one route through the disconnect connector's terminal (`buck/out+`, `bridge-5v-disconnect`, `ws35/5v`). The build (not the tests) also fails, once any route is drawn, on a run of the table with no route (task 5.3 draws them all).
- **Splitters (task 4.3a):** the polarity rules are in the route check (a positive route at the − block, a negative one at the + block, any route but the inlet's negative and the servo converter's input at the − block, each naming the route). Once printed parts hold the blocks, each `held/wago-221-420-…` turned half round about the vertical through its centre (shrunk 0.1 mm a side) must meet a printed part: the pocket's key. A plain box turned round is the same box, so the held block must carry its lever side's shape (task 5.1, after task 2.4a measures it). Between any two blocks, horizontal lines from points inside each block towards the other, at eight heights from 0.05 mm above the lower block's bottom to the taller block's top, must each meet a printed part: the spec's printed wall. With the blocks apart (above, "Where the study departs"), each pocket's own walls standing as high as its block meet the rule, which task 5.1's "wall between them" asks for anyway.
- **The bridge board (task 4.3):** the bezel check reads `cover` and `held/ws35-board` (its top face the glass, its active area `WS35_ACTIVE_LENGTH` × `_WIDTH` centred on it): 425 rays straight up from the active area meet nothing of the cover or its inlays, and the lid's top (the cover's highest point) is at least `BEZEL_DEPTH` above the glass. The plunger check reads `boot-plunger` and the buttons as `terminal/ws35/boot`, `-reset`, `-pwr` (contact points on the held board, not wire ends; task 7.2 draws them from `WS35_BUTTON_*`): the plunger slides along the horizontal axis towards BOOT; at rest it clears BOOT by at least 0.2 mm, it meets BOOT with at least 0.3 mm (a tactile switch's travel) left before it meets the cover, and its last 5 mm stay 3 mm from RESET and PWR along the edge. Once BOOT and the cover are drawn, the plunger is required. The access envelopes are `zone/access/s2040-usbc`, `ws35-usbc` and `ws35-tf` (required once printed parts are drawn and their held part is there), each starting at its part's box (within 0.5 mm), with its middle on that face, and at least the USB-C plug (`USB_C_PLUG_*`) or a microSD card (15 × 11 × 1.0) along the axis it leaves by; and `zone/access/bridge-5v-disconnect`, which holds `terminal/bridge-5v-disconnect`, lies (with it) outside the board's footprint and reaches up past the board's top. Any part in an envelope fails the overlap check, except the cover, its inlays and the bumpers, which come off. Where the envelopes sit on the board is not checked against `WS35_USBC_*` and `WS35_TF_*`: task 5.2 places them from those values.
- **Heat-set inserts (task 4.3b):** a cavity is declared by a cylinder `zone/insert/<name>` (its axis the caps' normal, the mouth the end with air beyond it), and a screw position that takes such an insert by `zone/screw-insert/<name>` (its screwdriver path), which must have `zone/insert/<name>` on its axis. The cavity's part is the printed copy whose material surrounds the cavity's middle, and its print direction is that copy's (the first copy's bed face turned as the copy is). Radial rays from the axis give the diameters (read 0.05 mm inside each end and extrapolated along the taper, outside the 50° sector under a teardrop's roof), the depth (where the radius steps down to the relief's), the relief (the axial ray's end), the chamfer (the diameter at the face against 0.5 mm in), the relief's diameter (at four depths over `INSERT_M3_RELIEF_EXTRA`, or to where it leaves the part, into air or a recess, where it runs through; a relief that runs through needs no length), the material round it (rays on from the wall at nine depths from the mouth to the bottom and four in the relief, and on from the relief's end unless it runs through) and the teardrop (the radius straight up as printed at least √2 times the cavity's). Insert zones are left out of the overlap check. A screw position that takes an insert but is declared as anything else is not caught: the declaration is the design's.
- **Markings (task 4.4):** an inlay's strokes are read on its faces towards the bed; an engraving is a planar floor, square to the print direction, sunk at most 1.2 mm (chosen) below every face just outside its outline (an inlay's pocket floor, covered by the inlay, is not one). Each region is opened by a disc of 0.8 mm on a 0.025 mm raster with exact distances to its outline (a pixel is kept within 0.4125 mm of a centre at least 0.3875 mm from the outline), so every stroke under 0.775 mm fails and every stroke of 0.8 mm passes; the tolerance is that one raster step. What the opening drops is excused only inside the kite it trims at a convex corner that holds the disc (its centre is a centre as above, so a dot or a short dash narrower than a stroke fails) (the corner, the tangent points r'/tan(θ/2) along its edges and the disc's centre r'/sin(θ/2) along its bisector, r' = 0.425 mm), so a narrow neck between wide strokes or a thin ring fails. An engraving whose surrounding faces lie on the bed is at most 3 mm wide (twice its largest distance to its outline). `print_thickness`, which design.md named, measures an inlay's depth too (task 1.0), so the check works on the meshes instead.

### Measurements and reference data (task group 2)

Recorded on 2026-11-30 (task 2.1, unattended; the measuring tasks 2.2 to 2.6 need the parts and stay open).

- **One parameter per number.** MitCad parameters are scalars, so v1's tuples are split into named scalars (`SZBK07_SIZE` into `SZBK07_LENGTH`, `_WIDTH` and `_HEIGHT`, and so on), and v1's flags (`SZBK07_TERMINALS_ON_SHORT_ENDS`, `FAN_WIRE_EXIT_AT_CORNER`) are unitless parameters, 1 for true. MitCad 0.77.0 takes and round-trips a parameter with no unit (checked: `export-script --check` passes).
- **What reads each value.** Each entry of `measurements.json` carries `read_by`: `mount.json: …` (a feature uses it), `check.py: …`, `reference-only` (recorded, read by nothing), or `planned: task N.N, …` (the part or check that will read it does not exist yet; the footprint study, task 3.1, and the checks of group 4 are the first readers). The measurements check fails on an entry without one of these forms. Deviation from task 2.1's wording (which names only the design, `check.py` and reference-only): with no part or check of v2 modelled yet, most values have no reader today, and calling them reference-only would be false, so `planned` is allowed until the task it names lands. The build enforces the expiry: it fails on a `planned` entry whose reader tasks (those named before the first comma) include one ticked in this change's `tasks.md`, and on any `planned` entry once the change is archived (no `tasks.md` at its path), so the task that adds the reader must change the entry to `mount.json` or `check.py`. Whether a named reader really reads the value is not checked mechanically (v1's frame entries are read through `insert_positions`, whose names are built, not literal).
- **The table lists every v2 entry.** The README's "Measure before printing" table lists each v2 entry, whatever its status (the WAGO outline, from WAGO's model, is `reference` and listed for task 2.4a); the check requires every `nominal` or `measured` entry in it, and fails, naming both values, when a value in the table differs from the design's parameter (the spec's "Measurement and parameter disagree": the Value column is the table's measurement), and when an entry's status is `measured` but its row's Measured column records nothing. The Measured column is the record of the reading, its method and date, and is not compared with the parameter: a reading that confirms a reference or drawing value within its task's tolerance (tasks 2.3 and 2.4a) is recorded there while the value and its status stay. The frame top's entries stay under "Reference data".
- **The Waveshare board's values** come from Waveshare's 2D/3D zip (`ESP32-S3-Touch-LCD-3.5-2Dand3D.zip`, files.waveshare.com, SHA-256 `c5eeccf8ced97b3ea6cd2e1123cb89a7ab1fdd1a17001cb4c7f4e79f2c53e691`, fetched 2026-11-30): the dimension drawing (`ESP32-S3-Touch-LCD-3.5.pdf`) for what it dimensions, and the STEP model (`ESP32-S3-Touch-LCD-3_5.stp`, component bounding boxes read with build123d 0.13.0) for the buttons', TF socket's, USB-C receptacle's and J8 header's positions and heights, which the drawing shows but does not dimension. All are `nominal`, to confirm on the board (task 2.3). The zip states no licence, so it is not copied into the repository; task 2.3 (or `waveshare-bridge` task 9.1) settles that.
  - The STEP model fits an M2 × 4 SMT threaded standoff (SMTSO-M2X4-4ET, 4.00 square) at each of the four holes, ending 11.50 below the glass top (the drawing's overall height): the holes take a screw from the back, as "The bridge board, its screen and its buttons" assumes. Task 2.3 still confirms it on the board.
  - J8's female header stands 1.10 beyond those standoffs (12.60 below the glass top), so the holder's standoffs must stand off more than the board's own, and the jumpers' depth (`DUPONT_JUMPER_DEPTH`, nominal 20 beyond J8's face) adds to it (task 2.6).
  - The STEP model also holds a camera module 13.40 below the glass top; the board as used has no camera fitted ("The bridge board, its screen and its buttons"), so it is not a measurement.
  - The drawing's back view puts the buttons and the TF socket on one long edge, the USB-C on a short edge (centred) and J8 centred along the other long edge. The buttons' order from the nearer hole (PWR, RESET, BOOT) is the order this design already assumed; the drawing does not label them, so task 2.3 confirms it.
- **The XT60E-M's housing** (for the cut-out) is taken as v1's Amass XT60 outline, 15.5 × 8.2, and its flange thickness as 2.0, both assumed until task 2.2; the screw is M2.5 until then (design: "Power panel").
- **The XL4005-M's outline and holes** are the common 5 A XL4005/XL4015 module's (about 54 × 23 × 18, two M3 holes on the diagonal 3 mm in from the corners), assumed until task 2.4.
- **The WAGO 221-420** gets its closed outline from WAGO's model; its levers-open size, clamp entries and lever side get constants in task 2.4a, which measures them, rather than invented values now. The 221-413 gets no constants until a layout uses one.
- **Splitter polarity** is declared in `check.py` (`SPLITTER_POLARITY`) against the held bodies' names, `held/wago-221-420-plus` and `held/wago-221-420-minus`; any other `held/wago-221-420-…` body fails the build, so the route checks of task 4.3a always find a polarity.
- **The heat-set insert cavity** starts at the spec's Ø4.00 mouth, Ø3.90 bottom and 4.0 depth (`INSERT_M3_*`, nominal: the middle cavity of the test print), with the spec's Ø3.4 relief 1.0 deeper and 2.0 of wall, all `nominal` so that the table must list them. The test print itself needs the printer and the iron, so it is part of the hardware work (with task 11.2's prints); its result changes the nominal entries.
- **Kept and carried values** (task 2.7): the SZBK07, the fans, the servo plug, the Schottky sleeve, the LSM6DSO and the fuse holder keep v1's nominal values and sources, each source naming v1's constant; v1 never measured them (`add-electronics-mount` task 1.1, closed as superseded). v1's `XT60_PLUG_LENGTH` and `USB_C_PLUG`, which this design names for the panel's recess and the access envelopes, are carried too. The LM2596's and the T-Display's values are gone.

### Documentation ownership across the v2 changes

Several v2 changes touch the same documents. This change owns:
- the mount's README;
- the power section of `docs/wiring.md` (with the divider drawn as `telemetry-v5` specifies it, on J6 pin 8 with GND on pin 16);
- `docs/bom.md`'s power, bridge-board and printed-part rows;
- the hardware-check skill's "Battery wiring";
- the assembly guide's wiring figure.

`waveshare-bridge` owns the link wiring (pins) and the bridge's boot and setup text. Whichever lands second rebases onto the other's text.

## Risks / Trade-offs

- **[Command reference read from binary strings]** The expectations, queries, plates and parameter commands above come from the reference embedded in `mitcad-cli`, read from its strings with a few symbols lost; booleans were not found by name. → Task 1.0's spike reads it locally and cross-checks the v0.77.0 tag, and exercises every command and query the checks use; whatever MitCad cannot express falls back to the wrapper on exported meshes, which can run every geometric check v1 had.
- **[A young tool]** MitCad 0.77.0 is pre-1.0; a kernel or export bug could pass a bad part. → `export-script --check`, `compare-step` on every export, mesh re-reads, and the test prints. The version is pinned by checksum, so nothing changes under the work.
- **[Mesh checks are approximate]** Ported from exact B-rep faces to triangles, the overhang and ray checks can miss or invent faults on curved faces. → Fine check meshes (deviation 0.01 mm, 5°), and a curved downward face still fails as in v1, so holes must be teardrops.
- **[Interactive edits drift from the script]** An edit made in the GUI but not exported is lost. → The source-of-truth rule in the skill and the README; `mise run cad` builds only from `mount.json`, so an unexported edit never reaches the print files.
- **[It does not fit]** A 47 mm switch depth, a 92.44 × 61 mm board with jumpers behind it and the servo converter under one lid inside r ≤ 78.8 is tight. → The footprint study (task 3.1) runs before any detailing, with the fallbacks in order and a render to the user.
- **[Unmeasured parts]** Several sizes are pending: the XT60E-M's screws and cut-out, the Waveshare board's features (from its drawing, not yet confirmed), the buck's size and dropout, the WAGO 221-420's levers open and closed (its outline comes from WAGO's STEP model), the BEC and the lid clearance. → Each is a named nominal constant listed in "Measure before printing", and the build re-checks after each measurement. The archive waits for the measuring tasks.
- **[The KCD4 snap fit]** PETG shrinks, and the clip grip depends on the 1 mm wall. → Print the panel face down for XY accuracy, starting at 30.2 × 22.2. Test-print a panel coupon before the cover.
- **[Heavy wires load the panel]** 12 AWG is stiff, and its spring-back pushes on the inlet and the switch. → The clamp behind the inlet, the bend radius in the routes, and the panel screwed to the deck.
- **[Back-feed into a USB host]** The bridge's USB-C VBUS and its header's 5 V are joined through a ferrite bead only. → The feed's disconnect plug, reachable with the cover off, the rule in the README and the hardware-check skill, and the flashing scenario checked on the boards. A hardware remedy is an open question.
- **[5 V on the wrong header pin]** Waveshare's pinout image and the Rev 2.0 schematic number J8 differently (the columns swapped), and 5 V on the BAT pin would feed the battery input. → The mount and its docs name the header connections by signal only (5 V (VBUS), GPIO17 TX, GPIO18 RX, GND), never by pin number, and `waveshare-bridge` task 8.1 finds the 5 V pin with a meter before any wire goes on.
- **[A wire in the wrong splitter]** The two blocks are identical, so a wire landed in the wrong one shorts the pack or reverses a converter. → One block per polarity, the separating wall, the polarity marks by each pocket and on the + block, the route check per block, and the continuity check before wiring.
- **[Buck dropout]** The XL4005-M's dropout at 6 V is unknown. → Measured in task 2.4 against the acceptance in "The buck: XL4005-M" (4.75 V out at 1 A, at 6.0 V in or at least down to 7.00 V); a module that fails it is not fitted.
- **[No assembly gate between this change and `mitcad-assembly`]** Removing `layout.py` breaks the FreeCAD assembly build, so task 9.1 retires it. Until `mitcad-assembly` lands, no gate places the mount in the robot assembly. → Accepted: the agreed order lands `mitcad-assembly` next, the mount's own checks (keep-clear region, frame clearance, deck on the inserts) still run, and porting the FreeCAD build to `layout.json` would be thrown away when `mitcad-assembly` replaces it.
- **[Pack voltage reads low with the switch off]** Q2's body diode puts J6 GND about 0.6 V above the pack's negative when the switch is off. → Errs on the safe side (an early low-battery shutdown); measured and documented at the fit check; the remedy is an open question.
- **[A second ground path]** The buck's negative on the − splitter would carry servo return current through the J6 ground wire. → "One ground path": the buck's negatives go to J6 logic GND, a route check, and a continuity check at the fit check.
- **[Logic stays on, pack runs flat]** With the switch off, the buck, the Servo 2040 and the bridge keep drawing current. → `low-battery-shutdown` tells the operator to unplug the battery. The mount's markings put the inlet in plain sight.
- **[Screwed bumpers lose the no-tool removal]** → Accepted: a screwdriver is at hand whenever the cover is serviced, and a screw is positive where v1's detents were untested (v1 task 7.2).
- **[Orange tint in the guide versus red parts on the robot]** → Stated in the guide's leg note and the assembly README until the user reprints the accents.

## Migration Plan

1. Implement on a delivery branch. The robot keeps its v1 mount until the v2 parts are printed and fitted.
2. Recover v1 files when needed from `v1.0.0` (`git checkout v1.0.0 -- hardware/spooder-electronics-mount`). Attaching v1's print files to the `v1.0.0` release is possible, but publishing needs the user's authorisation.
3. `add-electronics-mount` is archived (`openspec/changes/archive/2026-11-30-add-electronics-mount/`), with its hardware tasks 1.1, 7.2 and 7.3 closed as superseded. Its still-open measurements (the fans, the servo plug, the Schottky sleeve, the LSM6DSO and the fuse holder) are carried into this change's table (task 2.7); the servo converter is measured in task 2.5.
4. Rollback means not printing v2, or checking out v1's folder and docs from the tag.

## Before apply

Task group 0 ran unattended (the `deliver-changes` workflow, with no user to ask). Its answers were first inferred from the user's recorded statements and the other changes' artefacts; the user then confirmed both task 0.1 answers on 2026-11-30: the fuse between the inlet and the + splitter, and the SZBK07 as the 20 A BEC.

**Task 0.1, the two open questions that affect the spec or the layout:**
- **The fuse stays between the inlet and the + splitter.** Confirmed by the user (2026-11-30); first inferred from the project's recorded note (with the 100C pack's weighing, 2026-10-22) that the inline fuse at the pack is essential, not optional, because the pack can deliver hundreds of amps into a short that the firmware cannot catch; v1's `docs/bom.md` keeps it for the same reason, and `docs/wiring.md` draws it between the XT60 and every branch. The brief's chain (inlet → Wago → switch → BEC) lists the parts it changes and does not ask for the fuse's removal. So the spec's "What the mount holds" and "Power chain with the servos switched off" requirements keep the inline fuse holder (the design's rating, 15 A, is v1's fitted fuse; the spec names no rating), and the layout keeps it between the inlet and the + splitter ("Power chain details").
- **The 20 A BEC is the SZBK07.** Confirmed by the user (2026-11-30); first inferred from the user's converter choice (2026-11-10: an SZBK07 / SPX-20A, 6–40 V in, 20 A, bought from Hestore) from v1's `docs/wiring.md` and `docs/bom.md`, where the fitted servo converter is the SZBK07, and from `low-battery-shutdown`, whose sag measurements were taken "through the 20 A BEC" on the robot as fitted; no other 20 A converter appears in the project. Its nominal 60 × 54 × 28 mm stays its pending size until task 2.5 measures it.

**WAGO 221-420 model.** The user supplied WAGO's STEP model (2026-11-30), kept unchanged in `hardware/wago-221-420/` (CC BY-ND 4.0). It measures 29.8 × 18.3 × 15.75 mm. The layout takes the block's outline from it instead of a nominal value; task 2.4a still measures the levers open and closed and runs the continuity check on the blocks in hand.

**Task 0.2, sequencing:** none of `waveshare-bridge`, `telemetry-v5` and `low-battery-shutdown` is merged (`openspec list` shows each with 0 tasks done), so this change relies on their decisions being fixed in their artefacts. The decisions below are fixed there as plans. The facts `waveshare-bridge`'s on-board tasks 8.1 to 8.3 record are not yet: the board's revision, its M2 holes and its height with J8's plugs, the 5 V and BAT pins, that GPIO17, GPIO18 and GND are where the plan expects (8.3 may move a link pin), and whether the 5 V feed back-feeds a computer (8.2 keeps the feed disconnected until 8.1 allows otherwise). So tasks 2.3, 2.6 and 5.2, which take the board's physical sizes, wait on its task 8.1, and the tasks that use the link pins or the disconnect rule (2.3, 4.2, 4.3, 10.2) are rechecked against 8.1 to 8.3 before this change's archive:
- **Board** (`waveshare-bridge` design): the Waveshare ESP32-S3-Touch-LCD-3.5, powered through J8's 5 V (VBUS) pin, the link on GPIO17 (TX) and GPIO18 (RX) with GND, the header named by signal only, and the 5 V pin found with a meter in its task 8.1 before any wire goes on.
- **VBus** (`waveshare-bridge` design, "Contradictions with the notes" and Risks): D3 is a TVS to ground and L9 a ferrite bead, so nothing blocks back-feed from the 5 V feed into a computer on USB-C; the bridge is flashed with the 5 V feed disconnected. This change's disconnect rule ("Power chain details") matches it.
- **Divider** (`telemetry-v5` design): 107 kΩ / 33.2 kΩ, 0.1 % (ratio 0.2368), from the pack to J6 pin 8 (A2, GPIO28), GND on J6 pin 16, all six sensor inputs left to the end stops. `low-battery-shutdown` consumes the same divider, and its 7.00 V shutdown level is the one task 2.4's buck acceptance uses.
- **`add-electronics-mount`** is archived (`openspec/changes/archive/2026-11-30-add-electronics-mount/`), before this change's archive.

If one of those changes alters a decision above before it merges, this change's spec, layout and documentation follow it, and every task that names the decision is rechecked (among them: the board and its link pins, 2.1, 2.3, 2.6, 3.1, 4.2, 4.3, 5.2, 7.2, 10.2 and 11.3; the VBus rule and its disconnect connector, 4.3, 5.2, 10.2 and 11.3; the divider, 4.2, 5.1 and 10.2; the shutdown level, 2.4 and 10.2).

## Open Questions

- **Port the parametric reference parts to MitCad?** `hardware/parametric-reference-parts/` stays on build123d in this change; the user did not name it. Porting it is a separate change if wanted.

- **A hardware remedy for the bridge's back-feed.** The spec requires the inline disconnect connector and the rule. A remedy that removes the step could be a USB-C cable for flashing that carries data only (no VBUS), or a series diode or ideal-diode module on the 5 V lead. The user decides; either fits the route as drawn.
- **The pack-voltage offset with the switch off.** Q2's body diode makes the reading about 0.6 V low with the servos switched off ("Power chain details"). Accept and document it, or bypass Q2 with a wire from the screw terminal's negative to the board's ground (which gives up the board's reverse-polarity protection). The user decides after the fit check measures it.
- **The board's revision.** V1 and V2 of the 3.5" board differ (V2 adds TF card-detect, battery reverse protection and a PWR pull-up). The reseller does not say which ships, so the back label is read when it arrives. The drawing is assumed to hold for both.
- **Jumper depth.** Straight Dupont jumpers need about 14 mm of plug plus their wires' bend behind the header. If that sets the lid too high, right-angle jumpers or a bent-pin plug are the alternatives (task 2.6 decides).
- **TF card with the cover on.** The spec requires access with the cover off only. A slot through the wall could be added if the user wants to swap cards without opening.
- **The legs' accents.** Reprinting the Servo Mounts, Supports, feet and Hubcaps in orange is the user's choice. The documents show orange either way.
- **The orange filament.** Name the brand and colour if one is chosen, so that the material card matches it.

#### Layout rerun: moves the user allowed (2026-11-30)

After task group 5 stopped on the packed footprint, the user allowed all four candidate moves for the rerun (task 3.3): swap the servo converter's ends; seat the Servo 2040 lower and further back, with the IMU pad moved out from under it; move or turn the XL4005-M off its shelf over the converter, even at some cost to the converter's air (the cooling check in task 7.4 still applies); and run the converter's output to the Servo 2040's EXT terminal in 14 AWG with its own bend radius. The rerun reserves the routes before packing; the agent picks the combination and records why.

#### What the rerun found (task 3.3): not settled

Recorded on 2026-11-30, unattended, before `mount.json` was changed. It was worked on paper (no design built), with the study's plan (inside the walls |x|, |y| ≤ 63.3 and |x| + |y| ≤ 101.0), the parts' nominal boxes and the route check's model: a route is a chain of boxes, a heavy terminal lies at a box's end, and each turn's quarter annulus of inner radius r and width OD lies in the two boxes, so the turn's outer wall stands r + OD from where the run turns. Only the hardest run, the converter's output to EXT, was worked through. Whether it fits depends on sizes that are not measured and on choices about the panel, so the rerun stops for the user.

What decides it:
- **EXT's last turn.** EXT takes its wires from +x on the Servo 2040's right edge (x = e), its two poles 3.5 mm apart along y, 26.25 and 29.75 mm in front of the board's rear edge (y_r). The wire side and the pitch are v1's nominal readings of the drawing (v1's `S2040_EXT_WIRE_SIDE`: to be checked on the board), not confirmed. The run arrives along −x, its last box covering both poles, so its last turn from a run along y needs the band from e to e + r + OD clear up to the poles. Taking 14 AWG's OD as 3.5 to 3.8 mm and its radius as 3 × OD (the 12 AWG rule; neither is measured), r + OD is 14.0 to 15.2 mm for one conductor. With the + and − conductors side by side in the turn's plane, the outer one needs r + 2 × OD, 17.5 to 19.0 mm. check.py models a route as one wire of one OD.
- **The inlet.** It stands in the front tab (|`INLET_CX`| ≤ 19.9 with its housing upright; its body from y 18.8 to 40.5, z 31.0 to 58.1). The board stands in front of the converter (y_r ≥ −8.3) and, against the left wall, behind the front-left corner face (y_r ≤ −4.3), so EXT's poles lie at y 18 to 26 and the inlet's body covers the last turn's y from y 18.8. Upright and at its present height, the inlet must stand right of e + r + OD: with e ≥ −1.3 (the left wall), the inlet's left face at most 13.85 and a 0.5 mm gap, 4 × OD ≤ 14.65, so one conductor of OD up to about 3.65 mm, and not the pair side by side.
- **EXT's wire entry height,** which sets the run's height at EXT: assumed here 3.5 to 5 mm above the board, not measured (v1 drew the terminal from the board's top to the connectors' 12 mm height).

A candidate within the four moves, found by the review of this stage, not built. In check.py's model (one wire of one OD per route) its turns pass `bend_failures` at OD 3.5 mm and r 10.5 mm; as a pair of conductors it fails at EXT (below). The converter's ends as now, at x −30 to 30; the Servo 2040 on 3.35 mm standoffs (its top 1 mm under J8's jumper space at z 45.2), against the left wall at x −63.3 to −1.3, y −4.3 to 37.7; the inlet upright at `INLET_CX` about 19.3 to 19.9 (the review had 14.7, with the last box stopping short of the + pole); the switch upright beside it, to x about 49.6 to 50.2, so that the recess opens about 15 to 16 mm of the front-right corner face's 38.4 mm (task 3.1: 7.3 mm); the − splitter moved out of the rear-left corner. The EXT run goes along −x from the output (x −30) to x −48, forward left of the converter to y −4.35, along +x through the 4.9 mm band between the converter's front face (y −9.3) and the board's rear edge (y −4.3), forward at x about 3.9 to 12.7 to EXT's poles, and along −x into EXT; the turns stand beyond the band's ends, left of the converter and right of the board. Its conditions:
- 14 AWG of OD at most about 3.5 mm (the band's turns) and a radius of at most 3 × OD;
- the pair: the forward box's outer face (12.7) is e + r + OD, so the last turn ends at EXT's face with no straight length in which conductors stacked through the turns could come side by side for EXT's poles; side by side in the turn, the outer one needs r + 2 × OD. As recorded, the candidate fails at EXT for the pair;
- the converter's output poles within the first box's 18 mm along y (they sit on its terminal block, not measured: `SZBK07_TERMINAL_SPAN` is 30), or the box's run axis becomes y and the first turn is lost;
- the band 0.05 mm off the converter's long face (its heatsinks are live) and the board's rear edge;
- J6's wires, which leave the board's rear edge along −y at about z 34 to 36.5, passing under the run, which then stands above them (z about 36.6 to 44, under J8's jumpers), and so above EXT's wire entry if that is lower;
- the Servo 2040's USB-C, on its left edge against the wall, plugged in through the wall's line with the cover off (task 3.1 left 7.9 mm there);
- the inlet's two 12 AWG runs passing the switch's clear space (x about 27 to 50, y −7.5 to 40.5) to a fuse and a splitter behind it, with 1.8 mm behind it to the converter's face, 2.15 mm under it to the deck and 5.1 mm over it to the board's back: no path was found;
- the splitters, the fuse, the buck and the converter's input runs (the input at +x, behind the switch) packing on the right, not tried: the space behind the switch and right of the converter is about 33 mm wide.

Alternatives found, each outside the four moves: the inlet turned horizontal (12.1 mm tall, `INLET_CX` ≤ 16.25 for the plug's width in the tab) with its cut-out raised over the run, or upright with its cut-out raised a few millimetres over a run near the deck, which must then climb to EXT's entry; and, with the ends swapped, the switch moved into the front-right corner face or turned with its cut-out raised over the run, because the swapped output turns forward at x ≥ 36.3 (on the rear wall the converter's corners keep it within |x| ≤ 37.7) and the run comes back along −x across the panel. Turning the Servo 2040 (also outside the four moves) puts EXT on another edge, but its USB-C then plugs in through the inlet (turned half round) or faces the converter or the wall (turned a quarter).

**For the user:** confirm on the board EXT's wire side and pole pitch and its wire entry height, and give the 14 AWG wire's OD and bend radius (or nominal ones); then either accept the candidate's conditions, of which the pair at EXT and the inlet's runs past the switch are unsolved, or allow the panel changes above. The rerun then builds the chosen layout with every route.

#### Wiring constraints from the user (2026-12-01)

- **Servo leads run inside the frame.** The user threads the servo leads through the main body's side openings into the battery compartment (room there), and manages the slack outside the frame with zip ties. The deck therefore needs no servo-lead route across it to the legs: the leads come up to the Servo 2040's servo header from below, through a frame-top opening (confirmed by the user, 2026-12-01, with a photo: the leads come up through the frame top's large side windows between the X-shaped spokes; the centre hole is left empty; the rerun reserves the routes from those windows to the header, sized for whole servo plugs). Tie points for the external slack stay as the spec's tie holes and slots.
- **No re-termination.** Leads keep their factory connectors wherever possible: every opening a plugged lead passes through (frame-top opening, pass-throughs, pocket entries) is sized for the connector housing, not the bare wire. Servo plugs (3-pin, 2.54 mm) and the J6 sensor plugs pass whole.
- **USB access.** Lifting the cover off is acceptable; nothing else may need removing or unplugging to reach either board's USB-C port (the spec's "Access with the cover off" scenario already says so; the rerun keeps both ports' cable clearance as reserved zones). The clearance is sized for an awkward cable, not a slim one: in front of each port, a straight plug with a bulky overmould (13 × 9 mm in section, 40 mm long from the port's face, strain relief included) plus room for the cable to bend away at a 20 mm radius, with nothing held, routed or printed in that zone while the cover is off (`USB_PLUG_SECTION`, `USB_PLUG_LENGTH`, `USB_CABLE_BEND_R`, nominal, listed in the measurements table so a measured cable can replace them).

#### Freedom to redesign (user, 2026-12-01)

The user allows the mount to be redesigned as necessary: the panel (inlet turned or raised, switch moved or turned, a corner face used), the plan and the cover's height, the deck's levels, and the parts' places are all open. The four moves of task 3.3 are no longer a limit. The rerun chooses the layout that meets the spec with every route reserved, and records the choices and why. Where a spec requirement itself stands in the way (for example a fixed outline or panel position), it may be changed in this change's spec delta with the reason recorded, keeping the user's fixed points: black and orange, USB-C reachable with the cover off and room for a bulky cable, no re-termination, the WAGO one-block-per-polarity rule, the KCD4's 30 × 22 mm cut-out and 47 mm depth, the XT60E-M panel inlet, and the printed-part rules (teardrops, heat-set cavities). Unmeasured sizes stay nominal and conservative (14 AWG OD 3.8 mm, bend radius 3 × OD, the + and − pair side by side at EXT, EXT's wire side and pitch as v1 read them), each in the measurements table, so that the user's measurements (tasks 2.x) only tighten the layout.


#### Second rerun under the free redesign (task 3.3, 2026-12-01): not settled

Run unattended, before `mount.json` was changed. Candidate layouts were built as boxes in a scratch generator (held parts, terminals, reserved zones and route boxes, checked for overlap, for the cover's inside |x|, |y| ≤ 63.3 and |x| + |y| ≤ 101, and for each turn's quarter annulus) rather than in MitCad. No layout was found that reserves every run of "Cable routes" without one of the trade-offs listed at the end, each of which changes the product beyond what the record settles. Findings that hold for any layout:

- **The Servo 2040's orientation follows EXT.** EXT takes its wires from the board's right edge, 14 mm from its servo-header edge (v1's reading). A run arriving from the converter beside the board can only enter it with the board turned a quarter (EXT on the rear edge, the run arriving forward, or on the front edge, arriving rearward). The servo header then runs along y. J8's jumpers hang 32.6 mm below the glass along one long edge of the 3.5" board, and the servo plugs and their leads reach about 59 mm above the deck, so either the board's long axis also runs along y (J8 parallel to the header and beside it) or the board rises about 10 mm more.
- **The converter's terminal span costs about 24 mm at each end.** With the poles anywhere in `SZBK07_TERMINAL_SPAN` (30, unmeasured) and the output pair side by side (14 AWG, OD 3.8, radius 11.4), the first turn needs 7 mm of straight plus r + 2 × OD (19 mm) beyond the end face across the whole span, and r beyond its side. At the rear corners the far pole's arc stays inside |x| + |y| ≤ 101 only with that straight at most about 7 mm. Each turn's boxes must be at least s − 0.71 r wide (10.9 mm for the pair, 8.5 mm for single 12 AWG) to hold the annulus.
- **What fits side by side.** The flat converter (54 wide) against the left wall (x −63.3 to −9.3, y −30 to 30) and the board along y beside it (x −8.3 to 52.7, y −48.2 to 44.2) fit the plan. With the converter across the rear and the board along x (task 3.1's arrangement), the Servo 2040, its plugs and leads take the front tab and the converter the rear, which leaves the inlet no tab.
- **The inlet.** Its plug and bend (38 mm) must end in a tab (|x| ≤ 24, |y| ≤ 79), so its body lies at |y| 19.3 to 41 within |x| ≤ 24. In the converter-on-the-left layout it fits in the rear tab lying on its side and raised (x −1.6 to 25.6, z 45.5 to 57.6), its plug over the converter's output run.
- **The switch.** Its 48 mm (clear depth and clip wall) runs inward from a wall, so its terminals face inward, while the converter's input terminals face the nearest wall. The run between them must reverse: through the 9 mm gap between the converter and the boards a 12 AWG hairpin (2r + OD = 31.5 mm between its lanes) reaches only the input span's far half, so the + and − inputs cannot both be fed that way; or the switch turns its depth along x in a pocket of the front-right corner face, which puts its feed from the + splitter on the far side of the layout.

The leading candidate (scratch, not built): converter flat on the left (output rear, input front); board along y on the right, J8 on its left edge, buttons on its right edge towards the wall, top at z 84.5 (6.7 mm above task 3.1's); Servo 2040 turned a quarter (x −0.3 to 41.7), EXT on its rear edge, J6 on its left edge facing the gap, USB-C on its front edge out through the front wall, its leads down beside its right edge into the right-hand frame window; the output pair along the rear (y −56 to −45) and forward into EXT (x 22.2 to 33.2); the inlet raised in the rear tab. The held parts and the output run pass the overlap and plan checks. Not placed: the switch, the fuse, the splitters, the buck, the fans, the IMU and every other run.

**For the user**, one or more of:
- raise the board about 10 mm more (cover about 60 mm above the deck), which lets J8 hang over the servo plugs and frees a second level for the fuse, splitters and buck;
- stand the converter on its long edge (60 × 28 mm footprint, 54 mm tall; its terminal span then vertical), which frees a full-height strip about 36 mm wide but changes the cooling (task 7.4);
- give the switch its own small panel in a pocket of the front-right corner face, with a long + run;
- accept long 12 AWG runs (about 150 mm) through the gap beside the converter, departing from "Short heavy runs";
- measure the SZBK07's terminal block and pole order (task 2.5): known poles shrink each end's reservation from the full 30 mm span.

#### Layout choices settled (coordinator, 2026-12-01, under the user's freedom to redesign)

The second rerun's open choices are inside the freedom the user gave ("You're free to redesign the electronics mount as necessary"), so they are settled here and the next rerun does not stop for them:
- **The plan may grow to the keep-clear limit** (corners at r ≤ 78.8, about 145 mm across the flats, keeping the corner faces wide enough for the bumpers); the 132 mm octagon of task 3.1 is not a limit.
- **The height is free**, and the deck may have more than one level (a shelf, a raised board); the board may rise as far as the routes need, and the cover follows.
- **Every option the second rerun listed is allowed:** raise the board; stand the servo converter on its long edge, provided task 7.4's cooling check still passes; put the switch in a pocket in a corner face; run 12 AWG longer than "Short heavy runs" asks where no shorter route exists (record the length; that requirement may be relaxed in the spec delta with the reason); the Servo 2040 turned.
- **Unmeasured terminals** (the SZBK07's span and pole order, EXT's side and pitch) stay nominal and conservative; task 2.5 and the others only tighten them later.
- **Stop only** when a fixed point of "Freedom to redesign" cannot be met by any layout within the keep-clear region, with the evidence; otherwise pick the layout that meets the spec best, record the choice and why, and build it.

#### The servo converter is now the JDHMBD 20A SBEC (user, 2026-12-01)

The user dropped the SZBK07. The servo converter is a **JDHMBD 20A SBEC** (label: 6–50 V in, LiPo 2–12S, 20 A; output voltage selected by a jumper on a 5-position header, 5.0 / 5.5 / 6.0 / 7.0 / 9.0 V, fitted at 6.0 V). Measured by the user with calipers: **73 × 28 × 21.5 mm** (A length, B width, C height). From the user's photos:
- a heat-shrunk PCB with an aluminium heatsink plate on one large face (the label side), finned along its long edge; the heatsink's potential is not known, so it is treated as live and kept clear of wires and conductive parts;
- **no terminal block: flying leads**, ferrule-terminated. The input pair (one red, one black) leaves one short end (the bulk-capacitor end); the output leaves the other short end (the jumper end) as **two twisted red/black pairs** through a ferrite ring, so the robot's servo feed arrives as two ferrule-terminated pairs;
- the jumper header and its jumper stand at the output end and stay where a finger can reach them with the cover off (the voltage is set once, but must be checkable);
- lead lengths and gauges are not yet measured: from the photos the input pair is roughly 30 cm and the output pairs roughly 40 cm, gauge about 16–18 AWG; record them as nominal and conservative. The user prefers no re-termination, so the leads keep their length and ferrules, with the spare length coiled or zip-tied in a reserved space.

Consequences: every `SZBK07_*` constant, check and route is replaced by this part's (`SBEC_*`); the terminal-span reservation and the converter-end wiring room of the earlier reruns no longer apply; the converter can lie flat or stand on edge (heatsink facing the air path); the output reaches the Servo 2040's EXT terminal as two pairs, so check whether EXT takes both ferrules per pole (confirmed by the user, 2026-12-01: EXT does not take two ferrules per pole, so the two output pairs join in a WAGO 221 on each polarity before EXT: the two 221-413s on hand, one for the output + and one for the output −, each taking the two SBEC leads of its polarity and one short lead on to EXT; that short lead per pole is the one new piece of wire, ferrule-terminated at EXT; each 221-413 gets a keyed, marked pocket like the 221-420s, and the + and − blocks are never swapped); v1's cooling fans were sized for the SZBK07 and are kept only if task 7.4's thermal check needs them. The SZBK07 rows in the measurements table are removed or marked as v1-only. Task 2.5 now measures this part's lead lengths and gauges and the heatsink's potential (a meter from the plate to IN− and OUT−).

#### Layout rerun (task 3.3): built

Run on 2026-12-01, unattended, under the choices settled above. The stopped run's edit to `check.py` was kept (route boxes in the cover budget, a run's gauge and its conductors side by side in a bend, `check_route_space`). `mount.json` is the study: every held part, reserved zone, terminal and every run of "Cable routes" as a named box (166 bodies). `check.py` builds it with no held box, zone or route overlapping another except where `ROUTE_ZONES` or an inline part allows it, every held part and route box inside the cover's inside and under the lid (the USB-C access and cable zones reach outside: they apply with the cover off), every converter-lead and 12 AWG turn passing `bend_failures` (now also each box at least the wire's diameter thick across its turn), every route ending at exactly its terminals, and both USB-C ports' plug envelopes and cable zones present and long enough (`check_access` runs on the study once it names `USB_CABLE_BEND_R`) (`mise run cad` passes; the renders `images/footprint-study-top.png` and `-side.png` show held parts blue, the heavy runs red, the light runs yellow, the jumpers' and plugs' spaces green; the output run's junction box is hidden so the two 221-413s show). The heavy runs are drawn by hand; the light runs were found by a 1 mm grid search with a 2 × 2 mm section through the free space and re-exported as boxes (a scratch tool, not committed: `mount.json` is the source).

The layout, in the frame top's coordinates (+y forward), and why:
- **Plan and height.** `COVER_X` 70 (the plan grows by 8 mm across the flats; `COVER_DIAG` stays 104.82, so the corners are at r 78.2 and the corner faces 49.7 mm wide): inside the walls |x|, |y| ≤ 67.3 and |x| + |y| ≤ 101.0. The board's glass top at z 77.5 (`BOARD_TOP_Z`), the lid's underside at 79.1: about 0.3 mm lower than task 3.1's.
- **Servo converter on its long edge on the right** (x 29.5 to 51, y −39 to 34, 28 tall), heatsink plate towards the right wall. Output end forward, input end rearward. Standing it on edge narrows it to 21.5 mm and frees its top for the buck; its heatsink faces a channel to the right wall (`zone/servo-converter-air`, x 51.8 to 57.3). Lying flat it would need the air over its top, where nothing else could go.
- **The buck on a shelf over the converter** (z 59.55 to 77.55), pads at its two short ends with the wire exits above the converter's ends (the shelf is drawn in task 5.1). Nowhere on the deck had room for it once the panel, the converter and the Servo 2040 were placed.
- **Servo 2040 unturned at the front left** (x −40 to 22, y 17 to 59) on 4 mm standoffs, the IMU moved out from under it: EXT on its right edge faces the converter's output end, so the output takes one turn (`converter-to-ext`: forward from the output end in a box 11 mm wide for the two pairs side by side, then −x through its junction box into EXT). Its two pairs join per polarity in the two WAGO 221-413s (user, 2026-12-01: EXT takes one ferrule per pole), stacked one over the other in front of EXT (x 22 to 40.6, y 42 to 60.3; − at z 31, + at z 39.9) inside that junction box, which is the run's last box and holds the short lead per pole on to EXT; the output's folded spare has `zone/servo-converter-leads-out` above it. The blocks are inline parts of `converter-to-ext`; their pockets, keys and the + and − leads drawn apart are task 5.1's and 5.3's. Its USB-C faces the left wall, its plug and the cable's bend reserved (`zone/access/s2040-usbc`, `-cable`). The servo leads come up through the deck over the front-left frame window (x −47.5 to −40.5, y 16.5 to 25.5) and over the plugs (`servo-leads`).
- **Waveshare board with its long axis along y on the left** (x −49 to 12, y −51 to 41.44), clear of the converter, J8 on its right edge (the jumpers' space x 1.2 to 7.8), the buttons and the TF slot on its left edge towards the left wall for the BOOT plunger, its USB-C on its front short edge (`zone/access/ws35-usbc`, `-cable`, above the servo leads).
- **Power panel on the rear wall** (face y −40.5, facing rearward), the switch on the left (x −40 to −17.8, rocker upright) and the inlet on the right (`INLET_CX` −9.75, mated plug in the rear tab). The switch's body (`KCD4_BODY_DEPTH`, assumed 25) is `held/kcd4-switch`; its 47 mm clear space is `zone/kcd4-clear`, which its own two runs may enter (`ROUTE_ZONES`; the spec's "Depth"). The inlet's + contact is the upper one.
- **Fuse and + splitter in line ahead of the inlet's + tail** (fuse y −18.3 to 16.7 at z 43.25, the + block's clamps facing it at y 17.7 on a shelf over the Servo 2040, z 45.15 to 60.9): `inlet-pos-to-fuse` and `fuse-to-plus` are straight, and `plus-to-switch` runs straight from the block back into the switch's clear space. The + block's shelf over the Servo 2040 is task 5.1's to draw.
- **− splitter behind the converter's input end** (x 12 to 41.8, y −58.3 to −40, clamps facing forward): the converter's black lead goes straight in; the inlet's negative turns twice to reach it (12 AWG, along the gap between the panel and the converter).
- **Switch to converter** (the converter's red lead, 14 AWG): out of the switch's back and across in front of the panel at z 39 to 43 (under the jumpers), down the gap, over the − block (z 45 to 52) and into the converter's input end: four turns, each passing at 14 AWG's radius.
- **Fans:** the inlet fan low on the right wall beside the converter's heatsink, the outlet fan high on the left wall (spec: "inlet low on one side and an outlet high on the opposite side, with the servo converter in the path"). The channel between them crosses under the board; task 7.4 draws it.
- **J6** on the Servo 2040's rear edge takes its wires from behind; the J8 link wires, the buck's negatives and output (through the Schottky's sleeve, x 23 to 29), the divider's sleeve (over the Servo 2040) and the I²C wires (from the IMU at x −64 to −44 and the pass-through over the rear-left window) reach their pins along separate 2 mm lanes. The 5 V feed's disconnect (x 13 to 21, y −20 to −12) is outside the board's footprint, reached from above.

Assumptions and conservative readings (each a named measurement where it sizes a part):
- The converter's leads are read as 14 AWG (`WIRE_14AWG_OD` 3.8, `WIRE_14AWG_BEND_R` 11.4); the output's two twisted pairs lie one over the other, each pair's + and − side by side in a bend's plane (`converter-to-ext`: `conductors=2`, its boxes 15.2 tall). The 221-413's outline is nominal (`WAGO_221_413_*`, measured in task 2.4a).
- The leads' spare length is folded and tied in `zone/servo-converter-leads-out` (over the junctions) and `zone/servo-converter-leads-in` (over the − block), sized by hand for the photos' 30 and 40 cm at the real 16–18 AWG; `SBEC_IN_LEAD_LENGTH` and `SBEC_OUT_LEAD_LENGTH` record those lengths and size nothing, and no check ties a store to its runs. Risk: task 2.5's lengths may need more room than these spaces give.
- The leads leave the middle of each short end at the heights drawn (`terminal/servo-converter/...`); EXT takes its wires from +x on the board's right edge at about 4 mm above the PCB (v1's reading); J6's wires leave its rear edge horizontally.
- The USB-C clearance uses the bulky plug of "Wiring constraints from the user": `USB_C_PLUG_*` now hold 13 × 9 × 40 (one set of names, read by the access check), and `USB_CABLE_BEND_R` 20 sizes the cable boxes beyond the plug.
- Light runs are reserved 2 × 2 mm in section with square corners; their wires are 22–26 AWG, and the bend radius is checked only where the spec asks for it (12 AWG) and for the converter's leads. Task 5.3 widens the lanes where a bundle needs it and rounds their corners.

Left to later tasks: the + block's shelf over the Servo 2040 and the buck's shelf over the converter (5.1); the board's holder (5.2) bridging the panel, the fuse and the + block, whose tops (61.2, 53.25, 60.9) leave 4.8 mm under the board's back; the BOOT plunger through the left wall (7.2); the air channel from the right wall's inlet fan, past the heatsink, under the board to the left wall's outlet fan (7.4), which no run now crosses only because the channel is not yet drawn.


#### What task group 5 found on the built rerun (2026-12-01): stopped

Recorded unattended before `mount.json` was changed (baseline `7be7e2f`). The held boxes, zones and routes were read from the built study (`info --json`), and each printed support that task 5.1 needs was tried as a box against them. Task 5.1 cannot be finished as written for two reasons.

**It depends on task 2.4a, which needs the blocks in hand.** The splitter check (task 4.3a) turns each `held/wago-221-420-…` round about its vertical axis and requires the turned block to meet a printed part, which is the pocket's key. The held blocks are plain boxes, and a box turned round is the same box. So no pocket can pass that check until the held block carries its lever side's shape. This record already assigns that shape to task 5.1 *after* task 2.4a has measured it ("The new checks (task group 4)", and "a rib or wall matched to the block's lever side, chosen once the block is measured"). The WAGO README also says that the model's levers must be checked against the parts in hand before a pocket relies on them. If the deck were built first, `mise run cad` would fail on the branch.

**The study leaves no room for some of the printed supports.** Task 3.3 reserved routes but no printed material. Measured against the built study:
- **+ splitter shelf.** The + block's underside is at z 45.15, and the Servo 2040's box top is at 44.85, so 0.3 mm is left for a shelf. Raising the block by about 2.6 mm (z 47.75 to 63.5) leaves 0.35 mm under `fans-supply/3`. That move needs `sense/6` and `sense/11` (z 61.85 to 63.85, which cross over the block) rerouted, and `plus/1`, `plus/4` and `fuse-to-plus/1` moved up. A path was found on paper but not built: from `sense/8`, along x at y 16 to 17.6, then along y at x 7 to 9 at z 49.85 to 51.85 into `sense/15`, which grows to x 9, with `sense/13` stopping at z 51.85. It keeps 0.05 mm off the jumpers' zone (y ≤ 15.82). The shelf's legs would stand left of the Servo 2040 (x −38 to −33, y 15.2 to 16.9, after the end-stop entry is narrowed to y ≤ 15) and right of it (x 22.3 to 24.3, y 33 to 41). Both columns are free.
- **Buck shelf.** The 2.7 mm gap between the converter's top (56.85) and the buck's underside (59.55) is where `buck-in-neg/2` and `buck-in-neg/3` (z 56.85 to 58.85) run under the buck's footprint. A shelf (z 57.15 to 59.5) is clear only once `buck-in-neg` is rerouted around the buck's rear end. Then a saddle over the converter can stand on two free columns: x 44.1 to 51.5 at y −41.3 to −39.3, and x 45.8 to 51.5 at y 34.3 to 36.3.
- **WAGO 221-413 junctions.** They are stacked 0.3 mm apart inside `converter-to-ext/2`, whose box starts at z 30.85. Any pocket wall at their height lies inside that route, which the spec forbids ("Cable routes"). The spec also requires each junction in "its own pocket". The two blocks must sit apart, each in a pocket outside the route's boxes. The front-right corner (x 41 to 60, y 42 to 60) is the candidate.
- **IMU pad.** `held/imu` is centred at (−54, −0.5), 54 mm from the body's centre, but the spec's "Sensor provisions" asks for at most 30 mm. The deck level is free at x −8 to 14, y −9 to 9, z 28.85 to 34, which fits the breakout with 15 mm to the converter. That move means redrawing the `i2c` route.
- **Servo converter's stops.** On its left there is room for a rib (x 28.15 to 29.45, y −38 to 7.9, z to 33.8), and at its front for a 2 mm lip under `converter-to-ext/1`. On its right the air channel starts 0.8 mm away. At its rear the − block is 1 mm away, with `minus-to-converter/1` between them. The rear stop and the right-hand retention would have to come from the buck saddle's rear leg and a cable tie through the deck.
- **Fuse tie point.** This one is solvable: a post from the deck at x −12 to −4, y 8.3 to 11.9, up to z 43.2, is clear of everything.
- **Lid posts.** Only four regions are clear from the deck to the lid for a Ø9 post: x −60, y 12 to 27; (−54, −39); x 3 to 6, y −60 to −57; and x 51 to 54, y 39 to 42. They are spread round the plan, so they are usable.
- **Servo 2040 standoffs.** The board's mounting-hole positions are not yet named measurements. They come from `hardware/pimoroni-servo2040/`'s drawing, and adding them means new entries in `measurements.json` and the README's table.

**For the user / next run:** task 5.1 waits for task 2.4a, which gives the 221-420's lever side and its shape for the held body, and for a layout pass (task 3.3 again, under "Freedom to redesign") that reserves the printed supports above as well as the routes: the raised + block with `sense` rerouted, `buck-in-neg` rerouted, the 221-413s apart, the IMU moved within 30 mm of the centre, and the converter's stops. Task 5.2 waits for `waveshare-bridge` task 8.1. Task 5.3's tie holes and slots go through the deck of task 5.1. Its sleeve check (the Schottky's and the divider's routes wide enough for their parts in heat-shrink) and its frame-clearance check (1.5 mm free under each tie hole and slot, on the frame top's model) do not exist yet and are added with it.

#### Group 5 stop settled (coordinator, 2026-12-01)

- **Keyed pockets from WAGO's model now.** The 221-420 pockets take their key from the committed STEP model (`hardware/wago-221-420/221-420_HI.stp`), whose lever side makes the block asymmetric: the key is a printed feature that only the lever side clears, so the turned block hits it and the splitter check can pass. The 221-413 pockets use WAGO's published 221-413 outline with its lever side (nominal, in the measurements table). Task 2.4a still checks both against the blocks in hand and may move the key; until then the pockets carry `FIT` clearance plus the polarity marking and colour, so a wrong block cannot go in even if the key is loose.
- **Supports are part of the layout.** Group 5 may move any held part of task 3.3's layout to make room for its printed supports (shelves, stops, pocket walls, standoffs): the layout is not frozen by 3.3. No route may pass where a support stands, and no junction or printed part sits inside a route; each 221-413 gets its own pocket outside the converter-to-EXT route, the route ending at its clamps.
- **The IMU pad may sit up to 60 mm from the body's centre** instead of 30 mm (the IMU is not fitted and `add-body-sensing` is suspended; a gyro reads the same anywhere on a rigid body, and the accelerometer's lever-arm error at 60 mm is small at the robot's angular rates and can be corrected from the pad's recorded offset). This change's spec delta changes the requirement's 30 mm to 60 mm with this reason, and the pad's position is recorded for `add-body-sensing`.
- **Do not stop for layout choices** (as "Layout choices settled"): pick, record why, build. Stop only for a fixed point no layout can meet, or for a measurement that no nominal value can stand in for.


#### Deck and holders (task group 5): built

Run on 2026-12-01, unattended, on task 3.3's study (baseline `a7c492a`), under "Group 5 stop settled". `mount.json` was regenerated from the study with the edits below and exported again (`export-script --check`: 326 features, 182 bodies, the same on replay); `finish.json` gives each new part its appearance and bed face. `check.py` builds five printed parts and every check passes.

**The parts** (all black):
- **`deck`**: the plate under the cover's outline (`COVER_X`, `COVER_DIAG`) with tabs to the ring's four inserts, a clear Ø3.4 hole at each of the frame top's eight inserts, counterbored 1.8 mm from the top at the four floor inserts (their screws lie under the Servo 2040 and the routes). On it: the Servo 2040's four Ø5 standoffs (4 mm, M2.5 pilots, from `S2040_HOLE_INSET`, a new reference measurement from Pimoroni's drawing); the IMU pad's two bosses (3 mm, M2 pilots, from `LSM6DSO_HOLE_SPACING`), the breakout raised onto them; the servo converter's side stops (a rib each side; its ends are stopped by the buck shelf's columns); the − splitter's pocket and key, the engraved `−` beside it, an engraved `+` beside the + holder's column, and two tie slots across its wires; the 221-413s' lower pocket walls with three pins for their shelf and an engraved `−`; the fuse's tie post under it, with a slot for a tie; the + holder's post (with a pin) and column; the lid's four posts and the power panel's two bosses, each with a declared M3 × 4.6 × 4.0 cavity (`zone/insert/lid-*`, `panel-*`); the panel's seat groove (2.4 mm panel + `FIT`, 0.8 mm deep, along the panel's line at y −40.5); the servo lead entry, the end-stop entry and the I²C pass-through through the deck; two tie slots at the ends of the Schottky diode's sleeve (the strap runs along the sleeve: the converter stands 0.3 mm from its other side).
- **`plus-holder`**: the + splitter's shelf over the Servo 2040 (2.4 mm, `FIT` above its box), the keyed pocket's walls up to the block's top, the divider's shelf with two tie slots (the strap along the divider) and the engraved `+`. Its left arm rests on the deck's post and takes its pin; its right arm is screwed (M3 self-tapping) into the deck's column. Printed on its shelf's underside.
- **`buck-shelf`**: a 2.35 mm plate between the converter's top (0.3 mm below) and the buck, on two columns down to the deck that stop the converter's ends; the buck's two M2.5 pilots from `XL4005_HOLE_INSET`; the rear column screwed from under the deck (a counterbore in the deck's bed face), the front one on a pin. Printed upside down.
- **`junction-shelf`**: the plate between the two stacked 221-413s with the upper one's pocket walls and an engraved `+`, on the deck's lower walls by three pins.
- **`spacer`**: four copies of one spacer (a component placed four times) under the deck at the floor inserts, Ø7 × 5.78 with a clear M3 hole, as v1.

**Layout moves** (allowed by "Supports are part of the layout"), each recorded in `mount.json`:
- **The + splitter rises 2.45 mm** onto its shelf (z 47.6 to 63.35; `fans-supply/3` passes 0.5 mm over it), with its four clamp terminals. `fuse-to-plus/1` and `plus-to-switch/1` grow in height to take the clamp's new height (single boxes: the 12 AWG wire slopes 2.45 mm along them, with no turn).
- **The sense lead** no longer crosses over the block (the old `sense/3`, `/4`, `/6`, `/7`, `/8`, `/9`, `/11` and `/14` are gone): `sense/16` runs from the block's clamp along its rear face to the right, filling the pocket's rear opening from z 48.9 to just over its walls (63.45), and `sense/17` runs forward to the divider, which moves 2 mm forward and up onto the holder's shelf (`sense/15` with it). `plus-to-buck/2` and `/3` stop at y 15.85, short of it.
- **`buck-in-neg`** runs round the buck's rear end at z 61.85 to 63.85 (`/4` to `/6`) instead of under it, where the shelf now is.
- **The 221-413s** each lie in a box of their own run (`converter-to-ext/2`, the − block on the deck, and `/3`, the + block on the shelf), each longest along y like `/1`, so neither meets `/1` at a turn; the shelf lies in the 2 mm between them. `zone/servo-converter-leads-out` rises with the + block.
- **The − pocket's front wall is notched** where `inlet-neg-to-minus/3`, `switch-to-converter/3` and `minus-to-converter/1` pass; the first and last are reserved up past the wall's top (z 44.7), so the notches have no roof (a roof would be a bridge longer than 3 mm). By the converter the wall is 0.7 mm thick (the block stands 1 mm from the converter there).
- **`zone/servo-converter-air`** starts 3 mm above the deck (z 31.85), over the converter's right-hand stop. Task 7.4's channel check decides whether the channel still serves.
- **The end-stop entry** moves right (x −32 to −24), clear of the + holder's post.
- **The bridge's TF slot** gets its envelope (`zone/access/ws35-tf`, required once printed parts exist; task 5.2's to confirm): on the left long edge at the front end, 24.65 from the board's centre (`WS35_TF_OFFSET`), the card drawn out 15.5 mm along −x at `WS35_TF_Z` below the glass. The rear end of that edge lies at the outlet fan (`held/fan-outlet`), so the TF slot takes the front end, and **the buttons the rear end** (task 7.2's plunger must clear the outlet fan there). `fans-return/1` drops to z 66 to 68, under the card's path, with a new `/5` up to the fans' terminal.
- **The lid's front-left post** stands at (−32, 63.15), Ø8.2, in front of the servo plugs: task 3.3's free column at x −60 is now the TF card's path.

**The splitter key.** WAGO's model (`hardware/wago-221-420/221-420_HI.stp`) is the same on its two lever faces, but its back edges on those faces are rounded (radius about 0.6 to 2 mm) while the entry face's edges are square. Each held block carries a 0.6 mm chamfer on its back-bottom edge (inside the model's rounding, so the held body still contains the block), and each pocket a 0.55 mm 45° rib along that edge, 23 and 21 mm long. The block turned round brings its square entry edge onto the rib, which the splitter check finds. The key is small (half a millimetre); task 2.4a checks the blocks in hand and may enlarge or move it. The engraved marks and the orange mark on the + block remain the main guard.

**The splitter wall check, with routes.** The + block's clamps face the fuse and the − block's face the converter, so each pocket's wall towards the other block is where its wires leave: the spec's "Cable routes" forbids a wall in those routes, and the check's lines (task 4.3a) leave through them. `check_splitters` now counts a line as separated when it crosses a printed part or leaves the block through a reserved route at its face (`through_route`: a route box holds the point where the line crosses the block's face, and not the line's start inside the block); a unit test shows an opening passing only when a route fills it at the blocks' faces, and failing for a route in the gap away from them or inside a block. `sense/16` therefore reaches the + block's face. Elsewhere the pockets' walls stand as high as their blocks.

**The 221-413s' pockets** locate each block front and back by walls; on its left the Servo 2040's edge (EXT) and on its right the converter's forward run, where its own wires pass, leave no room for a wall. The two blocks are alike and stacked, each in its own run's box, so no key can tell the + position from the − one; this departs from "Group 5 stop settled" (a keyed 221-413 pocket from WAGO's outline), and the spec delta's "What the mount holds" now asks of a junction's pocket only that it locates the block front and back between those two and is marked. Their polarity is marked (`+` on the shelf's front wall, `−` on the deck beside them).

**Markings and the sensor provisions.** The deck carries an engraved `+` beside the + holder's column as well as the holder's own, so both polarity marks are on the deck (spec: "Splitter polarity"). `check.py` adds the IMU pad's place to its checks (`check_sensor_provisions`: the breakout centred within 60 mm of the body's centre, its plan outline 10 mm from the converter's, resting on printed bosses in each end quarter of its length, and present once the mount has printed parts; unit-tested); the pass-through's and the end-stop entry's free space over the frame is task 5.3's frame-clearance check.

Assumptions and risks:
- **The buck's screws** are M2.5 self-tapping into 2.0 mm deep pilots in the 2.35 mm shelf (the converter's top is 0.3 mm below, and the buck's top 1.25 mm under the lid's budget): two to three threads, enough for a 20 g module, to confirm at the fit check. A shelf of more threads means lowering the converter or raising the lid.
- **The + holder's rear wall** is 0.65 mm thick for 14 mm over the fuse (the fuse holder stands 1 mm behind the block's clamps).
- **The spacers** under the floor inserts assume the frame top's floor is flat round each insert (v1's spacers, unchecked against the frame's model).
- **The panel's seat** (groove and bosses) fixes where task 6.1's panel stands: its foot in the groove and two screw flanges over the bosses at (3.5, −33.5) and (−47, −32.6).

Left open: task 5.2 waits for `waveshare-bridge` task 8.1 (and the board's hole check, task 2.3); task 5.3 (every route's tie holes and slots, with the new sleeve and frame-clearance checks) is not done in this run.

#### Cooling: no fans in the layout (user, 2026-12-01)

With the SZBK07 gone, the mount is passively ventilated: an inlet low on one side, an outlet high on the other, the SBEC's heatsink plate facing the air path and touching no printed part. No fan is placed on the deck and no fan wiring is routed. The cover keeps a provision for one 30 × 30 × 10 mm fan in a wall (screw holes and a grille, on the air path), unused unless task 7.4's thermal check fails without a fan. Estimate behind it (not measured): the servo current is capped at 6 A sustained by protection, so the SBEC delivers at most about 36 W at 6 V and loses about 2–4 W at 90–94 % efficiency; the XL4005-M loses under 1 W; the heatsink plate is expected around 60–75 °C at a 25 °C room. v1's fan holders and fan constants are dropped from the deck.


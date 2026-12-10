# Parametric reference parts

Parametric MitCad designs of the reference printed parts that Spooder is built from, written as committed MitCad command scripts from named, measured dimensions. Each part carries named mount frames at the places it mates by, and its material. The build replays the scripts in the pinned MitCad and checks the designs.

The reference folders (`hardware/aecert-hexapod-v1/`, `hardware/lilygo-t-display/`) stay unchanged. The STLs of `hardware/aecert-hexapod-v1/` remain the print files and the names the build finds parts by. Nothing here is printed: the designs are for CAD, measuring and mating Spooder's own parts.

**The scripts are the only committed source.** Nothing the build makes is committed: the designs, the per-part designs and anything exported from them are written under `build/cad/` (git-ignored). A consumer that needs geometry exports it into `build/` when it runs.

## Layout

```text
hardware/parametric-reference-parts/
  README.md            this file
  build.py, build.py.lock   the build and its tests (below), its pinned dependencies
  discovery.py         the script contract: finding the sources, groups and parts, and the scan
  part_checks.py       the frame and material checks
  comparisons.py       the README comparisons (the coxa link geometry, the frame figures)
  test_build.py        the unit tests (build.py --test); no test runs MitCad
  testdata/            recorded MitCad 0.77.0 output the tests run on
  aecert-hexapod-v1/   a source: Aecert's Hexapod V1
    README.md          the source, its commit and licence, a parts table per group, a frame table per part
    <group>.json       a group script: the group's design (frame, coxa, femur, feet, tibia)
    finish/<group>.json   the group's finish script: its materials
    checks/<group>.json   the group's check script: its parametric checks
    step/              the frozen STEP files (see "The frozen STEP files")
```

## The script contract

A **source** is a folder here named after a reference folder (`hardware/<source>/stl/`), or holding a `finish/` or a `checks/` folder. A **group** is one MitCad design, and has three scripts, each a JSON array of MitCad commands:

| Script | What it holds | How the build runs it |
|---|---|---|
| `<source>/<group>.json`, the group script | the group's parameters (each with a comment saying how it was measured), sketches, features, components and mount frames | `mitcad cli run` on an empty design, saving the model design |
| `<source>/finish/<group>.json`, the finish script | the materials: `create_appearance`, `create_material` and `set_body_material` only | on a copy of the model design, saving the group design |
| `<source>/checks/<group>.json`, the check script | `set_parameter` steps and expectations: every part by its own `body` expectation, the parametric behaviour, the README's figures | on a copy of the group design |

A **part** is a component that a group script creates (`create_component`), named exactly as a reference STL without `.stl`, such as `Frame Top`. It holds one body of the same name, in the STL's own coordinates (the component at the identity). Every component a group script creates must be a part, and each part is declared once across all sources. A group's shared dimensions (the feet's flexure, the tibia plates' outline) are design parameters that every part of the group uses.

Each group script must have its finish and its check script, and each of those its group script. Before MitCad runs anything, `discovery.py` scans every script and fails, naming the script and the step index, on:

- a command in a group script that is not one `export-script` writes (`GROUP_COMMANDS`: parameters and their groups, units, components and `copy_occurrence`, `add_feature`, renames, timeline groups and `set_marker`, visibility and suppression).
- a command or feature type, in any letter case, at any depth and also after a `<namespace>.` prefix (`sketch.import_points`), that reads a file, inserts or links a design, pastes, converts a mesh or makes a base feature (`import_file`, `insert_component`, `mesh_convert`, every `import_*`, `mesh_*`, `insert_*`, `paste_*` and `link_*`, `paste`, `base`, `derived_part`).
- a command that writes a file, or a file named, in a group or a check script.
- a fixed reference: a sketch plane, feature placement or frame written as coordinates (`{"origin", "normal"}`, `{"point"}`, a `fixed` definition) rather than on the model's geometry, and a `frame_override` with an `origin` (frames take their origins from geometry).
- a command in a finish script other than `create_appearance`, `create_material` and `set_body_material`.
- a JSON file that no group would build, so no script is passed over.

So a part cannot be made from its mesh by mistake or habit: it is modelled from features (sketches, extrusions, holes, chamfers, fillets). Deliberately obfuscated scripts are left to review.

## Adding a part

1. Measure the STL (sections, probes, circle fits) in its own coordinates, and record how each value was measured.
2. In the group's script, add the part's component, named after its STL, with its parameters (each with a `comment` naming its measurement), its sketches (each fully constrained, dof 0, on the model's planes or faces), its features and its mount frames. A new group needs a new group script with its finish and check scripts.
3. Add the part's body to the finish script with `set_body_material`: PETG Orange for an accent part, PETG Black otherwise (`part_checks.ACCENT_PARTS`).
4. Add any parametric check the part needs to the group's check script. A `body` expectation for the part is optional: it makes the check script name the part if its component is removed, which the README's parts table check also catches.
5. Add the part to its group's parts table in the source README, its frame table under "Mount frames", and a line to `CHANGELOG.md`.
6. Run `mise run cad-reference` until it passes.

There is no registry of parts: the build finds them by their components' names.

## Editing in MitCad

Interactive work edits a built design and writes the script back:

1. Run `mise run cad-reference`, which writes the model design `build/cad/models/<group>.mitcad`.
2. Open that design in MitCad 0.77.0 (the GUI, or the MCP server with the app running) and edit it. Keep every sketch at dof 0, and place sketches and frames on the model's geometry.
3. Write the script back with `"$(tools/mitcad.sh)" cli export-script build/cad/models/<group>.mitcad hardware/parametric-reference-parts/<source>/<group>.json` from the repository root. The export ends with its own expectations of each body's volume and face count, which stay as the regression baseline.
4. Put any material or appearance change into the finish script by hand: `export-script` omits materials and appearances.
5. Run `mise run cad-reference` again, and commit the scripts.

## What the build checks

Each check fails the build naming the script, the design, the part or the frame:

- **Contract:** the scan above, before MitCad runs.
- **Round trip:** `export-script <model design> build/cad/replay/<group>.json --check` (a scratch file, never the committed script) exits 0 and prints no line starting with `Omitted` or `Skipped`.
- **Timeline:** in the group design, every part's component at the identity, no other component, no `base` feature, every feature computed and every sketch at dof 0 (`info --json`).
- **Check scripts:** each group's check script passes on a copy of the group design, so a part whose component is removed, or a parametric behaviour that breaks (the femur's axis-to-axis length, the feet's shared flexure, the tibia plates' shared outline), fails.
- **Comparisons:** the figures that `hardware/aecert-hexapod-v1/README.md` records about the frame group and the coxa link, measured on the built design's faces, against the record and the source README's coxa table, to 0.01 mm (`comparisons.py`).
- **Per-part designs:** each part saved as `build/cad/parts/<name>.mitcad` (`save_component_as_design`, on a copy of the group design), with the same timeline checks. A frozen copy of a reference outside the component (Foot Right's copy of Foot Left) is allowed only as a hidden body.
- **Frames:** each part's mount frames, read through MitCad's headless MCP server (`mount_frames`) on the group design and on the per-part design, match the source README's frame table: every frame in the table and every row on the part, each mount's joint kind, no frame on a fixed reference, and, while `hardware/spooder-assembly/geometry.py` exists, each frame against the row's `geometry.py` expression (origin within 10⁻⁶ mm, each axis within 10⁻⁹). The frames `geometry.py` requires must all exist. Foot Right's `foot` must lie on its screw hole's axis.
- **Materials:** each part's visible body is PETG Black or PETG Orange, by the accent set, with density 1.27 g/cm³ and its base colour (`filament_black`'s `#1f2022`, or `#e2551d`), on the group design and on the per-part design.

Only when every check has passed does the build write `build/cad/parts/sources.json`, the SHA-256 of each committed group and finish script the designs were built from. A consumer compares it with the committed scripts, so it never reads designs that are stale or from a failed build.

## MitCad version

The build runs MitCad **0.77.0**, the AppImage that `tools/mitcad.sh` pins by version, URL and SHA-256 and fetches into `build/tools/`. The build stops before anything else runs when `tools/mitcad.sh` fails or reports another version. A newer MitCad is a reviewed pin change in `tools/mitcad.sh`.

## Running the build

From the repository root, `mise run cad-reference` resolves MitCad (`tools/mitcad.sh`), runs the unit tests, then the build. It is a verification gate when this folder changes. From this folder:

```sh
uv run --locked --quiet --script build.py --test   # the unit tests; no MitCad
uv run --locked --quiet --script build.py          # build and check every group
```

There is no separate check mode: the build publishes nothing, so every run is a check. At the start it clears its own folders under `build/cad/` and, in `build/cad/parts/`, the stamp and every design named after a reference STL (other files there stay). It writes nothing outside `build/` and no committed file, and it exits non-zero naming every failure. A run leaves `git status` clean.

The build's Python has no third-party dependency. Python is pinned inline in `build.py` and locked in `build.py.lock` (`uv lock --script build.py` after a reviewed change).

CI does not run `mise run cad-reference`, as it does not run `mise run cad`.

## The frozen STEP files

`aecert-hexapod-v1/step/` holds the 19 STEP files that the retired build123d models last wrote. The build no longer writes or checks them. They stay only because the assembly guide (`mise run assembly-page`) reads 16 of them, until `mitcad-assembly` switches the guide to exports made when it runs and deletes the folder. **A later edit of a part does not reach its STEP file**, so the guide shows each part as it was ported.

## Retired: the build123d models and the STL gates

Until the change `mitcad-reference-parts`, each part was a build123d model, checked against its STL by gates (volume, two-way surface deviation, bounding box), exported as STEP and import-checked in FreeCAD and solidcraft. The port to MitCad compared each part once with its build123d model's STEP file (volume within 0.1 %, maximum deviation within 0.01 mm). The build123d models, the gates, the chord-error measurement and the import checks were then removed. They remain in the version history before that change. The tag `v1.0.0` holds the frame, coxa, femur and feet models with the gates of that time, but not the tibia models or the later gate fix.

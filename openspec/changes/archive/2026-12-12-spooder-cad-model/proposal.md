## Why

The user wants the robot as one parametric MitCad model: the parts that existed only as STLs, rebuilt top-down and assembled, so that later refinements (screw holes, insert seats, and eventually changes to the whole hexapod) are made in one place (user decision, 2026-12-11). The model follows the modelling rules of VeryADR ADR 0148 (Proposed) and its topic "Top-Down CAD Modelling", as adopted in `top-down-cad-scaffold`: a one-way reference graph, parameter sources, scaffold models with no production parts, parts that derive scaffold geometry, library parts entering at the top, an assembly that only places and moves, and one document until design freeze.

The user also decided how it is built: several agents work in the same live MitCad application through its MCP server, in one document. The earlier plans built the same result through script generators, headless replay gates and test suites, and the user rejected that weight for a one-time job.

This change delivers what `top-down-cad-scaffold` (changes 1 to 3 of its plan) and `mitcad-assembly` planned, as one document authored live. It does not include the firmware-constant check of `top-down-cad-scaffold`.

## What Changes

- **One document, `hardware/spooder-cad/spooder.mitcad`,** authored in the user's MitCad 0.85.0 application through its MCP server, saved and committed. Its exported command script, `hardware/spooder-cad/spooder.json`, is committed beside it so that a change shows as text in review.
- **Parameter sources:** design-wide parameter groups `robot`, `frame_interface`, `fasteners`, `MG996R` and `Pose`, with the drafts' names and values (`top-down-cad-scaffold` design, D5).
- **Top scaffold** (body frame, the `frame_top` frame, Frame Top's plate as a rough solid, the six pivots and `leg_N` frames, the leg mount hole pairs) and **leg scaffold** (in the leg frame: the coxa, femur and knee axes, the foot tip, the MG996R envelope and shaft offset, the bore pairs). Scaffold components hold no production part.
- **Library parts at the top:** the MG996R from its vendor STEP, and the electronics mount from its committed `step/` files and `layout.json`, as a placeholder until the mount is rebuilt on the scaffold.
- **The 19 Aecert parts rebuilt in the document,** one component each, every shared dimension taken from the scaffold by `derive` or from a parameter, the rest from the reference parts' scripts. Each part keeps its mount frame names and its PETG material.
- **The assembly** places occurrences of the parts and the library parts, joins them by their mount frames, and drives each leg's three revolute joints by the 18 `Pose` parameters. It creates no geometry.
- **Checks, run once through MCP queries and recorded** in `hardware/spooder-cad/README.md` with the date: each part against its reference design, the feet at the default pose, agreement with the FreeCAD placements, interference, the pose, the reference graph, and `export-script --check`.

**Non-goals:**
- the firmware-constant check and `robot-dimensions` (`top-down-cad-scaffold`, D7);
- rebuilding the electronics mount and the electronics scaffold;
- a `mise` task, CI or headless gate for the model, and the MitCad pin of the headless builds;
- the assembly guide, the FreeCAD assembly and the reference parts' designs, which stay as they are;
- run-time geometry on the bridge's SD card.

## Capabilities

### New Capabilities

- `robot-cad-model`: the robot as one top-down MitCad document: its parameter sources, scaffolds, library parts, part models and assembly, its reference rules, how it is authored and saved, and its recorded checks.

### Modified Capabilities

None.

## Impact

- **New:** `hardware/spooder-cad/` with `spooder.mitcad`, `spooder.json` and `README.md` (the graph, the parameters, opening and editing, the recorded checks).
- **Changed:** `CLAUDE.md` (the layout entry), `CHANGELOG.md`.
- **Superseded when this change lands:** `top-down-cad-scaffold` and `mitcad-assembly`. Withdrawing them is a separate decision for the user.
- **Tooling:** the MitCad 0.85.0 application, and its AppImage for `export-script --check`. The headless builds stay on 0.77.0.
- **Risk: low.** No firmware, gate or build changes.

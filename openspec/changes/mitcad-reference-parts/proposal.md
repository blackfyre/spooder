## Why

The user has decided (2026-11-30) that Spooder's robot CAD is parametric in MitCad all the way: native parametric parts, MitCad-native mates and a live pose. The whole-robot assembly (`mitcad-assembly`) can only mate parts by named frames if the parts themselves are MitCad designs. Today the parametric reference parts, the tibia group's included (landed with `parametric-tibia-group`), are build123d solids exported as STEP, which MitCad imports as bodies without history.

## What Changes

- **The reference parts become MitCad designs.** Each group of Aecert's parts (frame, coxa, femur, feet, tibia) is one MitCad design, built by replaying a committed JSON command script with the pinned MitCad. Each part is a component of its group's design. The named, sourced dimensions become named parameters, every sketch is fully constrained (dof 0), and features are placed on faces, planes and construction geometry so that they follow the model. A group's shared dimensions (the feet's flexure, the tibia plates' outline) are parameters of the group's design, so changing one changes every part that uses it.
- **Every part the assembly places is covered**, the tibia group included: Tibia Left, Tibia Right and Tibia Support are ported from the build123d models that `parametric-tibia-group` landed (archived 2026-11-30).
- **Named mount frames on every part.** Each part carries MitCad mount frames (joint origins with a `mount`), named by what mates there (`cradle`, `seat`, `horn`, `knee` …), on its parametric geometry. The assembly mates parts by these frames, never by topological face names.
- **Materials travel with the parts.** Each part's body is made of PETG Black or PETG Orange, Spooder's colour scheme, so that the assembly's linked parts show them.
- **The gates against the STLs are kept, with the same tolerances,** and run on the MitCad export: each part is exported as STEP, read back, and checked against its reference STL for one valid closed solid, volume, two-way surface deviation and bounding box. The deviation gate meshes the part at an absolute chordal tolerance.
- **The build123d models are retired** once each MitCad part passes the gates and matches its build123d model. Two parametric sources of one part would drift, and the STL, not the build123d model, is the reference the gates measure.
- **The parametric tests become MitCad checks**: scripts that change a parameter on the built design and expect the dependent geometry to follow (the femur's axis-to-axis length, the feet's flexure, the tibia plates' shared outline, the coxa comparison).
- **Import checks:** the STEP files are re-read by the gates' own reader (build123d, as the assembly guide reads them) and by solidcraft-cli. **BREAKING (tooling):** the FreeCAD import check is removed. FreeCAD's only remaining consumer, the FreeCAD assembly (`hardware/spooder-assembly/assembly.py`), loads 16 of the 19 STEP files in its own build (the tibia parts from their STLs), so `mise run cad-assembly` gates those MitCad exports in FreeCAD until `mitcad-assembly` retires it. No FreeCAD consumer reads the three tibia STEP files.
- **MitCad is pinned** through the shared `tools/mitcad.sh` (0.77.0, by release URL and SHA-256) that `electronics-mount-v2` adds. `mise run cad-reference` now needs MitCad and stays outside CI.

**Non-goals:**
- the plates (Leg Parts A, Leg Parts B, Foot Left Right) and the LilyGO case shell;
- the MG996R servo, which is a vendor model (`hardware/mg996r/`), not a reference part (`mitcad-assembly` wraps it);
- the assembly itself (`mitcad-assembly`);
- Spooder's own printed parts (`electronics-mount-v2`).

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `parametric-reference-parts`: the parts are MitCad designs from committed scripts instead of build123d code; the part contract, discovery, gates input, export, import checks and documentation change; each group requirement names its MitCad checks; the tibia group joins; parts carry named mount frames and materials.

## Impact

- **New:** `hardware/parametric-reference-parts/aecert-hexapod-v1/` group scripts (`frame.json`, `coxa.json`, `femur.json`, `feet.json`, `tibia.json`) and their checks (`checks/<group>.json`); `aecert-hexapod-v1/exceptions.json` (the gate exceptions, empty for now); the regenerated `step/` files, now MitCad exports; the frame table in the source README.
- **Rewritten:** `build.py` (run MitCad, export, gate, publish), `discovery.py` (the script contract), `export.py`, `import_check.py` (build123d and solidcraft), `test_build.py`, both READMEs.
- **Removed:** `aecert-hexapod-v1/parts/` (every build123d part file and helper), `test_coxa.py`, `test_femur.py`, `test_feet.py`, `test_tibia.py`, `freecad_import.py`.
- **Kept:** `gates.py` (with the absolute-deflection mesh), `chord_error.py`, the reference STLs, build123d and trimesh as the gates' reader and measurer.
- **Changed:** `mise.toml` (`cad-reference` resolves MitCad first), `CLAUDE.md` (layout entry and the `cad-reference` gate), `.claude/skills/spooder-printed-parts` (where reference parts are modelled), `REVIEW.md` (the `discovery.py` bug class), `CHANGELOG.md`; `docs/assembly/index.html` regenerated and accepted by a reviewed visual diff (before and after screenshots of every guide stage).
- **Consumers:** the STEP file names and their coordinates are unchanged, so `tools/assembly-page/` keeps working (its page's outlines may move where a part differs from its old STEP, within the 0.01 mm porting oracle or by a difference its README records; the regenerated page is accepted by the reviewed visual diff); `mitcad-assembly` links the per-part designs this build writes to `build/cad/parts/`.
- **Dependencies:** MitCad 0.77.0 (shared pin, from `electronics-mount-v2`); FreeCAD dropped from this folder.
- **Sequencing:** after `parametric-tibia-group` (landed) and the `tools/mitcad.sh` pin from `electronics-mount-v2` (on `main`); before `mitcad-assembly`.
- **Risk: high.** `tools/risk-tier.sh` rates any change to `mise.toml` high, and this change edits the `cad-reference` task there. Nothing runs on the robot, and a wrong port shows as a failed gate against the STL or a failed check.

## Why

The user has decided (2026-11-30) that Spooder's robot CAD is parametric in MitCad all the way: native parametric parts, MitCad-native mates and a live pose. The whole-robot assembly (`mitcad-assembly`) can only mate parts by named frames if the parts themselves are MitCad designs. Today the parametric reference parts, the tibia group's included (landed with `parametric-tibia-group`), are build123d solids exported as STEP, which MitCad imports as bodies without history.

## What Changes

- **The reference parts become MitCad designs.** Each group of Aecert's parts (frame, coxa, femur, feet, tibia) is one MitCad design, built by replaying a committed JSON command script with the pinned MitCad. Each part is a component of its group's design. The named, sourced dimensions become named parameters, every sketch is fully constrained (dof 0), and features are placed on faces, planes and construction geometry so that they follow the model. A group's shared dimensions (the feet's flexure, the tibia plates' outline) are parameters of the group's design, so changing one changes every part that uses it.
- **Every part the assembly places is covered**, the tibia group included: Tibia Left, Tibia Right and Tibia Support are ported from the build123d models that `parametric-tibia-group` landed (archived 2026-11-30).
- **Named mount frames on every part.** Each part carries MitCad mount frames (joint origins with a `mount`), named by what mates there (`cradle`, `seat`, `horn`, `knee` …), on its parametric geometry. The assembly mates parts by these frames, never by topological face names.
- **Materials travel with the parts.** Each part's body is made of PETG Black or PETG Orange, Spooder's colour scheme, so that the assembly's linked parts show them. Each group's materials live in a committed finish script (`finish/<group>.json`), applied after the group script and outside the round trip, as the electronics mount's `finish.json` does, because MitCad's script export omits materials.
- **The MitCad scripts are the only committed source; nothing exported is committed** (user decision, 2026-12-10). The build writes no STEP file and commits nothing it exports. Where geometry is needed (the per-part designs `mitcad-assembly` links), the build writes it to `build/` (git-ignored).
- **The STL gates are dropped** (user decision, 2026-12-10): the parts are no longer compared with Aecert's STLs on any build; the MitCad models are trusted. For porting safety only, each MitCad part is compared once, during the port, with its build123d model's committed STEP file (volume within 0.1 %, maximum deviation within 0.01 mm), as an acceptance recorded in design.md, not a lasting gate.
- **The build123d models are retired** once each MitCad part passes that acceptance. Two parametric sources of one part would drift.
- **The parametric tests become MitCad checks**: scripts that change a parameter on the built design and expect the dependent geometry to follow (the femur's axis-to-axis length, the feet's flexure, the tibia plates' shared outline, the coxa comparison).
- **The committed STEP files are frozen.** The 19 files in `aecert-hexapod-v1/step/` stay as the build123d models wrote them, no longer regenerated or checked, because the assembly guide (`mise run assembly-page`) reads 16 of them. (The FreeCAD assembly's sources name the same 16, but `electronics-mount-v2` retired its build, `mise run cad-assembly`.) `mitcad-assembly` deletes them once the guide no longer reads them. **BREAKING (tooling):** the STEP export, the import checks (FreeCAD and solidcraft) and the gates against the STLs are removed.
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

- `parametric-reference-parts`: the parts are MitCad designs from committed scripts instead of build123d code; the part contract, discovery and documentation change; the STL gates, the STEP export and the import checks are removed; no exported geometry is committed; each group requirement names its MitCad checks; the tibia group joins; parts carry named mount frames and materials.

## Impact

- **New:** `hardware/parametric-reference-parts/aecert-hexapod-v1/` group scripts (`frame.json`, `coxa.json`, `femur.json`, `feet.json`, `tibia.json`), their finish scripts (`finish/<group>.json`) and their checks (`checks/<group>.json`); the frame table in the source README.
- **Rewritten:** `build.py` (run MitCad, round trip, finish, checks, per-part designs; no export), `discovery.py` (the script contract), `test_build.py`, both READMEs.
- **Removed:** `aecert-hexapod-v1/parts/` (every build123d part file and helper), `test_coxa.py`, `test_femur.py`, `test_feet.py`, `test_tibia.py`, `gates.py`, `chord_error.py`, `export.py`, `import_check.py`, `freecad_import.py`; build123d, numpy, trimesh and rtree from `build.py`'s inline pins.
- **Kept unchanged:** the reference STLs; the 19 STEP files in `aecert-hexapod-v1/step/`, frozen.
- **Changed:** `mise.toml` (`cad-reference` resolves MitCad first, and its description), `CLAUDE.md` (layout entry and the `cad-reference` command and gate), `.claude/skills/spooder-printed-parts` (where reference parts are modelled), `REVIEW.md` (the `discovery.py` bug class), `CHANGELOG.md`.
- **Consumers:** `tools/assembly-page/` keeps reading the frozen STEP files, so `docs/assembly/index.html` does not change; `mitcad-assembly` links the per-part designs this build writes to `build/cad/parts/` (with their source stamp, `sources.json`), switches the guide to temporary exports and then deletes the frozen STEP files.
- **Dependencies:** MitCad 0.77.0 (shared pin, from `electronics-mount-v2`); FreeCAD, build123d and trimesh dropped from this folder.
- **Sequencing:** after `parametric-tibia-group` (landed) and the `tools/mitcad.sh` pin from `electronics-mount-v2` (on `main`); before `mitcad-assembly`.
- **Risk: high.** `tools/risk-tier.sh` rates any change to `mise.toml` high, and this change edits the `cad-reference` task there. Nothing runs on the robot, and a wrong port shows as a failed porting acceptance or a failed check.

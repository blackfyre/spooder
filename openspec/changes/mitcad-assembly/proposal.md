## Why

The user has decided that Spooder's parametric CAD work is done in MitCad, and (2026-11-30) that the MitCad assembly must be properly parametric all the way: native parametric parts, MitCad-native mates and a live pose. The whole-robot assembly (`hardware/spooder-assembly/`) is still a FreeCAD document, built by driving FreeCAD's GUI under `xvfb-run` from placements computed in Python (`geometry.py`). With the reference parts ported to MitCad designs with named mount frames (`mitcad-reference-parts`), the assembly can mate them in MitCad itself, so that a changed part dimension or a changed pose parameter moves the robot in MitCad.

## What Changes

- **The assembly is a MitCad design of linked native parts.** `mise run cad-assembly` replays the committed script `hardware/spooder-assembly/spooder.json` with the pinned MitCad and writes `build/cad/spooder.mitcad`. It links each part's design from `build/cad/parts/` (written by `mitcad-reference-parts`' build), places each part once per use by occurrences, and mates them by their named mount frames.
- **MitCad owns the placements.** Every placement comes from MitCad's joints between named frames: rigid joints within each group (Fixed, Coxa, Femur, Tibia), and per leg a rigid joint to the frame and three revolute joints, each driven by its `Pose` parameter. `geometry.py` is no longer the placement source: after a one-time acceptance check that the MitCad tree reproduces it, it is removed with its tests, as is `finish.py`.
- **No fallback to fixed transforms.** If the joints cannot reproduce today's placements or do not follow the parameters, the change blocks and the evidence is surfaced to the user. The only fixed transforms are the electronics mount's published copy placements from its `layout.json`, inside a mount component that is itself mated to the frame.
- **The `Pose` spreadsheet becomes MitCad parameters:** `leg0_coxa` … `leg5_tibia`, in degrees, in a `Pose` parameter group, each driving its revolute joint. Their defaults are MitCad expressions of the stance (190 mm out, 120 mm below the pivot) and the link lengths, rounded to 0.01°.
- **The script is generated from a mate table, not from placement maths.** `generate.py` turns a committed mate table (which part goes where, by which frames, which parameter drives which joint) and the mount's `layout.json` into `spooder.json`, resolving frame names to MitCad's feature ids. It computes no transform. The committed script is checked for freshness. MitCad's `export-script` cannot round-trip a design with linked components, so lasting edits go into the mate table, not the GUI.
- **The assembly guide reads the design's placements, not `geometry.py`.** The build exports, after every check passes, `hardware/spooder-assembly/placements.json`: each placed part's transform at the default pose, the Pose values, the robot's named lengths and the legs' pivot frames, read from the built design, with the digest of the `spooder.json` it came from. It is committed; `tools/assembly-page/` reads only it, the parts' STEP files and the mount's `layout.json`, so the guide still builds on CI without MitCad. `cad-assembly` fails when the committed export differs from the design, and `assembly-page` fails when its digest does not match the committed script.
- **The checks are kept, re-based on MitCad:** every source part one valid solid; placements: the default-pose foot positions, and once, the acceptance against `geometry.py` to 10⁻⁶ mm at the default pose and a changed pose; no interference beyond the bounded servo fits (the bounds move from `geometry.py` to a committed table); every printed part PETG Black or PETG Orange; the Home view. Query answers come from MitCad's headless MCP server.
- **Colours: black and orange for the whole robot.** The reference parts carry their materials from their own designs (`mitcad-reference-parts`); the servo design shows the servo colour; the mount's parts take the materials of their `layout.json` colours.
- **The electronics mount comes from `electronics-mount-v2`, which lands first:** its `step/` files and `layout.json` (schema 1), as before.
- **MitCad is pinned:** the 0.77.0 AppImage by its release URL and SHA-256, through the shared `tools/mitcad.sh` that `electronics-mount-v2` adds, with a version check before every use. The user waived the seven-day wait for this release.
- **BREAKING (tooling):** `spooder.FCStd` is no longer produced; opening the assembly needs MitCad 0.77.0; the FreeCAD material cards, `assembly.py`, `geometry.py` and `finish.py` are removed.

**Non-goals:**
- porting the v1 electronics mount;
- changing any measured value or the assembly reading for the femur and the tibia;
- the assembly guide's colours and wiring figure (`electronics-mount-v2`, its tasks 8.2 and 9);
- checking poses other than the default for collisions, or modelling joint limits;
- the reference parts and their import checks (`mitcad-reference-parts`).

## Capabilities

### New Capabilities

- `robot-assembly`: the whole-robot assembly as a MitCad design: the linked parts it places, the mates by named frames and the joint chain, the script and its mate table, the `Pose` parameters and their default, the placement export for the guide, the checks, the materials and colours, the Home view, the MitCad pin and the build command. The FreeCAD assembly never had a spec.

### Modified Capabilities

None. The assembly guide's requirement that its figures come from "the parts and placements of `hardware/spooder-assembly/`" still holds: the placements are now the committed export in that folder. The reference parts' import checks move in `mitcad-reference-parts`.

## Impact

- **Rewritten:** `hardware/spooder-assembly/build.py` (resolve MitCad, freshness, run, check, export placements, render, publish), `README.md`.
- **New in `hardware/spooder-assembly/`:**
  - `mates.json`: the mate table;
  - `generate.py` and `spooder.json` (generated, committed);
  - `servo.json`: the MG996R wrapped as a design with its frames and colour;
  - `overlaps.json`: the expected servo-fit overlaps with their bounds;
  - `check.py`: the checks that read the design;
  - `placements.json`: the placement export (generated, committed);
  - `test_generate.py`, `test_check.py`.
- **Removed:** `assembly.py`, `geometry.py`, `test_geometry.py`, `finish.py`, `test_finish.py`, `materials/` (both `.FCMat` cards), `build.py.lock` (the build no longer needs build123d).
- **Changed:**
  - `tools/assembly-page/extract.py` and `solve.py`: placements from `placements.json` instead of `geometry.py`; the digest check;
  - `mise.toml`: `cad-assembly` added back, building in MitCad;
  - `.gitignore` (drop `spooder.FCStd`);
  - `CLAUDE.md` (the `cad-assembly` command and gate entry, the layout entry) and `tools/CLAUDE.md`;
  - `CHANGELOG.md`.
- **Shared with `electronics-mount-v2`, which lands first:** `tools/mitcad.sh`; the mount's `step/` and `layout.json` (schema 1).
- **Depends on `mitcad-reference-parts`:** the per-part designs in `build/cad/parts/` with their mount frames and materials.
- **Dependencies:** MitCad 0.77.0 (pinned by SHA-256) added; FreeCAD (unpinned) and build123d dropped from the assembly; build123d stays for the guide and the reference parts' gates.
- **Sequencing:** after `electronics-mount-v2` and `mitcad-reference-parts`.
- **Risk: low.** No firmware or hardware behaviour changes. A wrong mate shows as a failed check or a misplaced part in an uncommitted design; the committed placement export makes any placement change visible in review.

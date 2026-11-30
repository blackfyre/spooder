## Why

The user has decided that Spooder's parametric CAD work is done in MitCad. The whole-robot assembly (`hardware/spooder-assembly/`) is still a FreeCAD document, built by driving FreeCAD's GUI under `xvfb-run`, and the v2 electronics mount (`electronics-mount-v2`) is being built in MitCad. Porting the assembly makes MitCad the one CAD tool that builds, checks and opens the robot, and retires FreeCAD from the repository.

## What Changes

- **The assembly is built in MitCad.** `mise run cad-assembly` replays a JSON command script with `mitcad cli run` and saves `hardware/spooder-assembly/spooder.mitcad` (git-ignored, as `spooder.FCStd` is now). FreeCAD, `xvfb-run` and the FreeCAD GUI script (`assembly.py`) go.
- **The placement maths stays in Python.** `geometry.py` stays the one source of every placement, the joint chain and the default pose. The assembly guide (`tools/assembly-page/`) also uses it, and it never reads the FreeCAD document. A new plain-Python generator turns `geometry.py` and `finish.py` into the script `spooder.json`. The script is committed, and a gate fails when it is stale. MitCad does no placement maths of its own beyond composing the transforms and driving the joints.
- **The `Pose` spreadsheet becomes MitCad parameters:** `leg0_coxa` to `leg5_tibia`, in degrees, in a `Pose` parameter group. Each drives a revolute joint, so editing a parameter in MitCad moves the leg, as editing a cell does in FreeCAD.
- **The checks are kept, re-based on MitCad:**
  - every source part imports as one valid closed solid, in its own file's coordinates;
  - the tibia STLs become faceted solids;
  - the placed tree matches `geometry.py` to 10⁻⁶ mm;
  - no interference beyond the bounded servo fits;
  - every printed part has its PETG material and colour;
  - the document opens on an isometric Home view.

  The checks that MitCad's script expectations cannot express run in a stdlib-only Python wrapper. It reads `mitcad cli info --json` and MitCad's `interference` query.
- **Colours: black and orange for the whole robot**, replacing black with red accents. Two MitCad materials, PETG Black and PETG Orange, each with the density of solid PETG and its filament colour, replace the FreeCAD cards `PETG-Black.FCMat` and `PETG-Red.FCMat`. The same leg parts take the accent as today. The electronics mount's parts take the colours the mount gives them.
- **The electronics mount comes from `electronics-mount-v2`, which lands first.** The port places the v2 mount from that change's outputs: `step/` in the frame top's coordinates, each part with its inlay solids, and `layout.json` in the schema that change's design defines. The v1 mount is not ported: it stays recoverable, with the FreeCAD assembly, from the `v1.0.0` tag. `electronics-mount-v2` retires the FreeCAD `cad-assembly` task, and this change puts it back, building in MitCad.
- **MitCad is pinned:** the 0.77.0 AppImage by its release URL and SHA-256, through the shared `tools/mitcad.sh` that `electronics-mount-v2` also specifies, with a `mitcad cli --version` check before every use.
- **FreeCAD is retired from the reference parts too.** The parametric reference parts' FreeCAD import check (`freecad_import.py`, the FreeCAD half of `import_check.py`) is replaced by a MitCad import check. MitCad is now the consumer of those STEP files, so the check follows the port. The solidcraft check stays.
- **No CI change.** `cad-assembly` and `cad-reference` stay outside CI. The MitCad import check reports `SKIPPED` where MitCad is absent, as the FreeCAD check does.
- **BREAKING (tooling):** `spooder.FCStd` is no longer produced. Anyone opening the assembly needs MitCad 0.77.0. The FreeCAD material cards are removed.

**Non-goals:**
- porting the parametric reference parts themselves (their build123d models) to MitCad (open question);
- porting the v1 electronics mount;
- changing any placement, measured constant or the assembly reading in `geometry.py`;
- the assembly guide's colours and wiring figure (`electronics-mount-v2`, its tasks 8.2 and 9);
- checking poses other than the default for collisions, or modelling joint limits.

## Capabilities

### New Capabilities

- `robot-assembly`: the whole-robot assembly as a MitCad design: the parts it places, the script as its source and how it is generated, the `Pose` parameters, the checks, the materials and colours, the Home view, the MitCad pin and the build command. The FreeCAD assembly never had a spec. This capability records the assembly's behaviour as it is after the port.

### Modified Capabilities

- `parametric-reference-parts`: the import checks run in MitCad and solidcraft instead of FreeCAD and solidcraft. The requirements that name the FreeCAD import check change: "Import checks in FreeCAD and solidcraft" and the coxa, femur and feet groups.

## Impact

- **Rewritten:** `hardware/spooder-assembly/`:
  - `build.py`: generate, run MitCad, check, render, publish;
  - `finish.py`: the MitCad materials, and black and orange;
  - `test_finish.py`;
  - `README.md`.
- **New in `hardware/spooder-assembly/`:**
  - `generate.py`: `geometry.py` and `finish.py` to `spooder.json`;
  - `spooder.json`: the committed generated script;
  - `check.py`: the wrapper's checks;
  - `test_generate.py` and `test_check.py`.
- **Removed:**
  - `hardware/spooder-assembly/assembly.py`;
  - `materials/PETG-Black.FCMat` and `materials/PETG-Red.FCMat`;
  - `build.py.lock`: the build no longer needs build123d;
  - `hardware/parametric-reference-parts/freecad_import.py`.
- **Changed:**
  - `hardware/parametric-reference-parts/import_check.py`, `test_build.py` and `README.md`;
  - `mise.toml`: `cad-assembly` added back, building in MitCad;
  - `.gitignore` (`spooder.mitcad` for `spooder.FCStd`);
  - `CLAUDE.md` (the `cad-assembly` command and gate entry, and the layout entries) and `tools/CLAUDE.md`;
  - the docstrings of `tools/assembly-page/extract.py` and `solve.py` that name the FreeCAD assembly or `assembly.py`;
  - `CHANGELOG.md`.
- **Shared with `electronics-mount-v2`, which lands first:** `tools/mitcad.sh`, which that change adds and this one extends with `--locate`. The mount's `step/` and `layout.json` (its design's schema 1) are the interface between the two changes.
- **Unchanged:** `geometry.py` and `test_geometry.py`. The assembly guide reads `geometry.py` and the part files, not the assembly document.
- **Dependencies:**
  - MitCad 0.77.0 (AppImage, pinned by SHA-256) is added for the assembly and the import check;
  - FreeCAD (unpinned, from `PATH` or the flatpak) is dropped;
  - build123d is no longer used by the assembly. It stays for the reference parts and the assembly guide.
- **Risk: low.** No firmware or hardware behaviour changes. A wrong port shows as a failed check or a misplaced part in a generated file that is not committed. The pin is one day old (published 2026-11-29). The project's rule prefers releases at least seven days old.

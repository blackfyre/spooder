## 1. Spike and pin

- [ ] 1.1 Reuse the `tools/mitcad.sh` that `electronics-mount-v2` adds, which lands first, and extend it with this change's `--locate` mode. If the work starts before that change lands, write the script to the same contract (design.md, "MitCad pin, shared with the mount") and reconcile it with that change's version when rebasing. Its parts:
  - the release URL;
  - SHA-256 `086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5`;
  - `build/tools/` as the cache;
  - the `MITCAD` override;
  - the `mitcad-cli 0.77.0` version check;
  - this change's `--locate` mode (no download).

  Land the pin no earlier than 2026-12-06 (the seven-day rule) unless the user waives it. Verify each of these:
  - a matching copy prints its path;
  - a copy with one byte changed is refused, naming both checksums;
  - `--locate` without a copy exits non-zero with the reason and downloads nothing.
- [ ] 1.2 Spike, in `build/` (not committed). Write a script that:
  - imports Frame Top, one Servo Mount, the MG996R and Tibia Left, the last converted with `mesh_convert` faceted;
  - builds one leg component with Coxa, Femur and Tibia group components and three revolute joints from `frame_override` origins, each driven by a `Pose` parameter;
  - sets materials and appearances, and a `Home` view.

  Record in the change's design.md:
  - the exact command and field names that work;
  - how `import_file` resolves relative paths;
  - the joints' `Rz` and `flip` convention against `geometry.leg_world`;
  - where a body's material, appearance and validity are reported (`info --properties --json`, or the `bodies` query);
  - whether `mitcad cli mcp --workspace … --read-only` answers `model_query` `interference` with explicit `{"body", "occurrence"}` bodies, and how long one leg against the frame takes.

  Verify:
  - the leg's occurrences' `world` transforms match `geometry.leg_world` to 10⁻⁶ mm at the default pose and at a pose with every joint changed by 20°;
  - `render --view Home` writes an image.

  If the joints cannot meet 10⁻⁶ mm or will not follow the parameters, stop and surface it (design.md, "The design's structure", fallback).

## 2. Generator and script

- [ ] 2.1 Rewrite `finish.py` for MitCad:
  - the per-part table keyed `black` and `orange` (the same accent parts as today);
  - the two materials' ids, names, density 1.27 g/cm³ and sRGB colours, the orange being `#e2551d`, the value `electronics-mount-v2` fixes for both changes, with that source;
  - the servo's colour;
  - the mount colour map black → PETG Black and orange → PETG Orange.

  Rewrite `test_finish.py` to check:
  - every source part the generator imports has a finish;
  - the accent set is exactly Servo Mount, Femur Support, Tibia Support, Foot Left, Foot Right and Hubcap;
  - every key names a material;
  - an unknown mount colour is refused.

  Verify with `build.py --test`.
- [ ] 2.2 Write `generate.py` (plain Python 3.12 uv script, no dependencies, pinned inline and locked). It imports `geometry.py` and `finish.py` and writes `spooder.json` deterministically: fixed float formatting, stable order, repository-relative paths. The script holds:
  - one import per source part, the tibia STLs followed by their faceted conversion;
  - the two appearances and materials, and each source body's material or the servo's appearance;
  - the `Body`, group and `Leg 0`–`Leg 5` components with their occurrences at `geometry.py`'s placements;
  - the 18 `Pose` parameters at the default pose rounded to 0.01°, and the 18 revolute joints driven by them;
  - the `Home` view;
  - expectations: every feature `ok` and the body count.

  `--write` updates the committed file. Write `test_generate.py` to check:
  - two runs give identical output;
  - every placed part of `geometry.py` has an occurrence;
  - every joint names its parameter;
  - the parameters hold the rounded default pose;
  - the committed `spooder.json` equals the generated one (the freshness gate).

  Verify with `build.py --test`.
- [ ] 2.3 Generate and commit `spooder.json` for the frame and legs (the mount follows in group 5). Verify:
  - `mitcad cli run hardware/spooder-assembly/spooder.json --save build/spooder-assembly/spooder.mitcad --json`, run from the repository root, exits 0;
  - the report lists every feature `ok`;
  - the design opens in the MitCad GUI with the robot in the Home view.

## 3. Checks

- [ ] 3.1 Write `check.py` (stdlib-only uv script) for the checks that read `info --json`:
  - each Aecert part and the servo one closed `solid` with positive volume, and valid where MitCad reports validity;
  - each Aecert STEP part's bounding box within 0.15 mm of its STL's on every face (STL boxes read with a small binary-STL reader);
  - each tibia's faceted solid the only solid of its component, with the mesh body hidden;
  - each occurrence's `world` origin and unit axes within 10⁻⁶ mm of `geometry.py`'s placement;
  - each printed body's material, and every part's appearance;
  - the `Home` view looking along (−1, 1, −1) with the whole robot's bounding box in frame.

  Write `test_check.py` on recorded JSON. It must show each check failing:
  - a part with two solids;
  - a box moved 0.2 mm;
  - an occurrence moved 10⁻⁵ mm;
  - a printed body without a material;
  - a view along another direction.

  Verify with `build.py --test`.
- [ ] 3.2 Add the interference check to `check.py`:
  - candidate pairs are the pairs whose placed bounding boxes (from `info --json` instances) overlap;
  - their common volumes come through the transport the spike chose (headless MCP `interference` query, else the fallbacks in design.md);
  - each pair is classified with `geometry.EXPECTED_OVERLAPS` and the same-joint rule: the same leg and group, or the frame for a coxa servo;
  - pairs over 1 mm³ fail unless expected and within their bound, and a pair whose volume cannot be computed fails;
  - the report gives the pairs checked, the expected kinds with their counts and largest volumes, and each failure.

  Add `test_check.py` cases on recorded answers:
  - an unexpected 5 mm³ clash fails;
  - an expected Servo Mount fit at 180 mm³ fails against its 175 mm³ bound;
  - a servo overlapping a part of another leg fails although the kind is expected;
  - a computation error fails.

  Verify with `build.py --test`.

## 4. Build command

- [ ] 4.1 Rewrite `build.py` as a dependency-free uv script running the flow in design.md ("Build flow and commands"):
  - `tools/mitcad.sh` and the version check;
  - the freshness gate;
  - `run --save` into `build/spooder-assembly/`;
  - `check.py`;
  - `render --view Home` to `build/spooder-assembly/preview.png`;
  - publish `hardware/spooder-assembly/spooder.mitcad` only when every check passes;
  - `--check` writes nothing; `--test` runs the unit tests.

  Delete `build.py.lock` and lock the new script. Add the `cad-assembly` task back to `mise.toml`, which `electronics-mount-v2` removed: dir `hardware/spooder-assembly`, run `build.py --test`, then `build.py`, described as building in MitCad. In `.gitignore`, replace `spooder.FCStd` with `spooder.mitcad`. Verify:
  - `mise run cad-assembly` passes and writes `spooder.mitcad` and `preview.png`;
  - with one placement in `spooder.json` edited by hand, it fails at the freshness gate and leaves the previous `spooder.mitcad` in place;
  - `build.py --check` writes no design.

## 5. Electronics mount (after `electronics-mount-v2` has landed)

- [ ] 5.1 Read the mount in `generate.py` from `hardware/spooder-electronics-mount/layout.json` (schema 1, as `electronics-mount-v2`'s design defines it) and the `step/` files it names:
  - each printed part's STEP is imported once;
  - it is placed by occurrences in `Electronics Mount` at each of its `placements`, the identity first;
  - each imported solid is matched by the body name the STEP file keeps (MitCad's export keeps body names): the solid named after the part takes the material of `colour`, and the solids named after an `inlays` entry's `body` take that entry's `colour`. A solid whose name matches neither, a part solid missing, or an entry whose named solids number other than its `solids` fails, naming the part and the body. Position in the file is never used for colour.

  Add the mount solid count to `check.py`: 1 + the sum of the `inlays` entries' `solids`. Add `test_generate.py` and `test_check.py` cases:
  - an unknown `schema`, a missing `placements` or `inlays` field, an inlay entry without a positive `solids`, or a colour other than black or orange is refused, naming the part and the field;
  - a part with two placements gives two occurrences;
  - a cover with one inlay entry of `solids: 12` whose STEP holds 13 solids passes: solid 1 takes the cover's colour and solids 2–13 orange;
  - the same cover whose STEP holds 2 solids fails the solid count, naming the part, 2 found and 13 expected;
  - a part with two inlay entries of 3 and 2 solids colours each solid by its kept body name, also when the STEP file lists them in another order (a test file with the inlay solids before the part's own solid colours them the same);
  - a solid with an unknown body name fails, naming it.

  Verify with `build.py --test`.
- [ ] 5.2 Regenerate `spooder.json` with the v2 mount and run `mise run cad-assembly`. Verify:
  - every mount part is placed, and its solids pass the solid check (1 + the sum of its entries' `solids`), the cover's and the power panel's inlay groups included;
  - the inlays show their layout colours (the cover's orange, the power panel's black);
  - the interference check passes with the mount, or each new clash is reported to the mount's owner rather than added to `EXPECTED_OVERLAPS`;
  - `preview.png` shows the mount on the frame in black and orange.

## 6. Reference parts' import check

- [ ] 6.1 Replace the FreeCAD half of `hardware/parametric-reference-parts/import_check.py` with a MitCad half:
  - MitCad located with `tools/mitcad.sh --locate`;
  - `mitcad cli import <file.step> --json` per file;
  - one body of kind `solid`, volume within 0.1 % of the built part's, validity where reported, and MitCad's version in each line;
  - `SKIPPED` with the reason when MitCad is absent or not the pin.

  Delete `freecad_import.py`. Rewrite `test_build.py`'s FreeCAD cases as MitCad cases on recorded JSON:
  - a pass;
  - two bodies;
  - a mesh body;
  - a volume 0.2 % off;
  - an unreadable file;
  - a non-zero exit;
  - a missing or unpinned MitCad giving `SKIPPED`.

  Keep the live test, now skipped unless MitCad and solidcraft-cli are both available. Verify with `mise run cad-reference`: every part passes the MitCad and solidcraft checks, and the summary counts both.
- [ ] 6.2 Update `hardware/parametric-reference-parts/README.md`:
  - the import checks: MitCad and solidcraft;
  - how MitCad is found;
  - the versions checked: MitCad 0.77.0 and solidcraft-cli as last run, with the date;
  - the opening line's "open in FreeCAD and solidcraft".

  Update the Purpose line of `openspec/specs/parametric-reference-parts/spec.md`, which names FreeCAD, when this change is archived. Verify with `grep -i freecad hardware/parametric-reference-parts` (no match).

## 7. Retire FreeCAD and update the documents

- [ ] 7.1 Delete `hardware/spooder-assembly/assembly.py` and `materials/` (both `.FCMat` cards). Verify:
  - `grep -rIl -i 'freecad\|fcstd\|FCMat' --exclude-dir=archive --exclude-dir=.git --exclude-dir=build .` lists only historical records: `CHANGELOG.md`'s earlier entries, `hardware/mg996r/README.md`'s note that the model came from a FreeCAD export, OpenSpec's archived changes and other changes' own text;
  - `mise run cad-assembly` still passes.
- [ ] 7.2 Rewrite `hardware/spooder-assembly/README.md` to the spec's "Documentation of the assembly":
  - building and opening (`mise run cad-assembly`, MitCad 0.77.0 through `tools/mitcad.sh`);
  - the source-of-truth rule (edit `geometry.py` or `finish.py`, regenerate; MitCad edits do not last);
  - the design's structure (as the Mermaid diagram in design.md);
  - the `Pose` parameters and a pose script example;
  - the materials (black and orange PETG) and which parts take each;
  - the sources;
  - the assembly reading, unchanged;
  - the checks, including the validity gap if MitCad exposes no validity;
  - what is not modelled.

  Verify that the README names every file in the folder, and that every command in it runs as written.
- [ ] 7.3 Update the other documents:
  - `CLAUDE.md`: the `cad-assembly` command line and its entry in the verification gates, both put back for MitCad, and the `spooder-assembly/` and `parametric-reference-parts/` layout entries (MitCad, black and orange);
  - `tools/CLAUDE.md`'s `extract.py` entry, which names `assembly.py`;
  - the docstrings of `tools/assembly-page/extract.py` and `solve.py` that name the FreeCAD assembly or `assembly.py`;
  - `CHANGELOG.md` under Unreleased: the assembly ported to MitCad, black and orange, the MitCad import check, FreeCAD removed.

  Verify that `mise run assembly-page` passes and leaves `docs/assembly/index.html` unchanged (only docstrings changed).

## 8. Verification

- [ ] 8.1 Run the gates this change touches:
  - `mise run cad-assembly`;
  - `mise run cad-reference`;
  - `mise run assembly-page`;
  - `mise run lint` and `mise run test` (unaffected, as a guard).

  Verify:
  - each passes;
  - `git status` shows no `spooder.FCStd`, and `spooder.mitcad` stays ignored;
  - opening `spooder.mitcad` in MitCad 0.77.0 shows the whole robot in black and orange in the Home view;
  - changing `leg0_femur` in the GUI raises leg 0's femur and tibia.

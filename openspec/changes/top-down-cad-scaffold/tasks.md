## 1. Preconditions and spike

- [ ] 1.1 Evaluate moving the MitCad pin from 0.77.0 to 0.85.0, the current release, under CLAUDE.md's pinning rule:
  - Read the upstream changelog from 0.78 to 0.85, with attention to `derive`, parameters, `joint_origin` mount frames, `cli run` and anything the mount or the reference parts use.
  - Check that 0.85.0 is at least 7 days old. If it is not, use the newest release that is.
  - Bump `tools/mitcad.sh`, the version and the SHA-256, in its own commit with a changelog entry.
  - Run `mise run cad-reference`, `mise run cad` and `mise run cad-preview`.

  Verify that all three pass with `git status` clean, apart from preview images that differ only in rendering. If a regression appears that this change cannot fix within its scope, keep 0.77.0 and record the evidence in design.md. Then surface the regression to the user.
- [ ] 1.2 Check the preconditions on `main`. `tools/mitcad.sh` must resolve the pinned MitCad. `mise run cad-reference` must write the five group designs to `build/cad/groups/`. `mise run cad` must build the mount. Verify that `"$(tools/mitcad.sh)" cli --version` prints the pinned version and that `ls build/cad/groups/*.mitcad | wc -l` gives 5. If either fails, stop as blocked.
- [ ] 1.3 Spike in `build/`, not committed. In one scratch design:
  - Make a parameter group and a scaffold component with a named rough solid and a two-hole pattern driven by the parameters.
  - Make a part component that derives that body (`derive`), sketches on a derived face, cuts the pattern and removes the derived copy before the end of its history.
  - Put a mount frame (`joint_origin` with `mount`) on a derived face.
  - Replay a second script onto the saved design with `mitcad cli run`.
  - Time a rebuild after a parameter change on a design scaled to the robot: 6 leg copies and 19 placeholder parts.

  Record the commands, the fields and the times in design.md, under a new section "MitCad capabilities". Verify these four results:
  - Changing a parameter moves the part's cut and its mount frame.
  - The part's bodies after the removal are its own only (the `bodies` query).
  - The second script replays onto the saved design, or the concatenation fallback of D1 works.
  - The rebuild time is recorded.

  If `derive` cannot carry a derived body through a parameter change, or the removal leaves the copy in the part, stop and surface the evidence to the user. No other method is substituted.

## 2. Reference graph and parameter source

- [ ] 2.1 Write `hardware/spooder-cad/README.md`. It holds:
  - the purpose, citing ADR 0148, the topic `top-down-cad-modelling` and the framework revision `2026-12-10.3cfaea132c98`;
  - the graph of design D2 as Mermaid, with the planned nodes marked, and one sentence per reference, including what a missing connection means;
  - the rule that the diagram changes with the graph;
  - the build command and the checks.

  Verify that the Mermaid block renders, for example in the GitHub preview, and that every node named in D2 appears.
- [ ] 2.2 Write `hardware/spooder-cad/parameters.json` with the groups of design D5:
  - `robot`, `frame_interface` and `fasteners`;
  - one group per library part, for the dimensions that position or size other parts.

  Each parameter carries a unit and a comment naming its source draft and how the value was measured. Keep the drafts' names. Verify that `mitcad cli run hardware/spooder-cad/parameters.json --save build/cad/spooder.mitcad --json` exits 0 and that the `parameters` query lists every group.
- [ ] 2.3 Write `hardware/spooder-cad/build.py` as a dependency-free uv script, pinned inline and locked. It does the following:
  - resolves MitCad through `tools/mitcad.sh` and checks the version;
  - lints `parameters.json`, failing on any command other than `add_parameter` and on a parameter without a group, a unit or a comment, before MitCad runs;
  - replays the scripts in order into `build/cad/spooder.mitcad`;
  - with `--test`, runs its unit tests.

  Add the `cad-robot` task to `mise.toml`, with dir `hardware/spooder-cad`, running `tools/mitcad.sh`, then `build.py --test`, then `build.py`. Write `test_build.py`, showing a stray `add_feature` in the parameter source failing and a parameter without a comment failing, each naming the script and the command. Verify with `mise run cad-robot`.

## 3. Scaffold models

- [ ] 3.1 Write `hardware/spooder-cad/scaffold.json` with the top scaffold of design D4:
  - the body frame;
  - Frame Top's rough plate with the insert holes and the keep-clear zone;
  - the six pivots with their `leg_0` … `leg_5` frames;
  - each leg's 28.5 mm hole pair.

  Every body is named and every sketch is fully constrained, with every dimension an expression of the parameters. Add the scaffold checks to `build.py`: an unnamed body, a sketch with degrees of freedom left, a dimension written as a bare number, and a reference to a model below or beside it in the graph. Add one `test_build.py` case per check, each failing and naming its item. Verify with `mise run cad-robot`.
- [ ] 3.2 Add the leg scaffold of D3 and D4 in the leg frame: the coxa, femur and knee axes, the foot tip, the MG996R envelope with its 9.9 mm shaft offset, and the femur and tibia bore pairs. Then add the electronics scaffold: the envelopes of the held boards and connectors on the deck plane. Verify with `mise run cad-robot` and a parameter test: changing `AXIS_TO_AXIS` in a scratch copy moves the knee axis and the foot tip by the same amount, and moves nothing in the top or electronics scaffold. The test is a `test_build.py` case on recorded query answers.
- [ ] 3.3 Write `hardware/spooder-cad/agreement.json` and add the agreement check of design D6 to `build.py`:
  - pairs of scaffold or parameter items with draft items, each pair naming its design;
  - a 10⁻³ mm tolerance;
  - failure on an uncovered scaffold interface item;
  - when two drafts hold one value differently, every copy listed.

  Add `test_build.py` cases: a mount value 0.002 mm off fails, naming both values and sources; an uncovered item fails; two drafts that disagree are listed together. Run it on the real drafts. Collect every disagreement, including the femur's 110 mm in the femur group against the 108 mm the robot measured, into one list. Surface the list to the user for one decision before continuing. Verify that `mise run cad-robot` passes once the user's decisions are applied.

## 4. Robot dimensions and the firmware check

- [ ] 4.1 Make `build.py` write `hardware/spooder-cad/robot-dimensions.json` after every check passes, as the spec "Exported robot dimensions" states. It reads the values from the built design and the lengths as design D7 defines them. Add `test_build.py` cases: two runs of the same answers give identical files, and the file is not written when a check fails. Verify with `mise run cad-robot`, then `git diff --stat`, which shows only `robot-dimensions.json` when it changed.
- [ ] 4.2 Write `tools/robot-dimensions/check.py` and its C++ printer as design D7 describes. The check compiles the printer against `core/movement/kinematics.h` and `body_geometry.h` with the native environment's host compiler. It then compares the printed constants with `robot-dimensions.json` within 0.05 mm, through `hardware/spooder-cad/firmware-deviations.json`, and checks the export's digest against the committed scripts. Write `test_check.py`, showing each failing:
  - an unlisted difference;
  - a listed entry whose values no longer match;
  - a stale digest;
  - an entry without a reason.

  Add the check as a step of `mise run test`, after `test-sources`.
- [ ] 4.3 Write `firmware-deviations.json` with the differences design D8 expects. Each entry holds the firmware's value, the CAD's value, the reason and the date 2026-12-11. If `PIVOTS` or `UNDERSIDE_Z` disagree, stop and surface it rather than adding an entry. Verify that `mise run test` passes and that the check's report lists each deviation.

## 5. Documentation and hold

- [ ] 5.1 Update the documentation:
  - `CLAUDE.md`: the `cad-robot` command, the gate "when `hardware/spooder-cad/` changes, `mise run cad-robot`", the layout entry for `hardware/spooder-cad/`, and the firmware check in the `mise run test` line.
  - The `spooder-printed-parts` skill: the graph rule. A shared value goes in the parameter source or a scaffold, a part references only the graph above it, and the diagram changes with the graph.
  - `CHANGELOG.md`, under Unreleased.

  Verify with `openspec validate --all --strict`, and by reading the three files.
- [ ] 5.2 Confirm that `openspec/changes/mitcad-assembly/proposal.md` carries the hold note, which was written when this change was drafted, and that its tasks are untouched. Verify with `git diff openspec/changes/mitcad-assembly/tasks.md`, which shows no change.

## 6. Verification

- [ ] 6.1 Run the gates on a clean checkout:
  - `mise run cad-reference`, `mise run cad` and `mise run cad-robot`, which leave `git status` clean;
  - `mise run test`, which includes the firmware check;
  - `mise run lint`;
  - `openspec validate --all --strict`.

  Record the results in the change's delivery report.
- [ ] 6.2 User check on the desktop: open `build/cad/spooder.mitcad` in the pinned MitCad. Change `INSERT_M3_MOUTH_D` and then the femur's axis-to-axis length. Confirm that the scaffold follows each change and that the graph in the README matches what the design shows. This check is reported, not a gate.

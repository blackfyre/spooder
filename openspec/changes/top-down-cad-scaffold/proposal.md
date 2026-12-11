## Why

Spooder's CAD model is to be refined over time, and some refinements will reach across the whole hexapod. Today the same interface is entered more than once:
- The electronics mount's `mount.json` holds its own measured copies of Frame Top's insert positions and keep-clear zone.
- Each reference part group measured its own side of every joint between groups.
- The firmware's link lengths (`core/movement/kinematics.h`: 41, 116 and 183 mm) are a third copy, and they already disagree with the parts. The parts measure 108 mm from femur axis to knee axis, not 116.

A refinement made in one copy drifts from the others. VeryADR's ADR 0148 (Proposed) and its topic "Top-Down CAD Modelling" remove this drift: define each shared value once, in a parameter source or a scaffold model, and pass it down a one-way reference graph. The user decided on 2026-12-11 to adopt this for the whole robot. The current models count as good drafts. This change is the first of four.

## What Changes

- **A spike first.** Test the pinned MitCad's `derive` and design-wide parameters in one design: a part component that derives a scaffold body, sketches on it and removes the copy before the end of its history. Also test mount frames on derived faces and the rebuild time. If `derive` cannot carry the method, the change blocks and the evidence goes to the user. There is no fallback.
- **The reference graph.** `hardware/spooder-cad/README.md` draws the whole robot's graph in Mermaid. The graph has these nodes:
  - the top parameter source;
  - the library inputs (MG996R, the boards, the connectors);
  - the top scaffold model;
  - a leg scaffold model;
  - an electronics scaffold model;
  - the part models that changes 2 and 3 will build on them;
  - the assembly.
  The README is updated in the same change as the graph.
- **The top parameter source.** `hardware/spooder-cad/parameters.json` is a MitCad script that holds only `add_parameter` commands, in named groups:
  - `robot`: the leg pivots, the link axes, the underside and the stance;
  - `frame_interface`: Frame Top's insert positions, ring height and keep-clear zone;
  - `fasteners`: the M3 heat-set insert cavity, screw clearances and `FIT`, which the first refinements will tune;
  - one group per library part, for each dimension that positions or sizes other parts.
- **The scaffold models.** `hardware/spooder-cad/scaffold.json` builds named rough solids, interface faces, datums and shared hole patterns, all driven by those parameters. It builds no production parts.
- **One design.** `mise run cad-robot` replays `parameters.json` then `scaffold.json` with the pinned MitCad into `build/cad/spooder.mitcad`. Changes 2 and 3 add the part models and the assembly to this same design. Everything stays in one design until the user declares design freeze.
- **Agreement with the drafts.** The build checks every interface value in the parameter source and the scaffold against the drafts it replaces:
  - the reference parts' mount frames and hole patterns, in `build/cad/groups/`;
  - the mount's `measurements` and fastener parameters in `mount.json`.
  The values agree within 10⁻³ mm. Until change 2 retires those copies, this check is what keeps them in step.
- **Robot dimensions for the firmware.** After every check passes, the build writes `hardware/spooder-cad/robot-dimensions.json`. It holds the pivots, the coxa, femur and tibia lengths and the underside, read from the built design, with the digest of the scripts that produced it. The file is committed.
- **The firmware check.** A host check, run by `mise run test` and therefore by CI, compares `kinematics::COXA_LENGTH`, `FEMUR_LENGTH`, `TIBIA_LENGTH`, `body_geometry::PIVOTS` and `UNDERSIDE_Z` with `robot-dimensions.json`. Today's known differences, such as femur 116 against 108, are listed in a shrink-only deviations file, each with its reason. An undeclared difference fails the check, and so does a listed difference that no longer exists. Aligning the firmware's values is a later decision, verified on the robot.
- **`mitcad-assembly` is on hold.** Change 3 replaces it. Its proposal records the hold.

Four changes, in order:
1. this one: the spike, the reference graph, the parameter source, the scaffold and the firmware check;
2. the parts rebuilt as part models on the scaffold, retiring the drafts' copies, with the interfaces checked against the drafts;
3. the assembly in the same design, its only joints the 18 posing joints;
4. aligning the firmware's constants with the parts, a firmware change verified on the robot.

**Non-goals:**
- rebuilding any part (change 2) or the assembly (change 3);
- changing any measured value or any firmware constant;
- setting the robot's geometry at run time. This is a separate later proposal: the robot would keep its compiled geometry as the default, and the bridge's SD card would provide overrides.
- deciding design freeze, which stays with the user.

## Capabilities

### New Capabilities

- `cad-scaffold`: the whole robot's CAD reference graph, the top parameter source, the scaffold models, the one-design build with the pinned MitCad, and the checks against the drafts.
- `robot-dimensions`: the robot dimensions exported from the CAD, and the host check that holds the firmware's geometry constants to them through a shrink-only deviations file.

### Modified Capabilities

None. The reference parts and the mount keep their requirements until change 2 rebuilds them.

## Impact

- **New:** `hardware/spooder-cad/` (`README.md`, `parameters.json`, `scaffold.json`, `build.py`, `robot-dimensions.json`, `firmware-deviations.json`); a `cad-robot` task in `mise.toml`; the host check of the firmware constants in `mise run test`.
- **Read, not changed:** `hardware/parametric-reference-parts/` (its build output), `hardware/spooder-electronics-mount/mount.json`, `core/movement/kinematics.h`, `core/movement/body_geometry.h`.
- **Edited:** `openspec/changes/mitcad-assembly/proposal.md` (the hold), `CLAUDE.md` (the command, the gate, the layout entry), the `spooder-printed-parts` skill (the graph rule), `CHANGELOG.md`.
- **Tooling:** the MitCad that `tools/mitcad.sh` pins. Today that is 0.77.0, and 0.85.0 is the current release. Task 1.1 evaluates moving the pin to 0.85.0 under the project's pinning rule before the spike, so that the method is built on the release it will live on. CI runs the firmware check and not `cad-robot`, as with the other CAD gates.

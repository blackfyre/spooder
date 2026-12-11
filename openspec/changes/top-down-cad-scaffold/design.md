## Context

See proposal.md, Why. The current state that shapes the approach:

- **The reference parts.** These are five MitCad group designs (frame, coxa, femur, tibia, feet), replayed from `hardware/parametric-reference-parts/aecert-hexapod-v1/*.json` by `mise run cad-reference` into `build/cad/groups/`. Each part is built in its STL's own coordinates and carries named mount frames (`hip`, `knee`, `cradle`, `leg_0` … `leg_5` and so on). The tibia's frames hold `geometry.py`'s numbers rather than following the plates (that change's design, "The tibia frames' origins are geometry.py's numbers").
- **The electronics mount.** It is one MitCad design replayed from `hardware/spooder-electronics-mount/mount.json`, with 1,382 features. Its 140 parameters sit in two groups: `measurements` (122) and `layout` (18). `measurements` mixes three kinds of value:
  - Frame Top's interface (`FRAME_FLOOR_INSERT_X/Y`, `FRAME_FLOOR_Z`, `FRAME_RING_INSERT_X/Y`, `FRAME_RING_TOP_Z`, `KEEP_CLEAR_R`, `KEEP_CLEAR_TAB_X/Y`);
  - library dimensions (`WS35_*`, `S2040_*`, `SBEC_*`, `XT60E_*`, `KCD4_*`, `WAGO_*` and others);
  - fasteners and fits (`INSERT_M3_*`, `FIT`).
- **The firmware's geometry.**
  - `core/movement/kinematics.h` holds `COXA_LENGTH` 41, `FEMUR_LENGTH` 116 and `TIBIA_LENGTH` 183. These are upstream's code values.
  - `core/movement/body_geometry.h` holds `PIVOTS` (97.50 mm and 108.03 mm out) and `UNDERSIDE_Z` −24.2. These were measured from the STLs.
  - `hardware/aecert-hexapod-v1/README.md` records the measured link lengths: coxa about 46.9 (47.0), femur 108, and tibia 195 at rest, 190 bottomed out, 200 to the ball foot.
  - The desktop's legview copies `PIVOTS` through `test/golden/body_geometry.txt`.
- **MitCad, pinned at 0.77.0 (0.85.0 is current, task 1.1).** As read in 0.77.0's reference:
  - Its `derive` feature copies bodies of other components into a component, and the copy follows when the source changes or moves (reference: "Geometry of other components > derive"). It copies bodies, not sketches.
  - Parameters are design-wide and carry a `group`.
  - `mitcad cli run` replays a script on a design.
  - Nothing yet uses `derive` in Spooder.

## Goals / Non-Goals

**Goals:**
- A graph and a parameter source that change 2 can build every part on, without reopening the graph.
- Interface values defined once, and checked against today's drafts, so that change 2 starts from agreed numbers.
- A firmware check that runs in CI with no MitCad.

**Non-Goals:**
- Choosing each part model's internal structure. That belongs to change 2.
- Any mesh or STL comparison. The user dropped the STL checks (2026-12-10).

## Decisions

### D1. One design, several committed scripts, replayed in order

The design is built by replaying `parameters.json` and then `scaffold.json` into one design. Changes 2 and 3 append their own scripts, one per part group, then the assembly, in an order the build states. These are scripts, not separate designs, because ADR 0148 keeps everything in one document until design freeze, and `derive` works between components of one design.

**Alternative:** separate designs linked together, as the reference parts are today. This is rejected before freeze, because a reference across designs needs an explicit update step. That is the staging the ADR places after freeze.

The spike (task 1.3) confirms that MitCad's run command can replay a second script onto an existing design. If it cannot, the build concatenates the scripts into one before running it. Either way the committed sources stay separate files.

### D2. The graph

```mermaid
flowchart TD
  P["Top parameter source<br/>parameters.json"]
  L["Library inputs<br/>MG996R, Waveshare 3.5, Servo 2040,<br/>SBEC, XT60E, KCD4, WAGO"]
  S["Top scaffold<br/>body frame, Frame Top interface,<br/>six pivots, leg mount hole pairs"]
  LS["Leg scaffold<br/>coxa, femur, knee axes, foot tip,<br/>servo envelope (leg frame)"]
  ES["Electronics scaffold<br/>board and connector envelopes"]
  BP["Body part models (planned, change 2)<br/>Frame Top, Frame Bottom, mounts, hubcap"]
  LP["Leg part models (planned, change 2)<br/>coxa, femur, tibia, feet"]
  MP["Mount part models (planned, change 2)<br/>deck, holders, panel, cover"]
  A["Assembly (planned, change 3)<br/>18 posing joints"]
  P --> S
  L --> P
  S --> LS
  S --> ES
  S --> BP
  LS --> LP
  ES --> MP
  BP --> A
  LP --> A
  MP --> A
  L --> A
```

The diagram makes these references:
- The library inputs enter as parameters of the top parameter source. No model below references a library part directly.
- The top parameter source drives the top scaffold.
- The top scaffold drives the leg scaffold, the electronics scaffold and the body part models.
- The leg scaffold drives the leg part models, and the electronics scaffold drives the mount part models.
- The assembly receives every part model and the library parts' models. Nothing references the assembly.
- There is no reference between the leg, electronics and body branches. A value two branches share belongs in the top scaffold or the parameter source.

The diagram has no direct reference from the parameter source to a lower scaffold. Each scaffold also reads parameters. MitCad's parameters are design-wide, so this is reading the parameter source, which ADR 0148 allows at any level. The README states this.

### D3. The leg scaffold is modelled in the leg frame

ADR 0148 lets a part be modelled at its own origin when it is used in more than one position. The six legs share one geometry. So the leg scaffold is modelled once, in a leg frame: the coxa pivot at the origin, x outward, z up. The top scaffold's `leg_0` … `leg_5` frames at the pivots place it. The body and mount branches use the body frame, the firmware's frame.

**Alternative:** six leg scaffolds in the body frame. This is rejected, because it would hold the same geometry six times.

### D4. What the scaffold holds

The scaffold holds only geometry that two or more models need. For each item, the models that need it are given in brackets.
- **Top scaffold:**
  - the body frame;
  - Frame Top's plate as a rough solid, with its insert holes and keep-clear zone (Frame Top, the mount);
  - the six pivots and their `leg_N` frames (frame, coxa, assembly);
  - each leg's 28.5 mm mount hole pair on Frame Top and Frame Bottom (both frames, the Bearing Axle Mount, the Servo Mount).
- **Leg scaffold:**
  - the coxa, femur and knee axes and the foot tip as datums (coxa, femur, tibia, feet);
  - the MG996R envelope and its 9.9 mm shaft offset as a named rough solid (Servo Mount, coxa plates, tibia cradle);
  - the femur's and the tibia's bore pairs (both plates of each link).
- **Electronics scaffold:** the envelope of each held board and connector, placed on the deck plane from `layout` values. Their dimensions are library parameters.

A value only one part uses stays in that part, for example a slot's corner radius on one plate.

### D5. Parameter source groups, and where values come from

- **`robot`:**
  - the pivot radii (97.50, 108.03) and angles;
  - the femur's axis-to-axis length (`AXIS_TO_AXIS`, 110 in the femur group's script). The README's measured 108 mm on the built robot is a known difference, which task 3.3 surfaces;
  - the coxa offset to the femur axis;
  - the tibia length to the tip;
  - the underside.
  Each value comes from the draft that holds it, with the draft named in its comment.
- **`frame_interface`:** the nine Frame Top values the mount uses, with the mount's current values. The comment names `frame.json` where Frame Top's draft holds the same feature.
- **`fasteners`:** `INSERT_M3_MOUTH_D`, `INSERT_M3_BOTTOM_D`, `INSERT_M3_DEPTH`, `INSERT_M3_RELIEF_D`, `INSERT_M3_RELIEF_EXTRA`, `INSERT_M3_WALL` and `FIT`, with the mount's current values. These are the values the user's first refinements will tune.
- **One group per library part:** only the dimensions that position or size another part move to the top. A connector's own internal detail does not.

Names stay as the drafts spell them. Renaming would be a drive-by change, and change 2's agreement checks match by name.

### D6. Agreement with the drafts is checked by MitCad queries

The build opens the drafts' built designs (`build/cad/groups/*.mitcad`, after `mise run cad-reference`, and the mount's design, after `mise run cad`). It queries the frames, hole axes and parameters there, and compares each with the scaffold's value from the same kind of query on `build/cad/spooder.mitcad`. A committed table, `agreement.json`, lists the pairs as scaffold item and draft item, each with its design. The build fails on a scaffold interface item that no pair covers, so the table cannot fall behind silently.

The tolerance is 10⁻³ mm. The drafts' frames agree with `geometry.py` to 10⁻⁶ mm, but the mount's measurements are written to 0.01 mm. 10⁻³ mm catches any real drift.

When two drafts disagree, the build fails and the change surfaces it. Examples are a hole spacing measured on two parts, or the femur at 110 against the 108 measured on the robot. The build does not pick a value.

`cad-robot` runs `cad-reference` and `cad` first only when their outputs are missing. It does not rebuild them on every run.

### D7. The firmware check compiles the constants it checks

`tools/robot-dimensions/check.py` compiles a small C++ program with the host compiler that PlatformIO's native environment uses. The program includes `core/movement/kinematics.h` and `body_geometry.h` and prints the constants. The check compares the printed values with `robot-dimensions.json` and `firmware-deviations.json`. It also checks `robot-dimensions.json`'s digest against the committed scripts. It runs as a step of `mise run test`, beside `test-sources`, and needs no MitCad. It has its own Python unit tests, for an unlisted difference, a stale entry and a stale digest.

**Alternative:** parse the headers as text. This is rejected, because it breaks on any expression, such as `MAX_KNEE_SPAN`, and does not read what the firmware compiles.

**Alternative:** a Unity test reading JSON. This is rejected, because it needs a JSON parser in the test build for one comparison.

The lengths the firmware means:
- `COXA_LENGTH`: the pivot axis to the femur axis, measured horizontally in the leg frame.
- `FEMUR_LENGTH`: the femur axis to the knee axis.
- `TIBIA_LENGTH`: the knee axis to the foot tip.

The tibia's reference point is the sprung tip at rest. The README's three readings (195 at rest, 190 bottomed out, 200 to the ball foot) say which is meant, and the comment names it.

### D8. The initial deviations

The check is expected to need entries for:
- `COXA_LENGTH`: 41 against about 47;
- `FEMUR_LENGTH`: 116 against 108 or 110 (task 3.3);
- `TIBIA_LENGTH`: 183 against 195.

The reason for each is the same. The firmware still carries upstream's code values, and changing them changes the gait. That change is verified on the robot (change 4). `PIVOTS` and `UNDERSIDE_Z` were measured from the same STLs, so they should agree with no entry. If they do not, that is a finding to surface, not an entry to add.

### D9. Run-time geometry is out of scope

The user asked whether the geometry could be set at run time, with the current geometry as the default. The bridge's SD card would provide the storage. That is a separate proposal for these reasons:
- It changes the link protocol, so both boards must be flashed together.
- It adds a path where a wrong file moves the legs through the wrong inverse kinematics.
- The robot must keep working without the bridge.

The geometry from this change's export would be the natural default for it. Nothing here blocks it.

## Risks / Trade-offs

- [Risk] `derive` misbehaves at the scale of the whole robot: slow rebuilds, or unstable frames on derived faces. → Mitigation: the spike measures both before any scaffold work. A failure blocks the change and goes to the user, with no fallback.
- [Risk] The drafts disagree with each other more often than expected, and every disagreement waits for the user. → Mitigation: task 3.3 collects every disagreement into one list for one decision, rather than stopping at the first.
- [Risk] ADR 0148 is Proposed and may change before acceptance. → Mitigation: the graph and the one-source rule are its core and are unlikely to change. The README cites the ADR and its framework revision, `2026-12-10.3cfaea132c98`.
- [Trade-off] Until change 2, each interface value exists twice: in the parameter source and in its draft. The agreement check holds the copies in step, so this is drift prevented, not removed.
- [Trade-off] `robot-dimensions.json` is a committed generated file. The digest check makes a stale file fail, as `placements.json` would have in `mitcad-assembly`.

## Migration Plan

Nothing is replaced in this change. The reference parts, the mount and their commands work as before. `mitcad-assembly` stays unarchived and on hold. Change 3 will either supersede it or be written as its revision.

## Open Questions

- The exact MitCad query for a hole's axis on a draft (an edge query, or the face's cylinder axis) is chosen during task 3.1. It changes neither the table nor the tolerance.

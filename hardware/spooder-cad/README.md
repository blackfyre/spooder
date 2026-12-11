# Spooder CAD model

`spooder.mitcad` is the whole robot as one top-down MitCad document: the parameter sources, the top scaffold, the leg scaffold, the library parts, Aecert's 19 printed parts rebuilt from the scaffolds, and the assembly of six legs posed by parameters. `spooder.json` is its exported command script, so that a review can read each change. The OpenSpec change is `spooder-cad-model`; the top-down rules come from `top-down-cad-scaffold` (VeryADR ADR 0148).

## Open and edit

1. Open `spooder.mitcad` in MitCad 0.85.0 or later. Earlier versions cannot open it. The headless builds elsewhere in the repository stay on 0.77.0.
2. Edit the document live in the application, by hand or through the MitCad MCP tools.
3. Save the document.
4. Export the script again, from the checkout's root:

   ```sh
   Mitcad-0.85.0-x86_64.AppImage cli export-script hardware/spooder-cad/spooder.mitcad hardware/spooder-cad/spooder.json
   ```

5. Commit the document and the script together.

The document is the source. The script is a record for review: it leaves out the imported STEP bodies (see [Script round trip](#script-round-trip)), so it cannot rebuild the document alone.

To pose the robot, change the `Pose` parameters `legN_coxa`, `legN_femur` and `legN_tibia` (degrees, N = 0 to 5). To change a shared dimension, change its parameter in `robot`, `frame_interface`, `fasteners` or `MG996R`. The scaffold occurrences `scaffold:1` and `leg-scaffold:1` are hidden. Show them to see the geometry the parts derive.

## The graph

```mermaid
flowchart TD
  P["Parameter sources<br/>robot, frame_interface, fasteners, MG996R, Pose"]
  L["Library parts<br/>MG996R, electronics mount (placeholder)"]
  S["Top scaffold (scaffold, C2)<br/>body frame, frame_top, pivots, leg_N, hole pairs"]
  LS["Leg scaffold (leg-scaffold, C3)<br/>axes, foot tip, servo envelopes, screw and bore pairs"]
  BP["Body parts<br/>Frame Top, Frame Bottom, Servo Mount,<br/>Bearing Axle Mount, Hubcap"]
  LP["Leg parts<br/>coxa, femur, tibia and feet groups"]
  A["Assembly (Component1, C1)<br/>occurrences, joints, Pose"]
  L --> P
  P --> S
  S --> LS
  S --> BP
  LS --> LP
  BP --> A
  LP --> A
  L --> A
```

- The library parts' positioning dimensions enter the parameter sources (the `MG996R` group).
- The parameter sources drive the top scaffold. Every component can read a parameter, because parameters are design-wide.
- The top scaffold places the leg scaffold: joint `F84` puts the leg scaffold's `leg` frame on the scaffold's `leg_0` frame.
- The top scaffold drives the body parts: Frame Top and Frame Bottom derive its leg mount hole bodies.
- The leg scaffold drives the leg parts: the coxa side plates derive its hip screw pair, the femur parts its bore pair, and the tibia parts its knee screw pair and knee axis.
- The coxa connectors, the tibia parts and the feet also take leg scaffold frames, axes and points through `datum_links`.
- The assembly receives the body parts and places them by joints.
- The assembly receives the leg parts and places them by joints, six times.
- The assembly receives the library parts and places them by joints.

A missing arrow means that no reference exists. No part references another part, a library part or the assembly. The body and leg branches do not reference each other. A value that two parts share is a parameter or a scaffold body.

## Components

| Component | What it holds |
|---|---|
| `Component1` (C1) | The assembly: 183 occurrences and 160 joints. Frame Top is the only grounded occurrence. |
| `scaffold` (C2) | The body frame: `frame_top`, the pivots sketch, the frames `leg_0` to `leg_5`, a rough Frame Top plate, the electronics keep-clear zone and the 24 leg mount hole bodies. |
| `leg-scaffold` (C3) | The leg frame at the zero pose: the coxa, hip and knee axes, the foot tip, the underside plane, three MG996R envelopes, the hip and knee screw pairs and the femur bore pair. It also holds the foot shaft axis and shaft, the foot screw and post, the foot mount, the knee mid-plane, the coxa axis point, the coxa levels and the coordinate systems that place the STL-based parts. |
| `MG996R` (C4) | The servo's STEP model (MIT), with the mount frames `cradle` and `horn`. Its body has the material `generic_black_plastic`. |
| `electronics-mount` (C5) | A placeholder: the 13 parts' STEP bodies from `hardware/spooder-electronics-mount/step/`, placed as `layout.json` places them. |
| C19 to C37 | Aecert's 19 parts, one component each, named after the part. |
| `bumper STEP` (C38), `spacer STEP` (C39) | The imported STEP features of the bumper and the spacer. `mount-bumper` (C9) and `mount-spacer` (C18) take their bodies from these with a `body_transfer`, because the bumper and the spacer have four occurrences each, and MitCad cannot move features into a component with several occurrences. |

## Parameter groups

| Group | Count | Content |
|---|---|---|
| `robot` | 29 | Dimensions shared between parts: pivots, corner angle, leg mount hole pair (`MOUNT_HOLE_HALF_SPACING`), plate levels, link lengths, plate thicknesses, the knee cradle angle, the foot shaft tilt (`FOOT_SHAFT_TILT`). |
| `frame_interface` | 16 | Frame Top's interface for the electronics mount: origin, floor and ring insert holes, keep-clear zone. |
| `fasteners` | 7 | The M3 heat-set insert cavity and `FIT`. |
| `MG996R` | 11 | The servo's positioning dimensions. |
| `Pose` | 20 | `STANCE_DISTANCE`, `STANCE_Z` and the 18 joint angles. |
| `frame` | 143 | The frame group's own dimensions (Frame Top, Frame Bottom, Servo Mount, Bearing Axle Mount, Hubcap). |
| `coxa` | 73 | The coxa group's own dimensions. |
| `femur` | 39 | The femur group's own dimensions, prefixed `FEMUR_`. |
| `tibia` | 67 | The tibia group's own dimensions. |
| `feet` | 77 | The feet group's own dimensions. |

Each parameter's comment names its source. The part groups keep the reference scripts' names, except where a name collided with another group. The comment of each renamed parameter gives its old name.

## Checks

The second run of the checks took place on 2026-12-11 against the saved document, after the refinements of the leg scaffold, the feet and the fixed axes. It used MitCad 0.85.0's MCP queries on the live application. The reference designs are `build/cad/parts/*.mitcad` from `mise run cad-reference`. Each check is as design D7 of `spooder-cad-model` defines it, and the script check as design D6 defines it.

| Check | Result | Passed |
|---|---|---|
| Parts against their references | All 19 parts: volume within 4.4e-11 % of the reference and the same mount frame names. Frame distances agree within 0.0019 mm for 18 parts. Tibia Right's `support` to `foot` distance differs by 0.0513 mm, over the 0.05 mm limit. | No |
| Feet at the default pose | All six foot tips are 190.0158 to 190.0164 mm out and 119.9927 mm below their pivots (limit 0.1 mm). | Yes |
| Agreement with `geometry.py` | Every placed occurrence of the six legs is within 0.0058 mm of `geometry.py` at the default pose (translation plus rotation weighted at 300 mm). The tibia and feet occurrences are within 0.0036 mm. Frame Top and Frame Bottom are at the identity. The electronics-mount placements equal those of the first run, which equalled `layout.json`. | Yes |
| Interference at the default pose | 226 placements, 699 pairs whose bounding boxes meet. 42 overlaps over 1 mm³, all expected servo fits within their `geometry.EXPECTED_OVERLAPS` bounds. No unexpected overlap. | Yes |
| Pose | `leg0_femur` 36.88° to 56.88° moved exactly 14 occurrences, all of leg 0's femur and tibia groups (with the feet and the knee servo parts). The moved placements agreed with `geometry.py` at the new pose within 0.0058 mm. Restored, every placement returned exactly. | Yes |
| Graph | All 10 `derive` features and all 40 links of construction features (38 `datum_links`, two `links`) in part components point at `scaffold` (O1/O2) or `leg-scaffold` (O1/O3). No part references another part or the assembly. The library's two `body_transfer` features take their bodies from `bumper STEP` (C38) and `spacer STEP` (C39). All 122 sketches have dof 0, and all 1065 features are ok. | Yes |
| Parametric | `MOUNT_HOLE_HALF_SPACING` 14.25 to 14.75 mm (pair spacing 28.5 to 29.5 mm): all 12 Frame Top leg mount holes, all 12 Frame Bottom holes and both Bearing Axle Mount holes moved. Every pair measured 29.5 mm, and each Bearing Axle Mount hole stayed within 0.0001 mm of a Frame Top and a Frame Bottom hole. Restored, the holes, the placements and every body volume returned exactly. | Yes |
| Script round trip | `export-script --check` exits with 5, and every omission is an imported library body, a feature that uses one, or a material, appearance or visibility. A replay of the script alone builds all 175 non-imported placed bodies as the document has them. | Yes |

### Details

**Parts.** Tibia Right fails the frame distance limit. Its foot screw hole moved 0.092 mm and its peg hole 0.094 mm onto the leg scaffold's `foot_screw` and `foot_post`, which follow `geometry.py`'s feet. After the move, the `support` to `foot` distance is 52.3136 mm against the reference's 52.2624 mm. The `knee` to `support` distance differs by 0.0311 mm, within the limit. Tibia Left's frame distances now equal the reference's (0.0137 mm at the first run). Frame Top's largest difference is 0.0019 mm. Two parts have the reference's frame distances but other frame axes. Foot Shaft's `collar` and `tip` frames are parallel, where the reference's are turned 90° against each other. Foot Left's `collar` x axis is opposite its `foot` x axis, where the reference's are perpendicular. The joints place these parts correctly, as the agreement check shows.

**Agreement.** The largest difference is 0.0058 mm, at the knee Servo Mount of legs 0, 2, 3 and 5: 0.0038 mm translation and 6.5e-6 rad rotation. The rotation is common to all legs. It probably comes from Frame Top's `leg_N` axes, which now follow the part's own hole pairs. This was not traced.

**Interference.** The expected overlaps, the largest of each kind: MG996R in its Servo Mount (18, at most 152.1 mm³, bound 175), in the Bearing Axle Mount (12, 60.6 mm³, bound 70), in Coxa Bearing Side (6, 121.6 mm³, bound 140) and in Frame Top (6, 88.1 mm³, bound 100). Below 1 mm³ there are 12 contacts of at most 0.0026 mm³: MG996R with Tibia Right, and Foot Shaft with Foot Tip. Pairs whose bounding boxes do not meet were not checked, because they cannot overlap. The hidden scaffold bodies were not checked.

**Graph.** The check reads the `derive` and `datum_links` sources from `spooder.json`, and the two `body_transfer` features (`F24441`, `F24442`) from the live document. Foot Right takes only leg scaffold frames, so it has no reference to Foot Left.

**Restoring the document.** The pose and parametric checks changed a parameter and restored it. Afterwards every parameter equalled its value before the checks, and every placed body, hidden ones included, matched the saved file. The document was then saved again, to clear its modified state.

### Script round trip

`spooder.json` was exported on 2026-12-11 with the 0.85.0 AppImage: 1049 features in 2939 steps. It omits these items:

- The 14 `Base` features: the imported STEP bodies of the MG996R and the electronics mount.
- The two `body_transfer` features `bumper from STEP` and `spacer from STEP`, which use imported bodies.
- The materials (3), the appearances (2), and the bodies' visibility, materials and appearances (82).

So `export-script --check` cannot replay the document by itself, and exits with 5. Design D6 accepts exit 5 when every omission is of these kinds, and all are.

A replay of `spooder.json` alone (`cli run`) builds every other body. All 175 non-imported placed bodies match the document, the 35 hidden scaffold bodies included: volumes within 5.6e-16 relative (limit 1e-6), bounding boxes equal (limit 0.001 mm).

## Known limitations

- Tibia Right's `support` to `foot` frame distance differs from the reference by 0.0513 mm, over the 0.05 mm limit (see [Details](#details)). Someone must decide whether the reference or the leg scaffold's foot holes are right.
- Fixed axis vectors (`frame_override`) remain at the four knee frames `F24060`, `F24125`, `F24247` and `F24256`. They point at `geometry.py`'s tibia post hole (1.7767°), where the scaffold's `foot_post` gives 1.7635°. A change of the knee geometry leaves these axes behind.
- 23 frames keep fixed axes along their own component's x, y or z axis: coxa `F23033`, `F23036`, `F23039`, `F23042`, `F23045`, `F23048`, `F23505`, `F23506`, `F23516`, `F23518`, `F23536`, `F23538`, femur `F24058`, `F24059`, `F24124`, `F24126`, MG996R `F92`, `F93`, and `F7161`, `F7274`, `F7071`, `F7030`, `F7011`.
- Foot Right is built on Foot Left's scaffold frames and mirrored about `knee_mid_plane`, but it keeps its own copy of the features. A change to Foot Left's features must be made in Foot Right too.
- The Servo Mount, Bearing Axle Mount and Hubcap stay in their STL coordinates and derive no scaffold body. They take their shared values from parameters.
- The MG996R body has the material `generic_black_plastic` (1.2 g/cm³), which gives 37.9 g. The real servo weighs 55 g, so the model undercounts each servo's mass.
- The electronics mount is a placeholder of STEP bodies. It is not parametric until its rebuild.

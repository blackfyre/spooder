# Aecert's Hexapod V1: parametric parts

MitCad designs of the printed parts of Ryan Mirch's Aecert's Hexapod V1, written as command scripts from dimensions measured on its STLs (`hardware/aecert-hexapod-v1/stl/`), each part with its mount frames and its material. The build, the script contract and the checks are in the folder's README (`../README.md`).

## Source

- Repository: https://github.com/Ryan-Mirch/Aecerts_Hexapod_V1
- Commit `ca5ed27` (2024-04-09), the one Spooder's movement code was ported from and whose STLs `hardware/aecert-hexapod-v1/` holds unchanged.
- Licence: upstream states no licence; the author knows about Spooder's derived models and has raised no concerns, which is informal and grants no licence. These parts reproduce Aecert's design; they are not Spooder's own work, and no licence is granted for them here.

Each part is built in its STL's own coordinates, as a component of its group's design. Frame Top and Frame Bottom share one frame, the body frame (y forward, z up, the coxa pivots at z = 0), so the movement constants measured from them (`core/movement/body_geometry.h`) can be read off these solids too.

## Frame group

| Part | STL | Group script | Material |
|---|---|---|---|
| Frame Top | `hardware/aecert-hexapod-v1/stl/Frame Top.stl` | `frame.json` | PETG Black |
| Frame Bottom | `hardware/aecert-hexapod-v1/stl/Frame Bottom.stl` | `frame.json` | PETG Black |
| Servo Mount | `hardware/aecert-hexapod-v1/stl/Servo Mount.stl` | `frame.json` | PETG Orange |
| Bearing Axle Mount | `hardware/aecert-hexapod-v1/stl/Bearing Axle Mount.stl` | `frame.json` | PETG Black |
| Hubcap | `hardware/aecert-hexapod-v1/stl/Hubcap.stl` | `frame.json` | PETG Orange |

- Frame Top and Frame Bottom share their plan in `frame.json`'s "Frame" parameters: the outline, the six arms (each placed at the gait's mount angles, 0° and ±56° from the sides, the corner arms 10.53 mm further out), the coxa servo slots, the Bearing Axle Mount hole pairs (28.5 mm apart, 87.60 mm from the centre on the middle arms and 98.13 mm on the corners), the open middle and the frame screws. Each plate's own values are prefixed `TOP_` or `BOTTOM_`.
- Where an STL's arc is not exactly circular (Frame Top's and Frame Bottom's arc C inside the rim and walls, Frame Bottom's second rear arc), the constant is the least-squares circle through its vertices, and the parameter comments say so.
- Frame Top's side openings meet arc A and arc C in a sharp corner. The build123d model rounded that meet r 6 over a 1.19° turn, about 0.0003 mm deep (the porting acceptance's 0.000284 mm).
- Frame Bottom's chamfers are MitCad chamfers on the edges of each level (the underside, the blocks and the arms), with the STL's own unchamfered edges (the corner slots' ends, the middle's boundary) left out, and its 0.75 mm rear floor round is a fillet. The top's chamfer runs along thin walls that end against tangent faces, where a chamfer feature fails; it is cut as tapered extrudes instead: the servo pockets' profiles widened at 45° from 1 mm below the top, and the outline narrowed at 45° as a kept body that a 2 mm slab at the top is cut by, before the slab is cut from the frame. The wire tunnels are hexagon sections on construction planes along the outline's four straight sides.
- **Frame Bottom against its frozen STEP file:** maximum deviation 0.016 mm (STEP to MitCad), above the porting acceptance's 0.01 mm, at (19.516, 54.793, −14.74): the floor hole's corner where its x = 19.5 side meets arc C, just above the underside chamfer. The volume between the two solids there is 0.000017 mm³. The likely cause is the build123d model's chamfer emulation, whose wedges ran 0.01 mm past each edge and met beyond re-entrant corners (`_frame.chamfer_wedges`, in the version history); the MitCad chamfer stops at the corner. The difference is a sliver of face, not a feature, so the MitCad part is kept as it is.
- Servo Mount: the 15 mm ring and the 5 mm ear pads that `hardware/aecert-hexapod-v1/README.md` uses for the coxa servo's height.
- Bearing Axle Mount: the 9.4 mm base and the axle 9.90 mm off the screw line, from which the coxa pivots are placed.

### Frame figures against the record

The figures that `hardware/aecert-hexapod-v1/README.md` records about the frame group, measured on the built design: `build.py` finds each from the parts' faces in the group design it has just built and checks it against the record's figure to 0.01 mm (`comparisons.py`, the frame comparison), and fails when the record no longer states it. On Frame Top and Frame Bottom, each Bearing Axle Mount hole pair is 28.5 mm apart and square to its leg, 87.60 mm from the centre on the middle arms and 98.13 mm on the corner arms, at 0° and 56° from the x axis (an angle is compared as the arc it turns a hole through, to 0.01 mm); the Servo Mount's ring is 15 mm high, its ear pads 5 mm above it, and it is 57 mm long; the Bearing Axle Mount's base is 9.4 mm, and its axle is 9.90 mm off its screws' line. `checks/frame.json` measures related figures between the parts' own faces with MitCad's `measure` query, so the holes' places relative to one another, not their distances from the centre or angles from the x axis themselves (each pair's spacing, the distances across the arms between opposite pairs, each middle arm's hole to both holes of the next corner arm, and four further hole-to-hole distances, which together fix the twelve holes' places relative to one another, the Servo Mount's ring, pads and length, the base, and the axle from each screw hole) and expects Frame Top's six `coxa_cradle_N` frames at the coxa pivots.

## Coxa group

| Part | STL | Group script | Material |
|---|---|---|---|
| Coxa Horn Connector | `hardware/aecert-hexapod-v1/stl/Coxa Horn Connector.stl` | `coxa.json` | PETG Black |
| Coxa Horn Side | `hardware/aecert-hexapod-v1/stl/Coxa Horn Side.stl` | `coxa.json` | PETG Black |
| Coxa Bearing Connector | `hardware/aecert-hexapod-v1/stl/Coxa Bearing Connector.stl` | `coxa.json` | PETG Black |
| Coxa Bearing Side | `hardware/aecert-hexapod-v1/stl/Coxa Bearing Side.stl` | `coxa.json` | PETG Black |

- The sides share their plate in `coxa.json`'s shared parameters and sketches (the outline, the ears, the 28.5 mm hole pair and the chamfers); they differ in their place, their window (57.3 × 20 mm on the Horn Side; 40 × 20 mm with an 8 mm slot on the Bearing Side) and which holes are countersunk. Their volumes differ by 21 %, so neither is a mirror of the other.
- The connectors share their ring and tongue (built by the same steps in `coxa.json`), the Bearing Connector's turned 180° about its axis; they differ in the seat: the horn's r 10.1 recess with its five holes, or the bearing's r 11.2 bore over an r 9 hole.
- The Bearing Side's window chamfer is cut 0.001 mm short of 1 mm: at 1 mm it takes the slot's r 1 corners to nothing, which OpenCascade's chamfer cannot do.
- The connectors' seats, with their rounded rims and floors, are cut with a solid turned from their profile, not rounded with fillets, as the build123d models cut them.

### Coxa link geometry against the record

The coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records, measured on the built design (`build.py` finds each value from the coxa parts' faces in the group design it has just built and checks it against this table to 0.01 mm, `comparisons.py`). `checks/coxa.json` measures related figures with MitCad's `measure` query: the ring's height, the insert hole's distances from the coxa axis and the underside, the hole pair's spacing, the ears' spacing (60.2 mm) and each ear's distance from the pair's nearer hole (32.134 mm), the plate's length, and the ears' centres from its lower edge (44 mm) with their half discs' r 4.025. A difference above 0.05 mm is marked `disagrees`; none is.

| Value | Part | Recorded (mm) | Model (mm) | Disagreement |
|---|---|---|---|---|
| Insert hole from the coxa axis | Coxa Horn Connector | 21.5 | 21.500 |  |
| Ring height | Coxa Horn Connector | 8.05 | 8.050 |  |
| Insert hole above the underside | Coxa Horn Connector | 4.025 | 4.025 |  |
| Insert hole from the coxa axis | Coxa Bearing Connector | 21.5 | 21.500 |  |
| Ring height | Coxa Bearing Connector | 8.05 | 8.050 |  |
| Insert hole above the underside | Coxa Bearing Connector | 4.025 | 4.025 |  |
| Each ear from the hole pair's middle | Coxa Horn Side | 30.10 | 30.100 |  |
| Hole pair spacing | Coxa Horn Side | 28.5 | 28.500 |  |
| Side plate length | Coxa Horn Side | 68.25 | 68.250 |  |
| Side plate width | Coxa Horn Side | 48 | 48.025 |  |
| Each ear from the hole pair's middle | Coxa Bearing Side | 30.10 | 30.100 |  |
| Hole pair spacing | Coxa Bearing Side | 28.5 | 28.500 |  |
| Side plate length | Coxa Bearing Side | 68.25 | 68.250 |  |
| Side plate width | Coxa Bearing Side | 48 | 48.025 |  |

The plate's width is 48.025 mm to the top of its ears (r 4.025 round holes 25.5 mm beyond the pair's middle, and 18.5 mm to the plate's other edge), within 0.05 mm of the recorded 48.

## Femur group

| Part | STL | Group script | Material |
|---|---|---|---|
| Femur Horn Side | `hardware/aecert-hexapod-v1/stl/Femur Horn Side.stl` | `femur.json` | PETG Black |
| Femur Bearing Side | `hardware/aecert-hexapod-v1/stl/Femur Bearing Side.stl` | `femur.json` | PETG Black |
| Femur Support | `hardware/aecert-hexapod-v1/stl/Femur Support.stl` | `femur.json` | PETG Orange |

- Femur Horn Side and Femur Bearing Side share their plan in `femur.json`'s shared parameters: the 30 mm stadium outline round the two bore axes, 8.35 mm thick, the two lightening slots (their 45° sides running back on the horn side and forward on the bearing side), the countersunk middle hole and the recess over the web between the slots. Each side's component holds its first bore's axis and its own bores: the horn side an r 10.098 horn recess with four screw holes 6.8 mm off each axis, the bearing side an r 11.2 bearing pocket over an r 9.0 hole through its floor.
- **Axis-to-axis length.** Both sides place their second bore `AXIS_TO_AXIS` (110.000 mm, a parameter of `femur.json`) along x from their first. Circle fits to the bores give 110.000 mm on both STLs, on every section; `hardware/aecert-hexapod-v1/README.md` gives the femur as 108 mm ("Measured on Spooder"), 2 mm less. The parameter takes the STLs' value; correcting that README's 108 is a follow-up. It is the printed parts' bore spacing, not the movement's femur link length (`FEMUR_LENGTH`, 116 mm). `checks/femur.json` measures both sides' bore axes `AXIS_TO_AXIS` apart, sets it to 120 mm, and checks that both sides' second bores and their `knee` frames follow it.
- Femur Support's sides and the two rounded ends of the plates' web recess are parabolas, not arcs (a parabola fits their vertices to 0.006 mm and 0.005 mm, a circle only to 0.081 mm and 0.07 mm), so each is modelled as a quadratic Bézier, which is exactly a parabola.

## Feet group

| Part | STL | Group script | Material |
|---|---|---|---|
| Foot Shaft | `hardware/aecert-hexapod-v1/stl/Foot Shaft.stl` | `feet.json` | PETG Black |
| Foot Left | `hardware/aecert-hexapod-v1/stl/Foot Left.stl` | `feet.json` | PETG Orange |
| Foot Right | `hardware/aecert-hexapod-v1/stl/Foot Right.stl` | `feet.json` | PETG Orange |
| Foot Tip | `hardware/aecert-hexapod-v1/stl/Foot Tip.stl` | `feet.json` | PETG Black |

- Foot Left: the foot half in `feet.json`, a plate with a block at the low-y end, the serpentine flexure, and a raised boss with a screw hole and a round post at the high-y end; a tented channel runs along y under the plate, crossed by a tented pocket in the block. Its sides that look straight are arcs (r 194.42 and r 296.47), and its chamfers are cut as the sides' tapered outline, not as OpenCascade chamfers.
- The flexure is a meander along x whose cuts are written out in one sketch of `feet.json`, one cut per turn, placed by these parameters; a change of them rebuilds both feet (Foot Right is Foot Left's body mirrored and moved), but a change of `FLEXURE_TURNS` also needs that sketch edited:

  | Parameter | Value | Meaning |
  |---|---|---|
  | `LEFT_X`, `FLEXURE_START_Y` | 104.765, 64.811 mm | where the path starts: the first beam's lower side, at the plate's left side |
  | `FLEXURE_TURNS` | 17 | turns, alternately right and left, the first on the right (18 beams); the flexure cuts' sketch writes out one cut per turn for these 17, so a change of the count also needs cuts added to or removed from that sketch |
  | `FLEXURE_PITCH` | 1.5 mm | from one beam to the next |
  | `RIGHT_X` | 121.479 mm | the plate's right side: a beam's run is `RIGHT_X - LEFT_X`, 16.714 mm |
  | `FLEXURE_TURN_RADIUS` | 0.875 mm | the turns' outer corners |
  | `FLEXURE_BEAM_WIDTH` | 1.0 mm | the beams along the runs |
  | `FLEXURE_TURN_WIDTH` | 2.0 mm | the turns, from the side to where the cut ends |
  | `FLEXURE_BLOCK_GAP` | 0.75 mm | the first cut, between the block and the first beam |

  The cuts' width (pitch less beam width, 0.5 mm) and their end rounds (half that width) follow from these, so a retuned beam width still builds a valid solid.
- Foot Right is not modelled on its own: its STL is Foot Left's reflected across x and moved 1.069 mm towards −y, which a mirror plane cannot express, so `feet.json` copies Foot Left's body into Foot Right's component, mirrors it across the plane x = `MIRROR_X` (124.4452) and moves it by `RIGHT_OFFSET_Y` (−1.0691 mm), both measured from the two STLs' bounding boxes. A retuned flexure changes both feet.
- Foot Shaft: a hexagonal shaft (flats 4 mm apart, 45° sides meeting 4.5 mm from the axis, those points rounded 0.8 mm), a half-hexagon pin with a slanted end, an upright collar and a 5 mm tongue.
- Foot Tip: a 10.4 mm cylinder whose top edge is a 4.5 mm round, turned as one profile, with an octagonal socket 5.15 mm deep in its underside.

## Tibia group

| Part | STL | Group script | Material |
|---|---|---|---|
| Tibia Left | `hardware/aecert-hexapod-v1/stl/Tibia Left.stl` | `tibia.json` | PETG Black |
| Tibia Right | `hardware/aecert-hexapod-v1/stl/Tibia Right.stl` | `tibia.json` | PETG Black |
| Tibia Support | `hardware/aecert-hexapod-v1/stl/Tibia Support.stl` | `tibia.json` | PETG Orange |

- **Why the plates are not a mirrored pair.** Tibia Right's STL is Tibia Left's plate in mirror image placed by a glide reflection (a reflection with a rotation and a translation in the plane), which one mirror plane cannot express, and the two differ in their holes. So `tibia.json` draws the plate once, from the group's shared parameters, in its own frame (the origin midway between the Servo Mount's screw holes, s along the tibia towards the foot), and each side's component places it by its measured `ORIGIN` and `ANGLE` (Tibia Left mirrored) and cuts its own holes: Tibia Left's foot-end hole is countersunk for the foot's M3 × 25 screw; Tibia Right's is a blind hole for the M3 heat-set insert that screw runs into (`INSERT_RADIUS` 2.2 mm, `INSERT_DEPTH` 5.85 mm), and its Servo Mount holes are countersunk underneath. A shared plate value changes both sides; `checks/tibia.json` checks that with the foot end's offset (both plates change, the support does not), that Tibia Right's insert radius changes Tibia Right only, and that a Tibia Support dimension changes Tibia Support only.
- The plate: a fork round the Servo Mount (57 × 37 mm, r 7 corners, a 20 mm slot), then two pairs of large arcs tangent to the arms (the outline r 290.311 and r 196.612, the inner pair r 264.61 and r 208.288), 8 mm bars across them separating the slot's end and two pockets, a straight foot end with a 12 mm wall, r 4 inside corners and 1 mm chamfers, 8.2 mm thick.
- Tibia Support follows the plate's arcs and bars from the shared parameters: a 14.9 mm tall shell with 1 mm edge chamfers, an open cradle with a 0.5 mm cap, two locating nubs up to z 10.4, two blind pilot holes, two screw holes and a trapezoid tunnel normal to the foot end. Its STL's regions touch along a line at z 5.0 (the cap below and the nubs above); modelled as they are, MitCad gives one closed solid, so **no bridge** is needed and none is modelled.

## Mount frames

Each part carries the MitCad mount frames below, each on the part's own parametric geometry, in its STL's coordinates. A frame is named after what mates there. The frames on both sides of a rigid mate coincide when the assembly is put together, so the joint between them has offset 0 and angle 0 (turned over where two faces meet, with `flip`). A revolute mate's two frames have their z axes on the joint's axis; its zero angle and sign are the assembly's (`mitcad-assembly`). A frame on the receiving side of a mate carries the placed part's frame in the receiving part's coordinates.

The last column is the `hardware/spooder-assembly/geometry.py` expression of the frame in the part's coordinates, which the build compares each built frame with (origin within 10⁻⁶ mm, each axis within 10⁻⁹) while that module exists. It may name geometry.py's names, `frame(origin, x, z)` (the frame at `origin`, z along `z`, x along the part of `x` square to it) and `inv(m)`. A placed part's frame is the source frame of the `frames(...)` call that places it; a receiving frame is the composition of geometry.py's placements. The build also fails when a frame that geometry.py's placements require (the placing frame of each part it places, Frame Top's pivot and coxa cradle frames, and the hip and knee cradles' frames) is missing from these tables or from the part. Foot Right's `foot` must also lie on its screw hole's axis (r 1.6 mm), read from the hole's edge. Each frame's Kind is its mount's `joint` (rigid when not given), which the build checks too.

**Frames held at geometry.py's values.** geometry.py places the tibia by its own circle fits of the plates' holes, which lie up to 0.03 mm from this model's holes and faces, beyond the 10⁻⁶ mm the check allows. So the origins of Tibia Right's `knee`, `knee_cradle`, `support` and `foot`, Tibia Left's `knee`, `axle_mount` and `foot`, and Tibia Support's `support` are sketch points held by named parameters (`RIGHT_KNEE_X` to `SUPPORT_SUPPORT_Z` in `tibia.json`). Each parameter holds geometry.py's value and names its expression. These frames do not follow the plates' parameters; `mitcad-assembly`, which retires geometry.py, moves them onto the plates' own geometry.

The servo's `horn` (`mitcad-assembly`'s MG996R) is taken at the spline's tip on the shaft's axis, 28.5 mm from the cradle's origin (`TIP_C`), with the cradle's axes; the `horn` frames below are placed there.

### Frame Top

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `body` | rigid | Frame Bottom `body`; the Electronics Mount | the origin planes' point (the body frame: x right, y forward, z up, the pivots at z 0) | `IDENTITY` |
| `leg_0` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 0's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(0)` |
| `leg_1` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 1's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(1)` |
| `leg_2` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 2's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(2)` |
| `leg_3` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 3's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(3)` |
| `leg_4` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 4's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(4)` |
| `leg_5` | revolute | Coxa Horn Connector `leg` (the coxa joint) | pivot 5's bearing axis at z 0, x outward through the pivot, z up | `leg_placement(5)` |
| `coxa_cradle_0` | rigid | Servo Mount `cradle` (coxa servo 0) | pivot 0's axis in the coxa Servo Mount ring's mid-plane (z 8.5), z down, x inboard | `chain(leg_placement(0), coxa_cradle_in_leg())` |
| `coxa_cradle_1` | rigid | Servo Mount `cradle` (coxa servo 1) | pivot 1's axis at z 8.5, z down, x inboard | `chain(leg_placement(1), coxa_cradle_in_leg())` |
| `coxa_cradle_2` | rigid | Servo Mount `cradle` (coxa servo 2) | pivot 2's axis at z 8.5, z down, x inboard | `chain(leg_placement(2), coxa_cradle_in_leg())` |
| `coxa_cradle_3` | rigid | Servo Mount `cradle` (coxa servo 3) | pivot 3's axis at z 8.5, z down, x inboard | `chain(leg_placement(3), coxa_cradle_in_leg())` |
| `coxa_cradle_4` | rigid | Servo Mount `cradle` (coxa servo 4) | pivot 4's axis at z 8.5, z down, x inboard | `chain(leg_placement(4), coxa_cradle_in_leg())` |
| `coxa_cradle_5` | rigid | Servo Mount `cradle` (coxa servo 5) | pivot 5's axis at z 8.5, z down, x inboard | `chain(leg_placement(5), coxa_cradle_in_leg())` |
| `axle_mount_0` | rigid | Bearing Axle Mount `seat` (pivot 0) | pivot 0's axis on the upper face (z 25.75), z up, x outward | `chain(leg_placement(0), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `axle_mount_1` | rigid | Bearing Axle Mount `seat` (pivot 1) | pivot 1's axis on the upper face, z up, x outward | `chain(leg_placement(1), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `axle_mount_2` | rigid | Bearing Axle Mount `seat` (pivot 2) | pivot 2's axis on the upper face, z up, x outward | `chain(leg_placement(2), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `axle_mount_3` | rigid | Bearing Axle Mount `seat` (pivot 3) | pivot 3's axis on the upper face, z up, x outward | `chain(leg_placement(3), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `axle_mount_4` | rigid | Bearing Axle Mount `seat` (pivot 4) | pivot 4's axis on the upper face, z up, x outward | `chain(leg_placement(4), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `axle_mount_5` | rigid | Bearing Axle Mount `seat` (pivot 5) | pivot 5's axis on the upper face, z up, x outward | `chain(leg_placement(5), fixed_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |

### Frame Bottom

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `body` | rigid | Frame Top `body` | the origin planes' point (the body frame) | `IDENTITY` |

### Servo Mount

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `cradle` | rigid | Frame Top `coxa_cradle_N`, Coxa Horn Side `hip_cradle`, Tibia Right `knee_cradle`; the MG996R's `cradle` | the shaft's axis, 9.9 mm from the screw pair's middle, in the ring's mid-plane (z 13.5), z towards the ear pads, x towards the screw pair | `inv(mount_in_cradle())` |

### Bearing Axle Mount

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `seat` | rigid | Frame Top `axle_mount_N`, Coxa Bearing Side `axle_mount`, Tibia Left `axle_mount` | the axle's axis on the base's underside (z 0), z up the axle, x along +x | `frame((*BAM_AXLE, 0), X, Z)` |

### Hubcap

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `seat` | revolute | Coxa Bearing Connector `hubcap`, Femur Bearing Side `hip_hubcap` and `knee_hubcap` (it turns with the axle it is keyed to) | the axis on the underside (z 45.225), z up, x along +x | `frame((*HUBCAP_CENTRE, HUBCAP_BASE_Z), X, Z)` |

### Coxa Horn Connector

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `coxa_axis` | rigid | Coxa Horn Connector's place in the coxa link (the link's other parts mate with its frames below) | the ring's axis on its underside, x along the tongue, z up | `frame((*HORN_CONNECTOR[0], HORN_CONNECTOR[1]), X, Z)` |
| `leg` | revolute | Frame Top `leg_N` (the coxa joint) | the ring's axis 24.225 mm above the underside (the pivots' height), x along the tongue, z up | `inv(coxa_parts()["Coxa Horn Connector"])` |
| `horn` | revolute | the coxa servo's `horn` | the ring's axis at the spline's tip, 4.225 mm above the underside, z down the shaft | `chain(inv(coxa_parts()["Coxa Horn Connector"]), coxa_cradle_in_leg(), translation((0, 0, TIP_C)))` |
| `horn_side` | rigid | Coxa Horn Side `pair` | on the tongue's horn-side face's plane, at the side plate's hole-pair middle (47 mm out, 9.9 mm above the pivots) | `chain(inv(coxa_parts()["Coxa Horn Connector"]), coxa_parts()["Coxa Horn Side"], frame((*COXA_PLATE_MIDDLES["Coxa Horn Side"], 0), neg(Y), Z))` |
| `bearing_side` | rigid | Coxa Bearing Side `pair` | on the tongue's other face's plane, at the side plate's hole-pair middle | `chain(inv(coxa_parts()["Coxa Horn Connector"]), coxa_parts()["Coxa Bearing Side"], frame((*COXA_PLATE_MIDDLES["Coxa Bearing Side"], 0), neg(Y), Z))` |
| `bearing_connector` | rigid | Coxa Bearing Connector `coxa_axis` | the ring's axis on the Coxa Bearing Connector's upper face's plane (68.25 mm above the underside), z down | `chain(inv(coxa_parts()["Coxa Horn Connector"]), coxa_parts()["Coxa Bearing Connector"], frame((*BEARING_CONNECTOR[0], BEARING_CONNECTOR[1]), neg(X), Z))` |

### Coxa Bearing Connector

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `coxa_axis` | rigid | Coxa Horn Connector `bearing_connector` | the ring's axis on its lower face in the STL (the upper face as assembled), x away from the tongue, z +z | `frame((*BEARING_CONNECTOR[0], BEARING_CONNECTOR[1]), neg(X), Z)` |
| `hubcap` | revolute | Hubcap `seat` (the coxa's hubcap, keyed to Frame Top's axle) | the ring's axis on that face, z out of it | `chain(inv(coxa_parts()["Coxa Bearing Connector"]), fixed_parts()["Hubcap"], frame((*HUBCAP_CENTRE, HUBCAP_BASE_Z), X, Z))` |

### Coxa Horn Side

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `pair` | rigid | Coxa Horn Connector `horn_side` | the 28.5 mm hole pair's middle on the plate's lower face (z 0), x along −y, z +z | `frame((*COXA_PLATE_MIDDLES["Coxa Horn Side"], 0), neg(Y), Z)` |
| `hip_cradle` | rigid | Servo Mount `cradle` (the femur servo) | the hip axis, 9.9 mm from the hole pair's middle, in the femur Servo Mount ring's mid-plane (7.5 mm off the plate's inner face), z towards the horn side, x towards the hole pair | `chain(inv(coxa_parts()["Coxa Horn Side"]), hip_cradle_in_leg())` |

### Coxa Bearing Side

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `pair` | rigid | Coxa Horn Connector `bearing_side` | the 28.5 mm hole pair's middle on the plate's lower face (z 0), x along −y, z +z | `frame((*COXA_PLATE_MIDDLES["Coxa Bearing Side"], 0), neg(Y), Z)` |
| `axle_mount` | rigid | Bearing Axle Mount `seat` (the hip's) | the hip axis on the plate's outer face, z outward | `chain(inv(coxa_parts()["Coxa Bearing Side"]), coxa_parts()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |

### Femur Horn Side

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `hip` | rigid | Femur Horn Side's place in the femur (the femur's other parts mate with its frames below) | the first bore's axis on the lower face (z 0), x towards the second bore, z +z | `frame((*FEMUR_BORES["Femur Horn Side"], 0), X, Z)` |
| `horn` | revolute | the femur servo's `horn` (the hip joint) | the first bore's axis at the spline's tip, 4.375 mm in from the outer face, z towards the outer face | `chain(inv(femur_in_hip_cradle()["Femur Horn Side"]), translation((0, 0, TIP_C)))` |
| `knee` | revolute | Tibia Right `knee` and Tibia Left `knee` (the knee joint); Femur Bearing Side `knee` | the second bore's axis (110 mm from the first) in the knee Servo Mount ring's mid-plane, z along the knee servo's shaft | `chain(inv(femur_in_hip_cradle()["Femur Horn Side"]), translation(scale(FEMUR_DIR, FEMUR_LENGTH)), knee_to_femur())` |
| `support` | rigid | Femur Support `support` | the Femur Support's middle, over the recess round the middle hole | `chain(inv(femur_in_hip_cradle()["Femur Horn Side"]), femur_in_hip_cradle()["Femur Support"], frame((SUPPORT_CENTRE[0], SUPPORT_START_Y + SUPPORT_LENGTH / 2, SUPPORT_CENTRE[1]), X, neg(Y)))` |

### Femur Bearing Side

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `hip` | rigid | Femur Bearing Side's place in the femur (it mates by `knee`) | the first bore's axis on the lower face (z 0), x towards the second bore, z +z | `frame((*FEMUR_BORES["Femur Bearing Side"], 0), X, Z)` |
| `knee` | revolute | Femur Horn Side `knee` | the second bore's axis in the knee Servo Mount ring's mid-plane, z along the knee servo's shaft | `chain(inv(femur_in_hip_cradle()["Femur Bearing Side"]), translation(scale(FEMUR_DIR, FEMUR_LENGTH)), knee_to_femur())` |
| `hip_hubcap` | revolute | Hubcap `seat` (the coxa link's, keyed to the hip's axle) | the first bore's axis on the outer face, z outward | `chain(inv(femur_in_hip_cradle()["Femur Bearing Side"]), hubcap_in_cradle(BEARING_PLATE_OUTER), frame((*HUBCAP_CENTRE, HUBCAP_BASE_Z), X, Z))` |
| `knee_hubcap` | revolute | Hubcap `seat` (the tibia's, keyed to the knee's axle) | the second bore's axis on the outer face, z outward | `chain(inv(femur_in_hip_cradle()["Femur Bearing Side"]), translation(scale(FEMUR_DIR, FEMUR_LENGTH)), knee_to_femur(), tibia_in_knee()["Hubcap"], frame((*HUBCAP_CENTRE, HUBCAP_BASE_Z), X, Z))` |

### Femur Support

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `support` | rigid | Femur Horn Side `support` | the middle of its length on its section's centre, x along +x, z along −y | `frame((SUPPORT_CENTRE[0], SUPPORT_START_Y + SUPPORT_LENGTH / 2, SUPPORT_CENTRE[1]), X, neg(Y))` |

### Tibia Right

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `knee` | revolute | Femur Horn Side `knee` (the knee joint); Tibia Left `knee`, turned over | the knee axis (9.9 mm from the 28.5 mm pair's middle, towards the fork's tips) 7.5 mm above the inner face, x towards the post's hole, z +z | `frame((*knee_in_stl("Tibia Right"), TIBIA_INNER_Z + HALF_GAP), sub((*TIBIA_HOLES["Tibia Right"]["post"], 0), (*knee_in_stl("Tibia Right"), 0)), Z)` |
| `knee_cradle` | rigid | Servo Mount `cradle` (the knee servo) | the knee axis in the gap's mid-plane, z along the knee servo's shaft, x towards the 28.5 mm pair's middle | `chain(inv(plate_in_knee("Tibia Right")), knee_cradle_in_knee())` |
| `support` | rigid | Tibia Support `support` | the first support hole's axis, 14.95 mm above the inner face, x towards the second hole | `chain(inv(plate_in_knee("Tibia Right")), support_in_knee(), frame((*SUPPORT_HOLES[0], 0), sub((*SUPPORT_HOLES[1], 0), (*SUPPORT_HOLES[0], 0)), Z))` |
| `foot` | rigid | Foot Left `foot` | the insert hole's axis in the gap's mid-plane, x towards the post's hole | `chain(inv(plate_in_knee("Tibia Right")), foot_left_in_knee(), frame((*FOOT_HOLE, 0), sub((*FOOT_POST, 0), (*FOOT_HOLE, 0)), Z))` |

### Tibia Left

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `knee` | revolute | Femur Horn Side `knee` (the knee joint); Tibia Right `knee`, turned over | the knee axis 7.5 mm above the inner face, x towards the post's hole, z +z | `frame((*knee_in_stl("Tibia Left"), TIBIA_INNER_Z + HALF_GAP), sub((*TIBIA_HOLES["Tibia Left"]["post"], 0), (*knee_in_stl("Tibia Left"), 0)), Z)` |
| `axle_mount` | rigid | Bearing Axle Mount `seat` (the knee's) | the knee axis on the plate's outer face, z outward | `chain(inv(plate_in_knee("Tibia Left")), tibia_in_knee()["Bearing Axle Mount"], frame((*BAM_AXLE, 0), X, Z))` |
| `foot` | rigid | Foot Right `foot` | the foot screw's hole axis in the gap's mid-plane, x towards the post's hole | `chain(inv(plate_in_knee("Tibia Left")), foot_right_in_knee(), frame((2 * FOOT_MIRROR_X - FOOT_HOLE[0], FOOT_HOLE[1] + FOOT_RIGHT_OFFSET_Y, 0), neg(X), Z))` |

### Tibia Support

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `support` | rigid | Tibia Right `support` | the first insert hole's axis on the underside (z 0), x towards the second hole | `frame((*SUPPORT_HOLES[0], 0), sub((*SUPPORT_HOLES[1], 0), (*SUPPORT_HOLES[0], 0)), Z)` |

### Foot Left

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `foot` | rigid | Tibia Right `foot`; Foot Right `foot`, turned over | the screw hole's axis on the joint face (z 0), x towards the post | `frame((*FOOT_HOLE, 0), sub((*FOOT_POST, 0), (*FOOT_HOLE, 0)), Z)` |
| `collar` | rigid | Foot Shaft `collar` | the channel's axis at the pocket's middle on the joint face, x along the channel (+y), z along −x | `chain(shaft_in_foot_left(), frame((COLLAR_MID_X, *SHAFT_AXIS), X, Z))` |

### Foot Right

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `foot` | rigid | Tibia Left `foot`; Foot Left `foot`, turned over | the screw hole's axis on the joint face (z 0), x towards the post (−x) | `frame((2 * FOOT_MIRROR_X - FOOT_HOLE[0], FOOT_HOLE[1] + FOOT_RIGHT_OFFSET_Y, 0), neg(X), Z)` |

### Foot Shaft

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `collar` | rigid | Foot Left `collar` | the shaft's axis at the collar's middle, x along the shaft, z towards the collar | `frame((COLLAR_MID_X, *SHAFT_AXIS), X, Z)` |
| `tip` | rigid | Foot Tip `tip` | the shaft's axis at the tongue's end, z along the shaft (+x), x up (+z) | `chain(tip_in_shaft(), frame((*TIP_CENTRE, TIP_SOCKET_ROOF), X, Z))` |

### Foot Tip

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `tip` | rigid | Foot Shaft `tip` | its axis at the socket's roof, z up, x along +x | `frame((*TIP_CENTRE, TIP_SOCKET_ROOF), X, Z)` |

## Groups still to model

Each is a later change adding its components to a group script (with the finish and check scripts), its tables here and a `CHANGELOG.md` line:

- **Plates:** Leg Parts A, Leg Parts B and Foot Left Right, arrangements of the single parts.

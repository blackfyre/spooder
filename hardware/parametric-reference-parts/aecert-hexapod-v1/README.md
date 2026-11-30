# Aecert's Hexapod V1: parametric parts

Parametric solids of the printed parts of Ryan Mirch's Aecert's Hexapod V1, modelled from dimensions measured on its STLs (`hardware/aecert-hexapod-v1/stl/`), checked against them and exported as STEP. The build, the part contract and the gates are in the folder's README (`../README.md`).

## Source

- Repository: https://github.com/Ryan-Mirch/Aecerts_Hexapod_V1
- Commit `ca5ed27` (2024-04-09), the one Spooder's movement code was ported from and whose STLs `hardware/aecert-hexapod-v1/` holds unchanged.
- Licence: upstream states no licence; the author knows about Spooder's derived models and has raised no concerns, which is informal and grants no licence. These parts reproduce Aecert's design; they are not Spooder's own work, and no licence is granted for them here.

Each part is built in its STL's own coordinates. Frame Top and Frame Bottom share one frame, the body frame (y forward, z up, the coxa pivots at z = 0), so the movement constants measured from them (`core/movement/body_geometry.h`) can be read off these solids too.

## Frame group

Every part passes the global gates (`../README.md`, "Gates and tolerances"); none declares an exception. The measured values are from `build.py --check` on 2026-11-11.

| Part | Part file | STL | STEP | Volume | Max deviation | 95th percentile | Exception |
|---|---|---|---|---|---|---|---|
| Frame Top | `parts/frame_top.py` | `hardware/aecert-hexapod-v1/stl/Frame Top.stl` | `step/Frame Top.step` | 0.109 % | 0.067 mm | 0.032 mm | none |
| Frame Bottom | `parts/frame_bottom.py` | `hardware/aecert-hexapod-v1/stl/Frame Bottom.stl` | `step/Frame Bottom.step` | 0.106 % | 0.123 mm | 0.032 mm | none |
| Servo Mount | `parts/servo_mount.py` | `hardware/aecert-hexapod-v1/stl/Servo Mount.stl` | `step/Servo Mount.step` | 0.001 % | 0.100 mm | 0.002 mm | none |
| Bearing Axle Mount | `parts/bearing_axle_mount.py` | `hardware/aecert-hexapod-v1/stl/Bearing Axle Mount.stl` | `step/Bearing Axle Mount.step` | 0.003 % | 0.004 mm | 0.002 mm | none |
| Hubcap | `parts/hubcap.py` | `hardware/aecert-hexapod-v1/stl/Hubcap.stl` | `step/Hubcap.step` | 0.019 % | 0.003 mm | 0.001 mm | none |

Limits: volume 0.5 %, maximum deviation 0.20 mm, 95th percentile 0.05 mm, bounding box 0.15 mm (every frame part within 0.025 mm).

- Frame Top and Frame Bottom share their plan in `parts/_frame.py`: the outline, the six arms (one modelled, placed at the gait's mount angles, 0° and ±56° from the sides, the corner arms 10.53 mm further out), the coxa servo slots, the Bearing Axle Mount hole pairs (28.5 mm apart, 87.60 mm from the centre on the middle arms and 98.13 mm on the corners), the open middle and the frame screws.
- Where an STL's arc is not exactly circular (Frame Top's and Frame Bottom's arc C inside the rim and walls, Frame Bottom's second rear arc), the constant is the least-squares circle through its vertices, and its comment says so.
- Frame Bottom's chamfers are cut as one wedge per convex edge (`_frame.chamfered`), where OpenCascade's chamfer fails on its thin walls; the STL's own unchamfered edges and its 0.75 mm rear floor round are modelled as it has them.
- Servo Mount: the 15 mm ring and the 5 mm ear pads that `hardware/aecert-hexapod-v1/README.md` uses for the coxa servo's height.
- Bearing Axle Mount: the 9.4 mm base and the axle 9.90 mm off the screw line, from which the coxa pivots are placed.

## Coxa group

Every part passes the global gates (`../README.md`, "Gates and tolerances"); none declares an exception. The measured values are from `build.py --check` on 2026-11-11.

| Part | Part file | STL | STEP | Volume | Max deviation | 95th percentile | Exception |
|---|---|---|---|---|---|---|---|
| Coxa Horn Connector | `parts/coxa_horn_connector.py` | `hardware/aecert-hexapod-v1/stl/Coxa Horn Connector.stl` | `step/Coxa Horn Connector.step` | 0.022 % | 0.017 mm | 0.002 mm | none |
| Coxa Horn Side | `parts/coxa_horn_side.py` | `hardware/aecert-hexapod-v1/stl/Coxa Horn Side.stl` | `step/Coxa Horn Side.step` | 0.001 % | 0.004 mm | 0.003 mm | none |
| Coxa Bearing Connector | `parts/coxa_bearing_connector.py` | `hardware/aecert-hexapod-v1/stl/Coxa Bearing Connector.stl` | `step/Coxa Bearing Connector.step` | 0.021 % | 0.018 mm | 0.002 mm | none |
| Coxa Bearing Side | `parts/coxa_bearing_side.py` | `hardware/aecert-hexapod-v1/stl/Coxa Bearing Side.stl` | `step/Coxa Bearing Side.step` | 0.003 % | 0.004 mm | 0.003 mm | none |

Limits: volume 0.5 %, maximum deviation 0.20 mm, 95th percentile 0.05 mm, bounding box 0.15 mm (every coxa part within 0.004 mm).

The STLs' own chord error (`build.py --chord-error`), far below the 0.15 mm above which a part would need a tessellation exception: Coxa Horn Connector 0.003 mm (r 10.10, n 123, the horn's recess), Coxa Horn Side 0.004 mm (r 7.00, n 92, the corners between the ears), Coxa Bearing Connector 0.003 mm (r 11.20, n 130, the bearing's seat), Coxa Bearing Side 0.004 mm (r 7.00, n 92).

- The sides share their plate in `parts/_coxa.py` (the outline, the ears, the 28.5 mm hole pair and the chamfers); they differ in their place, their window (57.3 × 20 mm on the Horn Side; 40 × 20 mm with an 8 mm slot on the Bearing Side) and which holes are countersunk. Their volumes differ by 21 %, so neither is a mirror of the other.
- The connectors share their ring and tongue in `parts/_coxa.py`, the Bearing Connector's turned 180° about its axis; they differ in the seat: the horn's r 10.1 recess with its five holes, or the bearing's r 11.2 bore over an r 9 hole.
- The Bearing Side's window chamfer is cut 0.001 mm short of 1 mm: at 1 mm it takes the slot's r 1 corners to nothing, which OpenCascade's chamfer cannot do.
- The connectors' seats, with their rounded rims and floors, are cut with a solid turned from their profile, not rounded with fillets: the fillets' tori come out of the STEP as open shells in solidcraft-cli 0.30.1, as the Bearing Axle Mount's boss foot did.

### Coxa link geometry against the record

The coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records, measured on the built solids (`test_coxa.py` finds each value from the solid's faces and checks it against this table to 0.01 mm). A difference above 0.05 mm is marked `disagrees`; none is.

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

Every part passes the global gates; none declares an exception. The measured values are from `build.py --check` on 2026-11-11.

| Part | Part file | STL | STEP | Volume | Max deviation | 95th percentile | Exception |
|---|---|---|---|---|---|---|---|
| Femur Horn Side | `parts/femur_horn_side.py` | `hardware/aecert-hexapod-v1/stl/Femur Horn Side.stl` | `step/Femur Horn Side.step` | 0.000 % | 0.013 mm | 0.004 mm | none |
| Femur Bearing Side | `parts/femur_bearing_side.py` | `hardware/aecert-hexapod-v1/stl/Femur Bearing Side.stl` | `step/Femur Bearing Side.step` | 0.013 % | 0.013 mm | 0.005 mm | none |
| Femur Support | `parts/femur_support.py` | `hardware/aecert-hexapod-v1/stl/Femur Support.stl` | `step/Femur Support.step` | 0.022 % | 0.007 mm | 0.004 mm | none |

Limits: volume 0.5 %, maximum deviation 0.20 mm, 95th percentile 0.05 mm, bounding box 0.15 mm (every femur part within 0.007 mm). The STLs' chord error (`build.py --chord-error`) is 0.007 mm on both side plates and 0.003 mm on Femur Support, well under the 0.15 mm above which a tessellation exception would be declared.

- Femur Horn Side and Femur Bearing Side share their plan in `parts/_femur.py`: the 30 mm stadium outline round the two bore axes, 8.35 mm thick, the two lightening slots (their 45° sides running back on the horn side and forward on the bearing side), the countersunk middle hole and the recess over the web between the slots. Each part file holds its first bore's axis and its own bores: the horn side an r 10.098 horn recess with four screw holes 6.8 mm off each axis, the bearing side an r 11.2 bearing pocket over an r 9.0 hole through its floor.
- **Axis-to-axis length.** Both sides place their second bore `AXIS_TO_AXIS` (110.000 mm, `parts/_femur.py`) along x from their first. Circle fits to the bores give 110.000 mm on both STLs, on every section; `hardware/aecert-hexapod-v1/README.md` gives the femur as 108 mm ("Measured on Spooder"), 2 mm less. The constant takes the STLs' value, which the gates hold the solids to; correcting that README's 108 is a follow-up. It is the printed parts' bore spacing, not the movement's femur link length (`FEMUR_LENGTH`, 116 mm). `test_femur.py` finds both sides' bore axes from the built solids' cylindrical faces, checks they lie `AXIS_TO_AXIS` apart to 0.01 mm, and rebuilds both with the constant raised by 1 mm to check they follow it.
- Femur Support's sides and the two rounded ends of the plates' web recess are parabolas, not arcs (a parabola fits their vertices to 0.006 mm and 0.005 mm, a circle only to 0.081 mm and 0.07 mm), so each is modelled as a quadratic Bézier, which is exactly a parabola, and needs no exception.

## Feet group

Every part passes the global gates (`../README.md`, "Gates and tolerances"); none declares an exception. Their STLs' chord error (`build.py --chord-error`) is 0.003 mm each, well under the 0.15 mm above which a tessellation exception is needed, and every feature is a flat, a 35° or 45° face, or a circular round or arc, so none needs a freeform exception. The measured values are from `build.py --check` on 2026-11-11.

| Part | Part file | STL | STEP | Volume | Max deviation | 95th percentile | Exception |
|---|---|---|---|---|---|---|---|
| Foot Shaft | `parts/foot_shaft.py` | `hardware/aecert-hexapod-v1/stl/Foot Shaft.stl` | `step/Foot Shaft.step` | 0.022 % | 0.003 mm | 0.002 mm | none |
| Foot Left | `parts/foot_left.py` | `hardware/aecert-hexapod-v1/stl/Foot Left.stl` | `step/Foot Left.step` | 0.037 % | 0.035 mm | 0.002 mm | none |
| Foot Right | `parts/foot_right.py` | `hardware/aecert-hexapod-v1/stl/Foot Right.stl` | `step/Foot Right.step` | 0.037 % | 0.035 mm | 0.002 mm | none |
| Foot Tip | `parts/foot_tip.py` | `hardware/aecert-hexapod-v1/stl/Foot Tip.stl` | `step/Foot Tip.step` | 0.188 % | 0.007 mm | 0.004 mm | none |

Limits: volume 0.5 %, maximum deviation 0.20 mm, 95th percentile 0.05 mm, bounding box 0.15 mm (every part within 0.003 mm).

- Foot Left: the foot half in `parts/_feet.py`, a plate with a block at the low-y end, the serpentine flexure, and a raised boss with a screw hole and a round post at the high-y end; a tented channel runs along y under the plate, crossed by a tented pocket in the block. Its sides that look straight are arcs (r 194.42 and r 296.47), and its chamfers are cut as the sides' tapered outline, not as OpenCascade chamfers.
- The flexure is a path along x, not a set of slots, so retuning the spring is a change of these constants in `parts/_feet.py`, which rebuilds both feet:

  | Constant | Value | Meaning |
  |---|---|---|
  | `FLEXURE_START_X`, `FLEXURE_START_Y` | 104.765, 64.811 mm | where the path starts: the first beam's lower side, at the plate's left side |
  | `FLEXURE_TURNS` | 17 | turns, alternately right and left, the first on the right (18 beams) |
  | `FLEXURE_PITCH` | 1.5 mm | from one beam to the next |
  | `FLEXURE_RUN_LENGTH` | 16.714 mm | a beam's run, the plate's width |
  | `FLEXURE_TURN_RADIUS` | 0.875 mm | the turns' outer corners |
  | `FLEXURE_BEAM_WIDTH` | 1.0 mm | the beams along the runs |
  | `FLEXURE_TURN_WIDTH` | 2.0 mm | the turns, from the side to where the cut ends |
  | `FLEXURE_BLOCK_GAP` | 0.75 mm | the first cut, between the block and the first beam |

  The cuts' width (pitch less beam width, 0.5 mm) and their end rounds (half that width) follow from these, so a retuned beam width still builds a valid solid.
- Foot Right is not modelled on its own: its STL is Foot Left's reflected across x and moved 1.069 mm towards −y, which a mirror plane cannot express, so its part file mirrors Foot Left's solid across `Plane.YZ.offset(MIRROR_X)` (x = 124.4452) and moves it by `RIGHT_OFFSET_Y` (−1.0691 mm), both measured from the two STLs' bounding boxes. A retuned flexure changes both feet.
- Foot Shaft: a hexagonal shaft (flats 4 mm apart, 45° sides meeting 4.5 mm from the axis, those points rounded 0.8 mm), a half-hexagon pin with a slanted end, an upright collar and a 5 mm tongue.
- Foot Tip: a 10.4 mm cylinder whose top edge is a 4.5 mm round, turned as one profile, with an octagonal socket 5.15 mm deep in its underside.

## Tibia group

Every part passes the global gates (`../README.md`, "Gates and tolerances"); none declares an exception. The measured values are from `build.py` on 2026-11-30.

| Part | Part file | STL | STEP | Volume | Max deviation | 95th percentile | Exception |
|---|---|---|---|---|---|---|---|
| Tibia Left | `parts/tibia_left.py` | `hardware/aecert-hexapod-v1/stl/Tibia Left.stl` | `step/Tibia Left.step` | 0.012 % | 0.034 mm | 0.008 mm | none |
| Tibia Right | `parts/tibia_right.py` | `hardware/aecert-hexapod-v1/stl/Tibia Right.stl` | `step/Tibia Right.step` | 0.013 % | 0.035 mm | 0.008 mm | none |
| Tibia Support | `parts/tibia_support.py` | `hardware/aecert-hexapod-v1/stl/Tibia Support.stl` | `step/Tibia Support.step` | 0.002 % | 0.007 mm | 0.003 mm | none |

Limits: volume 0.5 %, maximum deviation 0.20 mm, 95th percentile 0.05 mm, bounding box 0.15 mm (every tibia part within 0.007 mm).

The STLs' own chord error (`build.py --chord-error`), under the 0.15 mm above which a part would need a tessellation exception: Tibia Left 0.010 mm (r 4.00, n 44, section z = -14.77), Tibia Right 0.108 mm (r 65.07, n 55, section z = -15.77), the worst of every part here, and Tibia Support 0.004 mm (r 4.00, n 74, section z = 1.25). The plates' long walls (r 196.6 to 290.3) lie beyond `chord_error.MAX_RADIUS` and count as straight in that measurement; the deviation gate, meshing the part to an absolute 0.005 mm, checks them directly.

- **Why the plates are not a mirrored pair.** Tibia Right's STL is Tibia Left's plate in mirror image placed by a glide reflection (a reflection with a rotation and a translation in the plane), which the mirrored-pair mechanism's single plane cannot express, and the two differ in their holes. So the plate is modelled once in `parts/_tibia.py`, in its own frame (the origin midway between the Servo Mount's screw holes, s along the tibia towards the foot), and each side's file holds its measured `ORIGIN`, `ANGLE` and `MIRRORED` and its own holes: Tibia Left's foot-end hole is countersunk for the foot's M3 × 25 screw; Tibia Right's is a blind hole for the M3 heat-set insert that screw runs into (`INSERT_RADIUS` 2.2 mm, `INSERT_DEPTH` 5.85 mm), and its Servo Mount holes are countersunk underneath. A plate dimension in `parts/_tibia.py` changes both sides; `test_tibia.py` checks that, and that Tibia Right's insert radius changes Tibia Right only.
- The plate: a fork round the Servo Mount (57 × 37 mm, r 7 corners, a 20 mm slot), then two pairs of large arcs tangent to the arms (the outline r 290.311 and r 196.612, the inner pair r 264.61 and r 208.288), 8 mm bars across them separating the slot's end and two pockets, a straight foot end with a 12 mm wall, r 4 inside corners and 1 mm chamfers, 8.2 mm thick.
- Tibia Support follows the plate's arcs and bars from `parts/_tibia.py`: a 14.9 mm tall shell with 1 mm edge chamfers, an open cradle with a 0.5 mm cap, two locating nubs up to z 10.4, two blind pilot holes, two screw holes and a trapezoid tunnel normal to the foot end. Its STL's regions touch along a line at z 5.0 (the cap below and the nubs above); modelled as they are, OpenCascade gives one valid closed solid, so **no bridge** is needed and none is modelled.

## Groups still to model

Each is a later change adding its part files, its STEP files, its table here and a `CHANGELOG.md` line:

- **Plates:** Leg Parts A, Leg Parts B and Foot Left Right, arrangements of the single parts.

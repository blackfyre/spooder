## Purpose

The whole robot as one MitCad design: the frame, the six legs with all 18 servos and the electronics mount, each part a linked native design mated to its neighbours by named frames, posed by parameters that drive the leg joints, and checked for valid solids, placement and interference before the design is written.

## ADDED Requirements

### Requirement: Built in MitCad from a committed script
The assembly SHALL be built by replaying a committed JSON command script with the pinned MitCad on an empty design. The script SHALL be generated from a committed mate table and the electronics mount's published layout, and SHALL contain no placement computed outside MitCad: every part's place SHALL follow from MitCad's joints, except the electronics mount's copy placements, which come unchanged from the mount's layout. The build SHALL fail when the committed script differs from what the generator writes from the current sources, naming the first difference. The built design SHALL be written to `build/cad/spooder.mitcad` and SHALL NOT be committed. Edits made to the design in MitCad SHALL NOT feed back into the sources: the next build rebuilds the design from the script.

#### Scenario: Sources and script agree
- **WHEN** `mise run cad-assembly` is run and the committed script is what the generator writes
- **THEN** MitCad replays the script, the checks run, and on success the design is written to `build/cad/spooder.mitcad`

#### Scenario: Stale script
- **WHEN** the mate table, the mount's layout or a linked part's frames change and the script is not regenerated
- **THEN** the build fails before writing a design, naming the first line where the committed script and the generated one differ

#### Scenario: Design edited in MitCad
- **WHEN** the built design is edited in MitCad and the build is run again
- **THEN** the design is rebuilt from the committed script and the edit is gone

### Requirement: Pinned MitCad
The build SHALL use MitCad 0.77.0 from its release AppImage, identified by its SHA-256. Before any MitCad command, the build SHALL check the AppImage's checksum and that `mitcad cli --version` prints `mitcad-cli 0.77.0`. When either differs, the build SHALL stop before building, naming what it found and what it needs. A different MitCad SHALL be used only after its version and checksum are changed together in a reviewed commit.

#### Scenario: Pinned AppImage
- **WHEN** the AppImage's checksum and version match the pin
- **THEN** the build proceeds

#### Scenario: Other MitCad
- **WHEN** the AppImage's checksum or reported version differs from the pin
- **THEN** the build stops before running any script, naming the version or checksum found and the pinned one

### Requirement: The parts the assembly places
The assembly SHALL place the following parts:
- the frame (Frame Top, Frame Bottom);
- per leg, the fixed coxa servo with its Servo Mount, the frame's Bearing Axle Mount and its Hubcap;
- the coxa link group (connectors, side plates, the femur servo, its mount, Bearing Axle Mount and Hubcap);
- the femur group (Femur Horn Side, Femur Bearing Side, Femur Support);
- the tibia group (the tibia plates, Tibia Support, the tibia servo, its mount, Bearing Axle Mount and Hubcap, and the foot);
- the electronics mount's printed parts, each copy where the mount places it.

Aecert's parts SHALL be the parametric reference parts' MitCad designs, linked, not imported from STEP or STL. The servos SHALL come from one design that wraps the MG996R model, and the mount's parts from the mount's own exported files. Each source design SHALL be linked once and placed by occurrences. Screws, inserts, bearings, horns, cables and the electronics themselves SHALL NOT be placed.

#### Scenario: Full robot
- **WHEN** the design is built
- **THEN** it holds the frame, six legs with three servos each, and the electronics mount's printed parts, each part an occurrence of one component per source

#### Scenario: A part dimension changes
- **WHEN** a reference part's parameter is changed, its designs are rebuilt and the assembly is built again
- **THEN** the assembly shows the changed part, and the parts mated to its frames follow those frames

#### Scenario: Mount copies
- **WHEN** the electronics mount places a part more than once (a bumper, a spacer)
- **THEN** the assembly places an occurrence of that part at each copy's placement

### Requirement: Mates by named frames
Every part except the electronics mount's copies SHALL be placed by MitCad joints between named mount frames of the parts, never by a topological face name and never by a transform written in the script. Each mate within a group, each group's mate to the frame and the electronics mount component's mate to Frame Top SHALL be a rigid joint with no offset and no angle of its own. Each leg SHALL have three revolute joints in a chain: the coxa link on the coxa servo's output, the femur on the femur servo's output, and the tibia on the tibia servo's output. When the joints cannot place every part, a joint fails, or a part is placed by anything other than a joint (other than the mount's copies), the build SHALL fail naming the part or the joint. The build SHALL NOT fall back to fixed placements.

#### Scenario: Every part jointed
- **WHEN** the design is built
- **THEN** every joint holds, every occurrence except the frame's grounded one and the mount's copies is placed by a joint, and the design has one degree of freedom per leg joint, each driven

#### Scenario: A frame is missing
- **WHEN** a linked part lacks a frame the mate table names
- **THEN** the generator fails naming the part and the frame, and no design is written

#### Scenario: A joint fails
- **WHEN** a joint does not hold or MitCad reports joints that work against each other
- **THEN** the build fails naming the joint and MitCad's message, and writes no design

### Requirement: Pose parameters drive the legs
The design SHALL hold one parameter per joint, `legN_coxa`, `legN_femur` and `legN_tibia` for N from 0 to 5, in degrees, grouped as `Pose`. The angles SHALL be geometric, not the firmware's servo angles:
- **coxa:** about the coxa axis (+z), 0 pointing out through the leg's pivot along its mount direction;
- **femur:** the femur's elevation, 0 level and positive up;
- **tibia:** the tibia's angle from the femur's line, 0 straight on and negative folding down.

Each parameter SHALL be the driven position of the revolute joint it names, so that changing it in MitCad moves that leg's group and every group after it in the chain, and no other leg. The default values SHALL be the default pose, computed in the design from the stance (each foot 190 mm out from its pivot and 120 mm below it) and the link lengths, and rounded to 0.01°.

#### Scenario: Default pose
- **WHEN** the design is built
- **THEN** all six legs hold the default pose, and every foot's tip is 190 mm out from and 120 mm below its pivot, within 0.1 mm

#### Scenario: A parameter changes
- **WHEN** `leg2_femur` is changed in MitCad and the design recomputes
- **THEN** leg 2's femur and tibia groups turn about the hip axis by the change, and no other leg moves

### Requirement: Acceptance against the former placements
Before the former placement module (`hardware/spooder-assembly/geometry.py`) is removed, the MitCad design SHALL be shown to reproduce it: at the default pose, and at a pose with every joint of every leg changed by 20°, each placed part's origin SHALL lie within 10⁻⁶ mm of the module's placement and each of its unit axes within 10⁻⁹ in each component. If it does not, the port SHALL stop and the largest deviations SHALL be reported to the user; the module SHALL NOT be removed and no fixed placement SHALL be substituted.

#### Scenario: Tree agrees
- **WHEN** the acceptance check runs at both poses
- **THEN** it reports the largest deviation of any part's origin and axes, each within its tolerance, and the module may be removed

#### Scenario: Tree disagrees
- **WHEN** a part's placement in the design differs from the module's beyond the tolerance
- **THEN** the check fails naming the part, the pose and the deviation, and the port is blocked

### Requirement: Placements exported for the assembly guide
After every check passes, the build SHALL write `hardware/spooder-assembly/placements.json`: every placed part's transform in the design at the default pose, keyed by leg, group and part; the Pose values; the robot's named lengths; each leg's pivot frame; the electronics mount's placements; the MitCad version; and the SHA-256 of the committed script it was built from. The file SHALL be deterministic and committed. The build SHALL fail when the committed file differs from the one the design gives. The assembly guide SHALL read the robot's placements only from this file, and SHALL fail, before it reads any part geometry, when its recorded digest differs from the committed script's or its recorded digest of the reference parts' scripts differs from theirs, so that the guide never draws placements other than the design's. The build and the guide SHALL refuse per-part designs whose recorded source digests differ from the committed reference scripts. The guide SHALL take the reference parts' geometry from STEP files it exports from the parts' MitCad designs into `build/` when it runs, never from committed exports; once it does, the reference parts' frozen STEP files SHALL be removed from the repository.

#### Scenario: Export in step
- **WHEN** `mise run cad-assembly` passes and the committed export is what the design gives
- **THEN** `git status` shows no change to `placements.json`

#### Scenario: Script changed, export not rebuilt
- **WHEN** `spooder.json` is changed and committed without rebuilding the export
- **THEN** `mise run assembly-page` fails naming both digests, before it reads any part geometry

#### Scenario: Part changed, export not rebuilt
- **WHEN** a reference part's script is changed and committed without rebuilding the assembly's export
- **THEN** `mise run assembly-page` fails naming the reference script whose digest differs, before it reads any part geometry

#### Scenario: Guide geometry not committed
- **WHEN** `mise run assembly-page` is run
- **THEN** it exports the reference parts it draws from STEP into `build/`, reads them there, and `git status` shows no file added outside `docs/assembly/`, and no STEP file of the reference parts remains committed

#### Scenario: Export stale against the design
- **WHEN** the design's placements differ from the committed export
- **THEN** `build.py --check` fails naming the first differing part

### Requirement: Source parts as valid solids
Every linked reference part, the servo and every electronics mount part SHALL be valid closed solids with a positive volume, counting only a linked design's visible bodies (a per-part design's hidden, frozen reference bodies are left out of this and every other check). An electronics mount part SHALL import as its solids: the part's own, then the solids of each inlay entry the mount's layout lists for it, each entry giving how many solids it exported as; the number of solids SHALL be 1 + the sum of the entries' solid counts. The part's own solid SHALL take the part's colour, and each inlay entry's solids that entry's colour, matched by the body names the STEP file keeps. Where MitCad reports a body's validity, every body SHALL be valid.

#### Scenario: A part is not one solid
- **WHEN** a linked part or the servo has more than one solid, an open shell or a body MitCad reports as invalid
- **THEN** the build fails naming the part and what was found, and writes no design

#### Scenario: A mount part without its inlays
- **WHEN** a mount part's STEP file holds a number of solids other than 1 + the sum of its inlay entries' solid counts (for example, a cover with one inlay entry of 12 solids whose STEP holds 2)
- **THEN** the build fails naming the part, the solids found and the number expected, and writes no design

#### Scenario: An inlay group of many solids
- **WHEN** a cover's layout lists one orange inlay entry of 12 solids and its STEP file holds 13 solids
- **THEN** the cover's own solid takes the cover's colour, the 12 named after the entry take orange, and the solid check passes

### Requirement: No interference beyond the servo fits
In the default pose, every pair of placed parts whose placed bounding boxes overlap SHALL be checked for a common volume. A pair overlapping by more than 1 mm³ SHALL fail the build, unless it is an expected overlap within its bound. An expected overlap is one between a servo and a part of its own joint (the same leg and group, or the frame for a coxa servo), of a kind listed with its bound in the assembly's committed overlap table. A pair whose volume cannot be computed SHALL fail the build. The report SHALL give the number of pairs checked, each kind of expected overlap with its count and largest volume, and each failure.

#### Scenario: Clear assembly
- **WHEN** no pair overlaps by more than 1 mm³ other than the expected overlaps within their bounds
- **THEN** the interference check passes and reports the expected overlaps by kind

#### Scenario: A clash
- **WHEN** two placed parts that are not an expected pair overlap by more than 1 mm³
- **THEN** the build fails naming both parts and the volume

#### Scenario: A servo fit grows
- **WHEN** a servo overlaps a part of its own joint by more than that kind's bound
- **THEN** the build fails naming both parts, the volume and the bound

### Requirement: Black and orange PETG
Every printed part SHALL be made of one of two materials, PETG Black and PETG Orange, each with the density of solid PETG (1.27 g/cm³) and its filament colour. The reference parts SHALL show the materials their own designs give them (the accent parts PETG Orange: the Servo Mounts, the Femur Supports, the Tibia Supports, Foot Left, Foot Right and the Hubcaps). Each electronics mount part, and each inlay of a multi-colour mount part, SHALL take the material of the colour the mount gives it, black or orange; a mount colour that maps to neither SHALL fail the build. The servos SHALL have no material and SHALL show a near-black servo colour.

#### Scenario: Finish check
- **WHEN** the design is built
- **THEN** every printed part reports its material and every part shows a colour, and the report lists the parts in each material

#### Scenario: Missing finish
- **WHEN** a placed printed part has no material, or a mount part has a colour other than black or orange
- **THEN** the build fails naming the part

### Requirement: Opens on the whole robot
The design SHALL have a Home view: isometric, looking along (−1, 1, −1), with the whole robot in frame. The build SHALL render that view to `build/cad/preview.png`.

#### Scenario: Opening the design
- **WHEN** `build/cad/spooder.mitcad` is opened in MitCad
- **THEN** it shows the whole robot in the isometric Home view

### Requirement: Publish only when checked
The build SHALL write `build/cad/spooder.mitcad` and `placements.json` only when every check passes, and SHALL leave the previous files in place otherwise. `build.py --check` SHALL build and check without writing either. `build.py --test` SHALL run the unit tests of the generator and the checks' logic without MitCad. `mise run cad-assembly` SHALL run the unit tests and then the build. The build SHALL NOT be run on CI.

#### Scenario: A check fails
- **WHEN** any check fails
- **THEN** the build prints every failure, exits non-zero and leaves the design and the export as they were

#### Scenario: Check only
- **WHEN** `build.py --check` is run and every check passes
- **THEN** it reports the results and writes no design and no export

### Requirement: Documentation of the assembly
The assembly folder's README SHALL state how to build and open the design, the MitCad version needed and how it is pinned, the design's structure, the mate table and how to change a mate, the joint chain with its frames, the Pose parameters and their default, the placement export and who reads it, the materials and which parts take each, the sources of the parts, the assembly reading for the femur and the tibia, what the build checks, and what is not modelled.

#### Scenario: Reading the README
- **WHEN** someone opens the assembly folder's README
- **THEN** it says to run `mise run cad-assembly`, to open `build/cad/spooder.mitcad` in MitCad 0.77.0, how to change the pose with the `Pose` parameters, and that lasting changes go into the mate table or the parts' scripts

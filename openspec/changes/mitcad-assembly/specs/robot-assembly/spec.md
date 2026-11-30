## Purpose

The whole robot as one MitCad design: the frame, the six legs with all 18 servos and the electronics mount, each part placed from the features it mates by, posed from parameters, and checked for valid solids, placement and interference before the design is written.

## ADDED Requirements

### Requirement: Built in MitCad from a committed generated script
The assembly SHALL be built by replaying a committed JSON command script with the pinned MitCad on an empty design. The script SHALL be generated from the assembly's placement module and finish table, with no placement written by hand. The build SHALL fail when the committed script differs from what the generator writes from the current sources, naming the first difference. The built design SHALL be written to `hardware/spooder-assembly/spooder.mitcad`, which is git-ignored and not committed. Edits made to the design in MitCad SHALL NOT feed back into the sources: the next build rebuilds the design from the script.

#### Scenario: Sources and script agree
- **WHEN** `mise run cad-assembly` is run and the committed script is what the generator writes
- **THEN** MitCad replays the script, the checks run, and on success the design is written to `hardware/spooder-assembly/spooder.mitcad`

#### Scenario: Stale script
- **WHEN** a placement, a finish or a source part list changes and the script is not regenerated
- **THEN** the build fails before running MitCad, naming the first line where the committed script and the generated one differ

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

Aecert's parts SHALL come from the parametric STEP files, except Tibia Left, Tibia Right and Tibia Support, which SHALL come from their STLs. The servos SHALL come from the MG996R model, and the mount's parts from the mount's own exported files. Each source part SHALL be loaded once and placed by occurrences. Screws, inserts, bearings, horns, cables and the electronics themselves SHALL NOT be placed.

#### Scenario: Full robot
- **WHEN** the design is built
- **THEN** it holds the frame, six legs with three servos each, and the electronics mount's printed parts, each part an occurrence of one source component per part

#### Scenario: Mount copies
- **WHEN** the electronics mount places a part more than once (a bumper, a spacer)
- **THEN** the assembly places an occurrence of that part at each copy's placement

### Requirement: Source parts as valid solids in their own coordinates
Every Aecert part and the MG996R SHALL import as exactly one closed solid with a positive volume. An electronics mount part SHALL import as its solids: the part's own first, then the solids of each inlay entry the mount's layout lists for it, in list order, each entry giving how many solids it exported as. Each solid SHALL be closed with a positive volume. The number of solids SHALL be 1 + the sum of the entries' solid counts. The part's own solid SHALL take the part's colour, and each entry's run of solids that entry's colour. Where MitCad reports a body's validity, every body SHALL be valid. A STEP file SHALL be imported with any placement it stores kept in the part's geometry, so the part sits in its file's own coordinates. Each tibia STL SHALL be converted to a faceted solid. It SHALL be one closed solid with a volume within the conversion's tolerance of the mesh's. Each of Aecert's STEP parts, as imported, SHALL have a bounding box within 0.15 mm of its reference STL's on every face.

#### Scenario: A part is not one solid
- **WHEN** an Aecert part or the servo imports as more than one solid or as an open shell, a body MitCad reports as invalid, or a tibia mesh does not convert
- **THEN** the build fails naming the part and what was found, and writes no design

#### Scenario: A mount part without its inlays
- **WHEN** a mount part's STEP file holds a number of solids other than 1 + the sum of its inlay entries' solid counts (for example, a cover with one inlay entry of 12 solids whose STEP holds 2)
- **THEN** the build fails naming the part, the solids found and the number expected, and writes no design

#### Scenario: An inlay group of many solids
- **WHEN** a cover's layout lists one orange inlay entry of 12 solids and its STEP file holds 13 solids
- **THEN** the first solid takes the cover's colour, the next 12 take orange, and the solid check passes

#### Scenario: A stored placement is dropped
- **WHEN** an Aecert STEP part that stores its position as a placement (Coxa Horn Connector, Coxa Bearing Connector, Foot Right) imports without that placement
- **THEN** its bounding box differs from its STL's by more than 0.15 mm, and the build fails naming the part

### Requirement: Pose parameters drive the legs
The design SHALL hold one parameter per joint, `legN_coxa`, `legN_femur` and `legN_tibia` for N from 0 to 5, in degrees, grouped as `Pose`. The angles SHALL be geometric, not the firmware's servo angles:
- **coxa:** about the coxa axis (+z), 0 pointing out through the leg's pivot along its mount direction;
- **femur:** the femur's elevation, 0 level and positive up;
- **tibia:** the tibia's angle from the femur's line, 0 straight on and negative folding down.

Each parameter SHALL drive the joint it names, so that changing it in MitCad moves that leg's group and every group after it in the chain. The default values SHALL be the default pose, solved from the parts' link lengths and rounded to 0.01°, which puts every foot 190 mm out from its pivot and 120 mm below it.

#### Scenario: Default pose
- **WHEN** the design is built
- **THEN** all six legs hold the default pose, and every foot is 190 mm out from and 120 mm below its pivot

#### Scenario: A parameter changes
- **WHEN** `leg2_femur` is changed in MitCad and the design recomputes
- **THEN** leg 2's femur and tibia groups turn about the hip axis by the change, and no other leg moves

### Requirement: Placements match the placement module
In the default pose, the design SHALL put every placed part where the placement module puts it: each part's origin and unit axes SHALL lie within 10⁻⁶ mm of the module's placement. The check SHALL read the placements MitCad computes, including those the Pose joints set.

#### Scenario: Tree agrees
- **WHEN** the design is built in the default pose
- **THEN** the largest deviation of any part's origin or axes from the module's placement is reported and is at most 10⁻⁶ mm

#### Scenario: Tree disagrees
- **WHEN** a joint, a group transform or an occurrence puts a part elsewhere than the module does
- **THEN** the build fails naming the part and its deviation, and writes no design

### Requirement: No interference beyond the servo fits
In the default pose, every pair of placed parts whose placed bounding boxes overlap SHALL be checked for a common volume. A pair overlapping by more than 1 mm³ SHALL fail the build, unless it is an expected overlap within its bound. An expected overlap is one between a servo and a part of its own joint (the same leg and group, or the frame for a coxa servo), of a kind listed with its bound in the placement module. A pair whose volume cannot be computed SHALL fail the build. The report SHALL give the number of pairs checked, each kind of expected overlap with its count and largest volume, and each failure.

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
Every printed part SHALL be made of one of two design materials, PETG Black and PETG Orange. Each SHALL carry the density of solid PETG (1.27 g/cm³) and show its filament colour. The accent parts SHALL be PETG Orange: the Servo Mounts, the Femur Supports, the Tibia Supports, Foot Left, Foot Right and the Hubcaps. Every other Aecert part SHALL be PETG Black. Each electronics mount part, and each inlay of a multi-colour mount part, SHALL take the material of the colour the mount gives it, black or orange. A mount colour that maps to neither SHALL fail the build. The servos SHALL have no material and SHALL show a near-black servo colour.

#### Scenario: Finish check
- **WHEN** the design is built
- **THEN** every printed part reports its material and every part shows a colour, and the report lists the parts in each material

#### Scenario: Missing finish
- **WHEN** a source part has no entry in the finish table, or a mount part has a colour other than black or orange
- **THEN** the build fails naming the part

### Requirement: Opens on the whole robot
The design SHALL have a Home view: isometric, looking along (−1, 1, −1), with the whole robot in frame. The build SHALL render that view to `build/spooder-assembly/preview.png`.

#### Scenario: Opening the design
- **WHEN** `spooder.mitcad` is opened in MitCad
- **THEN** it shows the whole robot in the isometric Home view

### Requirement: Publish only when checked
The build SHALL write `spooder.mitcad` only when every check passes, and SHALL leave the previous file in place otherwise. `build.py --check` SHALL build and check without writing it. `build.py --test` SHALL run the unit tests of the placement module, the finish table, the generator and the checks' logic without MitCad. `mise run cad-assembly` SHALL run the unit tests and then the build. The build SHALL NOT be run on CI.

#### Scenario: A check fails
- **WHEN** any check fails
- **THEN** the build prints every failure, exits non-zero and leaves `spooder.mitcad` as it was

#### Scenario: Check only
- **WHEN** `build.py --check` is run and every check passes
- **THEN** it reports the results and writes no design

### Requirement: Documentation of the assembly
The assembly folder's README SHALL state how to build and open the design, the MitCad version needed and how it is pinned, the design's structure, the Pose parameters and their frames, the default pose, the materials and which parts take each, the sources of the parts, the assembly reading for the femur and the tibia, what the build checks, and what is not modelled.

#### Scenario: Reading the README
- **WHEN** someone opens the assembly folder's README
- **THEN** it says to run `mise run cad-assembly`, to open `spooder.mitcad` in MitCad 0.77.0, and how to change the pose with the `Pose` parameters

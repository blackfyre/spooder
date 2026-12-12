# robot-cad-model Specification

## Purpose
The whole robot as one top-down MitCad document: parameter sources, scaffolds and library parts at the top, every printed part derived from a scaffold, and an assembly that only places and moves, with checks against the reference parts and `geometry.py`.

## Requirements

### Requirement: One top-down MitCad document
The robot SHALL be one MitCad document, `hardware/spooder-cad/spooder.mitcad`, committed with its exported command script `hardware/spooder-cad/spooder.json`. It SHALL hold the parameter sources, the top scaffold, the leg scaffold, the library parts, the 19 Aecert part models and the assembly. The exported script SHALL leave out only the imported library bodies (the MG996R and the electronics mount STEP bodies), the features that use them, and the bodies' materials, appearances and visibility, which MitCad cannot write into a script. A replay of the script alone SHALL build every other placed body as the document has it.

#### Scenario: Whole robot
- **WHEN** the document is opened in MitCad 0.85.0
- **THEN** it shows the frame, six legs with 18 servos and six feet, and the electronics mount

#### Scenario: Script omits only the imported library bodies
- **WHEN** `export-script --check` is run on the document with MitCad 0.85.0
- **THEN** it exits with 5, and every feature it omits is an imported library body, a feature that uses one, or a material, appearance or visibility

#### Scenario: Script replay matches the document
- **WHEN** the exported script is replayed alone with `cli run`
- **THEN** every placed body that is not an imported library body has the document's volume within 1e-6 relative and its bounding box within 0.001 mm

### Requirement: One-way reference graph
Each shared dimension SHALL be defined once, in a parameter or a scaffold. A part SHALL take geometry only from a scaffold, by `derive`, and SHALL NOT reference another part or the assembly. Scaffold components SHALL hold no production part. A library part's positioning dimensions SHALL be parameters, and no part SHALL reference a library part's geometry.

#### Scenario: Derives point at scaffolds
- **WHEN** every `derive` feature of the part components is listed
- **THEN** each points at a scaffold component

#### Scenario: A shared value changes
- **WHEN** the leg mount hole pair spacing parameter is changed by 1 mm
- **THEN** the holes of Frame Top, Frame Bottom and the Bearing Axle Mount move together

### Requirement: Parts match their drafts
Each of the 19 part models SHALL match its reference design in `hardware/parametric-reference-parts/`: its volume within 1 %, its mount frames with the same names, and the distances between its mount frames within 0.1 mm. Each SHALL be one solid with its reference material.

#### Scenario: Part compared
- **WHEN** a part model is compared with its reference design
- **THEN** the volume, the frame names and the frame distances agree within the tolerances, or the difference is recorded with its cause

### Requirement: The assembly places and moves only
The assembly SHALL create no geometry. It SHALL place every occurrence except Frame Top's by a joint between mount frames, except the electronics mount placeholder's copies, which come from its `layout.json`. Each leg SHALL have three revolute joints driven by the parameters `legN_coxa`, `legN_femur` and `legN_tibia` in the `Pose` group, in degrees. Their defaults SHALL put every foot tip within 0.1 mm of 190 mm out and 120 mm below its pivot.

#### Scenario: Default pose
- **WHEN** the document is opened with the default `Pose` values
- **THEN** every foot tip is within 0.1 mm of 190 mm out and 120 mm below its pivot

#### Scenario: A pose parameter changes
- **WHEN** `leg0_femur` is changed by 20°
- **THEN** only leg 0's femur and tibia groups move

### Requirement: Checks recorded
`hardware/spooder-cad/README.md` SHALL record, with the date they were run, the results of: the part comparisons, the feet at the default pose, the agreement of every placed part with `hardware/spooder-assembly/geometry.py` within 0.05 mm, the interference at the default pose, the pose check, the graph check and the script round trip. An overlap over 1 mm³ that is not an expected servo fit SHALL be reported to the user.

#### Scenario: Recorded results
- **WHEN** the README is read
- **THEN** it states each check's result and the date it was run

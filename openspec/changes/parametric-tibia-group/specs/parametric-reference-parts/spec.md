## MODIFIED Requirements

### Requirement: Gates against the reference STL
In check mode the build SHALL check each part and report every failure by part and gate. A part SHALL pass only when:
- it is one valid, closed solid;
- its volume lies within the stated volume tolerance of its STL's;
- the symmetric surface deviation, from points on the part's surface to the STL and from points on the STL to the part, has a maximum and a 95th percentile within the stated limits, where the points on each side include every vertex of that side's mesh subdivided to a stated maximum edge length as well as points sampled by area, and the documentation states the resulting bound on the unsampled deviation;
- each face of its bounding box lies within the stated tolerance of the STL's.

The part's mesh for the surface deviation SHALL lie within the stated absolute chordal tolerance of the part's exact surface on every face, whatever the face's radius, so that the gate measures the part and not its mesh.

The tolerances SHALL be stated in the documentation with their justification against the STL's tessellation chord error. A part that cannot meet a gate with feature-based modelling SHALL have a documented, per-part exception naming the feature and the amount; the global tolerances SHALL NOT be loosened for it.

#### Scenario: A part fails a gate
- **WHEN** any part fails any gate
- **THEN** the build names the part, the gate and the measured value against its limit, exits non-zero, and writes no files

#### Scenario: Deviation measured both ways
- **WHEN** a part lacks a feature the STL has, or has a feature the STL lacks, standing more than the maximum deviation plus the stated sampling bound off the other surface, however small its area
- **THEN** the surface deviation gate fails

#### Scenario: A large-radius face is meshed to the chordal tolerance
- **WHEN** a part has a curved face of large radius, such as an arc wall of r 250 mm
- **THEN** every vertex, edge midpoint and facet centroid of the part's mesh on that face lies within the stated chordal tolerance of the exact surface

#### Scenario: Documented exception
- **WHEN** a part declares an exception for one gate
- **THEN** that part is checked against the exception's limit, the build prints the exception, and every other part keeps the global limits

## ADDED Requirements

### Requirement: The tibia group
The Aecert source SHALL include the tibia group: Tibia Left, Tibia Right and Tibia Support, each built from named, sourced dimensions in its STL's own coordinates, passing the gates (the global limits, or a documented per-part exception) and exported as STEP. Since Tibia Right is Tibia Left's plate in mirror image placed by a glide reflection, with its own foot-end insert hole and countersunk Servo Mount holes, which a mirror plane cannot express, Tibia Left and Tibia Right SHALL each be a part file of its own, building the plate they share from one group helper, rather than a mirrored pair. Any bridge Tibia Support needs to be one valid solid where its STL's regions touch along a line SHALL be a named dimension, documented with its size in the source README.

#### Scenario: Tibia group built
- **WHEN** the build is run
- **THEN** it checks and exports Tibia Left, Tibia Right and Tibia Support, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the FreeCAD and solidcraft import checks where the tool is installed, and reports `SKIPPED` where it is not

#### Scenario: A tibia part is missing
- **WHEN** any of the three tibia parts is not declared in the Aecert source's parts folder
- **THEN** the unit tests fail naming the missing part

#### Scenario: Shared plate geometry
- **WHEN** a plate dimension in the group helper is changed and both plates are rebuilt
- **THEN** Tibia Left's and Tibia Right's solids both change

#### Scenario: A side's own hole
- **WHEN** Tibia Right's foot-end insert hole dimension is changed and both plates are rebuilt
- **THEN** Tibia Right's solid changes and Tibia Left's does not

#### Scenario: Tibia Support's bridge documented
- **WHEN** Tibia Support's model joins its STL's touching regions with a bridge
- **THEN** the bridge's size is a named dimension in its part file, changing that dimension changes Tibia Support's solid, and the source README's tibia section names it with the same size

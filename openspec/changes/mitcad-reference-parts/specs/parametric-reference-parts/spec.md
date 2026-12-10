## RENAMED Requirements

- FROM: `### Requirement: Import checks in FreeCAD and solidcraft`
- TO: `### Requirement: Import checks in build123d and solidcraft`

## MODIFIED Requirements

### Requirement: Parts built from named dimensions
Each converted part SHALL be a component of a MitCad design built by replaying a committed JSON command script with the pinned MitCad, from named parameters for its measured dimensions, each documented with how it was measured from its reference STL. The part SHALL be built from modelling features (sketches, extrusions, revolutions, holes, chamfers, fillets, patterns, mirrors), so that changing a parameter and rebuilding yields the changed part. Every sketch SHALL be fully constrained, with zero degrees of freedom. Sketches and features SHALL be placed on the part's faces, origin planes or parametric construction geometry, not on fixed planes or points written as numbers, so that they follow the model when a parameter changes. A part SHALL NOT be produced from the mesh: a part's script SHALL NOT import or insert any file, convert a mesh or create a base feature, and the build SHALL fail, naming the script and the step, when one does or when the built design holds a base feature. Each part SHALL be built in its reference STL's own coordinate frame. The reference files SHALL stay unchanged.

#### Scenario: A dimension changes
- **WHEN** a named parameter of a part is changed in its script and the build is run in check mode
- **THEN** the part is rebuilt with that value, and the gates report its deviation from the STL

#### Scenario: A part file reads a mesh
- **WHEN** a part's script imports a file, inserts a design, converts a mesh or makes a base feature
- **THEN** the build fails naming the script and the step, and writes no files

#### Scenario: An under-constrained sketch
- **WHEN** a sketch of a part has one or more degrees of freedom left
- **THEN** the build fails naming the design, the sketch and its degrees of freedom

#### Scenario: Coordinate frame kept
- **WHEN** a built part is compared with its STL
- **THEN** both are compared in the STL's coordinates, without any alignment or transform

### Requirement: Parts discovered without a registry
The build SHALL find every part from the source's own scripts, with no shared list of parts: each group script in a source builds one design, and each component of that design whose name is a reference STL's name without `.stl` is a part. A group's shared dimensions SHALL be parameters of its design, used by every part that has that dimension. A part whose STL is the mirror image of another part's STL, possibly moved (such as Foot Right), SHALL be made from that part's body by the design's own features (a mirror, with any move), not modelled again, and SHALL be checked against its own STL. Parts that share geometry but differ in their own features (the tibia plates, which differ in their own holes) SHALL NOT be made from each other's bodies; they SHALL share that geometry through the group's parameters. The build SHALL fail on a group script whose design holds no part, on a component whose name matches no STL in the source's reference folder, and on a part name declared twice. Adding a part SHALL need only its component in its group's script, its committed STEP output, its source README's rows and a changelog entry.

#### Scenario: A part file is added
- **WHEN** a new part component is added to a group's script
- **THEN** the next build checks and exports that part without any other file being edited

#### Scenario: A mirrored pair
- **WHEN** a part is built in its group's design as the mirror of another part
- **THEN** the build checks each against its own STL, and changing a parameter of the first changes both

### Requirement: Gates against the reference STL
In check mode the build SHALL check each part, as read back from its STEP export from MitCad, and report every failure by part and gate. A part SHALL pass only when:
- it is one valid, closed solid;
- its volume lies within the stated volume tolerance of its STL's;
- the symmetric surface deviation, from points on the part's surface to the STL and from points on the STL to the part, has a maximum and a 95th percentile within the stated limits, where the points on each side include every vertex of that side's mesh subdivided to a stated maximum edge length as well as points sampled by area, and the documentation states the resulting bound on the unsampled deviation;
- each face of its bounding box lies within the stated tolerance of the STL's.

The part's mesh for the surface deviation SHALL lie within the stated absolute chordal tolerance of the part's exact surface on every face, whatever the face's radius, so that the gate measures the part and not its mesh.

The tolerances SHALL be stated in the documentation with their justification against the STL's tessellation chord error, and SHALL be those in force before the port: volume 0.5 %, deviation maximum 0.20 mm and 95th percentile 0.05 mm, bounding box 0.15 mm. A part that cannot meet a gate with feature-based modelling SHALL have a documented, per-part exception naming the feature and the amount; the global tolerances SHALL NOT be loosened for it. Exceptions SHALL be declared in the source's exceptions file, each for a discovered part and a known gate, with exactly a limit (a positive number), a feature and a reason (each non-empty text); the build SHALL fail on any other entry, naming its part, and its gate where it has one.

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

#### Scenario: An exception for no part
- **WHEN** an exception is declared for a name that is not a discovered part, for an unknown gate, with keys other than its limit, feature and reason, with a limit that is not a positive number, or with an empty feature or reason
- **THEN** the build fails naming the entry's part, and its gate where it has one, and writes no files

### Requirement: STEP export written only after re-reading
When every part passes, the build SHALL export each part's body from its MitCad design as STEP into a staging folder, re-read each file there as one solid whose volume and bounding box match the body MitCad reports, and only then replace the committed STEP folder as a whole, so that the folder never holds a mixture of old and new files; a run interrupted during the replacement SHALL leave the old files complete, and the next build SHALL restore them before anything else. STEP files of parts that no longer exist SHALL be removed. A STEP file SHALL keep its name (the STL's name with `.step`) and the STL's coordinates. An unchanged part SHALL leave its committed file unchanged byte for byte: where MitCad's export of an unchanged body is not byte-identical, the build SHALL keep the committed file of each part whose staged solid matches it, volume within 0.001 % and maximum surface deviation within 0.001 mm, and only when the committed file was exported by the same MitCad version and, where the export carries colour or material data, those data match; a file another producer or another MitCad version wrote SHALL be replaced.

#### Scenario: Export succeeds
- **WHEN** all gates pass and every staged STEP re-reads correctly
- **THEN** the STEP folder holds exactly one file per current part

#### Scenario: Re-read fails
- **WHEN** a staged STEP does not re-read as one solid with matching volume and bounding box
- **THEN** the build reports it and the committed STEP folder is left as it was

#### Scenario: Replacement fails
- **WHEN** replacing the committed STEP folder with the staged one fails part way
- **THEN** the committed STEP folder holds either all the old files or all the new ones, or is restored with all the old files by the next build

#### Scenario: An unchanged part
- **WHEN** the build is run twice with no change to any script
- **THEN** the second run leaves every committed STEP file byte-identical, whether or not MitCad's two exports of a body are byte-identical

#### Scenario: A file from another producer
- **WHEN** a committed STEP file was written by another producer (such as build123d) and the part's MitCad export matches its geometry
- **THEN** the build replaces it with the MitCad export

### Requirement: Import checks in build123d and solidcraft
The build SHALL check that each committed STEP imports as one closed solid, with volume within the stated tolerance of the part's body in MitCad, in build123d (the reader the assembly guide uses) and in solidcraft-cli. Each import check SHALL report its result per part, with the tool's version. When solidcraft-cli is not installed, its check SHALL report `SKIPPED` with the reason, and the build's summary SHALL say which checks were skipped; it SHALL NOT report a pass. A failed import check SHALL fail the build. The tool versions last checked SHALL be recorded in the documentation.

#### Scenario: Tool present
- **WHEN** solidcraft-cli is installed and a STEP imports as one solid with matching volume in both tools
- **THEN** each check reports a pass for that part with the tool's version

#### Scenario: Tool absent
- **WHEN** solidcraft-cli is not installed
- **THEN** its check reports `SKIPPED` naming the missing tool, and the summary lists it as skipped, not passed

#### Scenario: Import mismatch
- **WHEN** a STEP imports as more than one solid, or as an open shell, or with a volume outside tolerance
- **THEN** the build fails naming the part, the tool and the measured value

### Requirement: Documentation of the parametric parts
The parametric parts folder SHALL carry a README stating how a part is added, the script contract, how to edit a design in MitCad and write its script back, the gates and their tolerances, the import checks with the tool versions checked, the MitCad version and how it is pinned, and how to run the build. Each source SHALL carry a README stating its source repository, the reference commit, its licence (for Aecert's parts: that upstream states no licence, said plainly, and beside it that the author knows about Spooder's derived models and has raised no concerns, stated as informal and not a licence), a parts table per group, each part with its STL, its group script, its STEP file, its material and any gate exception, and a frame table per part, each mount frame with its name, what it mates with and the geometry it is placed on.

#### Scenario: A part is listed
- **WHEN** a part's component exists in a source's group script
- **THEN** that source's README lists the part with its STL, group script, STEP file, material and frames

#### Scenario: An exception is documented
- **WHEN** a part declares a gate exception
- **THEN** the source README names the feature responsible and the amount by which it exceeds the global limit

#### Scenario: Author's awareness stated
- **WHEN** the Aecert source README states that upstream gives no licence
- **THEN** it states beside it that the author knows about Spooder's derived models and has raised no concerns, and that this is informal and grants no licence

### Requirement: The frame group
The Aecert source SHALL include the frame group: Frame Top, Frame Bottom, Servo Mount, Bearing Axle Mount and Hubcap, each passing the gates and exported as STEP.

#### Scenario: Frame group built
- **WHEN** the build is run
- **THEN** it checks and exports the five frame parts, each against its STL in `hardware/aecert-hexapod-v1/stl/`

#### Scenario: A frame part is missing
- **WHEN** any of the five frame parts is not a component of the frame group's design
- **THEN** the build fails naming the missing part

### Requirement: The coxa group
The Aecert source SHALL include the coxa group: Coxa Horn Connector, Coxa Horn Side, Coxa Bearing Connector and Coxa Bearing Side, each modelled from features with named, sourced parameters in its STL's own coordinates, each passing the gates under the global limits (or a documented per-part exception where the STL's own chord error exceeds 0.15 mm, or for a named feature that feature-based modelling cannot match, with its size), and each exported as STEP that passes the import checks. The source README SHALL compare the built parts with the coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records (the tongues' insert holes 21.5 mm from the coxa axis, the 8.05 mm ring, the ears 30.10 mm either side of the 28.5 mm hole pair's middle, the 68.25 × 48 mm side plates), giving for each value the recorded value and the model's, and state each disagreement. The build's checks SHALL confirm that the four coxa parts are present and that the model's values in that comparison match the built design.

#### Scenario: Coxa group built
- **WHEN** the build is run
- **THEN** it checks and exports the four coxa parts, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the import checks, solidcraft reporting `SKIPPED` where it is not installed

#### Scenario: A coxa part is missing
- **WHEN** any of the four coxa parts is not a component of the coxa group's design
- **THEN** the build fails naming the missing part

#### Scenario: Coxa comparison matches the built parts
- **WHEN** the coxa checks run on the built design
- **THEN** each value of the recorded coxa link geometry, measured on the built design, matches the model's value that the source README's coxa comparison states to 0.01 mm, the comparison's recorded values match those in `hardware/aecert-hexapod-v1/README.md`, each difference above 0.05 mm is marked as a disagreement and no other is, and a part changed so that a compared value moves fails the check

#### Scenario: Recorded coxa geometry compared
- **WHEN** a value of the coxa link geometry recorded in `hardware/aecert-hexapod-v1/README.md` differs from the built part's by more than 0.05 mm
- **THEN** the source README marks it as a disagreement, with the recorded value, the model's value and the part

### Requirement: The femur group
The Aecert source SHALL include the femur group: Femur Horn Side, Femur Bearing Side and Femur Support, each built from features in its STL's own coordinates, passing the gates (with only documented per-part exceptions) and exported as STEP. The femur's axis-to-axis length, the distance between the two bore axes of each femur side plate, SHALL be one named parameter of the femur group's design from which both side plates place their bores, and the build's checks SHALL confirm it against the bore axes of the built design.

#### Scenario: Femur group built
- **WHEN** the build is run
- **THEN** it checks and exports Femur Horn Side, Femur Bearing Side and Femur Support, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the import checks, solidcraft reporting `SKIPPED` where it is not installed

#### Scenario: A femur part is missing
- **WHEN** any of the three femur parts is not a component of the femur group's design
- **THEN** the build fails naming the missing part

#### Scenario: Axis-to-axis length checked
- **WHEN** the femur checks run on the built design
- **THEN** each side's two bore axes lie the named axis-to-axis length apart, and a bore placed elsewhere fails the check

#### Scenario: Axis-to-axis length changed
- **WHEN** the femur checks set the named axis-to-axis length to another value on the built design
- **THEN** both sides' bore axes lie the changed length apart, and a side that does not place its bores from the named length fails the check

### Requirement: The feet group
The Aecert source SHALL include the feet group: Foot Left, Foot Right, Foot Shaft and Foot Tip, each built from named parameters in its STL's coordinates, passing the gates (the global limits, or a documented per-part exception) and exported as STEP. The serpentine flexure in Foot Left and Foot Right SHALL be modelled from named parameters of its path and beam widths, shared by both feet, so that changing one and rebuilding changes the spring of both. Foot Right SHALL be built from Foot Left's body in the feet group's design, not modelled separately: since its STL is Foot Left's mirror image moved 1.069 mm along y, Foot Right SHALL be Foot Left's body mirrored and moved by named parameters.

#### Scenario: Feet group built
- **WHEN** the build is run
- **THEN** it checks and exports Foot Left, Foot Right, Foot Shaft and Foot Tip, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file imports as one closed solid in build123d and solidcraft, solidcraft reporting `SKIPPED` where it is not installed

#### Scenario: A foot part is missing
- **WHEN** any of the four foot parts is not a component of the feet group's design
- **THEN** the build fails naming the missing part

#### Scenario: The flexure is retuned
- **WHEN** the feet checks raise a flexure beam width by 0.3 mm on the built design
- **THEN** Foot Left's and Foot Right's bodies both change volume, and each differs from its STL by more than its volume or surface deviation gate allows

#### Scenario: A foot STL's chord error is too coarse
- **WHEN** a foot part's STL chord error, as `chord_error.measure` gives it, exceeds 0.15 mm
- **THEN** that part declares a `deviation_max` exception naming the feature, with the limit at the chord error plus 0.05 mm rounded up to 0.01 mm, and the source README's row for it gives the feature, the limit and the amount over the global limit

#### Scenario: A foot feature is freeform
- **WHEN** a foot part has a freeform feature that feature-based modelling cannot match
- **THEN** that part declares an exception for the failing gate only, whose reason starts with "freeform" and whose limit exceeds the global limit, and the source README's row for it gives the feature, the limit and the amount over the global limit

#### Scenario: Other foot parts keep the global limits
- **WHEN** a foot part's chord error is at most 0.15 mm and it has no freeform feature
- **THEN** it declares no exception

### Requirement: The tibia group
The Aecert source SHALL include the tibia group: Tibia Left, Tibia Right and Tibia Support, each built from named, sourced parameters in its STL's own coordinates, passing the gates (the global limits, or a documented per-part exception) and exported as STEP. Since Tibia Right is Tibia Left's plate in mirror image placed by a glide reflection, with its own foot-end insert hole and countersunk Servo Mount holes, the plate's outline SHALL be parameters of the tibia group's design shared by both plates, and each plate's own holes SHALL be parameters of that plate alone. Any bridge Tibia Support needs to be one valid solid where its STL's regions touch along a line SHALL be a named parameter, documented with its size in the source README.

#### Scenario: Tibia group built
- **WHEN** the build is run
- **THEN** it checks and exports Tibia Left, Tibia Right and Tibia Support, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the import checks, solidcraft reporting `SKIPPED` where it is not installed

#### Scenario: A tibia part is missing
- **WHEN** any of the three tibia parts is not a component of the tibia group's design
- **THEN** the build fails naming the missing part

#### Scenario: Shared plate geometry
- **WHEN** the tibia checks change a shared plate parameter on the built design
- **THEN** Tibia Left's and Tibia Right's bodies both change

#### Scenario: A side's own hole
- **WHEN** the tibia checks change Tibia Right's foot-end insert hole parameter on the built design
- **THEN** Tibia Right's body changes and Tibia Left's does not

#### Scenario: Tibia Support's bridge documented
- **WHEN** Tibia Support's model joins its STL's touching regions with a bridge
- **THEN** the bridge's size is a named parameter, changing it changes Tibia Support's body, and the source README's tibia section names it with the same size

## ADDED Requirements

### Requirement: Built with the pinned MitCad
The build SHALL use MitCad 0.77.0 from its release AppImage, identified by its SHA-256, through the repository's shared MitCad pin. Before any MitCad command, the build SHALL check the AppImage's checksum and that its command-line interface reports version 0.77.0, and SHALL stop before building, naming what it found and what it needs, when either differs. Each group's design SHALL be rebuilt from its committed script on every build, and the build SHALL fail when the script, exported back from the built design, would not rebuild the same design (features, parameters, bodies, volumes and face names), or when the export omits anything. The built designs SHALL NOT be committed.

#### Scenario: Pinned AppImage
- **WHEN** the AppImage's checksum and version match the pin
- **THEN** the build proceeds

#### Scenario: Other MitCad
- **WHEN** the AppImage's checksum or reported version differs from the pin
- **THEN** the build stops before running any script, naming the version or checksum found and the pinned one

#### Scenario: A script does not round-trip
- **WHEN** a group's script, exported back from its built design and replayed on an empty design, gives a different design or omits a step
- **THEN** the build fails naming the group and the first difference

### Requirement: Named mount frames for mating
Every part SHALL carry MitCad mount frames, each named after what mates there and placed on the part's parametric geometry (faces, edges, sketch points or construction geometry), so that a frame follows its part when a parameter changes. The frames SHALL include both sides of every mate the assembly makes with a reference part: the part being placed and the part, servo or mount it is placed on, Foot Right included. Each rigid mate SHALL be expressible as a joint between two named frames, one on each mating part, with no offset or angle of its own (turned over where the two faces meet). Each revolute mate (a leg joint) SHALL be a joint between two named frames whose z axes lie on the joint's axis; its zero angle and sign are the assembly's to choose. Each part SHALL also be written as a MitCad design of its own that keeps its frames and its material, for the assembly to link, and the frame and material checks SHALL pass on that design as on the group's. Until the assembly no longer uses `hardware/spooder-assembly/geometry.py`, each frame SHALL match, its origin within 10⁻⁶ mm and its axes within 10⁻⁹ in each component, the frame that module gives for it in the part's own coordinates: the source frame of its `frames(...)` mate for a part being placed, or the composition of that module's placements for a frame on the receiving side (such as Frame Top's `leg_N` and `coxa_cradle_N`). While that module is used, the source README's frame table SHALL name, for each frame, the `geometry.py` expression the check compares it with, and the build SHALL fail when a frame that module's placements require (the placing frame of each part it places, and the receiving frames of its cradles and pivots) is missing from the table or from the part.

#### Scenario: Frames on a part
- **WHEN** a part's design is built
- **THEN** it lists every frame the source README's frame table names for that part, and no frame of a part is placed on a fixed plane or point written as numbers

#### Scenario: A required frame is missing
- **WHEN** the assembly still uses `geometry.py` and Frame Top's `coxa_cradle_3` is removed from both the frame group's script and the frame table
- **THEN** the build fails naming Frame Top and `coxa_cradle_3`

#### Scenario: A receiving-side frame is wrong
- **WHEN** the assembly still uses `geometry.py` and a frame on the receiving side of a mate, such as Frame Top's `coxa_cradle_2`, has an axis turned the wrong way
- **THEN** the build fails naming the part, the frame and the deviation from the composed `geometry.py` frame

#### Scenario: A per-part design loses a frame or material
- **WHEN** a part's own design in `build/cad/parts/` lacks a frame of its frame table, or its material
- **THEN** the build fails naming the part and the missing frame or material

#### Scenario: A frame follows its part
- **WHEN** a parameter that moves a mating feature (such as the femur's axis-to-axis length) is changed on the built design
- **THEN** the frame on that feature moves with it

#### Scenario: A frame disagrees with the placement module
- **WHEN** the assembly still uses `geometry.py` and a frame's origin or an axis differs from the source frame of its mate in `geometry.py` by more than the tolerance
- **THEN** the build fails naming the part, the frame and the deviation

### Requirement: Materials of the parts
Every part's body SHALL be made of one of two materials, PETG Black and PETG Orange, each with the density of solid PETG (1.27 g/cm³) and its filament colour: PETG Black MitCad's `filament_black` base colour unchanged, PETG Orange Spooder's accent `#e2551d`. The Servo Mount, the Femur Support, the Tibia Support, Foot Left, Foot Right and the Hubcap SHALL be PETG Orange; every other part SHALL be PETG Black. A part without one of the two materials, or with a material whose density or colour differs from these, SHALL fail the build.

#### Scenario: Material check
- **WHEN** the build is run
- **THEN** every part reports PETG Black or PETG Orange as its material, the accent parts PETG Orange, each with density 1.27 g/cm³ and its colour

#### Scenario: Wrong material properties
- **WHEN** a material named PETG Orange has another density or a colour other than `#e2551d`
- **THEN** the build fails naming the part and the property

#### Scenario: Missing material
- **WHEN** a part's body has no material, or another material
- **THEN** the build fails naming the part

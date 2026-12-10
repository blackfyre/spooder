## REMOVED Requirements

### Requirement: Gates against the reference STL
**Reason**: User decision (2026-12-10): "Drop the STL checks". The MitCad models are trusted, and no part is compared with Aecert's STLs on any build. Porting safety comes from a one-time acceptance during the port: each MitCad part is compared with its build123d model's committed STEP file (volume within 0.1 %, maximum deviation within 0.01 mm), recorded in the change's design and tasks, not a lasting gate.
**Migration**: `gates.py`, `chord_error.py`, the gate exceptions and their tests are deleted. The tolerances, their justification and the chord-error table stay in version history (at `v1.0.0` as they stood before the tibia group and its gate fix). The reference STLs stay unchanged as the print files and as the names the build discovers parts by.

### Requirement: STEP export written only after re-reading
**Reason**: User decision (2026-12-10): "If there's a MitCad source file, I don't care about the individual STEP files" and "no STEP export required from MitCad". The MitCad scripts are the only committed source of the parts, and the build commits no exported geometry.
**Migration**: `export.py` and the staging, re-read and publish logic are deleted. The STEP files the build123d models wrote stay in `aecert-hexapod-v1/step/` unchanged, no longer written or checked by the build, because the assembly guide reads 16 of them; `mitcad-assembly` deletes them once the guide takes the parts' geometry from temporary exports. A consumer that needs a part's geometry exports it into `build/` at that moment ("No exported geometry committed").

### Requirement: Import checks in FreeCAD and solidcraft
**Reason**: The build writes no STEP file (see "STEP export written only after re-reading"), so there is nothing for an import check to read.
**Migration**: `import_check.py` and `freecad_import.py` are deleted. The assembly guide keeps reading the frozen STEP files with build123d until `mitcad-assembly` switches it to temporary exports.

## MODIFIED Requirements

### Requirement: Parts built from named dimensions
Each converted part SHALL be a component of a MitCad design built by replaying a committed JSON command script with the pinned MitCad, from named parameters for its measured dimensions, each documented with how it was measured from its reference STL. The part SHALL be built from modelling features (sketches, extrusions, revolutions, holes, chamfers, fillets, patterns, mirrors), so that changing a parameter and rebuilding yields the changed part. Every sketch SHALL be fully constrained, with zero degrees of freedom. Sketches and features SHALL be placed on the part's faces, origin planes or parametric construction geometry, not on fixed planes or points written as numbers, so that they follow the model when a parameter changes. A part SHALL NOT be produced from the mesh: a group script SHALL NOT import or insert any file, convert a mesh or create a base feature, a group's finish script SHALL hold only material and appearance commands, and the build SHALL fail, naming the script and the step, when one does. The build SHALL also fail, naming the design and the step, when a group's built design holds a base feature; the per-part designs written for linking MAY hold the frozen bodies of references outside the part (such as Foot Left's body in Foot Right's design) as base features. Each part SHALL be built in its reference STL's own coordinate frame. The reference files SHALL stay unchanged.

#### Scenario: A dimension changes
- **WHEN** a named parameter of a part is changed in its group script and the build is run
- **THEN** the part is rebuilt with that value, and the build's checks (the round trip, the sketches' degrees of freedom, the check scripts, the frames and the materials) run on the changed part

#### Scenario: A part file reads a mesh
- **WHEN** a group script imports a file, inserts a design, converts a mesh or makes a base feature, or a finish script holds any command other than a material or appearance command
- **THEN** the build fails naming the script and the step, before MitCad runs it

#### Scenario: An under-constrained sketch
- **WHEN** a sketch of a part has one or more degrees of freedom left
- **THEN** the build fails naming the design, the sketch and its degrees of freedom

#### Scenario: Coordinate frame kept
- **WHEN** a part is built from its group script
- **THEN** its component is placed at the identity, so the part lies in its STL's coordinates without any alignment or transform

### Requirement: Parts discovered without a registry
The build SHALL find every part from the source's own scripts, with no shared list of parts: each group script in a source builds one design, and each component of that design whose name is a reference STL's name without `.stl` is a part. A group's shared dimensions SHALL be parameters of its design, used by every part that has that dimension. A part whose STL is the mirror image of another part's STL, possibly moved (such as Foot Right), SHALL be made from that part's body by the design's own features (a mirror, with any move), not modelled again. Parts that share geometry but differ in their own features (the tibia plates, which differ in their own holes) SHALL NOT be made from each other's bodies; they SHALL share that geometry through the group's parameters. The build SHALL fail on a group script whose design holds no part, on a component whose name matches no STL in the source's reference folder, on a part name declared twice, and on a group script without a finish script of the same name or a finish script without a group script. Adding a part SHALL need only its component in its group's script, its material in the group's finish script, its source README's rows and a changelog entry.

#### Scenario: A part file is added
- **WHEN** a new part component is added to a group's script and its material to the group's finish script
- **THEN** the next build checks that part and writes its own design, with no file edited beyond the source README's rows and the changelog (no registry and no check script)

#### Scenario: A mirrored pair
- **WHEN** a part is built in its group's design as the mirror of another part
- **THEN** the build checks each part, and changing a parameter of the first changes both

### Requirement: Documentation of the parametric parts
The parametric parts folder SHALL carry a README stating how a part is added, the script contract (the group scripts, the finish scripts and the check scripts), how to edit a design in MitCad and write its script back, what the build checks, the MitCad version and how it is pinned, how to run the build, that the MitCad scripts are the only committed source of the parts and nothing exported from them is committed, and, while the STEP folder the build123d models wrote remains, its status (frozen, no longer written or checked, kept only while the assembly guide reads it). Each source SHALL carry a README stating its source repository, the reference commit, its licence (for Aecert's parts: that upstream states no licence, said plainly, and beside it that the author knows about Spooder's derived models and has raised no concerns, stated as informal and not a licence), a parts table per group, each part with its STL, its group script and its material, a frame table per part, each mount frame with its name, what it mates with and the geometry it is placed on, and each difference the port left between a part and its build123d model beyond the porting acceptance's limits.

#### Scenario: A part is listed
- **WHEN** a part's component exists in a source's group script
- **THEN** that source's README lists the part with its STL, group script, material and frames

#### Scenario: An exception is documented
- **WHEN** a ported part differs from its build123d model's STEP file by more than the porting acceptance allows (volume 0.1 %, maximum deviation 0.01 mm)
- **THEN** the source README names the part, the feature responsible, the amount and the reason

#### Scenario: Author's awareness stated
- **WHEN** the Aecert source README states that upstream gives no licence
- **THEN** it states beside it that the author knows about Spooder's derived models and has raised no concerns, and that this is informal and grants no licence

### Requirement: The frame group
The Aecert source SHALL include the frame group: Frame Top, Frame Bottom, Servo Mount, Bearing Axle Mount and Hubcap, each a component of the frame group's design that passes the build's checks.

#### Scenario: Frame group built
- **WHEN** the build is run
- **THEN** it builds and checks the five frame parts, each named after its STL in `hardware/aecert-hexapod-v1/stl/`, and writes each part's own design

#### Scenario: A frame part is missing
- **WHEN** any of the five frame parts is not a component of the frame group's design
- **THEN** the build fails naming the missing part

### Requirement: The coxa group
The Aecert source SHALL include the coxa group: Coxa Horn Connector, Coxa Horn Side, Coxa Bearing Connector and Coxa Bearing Side, each modelled from features with named, sourced parameters in its STL's own coordinates, each a component of the coxa group's design that passes the build's checks. The source README SHALL compare the built parts with the coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records (the tongues' insert holes 21.5 mm from the coxa axis, the 8.05 mm ring, the ears 30.10 mm either side of the 28.5 mm hole pair's middle, the 68.25 × 48 mm side plates), giving for each value the recorded value and the model's, and state each disagreement. The build's checks SHALL confirm that the four coxa parts are present and that the model's values in that comparison match the built design.

#### Scenario: Coxa group built
- **WHEN** the build is run
- **THEN** it builds and checks the four coxa parts, each named after its STL in `hardware/aecert-hexapod-v1/stl/`, and writes each part's own design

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
The Aecert source SHALL include the femur group: Femur Horn Side, Femur Bearing Side and Femur Support, each built from features in its STL's own coordinates, each a component of the femur group's design that passes the build's checks. The femur's axis-to-axis length, the distance between the two bore axes of each femur side plate, SHALL be one named parameter of the femur group's design from which both side plates place their bores, and the build's checks SHALL confirm it against the bore axes of the built design.

#### Scenario: Femur group built
- **WHEN** the build is run
- **THEN** it builds and checks Femur Horn Side, Femur Bearing Side and Femur Support, each named after its STL in `hardware/aecert-hexapod-v1/stl/`, and writes each part's own design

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
The Aecert source SHALL include the feet group: Foot Left, Foot Right, Foot Shaft and Foot Tip, each built from named parameters in its STL's coordinates, each a component of the feet group's design that passes the build's checks. The serpentine flexure in Foot Left and Foot Right SHALL be modelled from named parameters of its path and beam widths, shared by both feet, so that changing one and rebuilding changes the spring of both. Foot Right SHALL be built from Foot Left's body in the feet group's design, not modelled separately: since its STL is Foot Left's mirror image moved 1.069 mm along y, Foot Right SHALL be Foot Left's body mirrored and moved by named parameters. A freeform feature SHALL be modelled from features with named parameters as well (a spline through fit points, each dimensioned from named parameters), with no gate exception.

#### Scenario: Feet group built
- **WHEN** the build is run
- **THEN** it builds and checks Foot Left, Foot Right, Foot Shaft and Foot Tip, each named after its STL in `hardware/aecert-hexapod-v1/stl/`, and writes each part's own design

#### Scenario: A foot part is missing
- **WHEN** any of the four foot parts is not a component of the feet group's design
- **THEN** the build fails naming the missing part

#### Scenario: The flexure is retuned
- **WHEN** the feet checks raise a flexure beam width by 0.3 mm on the built design
- **THEN** Foot Left's and Foot Right's bodies both change volume

#### Scenario: A foot STL's chord error is too coarse
- **WHEN** a foot part's STL has a chord error above 0.15 mm
- **THEN** the build is unaffected: it does not read the STL's mesh, and no part declares a gate exception for it

#### Scenario: A foot feature is freeform
- **WHEN** a foot part has a freeform feature
- **THEN** the feature is built from named parameters with its sketches at zero degrees of freedom, and the build fails naming the sketch when one is not

#### Scenario: Other foot parts keep the global limits
- **WHEN** the build checks the foot parts
- **THEN** every foot part passes the same checks as every other part, with no per-part exception or limit of its own

### Requirement: The tibia group
The Aecert source SHALL include the tibia group: Tibia Left, Tibia Right and Tibia Support, each built from named, sourced parameters in its STL's own coordinates, each a component of the tibia group's design that passes the build's checks. Since Tibia Right is Tibia Left's plate in mirror image placed by a glide reflection, with its own foot-end insert hole and countersunk Servo Mount holes, the plate's outline SHALL be parameters of the tibia group's design shared by both plates, and each plate's own holes SHALL be parameters of that plate alone. Any bridge Tibia Support needs to be one valid solid where its STL's regions touch along a line SHALL be a named parameter, documented with its size in the source README.

#### Scenario: Tibia group built
- **WHEN** the build is run
- **THEN** it builds and checks Tibia Left, Tibia Right and Tibia Support, each named after its STL in `hardware/aecert-hexapod-v1/stl/`, and writes each part's own design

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
The build SHALL use MitCad 0.77.0 from its release AppImage, identified by its SHA-256, through the repository's shared MitCad pin. Before any MitCad command, the build SHALL check the AppImage's checksum and that its command-line interface reports version 0.77.0, and SHALL stop before building, naming what it found and what it needs, when either differs. Each group's design SHALL be rebuilt from its committed group script on every build, and the build SHALL fail when the script, exported back from the design it builds (before the finish script runs), would not rebuild the same design (features, parameters, bodies, volumes and face names), or when that export omits anything. The group's finish script SHALL then be applied to a copy of that design, outside the round trip. The built designs SHALL NOT be committed.

#### Scenario: Pinned AppImage
- **WHEN** the AppImage's checksum and version match the pin
- **THEN** the build proceeds

#### Scenario: Other MitCad
- **WHEN** the AppImage's checksum or reported version differs from the pin
- **THEN** the build stops before running any script, naming the version or checksum found and the pinned one

#### Scenario: A script does not round-trip
- **WHEN** a group's script, exported back from its built design and replayed on an empty design, gives a different design or omits a step
- **THEN** the build fails naming the group and the first difference

### Requirement: No exported geometry committed
The committed MitCad scripts SHALL be the only committed source of the parts' geometry. The build SHALL NOT write, read or check any committed STEP, STL or other exported file of the parts, and SHALL write only under `build/`. Where a consumer needs a part's geometry (such as the per-part designs the assembly links, or STEP files for the assembly guide), it SHALL be exported from the built designs into `build/` when the consumer runs, and not committed. The STEP files that the build123d models wrote before the port SHALL stay in the source's STEP folder unchanged, neither regenerated nor checked, until the assembly guide no longer reads them, and SHALL then be removed.

#### Scenario: A build leaves the committed files alone
- **WHEN** the build is run, whether it passes or fails
- **THEN** `git status` shows no change under `hardware/parametric-reference-parts/`, and the STEP folder is byte-identical to its state before the run

#### Scenario: Geometry for a consumer
- **WHEN** a consumer needs a part's geometry
- **THEN** the geometry is exported from the part's built design into `build/`, and no exported file is added to the repository

### Requirement: Named mount frames for mating
Every part SHALL carry MitCad mount frames, each named after what mates there and placed on the part's parametric geometry (faces, edges, sketch points or construction geometry), so that a frame follows its part when a parameter changes. The one exception, while the assembly uses `hardware/spooder-assembly/geometry.py`: a frame whose value in that module lies off the part's own geometry by more than the frame tolerance below (the tibia plates' frames, which that module places by its own circle fits, up to 0.03 mm from the modelled holes and faces) SHALL be a sketch point held by named parameters holding that module's values, each commented with the expression it comes from, and the source README SHALL name each such frame; it need not follow its part when a parameter changes. The frames SHALL include both sides of every mate the assembly makes with a reference part: the part being placed and the part, servo or mount it is placed on, Foot Right included. Each rigid mate SHALL be expressible as a joint between two named frames, one on each mating part, with no offset or angle of its own (turned over where the two faces meet). Each revolute mate (a leg joint) SHALL be a joint between two named frames whose z axes lie on the joint's axis; its zero angle and sign are the assembly's to choose. Each part SHALL also be written as a MitCad design of its own under `build/`, which keeps its frames and its material, for the assembly to link, and the frame and material checks SHALL pass on that design as on the group's, counting only its visible bodies. When every check passes, the build SHALL record beside those designs the SHA-256 of each committed script they were built from. It SHALL remove any earlier record before it builds, and SHALL NOT record one when any check fails. Until the assembly no longer uses `hardware/spooder-assembly/geometry.py`, each frame SHALL match, its origin within 10⁻⁶ mm and its axes within 10⁻⁹ in each component, the frame that module gives for it in the part's own coordinates: the source frame of its `frames(...)` mate for a part being placed, or the composition of that module's placements for a frame on the receiving side (such as Frame Top's `leg_N` and `coxa_cradle_N`). While that module is used, the source README's frame table SHALL name, for each frame, the `geometry.py` expression the check compares it with, and the build SHALL fail when a frame that module's placements require (the placing frame of each part it places, and the receiving frames of its cradles and pivots) is missing from the table or from the part.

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
Every part's body SHALL be made of one of two materials, PETG Black and PETG Orange, each with the density of solid PETG (1.27 g/cm³) and its filament colour: PETG Black MitCad's `filament_black` base colour unchanged, PETG Orange Spooder's accent `#e2551d`. The materials SHALL be created and set by each group's committed finish script, applied after the group script. The Servo Mount, the Femur Support, the Tibia Support, Foot Left, Foot Right and the Hubcap SHALL be PETG Orange; every other part SHALL be PETG Black. A part without one of the two materials, or with a material whose density or colour differs from these, SHALL fail the build.

#### Scenario: Material check
- **WHEN** the build is run
- **THEN** every part reports PETG Black or PETG Orange as its material, the accent parts PETG Orange, each with density 1.27 g/cm³ and its colour

#### Scenario: Wrong material properties
- **WHEN** a material named PETG Orange has another density or a colour other than `#e2551d`
- **THEN** the build fails naming the part and the property

#### Scenario: Missing material
- **WHEN** a part's body has no material, or another material
- **THEN** the build fails naming the part

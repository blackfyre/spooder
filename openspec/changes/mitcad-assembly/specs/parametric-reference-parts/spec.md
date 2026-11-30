## RENAMED Requirements

- FROM: `### Requirement: Import checks in FreeCAD and solidcraft`
- TO: `### Requirement: Import checks in MitCad and solidcraft`

## MODIFIED Requirements

### Requirement: Import checks in MitCad and solidcraft
The build SHALL check that each committed STEP imports as one closed solid, with volume within the stated tolerance of the built part's, in the pinned MitCad's command-line interface and in solidcraft-cli. MitCad SHALL be used only when its AppImage matches the pinned checksum and reports the pinned version; the check SHALL NOT download it. Each import check SHALL report its result per part, with the tool's version. When a tool is not available (MitCad absent or not the pinned one, or solidcraft-cli not installed), its check SHALL report `SKIPPED` with the reason, and the build's summary SHALL say which checks were skipped; it SHALL NOT report a pass. A failed import check SHALL fail the build. The tool versions last checked SHALL be recorded in the documentation.

#### Scenario: Tool present
- **WHEN** the pinned MitCad or solidcraft-cli is available and a STEP imports as one solid with matching volume
- **THEN** the check reports a pass for that part with the tool's version

#### Scenario: Tool absent
- **WHEN** MitCad or solidcraft-cli is not available, as on CI
- **THEN** the check reports `SKIPPED` naming the missing tool, and the summary lists it as skipped, not passed

#### Scenario: MitCad not the pinned one
- **WHEN** the MitCad found has another checksum or reports another version than the pin
- **THEN** the MitCad check reports `SKIPPED` naming the version or checksum found and the pinned one, and does not report a pass

#### Scenario: Import mismatch
- **WHEN** a STEP imports as more than one solid, or as an open shell, or with a volume outside tolerance
- **THEN** the build fails naming the part, the tool and the measured value

### Requirement: The coxa group
The Aecert source SHALL include the coxa group: Coxa Horn Connector, Coxa Horn Side, Coxa Bearing Connector and Coxa Bearing Side, each modelled from features with named, sourced dimensions in its STL's own coordinates, each passing the gates under the global limits (or a documented per-part exception where the STL's own chord error exceeds 0.15 mm, or for a named feature that feature-based modelling cannot match, with its size), and each exported as STEP that passes the MitCad and solidcraft import checks where the tool is installed. The source README SHALL compare the built parts with the coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records (the tongues' insert holes 21.5 mm from the coxa axis, the 8.05 mm ring, the ears 30.10 mm either side of the 28.5 mm hole pair's middle, the 68.25 × 48 mm side plates), giving for each value the recorded value and the model's, and state each disagreement. The unit tests SHALL check that the four coxa parts are declared and that the model's values in that comparison match the built solids.

#### Scenario: Coxa group built
- **WHEN** the build is run
- **THEN** it checks and exports the four coxa parts, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the MitCad and solidcraft import checks where the tool is installed, and reports `SKIPPED` where it is not

#### Scenario: A coxa part is missing
- **WHEN** any of the four coxa parts is not declared in the Aecert source's parts folder
- **THEN** the unit tests fail naming the missing part

#### Scenario: Coxa comparison matches the built parts
- **WHEN** the unit tests build the four coxa parts
- **THEN** each value of the recorded coxa link geometry, measured on the built solids, matches the model's value that the source README's coxa comparison states to 0.01 mm, the comparison's recorded values match those in `hardware/aecert-hexapod-v1/README.md`, each difference above 0.05 mm is marked as a disagreement and no other is, and a part changed so that a compared value moves fails the test

#### Scenario: Recorded coxa geometry compared
- **WHEN** a value of the coxa link geometry recorded in `hardware/aecert-hexapod-v1/README.md` differs from the built part's by more than 0.05 mm
- **THEN** the source README marks it as a disagreement, with the recorded value, the model's value and the part

### Requirement: The femur group
The Aecert source SHALL include the femur group: Femur Horn Side, Femur Bearing Side and Femur Support, each built from features in its STL's own coordinates, passing the gates (with only documented per-part exceptions) and exported as STEP. The femur's axis-to-axis length, the distance between the two bore axes of each femur side plate, SHALL be one named constant from which both side plates place their bores, and the unit tests SHALL check it against the bore axes found on the built solids.

#### Scenario: Femur group built
- **WHEN** the build is run
- **THEN** it checks and exports Femur Horn Side, Femur Bearing Side and Femur Support, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file passes the MitCad and solidcraft import checks where the tool is installed, and reports `SKIPPED` where it is not

#### Scenario: A femur part is missing
- **WHEN** any of the three femur parts is not declared in the Aecert source's parts folder
- **THEN** the unit tests fail naming the missing part

#### Scenario: Axis-to-axis length checked
- **WHEN** the unit tests build Femur Horn Side and Femur Bearing Side
- **THEN** each side's two bore axes, found from the solid's cylindrical faces, lie the named axis-to-axis length apart, and a bore placed elsewhere fails the test

#### Scenario: Axis-to-axis length changed
- **WHEN** the unit tests rebuild Femur Horn Side and Femur Bearing Side with the named axis-to-axis length changed
- **THEN** both sides' bore axes lie the changed length apart, and a side that does not place its bores from the named length fails the test

### Requirement: The feet group
The Aecert source SHALL include the feet group: Foot Left, Foot Right, Foot Shaft and Foot Tip, each built from named dimensions in its STL's coordinates, passing the gates (the global limits, or a documented per-part exception) and exported as STEP. The serpentine flexure in Foot Left and Foot Right SHALL be modelled from named dimensions of its path and beam widths, shared by both feet, so that changing one and rebuilding changes the spring of both. Foot Right SHALL be built from Foot Left's model, not modelled separately: since its STL is Foot Left's mirror image moved 1.069 mm along y, which a mirror plane cannot express, Foot Right SHALL be a part file of its own whose build mirrors Foot Left's solid and moves it, rather than the second side of a mirrored pair.

#### Scenario: Feet group built
- **WHEN** the build is run
- **THEN** it checks and exports Foot Left, Foot Right, Foot Shaft and Foot Tip, each against its STL in `hardware/aecert-hexapod-v1/stl/`, and each STEP file imports as one closed solid in MitCad and solidcraft, where the tool is available, and reports `SKIPPED` where it is not

#### Scenario: A foot part is missing
- **WHEN** any of the four foot parts is not declared in the Aecert source's parts folder
- **THEN** the unit tests fail naming the missing part

#### Scenario: The flexure is retuned
- **WHEN** a flexure beam width in the shared foot model is raised by 0.3 mm and both feet are rebuilt
- **THEN** Foot Left and Foot Right both differ from their unchanged builds, and each fails its volume or surface deviation gate against its STL

#### Scenario: A foot STL's chord error is too coarse
- **WHEN** a foot part's STL chord error, as `chord_error.measure` gives it, exceeds 0.15 mm
- **THEN** that part declares a `deviation_max` exception naming the feature, with the limit at the chord error plus 0.05 mm rounded up to 0.01 mm, and the source README's row for it gives the feature, the limit and the amount over the global limit

#### Scenario: A foot feature is freeform
- **WHEN** a foot part has a freeform feature that feature-based modelling cannot match
- **THEN** that part declares an exception for the failing gate only, whose reason starts with "freeform" and whose limit exceeds the global limit, and the source README's row for it gives the feature, the limit and the amount over the global limit

#### Scenario: Other foot parts keep the global limits
- **WHEN** a foot part's chord error is at most 0.15 mm and it has no freeform feature
- **THEN** it declares no exception

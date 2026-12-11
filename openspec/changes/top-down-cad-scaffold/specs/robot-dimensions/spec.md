## Purpose

The robot's dimensions as the CAD defines them, exported for the firmware, and a host check that holds the firmware's geometry constants to them, so that a refinement of the CAD cannot leave the movement code on stale geometry unnoticed.

## ADDED Requirements

### Requirement: Exported robot dimensions
After every check passes, `mise run cad-robot` SHALL write `hardware/spooder-cad/robot-dimensions.json`, read from the built design, not from the scripts' text. The file SHALL hold a schema number, the MitCad version, the SHA-256 of the parameter source and the scaffold script it was built from, and in millimetres in the firmware's body frame (x right, y forward, z up, origin at the frame's centre, the coxa pivots at z 0):
- the six coxa pivots, in servo output order;
- the coxa, femur and tibia lengths, each the distance between the two scaffold axes or points that bound it;
- the underside's height.
The file SHALL be committed. A check run by `mise run test` SHALL fail when the recorded SHA-256 does not match the committed scripts, stating that `mise run cad-robot` must be run.

#### Scenario: A script changes
- **WHEN** the parameter source or the scaffold script is edited and `robot-dimensions.json` is not rebuilt
- **THEN** `mise run test` fails, naming the stale file and the command that rebuilds it

#### Scenario: The export follows the design
- **WHEN** the femur's axis-to-axis length is changed and `mise run cad-robot` is run
- **THEN** `robot-dimensions.json` holds the new femur length and the new digest

### Requirement: Firmware geometry held to the CAD
A host check run by `mise run test` SHALL compare these firmware constants with `robot-dimensions.json`:
- `kinematics::COXA_LENGTH`, `FEMUR_LENGTH` and `TIBIA_LENGTH`;
- `body_geometry::PIVOTS`;
- `body_geometry::UNDERSIDE_Z`.
The tolerance SHALL be 0.05 mm. The check SHALL read the constants that the firmware compiles, not a copy of them. A difference SHALL pass only when the committed deviations file lists that constant with the firmware's value, the CAD's value and a reason. The check SHALL fail, naming the constant and both values, on an unlisted difference. It SHALL also fail on a listed difference whose values no longer match, so that the deviations file only shrinks.

#### Scenario: Today's known difference
- **WHEN** the firmware's `FEMUR_LENGTH` is 116 mm, the CAD's femur length is 108 mm, and the deviations file lists that pair with its reason
- **THEN** the check passes and reports the listed difference

#### Scenario: A CAD refinement moves a pivot
- **WHEN** a refinement moves a leg pivot in the CAD and the firmware's `PIVOTS` is not updated
- **THEN** `mise run test` fails naming the leg, the firmware's value and the CAD's value

#### Scenario: A deviation is fixed
- **WHEN** the firmware's constant is changed to the CAD's value but its entry stays in the deviations file
- **THEN** the check fails, naming the stale entry to remove

### Requirement: Deviations recorded with their reasons
The deviations file SHALL list each accepted difference with the constant, the firmware's value, the CAD's value, the reason and the date it was recorded. Adding an entry SHALL be a reviewed change that states why the firmware keeps a value the CAD does not have. Removing the deviation SHALL be a firmware change verified on the robot.

#### Scenario: A new deviation is proposed
- **WHEN** a change adds an entry to the deviations file
- **THEN** its review checks that the entry states a reason, and answers an entry without one with a finding

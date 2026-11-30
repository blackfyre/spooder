# Spec Delta

## ADDED Requirements

### Requirement: Battery state
The app SHALL show, from the latest telemetry, the battery state: off while telemetry reports no battery measurement, low while the battery-low flag is set, and flat while the low-battery fault is latched. While the low-battery fault is latched, it SHALL show a banner, in the alarm colours, that names the flat battery and tells the operator to unplug the battery; while only the warning is raised, a banner in the warning colours that names the low battery and tells the operator to charge it. The low-battery fault SHALL be named among the latched faults, on the console's decoded telemetry and in the WiFi drive probe's summary as well.

#### Scenario: Shutdown in the calibrator
- **WHEN** telemetry reports the low-battery fault
- **THEN** the app shows the alarm banner telling the operator to unplug the battery, and names the low-battery fault among the faults

#### Scenario: Warning in the calibrator
- **WHEN** telemetry has the battery-low flag set and no low-battery fault
- **THEN** the app shows the warning banner naming the low battery and telling the operator to charge it

#### Scenario: No divider fitted
- **WHEN** telemetry reports no battery measurement
- **THEN** the app shows battery protection as off and shows no battery banner

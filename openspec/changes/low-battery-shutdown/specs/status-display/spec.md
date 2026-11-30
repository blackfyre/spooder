# Spec Delta

## ADDED Requirements

### Requirement: Battery state on the screen
While telemetry is fresh, the status strip on every page SHALL name the low-battery fault as a flat battery together with the instruction to unplug the battery, in the fault tone, and SHALL name the low-battery warning, while the fault is not latched, together with the instruction to charge the battery, in the warning tone. The two instructions SHALL differ, so the operator can tell a pack to charge (the body refuses to start, or will soon sit down) from a pack to unplug. Where the screen shows the battery, it SHALL show battery protection as off while telemetry reports no battery measurement.

#### Scenario: Warning on the strip
- **WHEN** fresh telemetry has the battery-low flag set and no low-battery fault
- **THEN** the status strip names the low battery and tells the operator to charge it, in the warning tone, on whichever page is shown

#### Scenario: Shutdown on the strip
- **WHEN** fresh telemetry reports the low-battery fault
- **THEN** the status strip names the flat battery and tells the operator to unplug it, in the fault tone, on whichever page is shown

#### Scenario: No divider fitted
- **WHEN** fresh telemetry reports no battery measurement
- **THEN** the screen shows battery protection as off, and the status strip does not name it

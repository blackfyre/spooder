# Spec Delta

## ADDED Requirements

### Requirement: Battery state on the handheld
The handheld's live screen SHALL show, from the newest telemetry, the battery state: off while telemetry reports no battery measurement, low with the instruction to charge the battery, in the warning colour, while the battery-low flag is set and the fault is not latched, and, while the low-battery fault is latched, the flat battery with the instruction to unplug the battery, in the fault colour, on both pages. The low-battery fault SHALL be named among the faults. Its latching SHALL count as a newly latched protection fault for the handheld's fault feedback.

#### Scenario: Shutdown on the handheld
- **WHEN** fresh telemetry reports the low-battery fault
- **THEN** the screen tells the operator, on whichever page is shown, that the battery is flat and must be unplugged, and names the low-battery fault

#### Scenario: Warning on the handheld
- **WHEN** fresh telemetry has the battery-low flag set and no low-battery fault
- **THEN** the screen shows the battery as low and tells the operator to charge it, in the warning colour

#### Scenario: No divider fitted
- **WHEN** telemetry reports no battery measurement
- **THEN** the screen shows battery protection as off

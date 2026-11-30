# Spec Delta

## ADDED Requirements

### Requirement: Battery state in telemetry
Every telemetry frame SHALL report the low-battery fault among the latched faults, as fault bit 7, and the low-battery warning as a telemetry flag, bit 7 of the flags, set while the warning is raised. Neither SHALL change the frame layout or the protocol version. A receiver that does not know the fault bit SHALL still show it, by number; one that does not know the flag ignores it.

#### Scenario: Warning in telemetry
- **WHEN** the robot raises the low-battery warning
- **THEN** every following telemetry frame on every link has the battery-low flag set, until the warning ends

#### Scenario: Shutdown in telemetry
- **WHEN** the low-battery fault latches
- **THEN** the next telemetry frame on every link reports fault bit 7 and the battery-low flag, with the battery voltage

#### Scenario: Golden frame
- **WHEN** the host tests write the golden frame file
- **THEN** it holds a telemetry vector with the low-battery fault and the battery-low flag, which the desktop and handheld decoders decode to the same fault and flag

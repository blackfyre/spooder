# Spec Delta

## ADDED Requirements

### Requirement: Simulated battery
The virtual robot SHALL simulate the battery voltage measurement with a settable pack voltage, starting at a charged pack for its configured cell count unless a start-up option gives another pack voltage, and SHALL accept on standard input a command that sets the pack voltage and one that makes the measurement absent. Battery protection SHALL see the simulated voltage exactly as it sees the board's, with the build's battery limits, which its power limits file SHALL define even when it configures no battery measurement.

#### Scenario: Low pack from start-up in the virtual robot
- **WHEN** the virtual robot starts with a 2S configuration and a pack voltage of 7.1 V given at start-up, and Walk is requested
- **THEN** the body never starts and telemetry reports the battery-low flag once the first 1 s average is available

#### Scenario: Shutdown in the virtual robot
- **WHEN** the virtual robot runs with a 2S configuration, the body walks, and the pack voltage is set to 6.9 V
- **THEN** within 6 s of robot time (the 1 s average falling below 7.00 V, then the 5 s debounce) the low-battery fault latches, the body sleeps, and telemetry reports the fault and the battery-low flag

#### Scenario: Recovery in the virtual robot
- **WHEN** after that shutdown the pack voltage is set to 8.0 V and a clear request arrives
- **THEN** the warning ends and the fault clears, and the body stays asleep until a new non-Sleep request arrives

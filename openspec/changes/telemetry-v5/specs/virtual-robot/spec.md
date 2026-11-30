## MODIFIED Requirements

### Requirement: Timing modes
The virtual robot SHALL tick every 20 ms of virtual time. In real time it SHALL pace ticks to 20 ms of wall-clock time; with a speed factor it SHALL pace them that many times faster; in stepped mode it SHALL tick only when told to, a given number of ticks at once. Robot time SHALL be the virtual time in every mode.

#### Scenario: Stepped
- **WHEN** the virtual robot runs stepped and is told to step 10 ticks
- **THEN** robot time advances by exactly 200 ms, and five telemetry frames, five diagnostics frames and five pose frames are sent per link

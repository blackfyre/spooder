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

## MODIFIED Requirements

### Requirement: Status content
The bridge screen SHALL show its status on pages (see Display pages). The drive page SHALL show:
- whether a handheld is in control, connected without control (its frames clear the controller-connected flag), or not connected;
- the link state (receiving telemetry, or lost);
- the robot's body mode, and its gait, or the gesture while one plays;
- whether servo output is on;
- supply voltage and current, as values and as bars;
- the requested height and speed, as values and as bars, and the stride mode (command frames carry no stick mode, so none is shown).

Every page SHALL show a status strip that names, in words: an active emergency stop, every latched fault, a lost link, and a source conflict or the USB link being in control. With none of these, it SHALL show that there are no faults. When the strip cannot hold every name whole, it SHALL show, whole and in its order (the emergency stop and the battery first), as many names as fit, and SHALL end with `+N`, N being the number of names left out; it SHALL never cut a name. Sensor readings SHALL be shown on the drive page once telemetry reports them as available.

#### Scenario: Fault on the robot
- **WHEN** telemetry reports a latched undervoltage fault
- **THEN** the status strip names the undervoltage fault on whichever page is shown, and the drive page shows the measured voltage

#### Scenario: Emergency stop on another page
- **WHEN** the emergency stop becomes active while the power page is shown
- **THEN** the status strip shows the emergency stop at the next refresh, without changing the page

#### Scenario: Handheld in WiFi drive
- **WHEN** a handheld session is live with the controller-connected flag set
- **THEN** the drive page shows the handheld in control and no stick mode

#### Scenario: Handheld without control
- **WHEN** a live handheld's frames clear the controller-connected flag
- **THEN** the drive page shows the handheld connected without control, not in control

#### Scenario: No handheld
- **WHEN** no handheld session is live
- **THEN** the drive page shows no handheld connected

#### Scenario: Gamepad without a battery report
- **WHEN** the drive page is shown, with or without a handheld
- **THEN** it shows no gamepad and no gamepad battery level, since the bridge has no gamepad

#### Scenario: More names than the strip holds
- **WHEN** fresh telemetry reports the emergency stop, the low-battery fault, overcurrent, overload, undervoltage and brown-out latched and a source conflict
- **THEN** the status strip shows the emergency stop, the flat battery and the four supply faults whole and ends with `+1`, without the source conflict and with no name cut

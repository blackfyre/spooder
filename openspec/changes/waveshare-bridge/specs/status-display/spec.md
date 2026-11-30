## ADDED Requirements

### Requirement: Screen layout on the 3.5-inch panel
The bridge screen SHALL be the board's 480×320 panel used in landscape. The logo, the start-up log, the status pages and the setup screen SHALL fill it, each region of a status page keeping its place on every page. Every text SHALL fit its field at its font: the longest text a field can show SHALL be neither cut off nor drawn over another field or region, which a host test SHALL check for every field. The setup screen's joining QR code SHALL be at least 200 px square, with its quiet zone, beside the setup text.

#### Scenario: Whole panel used
- **WHEN** the status screen is shown
- **THEN** its header, body, status strip and page marker together span the full 480 px width and 320 px height

#### Scenario: Longest texts fit
- **WHEN** every fault is latched, the source state is shown and every value is at its widest
- **THEN** no text is cut off or drawn over another field

#### Scenario: Setup screen
- **WHEN** the bridge is in setup mode
- **THEN** the joining QR code is at least 200 px square and the network name, password and address are shown beside it in full

## MODIFIED Requirements

### Requirement: Status content
The bridge screen SHALL show its status on pages (see Display pages). The drive page SHALL show:
- whether a handheld is in control, connected without control (its frames clear the controller-connected flag), or not connected;
- the link state (receiving telemetry, or lost);
- the robot's body mode, and its gait, or the gesture while one plays;
- whether servo output is on;
- supply voltage and current, as values and as bars;
- the requested height and speed, as values and as bars, and the stride mode (command frames carry no stick mode, so none is shown).

Every page SHALL show a status strip that names, in words: an active emergency stop, every latched fault, a lost link, and a source conflict or the USB link being in control. With none of these, it SHALL show that there are no faults. Sensor readings SHALL be shown on the drive page once telemetry reports them as available.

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

### Requirement: Start-up sequence
At power-up the screen SHALL show the Spooder logo, then a start-up log of the bridge's set-up steps, for no more than 3 seconds in total, and then the status screen. The start-up log SHALL begin with the bridge's build identity (see the build-identity capability). Command frames SHALL be sent throughout. If the commanded emergency stop (the one the command frames carry) becomes active during the sequence, the status screen SHALL be shown at once; the robot's latched emergency-stop fault alone does not cut the sequence short.

#### Scenario: Normal power-up
- **WHEN** the bridge powers up
- **THEN** the logo is shown, then the start-up log, and the status screen appears within 3 seconds of the logo appearing

#### Scenario: Build shown at start-up
- **WHEN** the start-up log is shown
- **THEN** its first line names the bridge's build identity

#### Scenario: Emergency stop during start-up
- **WHEN** a handheld's accepted frames carry the emergency-stop flag while the start-up log is shown
- **THEN** the status screen is shown at once, with emergency stop active

### Requirement: Display pages
The status screen SHALL have three pages, in order: drive, power and link. It SHALL start on the drive page. After the start-up sequence, a short press of the BOOT button (GPIO0) SHALL show the next page, from the link page back to the drive page, at the next refresh. A press SHALL count once it has been released, after being down for at least 30 ms and less than 1 s. Presses during the start-up sequence SHALL NOT change the page; holding the button during the logo still enters setup mode. The shown page SHALL be marked on screen.

#### Scenario: Cycling the pages
- **WHEN** the BOOT button is pressed and released three times on the drive page
- **THEN** the power page, the link page and the drive page are shown in turn

#### Scenario: Bounce and long hold ignored
- **WHEN** the BOOT button closes for under 30 ms, or is held for 1 s or longer
- **THEN** the page does not change

### Requirement: Link page
The link page SHALL show, while the link is up: the frames the robot's decoder accepted and rejected per second on the bridge link, the frames the bridge's decoder accepted and rejected per second, the age of the newest telemetry, and which source the robot follows (the bridge, the USB link in control, or a conflict). It SHALL also show the WiFi drive network name and password, and the handheld's state as on the drive page, whether or not the link is up. The rates SHALL be computed over about one second.

#### Scenario: Healthy link
- **WHEN** the robot accepts every command frame and sends telemetry, pose and diagnostics on the bridge link, each frame type at the protocol's telemetry rate
- **THEN** the link page shows about 50 frames per second accepted by the robot and, accepted by the bridge, about three times the telemetry rate (30 at 10 Hz, 75 at 25 Hz), none rejected

#### Scenario: Joining WiFi drive
- **WHEN** no handheld has joined
- **THEN** the link page shows the network name and the password to join with, and no handheld connected

### Requirement: The emergency stops shown

The bridge screen SHALL show two sources of the emergency stop, and no other:
- the commanded emergency stop, which SHALL be the emergency stop the bridge's command frames carry, computed by the same rule: in WiFi drive the handheld's emergency-stop flag, kept through a lapse; in setup mode none;
- the robot's latched emergency-stop fault, while fresh telemetry reports it.

The status strip SHALL name the emergency stop while either is active. The setup screen's e-stop line SHALL show `E-STOP` while fresh telemetry reports the fault latched, `E-stop: off` while fresh telemetry reports it clear, and `E-stop: --` while no fresh telemetry has arrived. The screen SHALL take the commanded emergency stop from the same snapshot of the link state as the telemetry it shows with it, never by combining values read at different times.

#### Scenario: Handheld emergency stop in WiFi drive

- **WHEN** the handheld's accepted frames carry the emergency-stop flag
- **THEN** the command frames carry the emergency stop and the status strip shows the emergency stop

#### Scenario: Handheld flag kept through a lapse

- **WHEN** the handheld's liveness lapses after a frame that carried the emergency-stop flag
- **THEN** the command frames keep carrying the emergency stop and the status strip keeps showing it until an accepted frame clears the flag

#### Scenario: GPIO35 toggle in Bluetooth drive

- **WHEN** the bridge runs, which has no GPIO35 toggle and no Bluetooth drive, with the handheld's flag clear and no emergency-stop fault in fresh telemetry
- **THEN** the command frames carry no emergency stop and the status strip shows none

#### Scenario: Robot's fault after the flag is released

- **WHEN** the handheld clears its emergency-stop flag and the robot keeps its emergency-stop fault latched
- **THEN** the command frames no longer carry the emergency stop, and the status strip keeps naming the emergency stop while fresh telemetry reports the fault latched, until a fault clear

#### Scenario: Robot's e-stop fault in setup mode

- **WHEN** the bridge is in setup mode and fresh telemetry reports the emergency-stop fault latched (an e-stop from the USB link)
- **THEN** the command frames carry no emergency stop, and the setup screen's e-stop line shows `E-STOP` until telemetry reports the fault cleared, then `E-stop: off`

#### Scenario: Setup screen without telemetry

- **WHEN** the bridge is in setup mode and no fresh telemetry has arrived
- **THEN** the setup screen's e-stop line shows `E-stop: --`

## RENAMED Requirements

- FROM: `### Requirement: The emergency stop shown is the one the command frames carry`
- TO: `### Requirement: The emergency stops shown`

## REMOVED Requirements

### Requirement: Drive mode switch notice
**Reason**: The drive mode switch is removed (wifi-drive): WiFi drive is the only drive mode, so there is no switch position to disagree with it.
**Migration**: None.

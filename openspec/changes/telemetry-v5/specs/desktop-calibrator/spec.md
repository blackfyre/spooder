## MODIFIED Requirements

### Requirement: Telemetry view
The app SHALL show, from the latest telemetry:
- body mode and gait;
- whether servo output is on;
- supply voltage and current;
- the battery voltage when telemetry reports it as available, or that the robot measures no battery;
- every latched fault by name;
- the link's valid and discarded frame counts;
- which source controls the robot: bridge, USB, none or conflict.

Values SHALL be marked as not current when no telemetry has arrived for 1 second.

#### Scenario: Fault on the robot
- **WHEN** telemetry reports an undervoltage fault
- **THEN** the app shows the fault by name and the measured voltage

#### Scenario: Battery reported
- **WHEN** telemetry reports a battery voltage of 7.40 V as available
- **THEN** the app shows a battery voltage of 7.40 V

#### Scenario: No battery divider
- **WHEN** telemetry reports the battery voltage as unavailable
- **THEN** the app shows that the robot measures no battery, and no battery voltage

### Requirement: Charts
The app SHALL keep the last ten minutes of telemetry, diagnostics and pose on the current connection. It SHALL show them in a charts tab as stacked charts sharing one time axis:
- supply voltage, drawn as each telemetry frame's lowest voltage over its window, with the minimum, maximum and brown-out voltages;
- current, drawn as each telemetry frame's highest current over its window, and averaged current, with the trip and sustained currents;
- battery voltage, when the robot reports it;
- accepted frames per second on the robot's link, the bridge's link and the host link;
- rejected frames per second on the same three links;
- a timeline of the body mode, servo output and faults;
- the fastest joint speed of each joint kind (coxa, femur, tibia), over all legs, with the joint speed budget and the rated speed;
- the selected leg's servo angles, with the 0° and 180° limits;
- the budget's motion share;
- the control loop's longest and mean working time, with the 20 ms period;
- backstop hits per second.

Each chart SHALL have one value axis. Charts of two or more series SHALL have a legend, and reference lines SHALL be named. A window selector SHALL choose the last 30 seconds, 2 minutes or 10 minutes. Hovering a chart SHALL show the time and the values at that moment on every chart. A chart whose data the robot does not send SHALL say so instead of drawing nothing: a robot without diagnostics, no pose frames, or no battery measurement.

#### Scenario: Supply sag while walking
- **WHEN** the robot walks and the supply voltage dips
- **THEN** the voltage chart shows the dip against the minimum voltage, and the timeline shows Walk at that time

#### Scenario: Peak between frames
- **WHEN** a telemetry frame reports a current of 2.10 A with a window highest of 9.89 A
- **THEN** the current chart reaches 9.89 A at that frame's time, against the trip current

#### Scenario: No battery measurement
- **WHEN** telemetry reports the battery voltage as unavailable
- **THEN** the battery chart says that the robot measures no battery

#### Scenario: Window
- **WHEN** the operator selects 30 s
- **THEN** every chart shows the last 30 seconds, and selecting 10 min shows up to ten minutes

#### Scenario: Hover
- **WHEN** the operator hovers a moment on any chart
- **THEN** every chart marks that moment and shows its values there

#### Scenario: New connection
- **WHEN** the app connects to a robot
- **THEN** the history starts empty

### Requirement: CSV export of the history
The charts tab SHALL offer to save the kept history as a CSV file. The file SHALL have a header row naming the columns and their units, then one row per telemetry sample. Each row SHALL hold the sample's time, the telemetry values (the window extremes and the battery voltage included, the battery voltage's cell empty in a sample with no battery measurement), the latest diagnostics and the joint speeds at that time. The app SHALL write the file whole, to a temporary file that it then renames. It SHALL write it in the user's downloads directory, or the home directory when there is none, and SHALL name the file it wrote.

#### Scenario: Save
- **WHEN** the operator saves the history after a minute of telemetry
- **THEN** a CSV file with a header row and about 1500 rows is written, and the app shows its path

### Requirement: Held extremes on the charts
The current chart SHALL mark the highest current reported recently, and the supply chart the lowest voltage, each as a named line in its series' colour with the held value. Both SHALL be taken from the telemetry frames' window extremes. A held extreme SHALL move at once to a window extreme at or beyond it, and SHALL stay for 3 seconds after it was last reached. It SHALL then move back towards the frames' window extremes, at 2 A per second for the current and 0.5 V per second for the voltage, until it meets them, as on the bridge's drive page. With no telemetry on the connection, or none for longer than the gap between samples, no held extreme SHALL be shown.

#### Scenario: Stand surge
- **WHEN** the window highest current is 4.3 A once and 0.4 A from then on
- **THEN** the current chart's held line shows 4.3 A for 3 seconds, 2.3 A one second later, and then follows the current at 0.4 A

#### Scenario: Supply sag
- **WHEN** the window lowest voltage dips to 5.5 V and returns to 6.0 V
- **THEN** the supply chart's held line shows 5.5 V for 3 seconds, then rises to 6.0 V within a further second

## MODIFIED Requirements

### Requirement: Power history page
The bridge SHALL keep the robot's supply voltage and current from telemetry for the last 60 seconds. It SHALL record one sample every 100 ms while the link is up, and none while it is lost. Each sample SHALL hold the lowest supply voltage and the highest supply current over every telemetry frame received since the previous sample, taken from the frames' window extremes. A frame received while the screen was busy SHALL count in the next sample. A sample due while the link is up with no telemetry frame received since the previous sample SHALL hold the newest frame's window extremes again. The power page SHALL show the voltage and the current over that window as traces, each with the newest telemetry's value, the lowest voltage and the highest current in the window. Time without samples SHALL show as a gap. The page SHALL state that the traces are the extremes of each 100 ms.

#### Scenario: Supply sag during a stand
- **WHEN** telemetry reported a lowest voltage of 5.65 V and a highest current of 4.3 A twenty seconds ago, and at least 6.05 V and at most 0.4 A since
- **THEN** the power page shows a lowest voltage of 5.65 V and a highest current of 4.3 A

#### Scenario: Peak between telemetry frames
- **WHEN** a telemetry frame reports a current of 2.10 A with a window highest of 9.89 A, and no other frame in the window reports more
- **THEN** the power page shows a highest current of 9.89 A, and the current trace reaches 9.89 A at that time

#### Scenario: Frames while the screen is busy
- **WHEN** three telemetry frames arrive while the bridge redraws the screen, and only the first of them holds the window's lowest voltage
- **THEN** the next sample holds that lowest voltage

#### Scenario: No frame since the previous sample
- **WHEN** the link is up and no telemetry frame arrives between two samples, the newest frame having reported a window lowest voltage of 5.90 V and highest current of 1.20 A
- **THEN** the later sample holds 5.90 V and 1.20 A, and the power page's lowest voltage and highest current are unchanged by it

#### Scenario: Old samples leave the window
- **WHEN** the highest current was reported more than 60 seconds ago
- **THEN** it no longer counts as the window's highest current

#### Scenario: Link lost for a while
- **WHEN** the link was lost for 10 seconds within the window
- **THEN** the traces show a gap for that time

### Requirement: Link page
The link page SHALL show, while the link is up:
- the frames the robot's decoder accepted and rejected per second on the bridge link;
- the frames the bridge's decoder accepted and rejected per second;
- the age of the newest telemetry;
- which source the robot follows: the bridge, the USB link in control, or a conflict.

In Bluetooth drive it SHALL also show whether a gamepad is connected, and its battery level when reported. In WiFi drive it SHALL instead show the WiFi drive network name and password, and the handheld's state as on the drive page, whether or not the link is up. The rates SHALL be computed over about one second.

#### Scenario: Healthy link
- **WHEN** the robot accepts every command frame and sends telemetry, pose and diagnostics at 25 Hz each on the bridge link
- **THEN** the link page shows about 50 frames per second accepted by the robot and about 75 accepted by the bridge, none rejected

#### Scenario: Joining WiFi drive
- **WHEN** the bridge is in WiFi drive and no handheld has joined
- **THEN** the link page shows the network name and the password to join with, and no handheld connected

### Requirement: Held extremes on the drive bars
The drive page's current bar SHALL mark the highest current reported recently, and its voltage bar the lowest voltage, taken from the telemetry frames' window extremes. Every telemetry frame received SHALL count, also when several arrive between two screen updates, and a screen update with no frame received since the previous one SHALL take no new extreme. A held extreme SHALL move at once to a window extreme at or beyond it, and SHALL stay for 3 seconds after it was last reached. It SHALL then move back towards the frames' window extremes, at 2 A per second for the current and 0.5 V per second for the voltage, until it meets them. While the link is lost, no held extreme SHALL be shown, and holding SHALL start again from the first frame after it returns.

The current value SHALL be shown in the warning colour from a frame whose window highest current exceeds the held highest current by more than 0.1 A. The voltage value SHALL be shown in the warning colour from a frame whose window lowest voltage is below the held lowest voltage by more than 0.05 V. While warning, every further frame beyond the held extreme SHALL keep the warning, which SHALL end 1 second after the last one. Frames within the margin SHALL NOT start a warning.

#### Scenario: New high current
- **WHEN** the frames' window highest current is 0.4 A, then 4.3 A once, then 0.4 A again
- **THEN** the current value is shown in the warning colour from the 4.3 A frame for 1 second, and then in the normal colour

#### Scenario: Noise at a steady current
- **WHEN** the window highest current wobbles by 0.05 A around a steady 0.4 A
- **THEN** the current value stays in the normal colour

#### Scenario: Deeper sag
- **WHEN** the held lowest voltage is 6.0 V and a frame's window lowest voltage is 5.6 V
- **THEN** the voltage value is shown in the warning colour

#### Scenario: Stand surge
- **WHEN** the window highest current is 4.3 A once and 0.4 A from then on
- **THEN** the current bar's mark stays at 4.3 A for 3 seconds, is at 2.3 A one second later, and meets 0.4 A

#### Scenario: Supply sag
- **WHEN** the window lowest voltage dips to 5.5 V and returns to 6.0 V
- **THEN** the voltage bar's mark stays at 5.5 V for 3 seconds, then rises to 6.0 V within a further second

#### Scenario: No frame between screen updates
- **WHEN** a frame with a window highest current of 4.3 A sets the current bar's mark, no further frame arrives for 0.9 s while the link counts as up, and frames then report 0.4 A
- **THEN** the mark starts to fall back 3 seconds after the 4.3 A frame, not 3 seconds after the last screen update of the pause

#### Scenario: Peak between screen updates
- **WHEN** two telemetry frames arrive between two screen updates, the first with a window highest current of 6.0 A and the second with 1.0 A
- **THEN** the current bar's mark shows 6.0 A at the next update

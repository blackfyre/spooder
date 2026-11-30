## MODIFIED Requirements

### Requirement: Diagnostics frame contents
The robot SHALL report, for each window of two control ticks (40 ms):
- the smallest motion share the joint speed budget allowed in that window, in thousandths (1000 = full rate);
- the output rate backstop's count of ticks that held a joint back, since start, wrapping at 16 bits;
- the longest and the mean working time of a control tick in the window, in microseconds;
- the protection's averaged current over its sustained window, in milliamperes.

It SHALL also report the configured limits: the trip and sustained currents in milliamperes; the minimum, maximum and brown-out voltages in millivolts; and the servo profile's joint speed budget and rated speed in degrees per second.

#### Scenario: Governed walking
- **WHEN** the robot walks fast enough that the budget slows its motion
- **THEN** the diagnostics report a motion share below 1000, and the budget and rated speed of the build's servo profile

#### Scenario: Idle robot
- **WHEN** the robot stands still
- **THEN** the diagnostics report a motion share of 1000, and the control tick's working time

### Requirement: Diagnostics frame on both links
The robot SHALL send the diagnostics frame on its USB link and on the bridge link, once per telemetry period (25 times per second), on each link. Each frame SHALL go whole or not at all, under the same rules as other frames on that link. The frame SHALL go out on the telemetry tick, after the telemetry frame, and never on the pose tick. Both links SHALL carry the same values for a window. The robot SHALL send the frames on the bridge link whatever mode the bridge is in. A frame refused by one link SHALL NOT stop it being sent on the other.

#### Scenario: Both links
- **WHEN** the robot runs with the bridge connected and a host on USB
- **THEN** the host and the bridge each receive diagnostics frames at about 25 Hz, each right after a telemetry frame on the same tick, with the same values for each window

#### Scenario: One window per period
- **WHEN** a diagnostics tick comes, whichever links send the frame
- **THEN** the window is read and restarted once on that tick, and each frame sent reports the two ticks before it

#### Scenario: Both links refusing, then recovering
- **WHEN** both links refuse the diagnostics frames for several periods and then accept them again
- **THEN** the first frame sent after the recovery reports only the two ticks before it, and no earlier window is retried or accumulated

### Requirement: Diagnostics frame in the link protocol
The diagnostics frame SHALL be a frame type of link protocol version 5, with the layout it has had since version 3. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect diagnostics frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged
- **WHEN** a bridge of version 5 is connected to a robot that sends diagnostics frames on the bridge link
- **THEN** the bridge counts them as accepted frames and rejects none of them. In each drive mode and in setup mode, it drives and shows status as it would without them, and in WiFi drive it relays them.

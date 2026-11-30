## MODIFIED Requirements

### Requirement: Pose frame in the link protocol
The pose frame SHALL be an additional frame type of link protocol version 2, without changing the protocol version or any other frame. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect pose frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged in behaviour
- **WHEN** a bridge is connected to a robot that sends pose frames on the bridge link
- **THEN** the bridge counts them as accepted frames, rejects none of them, and drives and shows status as it would without them, in WiFi drive and in setup mode

### Requirement: Bridge link state in telemetry
Every telemetry frame, on both links, SHALL carry the bridge link's state: whether a valid bridge command frame (the bridge's 20 ms heartbeat, in both of its modes) arrived within the link-gap time, whether the newest bridge frame reports a connected controller, and the bridge link's valid and discarded frame counts. The fields SHALL use bytes reserved in protocol version 3, so that front-ends and robots of either age interoperate.

#### Scenario: Bridge without a gamepad
- **WHEN** the bridge is running with no handheld in control and the robot is read on USB
- **THEN** telemetry reports the bridge link up, no controller connected, and rising valid counts

#### Scenario: Bridge unplugged
- **WHEN** the bridge is unplugged
- **THEN** within the link-gap time telemetry reports the bridge link down, and the counts stop rising

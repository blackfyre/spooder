## MODIFIED Requirements

### Requirement: Pose frame on both links
The robot SHALL send the pose frame on its USB link and on the bridge link, 25 times per second on each. Each frame SHALL go whole or not at all, under the same rules as other frames on that link. The pose frame SHALL go out on the control tick between two telemetry ticks, a tick of its own that carries no telemetry or diagnostics frame. The robot SHALL send the frames on the bridge link whatever mode the bridge is in. A frame refused by one link SHALL NOT stop it being sent on the other.

#### Scenario: Both links
- **WHEN** the robot runs with the bridge connected and a host on USB
- **THEN** the host and the bridge each receive pose frames at about 25 Hz, on the same ticks, and neither link receives a pose frame on a telemetry tick

#### Scenario: Host not reading
- **WHEN** a host holds the USB port open without reading
- **THEN** pose frames that do not fit are dropped whole, the bridge link still receives every pose frame, and the control loop keeps its period

#### Scenario: Bridge link full
- **WHEN** the bridge link's transmit queue cannot hold a pose frame
- **THEN** that pose frame is dropped whole on the bridge link, the USB link still receives it, and the control loop keeps its period

### Requirement: Pose frame in the link protocol
The pose frame SHALL be a frame type of link protocol version 5, with the layout it has had since version 2. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect pose frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged in behaviour
- **WHEN** a bridge of version 5 is connected to a robot that sends pose frames on the bridge link
- **THEN** the bridge counts them as accepted frames and rejects none of them. In each drive mode and in setup mode, it drives and shows status as it would without them, and in WiFi drive it relays them.

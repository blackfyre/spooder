# pose-telemetry Specification

## Purpose
Lets a computer on the robot's USB port see what the robot commands each joint to do: the angle the body asks for, the servo angle after calibration, and the pulse set for the output.

## Requirements

### Requirement: Pose frame contents
The robot SHALL report its pose in a link protocol frame that carries, for each of the 18 joints in servo output order:
- the commanded angle, as the inverse kinematics solved it before the joint's calibration offset;
- the servo angle, the commanded angle plus the calibration offset in use, before the pulse conversion limits it to 0–180°;
- the pulse width last set for the joint's output, or 0 if the output has not been set since power-up.

Angles SHALL be in hundredths of a degree. The frame SHALL also state whether servo output is on. In bench simulation, the pulse widths and the output state SHALL be the servo model's.

#### Scenario: Calibration pose
- **WHEN** every leg holds the calibration pose with the default offsets
- **THEN** the pose frame reports commanded angles of 0°, 90° and 90° for each leg's coxa, femur and tibia, and servo angles equal to those plus each joint's offset

#### Scenario: Output off
- **WHEN** the body has folded the legs in Sleep and servo output is off
- **THEN** the pose frame reports output off, with the last pulses that were set

#### Scenario: Pose in bench simulation
- **WHEN** the robot stands in bench simulation
- **THEN** the pose frame reports the modelled pulses and output on, while no servo output produces a pulse

### Requirement: Pose frame in the link protocol
The pose frame SHALL be an additional frame type of link protocol version 2, without changing the protocol version or any other frame. Golden vectors for it SHALL be part of the protocol's golden frame file, and every implementation SHALL decode and re-encode them byte for byte. A receiver that does not expect pose frames SHALL ignore them.

#### Scenario: Bridge firmware unchanged in behaviour
- **WHEN** a bridge, built before or after this change, is connected to a robot that sends pose frames on the bridge link
- **THEN** the bridge counts them as accepted frames, rejects none of them, and drives and shows status as before, in Bluetooth drive and in setup mode

### Requirement: Bridge link state in telemetry
Every telemetry frame, on both links, SHALL carry the bridge link's state: whether a valid bridge command frame (the bridge's 20 ms heartbeat, in both of its modes) arrived within the link-gap time, whether the newest bridge frame reports a connected gamepad, and the bridge link's valid and discarded frame counts. The fields SHALL use bytes reserved in protocol version 3, so that front-ends and robots of either age interoperate.

#### Scenario: Bridge without a gamepad
- **WHEN** the bridge is running with no gamepad paired and the robot is read on USB
- **THEN** telemetry reports the bridge link up, no gamepad, and rising valid counts

#### Scenario: Bridge unplugged
- **WHEN** the bridge is unplugged
- **THEN** within the link-gap time telemetry reports the bridge link down, and the counts stop rising

### Requirement: Pose frame on both links
The robot SHALL send the pose frame on its USB link and on the bridge link, about ten times per second on each, whole or not at all, under the same rules as other frames on that link, and on a different tick from the telemetry and diagnostics frames. It SHALL send them on the bridge link whatever mode the bridge is in. A frame refused by one link SHALL NOT stop it being sent on the other.

#### Scenario: Both links
- **WHEN** the robot runs with the bridge connected and a host on USB
- **THEN** the host and the bridge each receive pose frames at about 10 Hz, on the same ticks, and neither link receives a pose frame on a telemetry tick

#### Scenario: Host not reading
- **WHEN** a host holds the USB port open without reading
- **THEN** pose frames that do not fit are dropped whole, the bridge link still receives every pose frame, and the control loop keeps its period

#### Scenario: Bridge link full
- **WHEN** the bridge link's transmit queue cannot hold a pose frame
- **THEN** that pose frame is dropped whole on the bridge link, the USB link still receives it, and the control loop keeps its period

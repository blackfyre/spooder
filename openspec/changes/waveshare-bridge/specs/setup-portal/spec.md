## MODIFIED Requirements

### Requirement: Entering and leaving setup mode
The bridge SHALL enter setup mode when its BOOT button (GPIO0) is held for at least 1 second while the boot logo is shown in WiFi drive, by restarting into setup mode. The button SHALL NOT be read at reset, where holding it selects the chip's download mode. The bridge SHALL leave setup mode only by restarting into WiFi drive, either from the portal's exit control or from a reset. A normal power-up SHALL always start in WiFi drive.

#### Scenario: Enter setup mode
- **WHEN** the BOOT button is held for 1 second during the boot logo
- **THEN** the bridge restarts and comes up in setup mode

#### Scenario: Enter setup mode from WiFi drive
- **WHEN** the bridge runs WiFi drive and the BOOT button is held for 1 second during its boot logo
- **THEN** the bridge restarts and comes up in setup mode, with the setup network and not the WiFi drive network

#### Scenario: Short press during the logo
- **WHEN** the BOOT button is pressed and released within 1 second during the boot logo
- **THEN** the bridge stays in WiFi drive

#### Scenario: Power-up after setup mode
- **WHEN** the bridge is reset or powered up after being in setup mode
- **THEN** it starts in WiFi drive

### Requirement: One radio at a time
The bridge SHALL NOT start Bluetooth in any mode. It SHALL run one access point at a time: the setup network in setup mode, the WiFi drive network in WiFi drive, never both.

#### Scenario: No gamepad in setup mode
- **WHEN** the bridge is in setup mode
- **THEN** the setup network is up, the WiFi drive network is not, and no Bluetooth device can connect

#### Scenario: No gamepad in WiFi drive
- **WHEN** the bridge is in WiFi drive
- **THEN** the WiFi drive network is up, the setup network is not, and no Bluetooth device can connect

#### Scenario: No WiFi in Bluetooth drive
- **WHEN** the bridge starts, in any mode
- **THEN** it never starts Bluetooth beside WiFi, since it has no Bluetooth drive

### Requirement: Safety in setup mode
The command link and the robot's protection SHALL work in setup mode exactly as in WiFi drive. The bridge has no emergency-stop control, so its command frames in setup mode SHALL NOT carry the emergency stop; the robot's other source of the emergency stop (the USB link) and the battery's XT60 plug at the robot (and the servo power switch, once `electronics-mount-v2` is fitted) are unaffected. The portal SHALL show the robot's telemetry and SHALL show an emergency-stop indication while telemetry reports the emergency-stop fault latched. The portal SHALL offer a fault-clear control that acts as the gamepad mapping's clear combination; it SHALL NOT count as a mode request.

#### Scenario: Emergency stop during calibration
- **WHEN** a computer on the robot's USB port signals the emergency stop while the portal is calibrating a joint
- **THEN** servo output switches off, and the portal shows the emergency stop from the next telemetry

#### Scenario: Clear after an emergency stop
- **WHEN** the emergency stop is no longer signalled and the operator presses Clear faults on the portal
- **THEN** the next command frames carry a new fault-clear counter value, and the robot stays asleep until the next mode request

#### Scenario: No stop from the bridge
- **WHEN** the bridge is in setup mode
- **THEN** none of its command frames carries the emergency stop

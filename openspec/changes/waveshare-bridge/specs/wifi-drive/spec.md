## ADDED Requirements

### Requirement: WiFi drive at every power-up
WiFi drive SHALL be the bridge's only drive mode. The bridge SHALL start WiFi drive at every power-up or reset that does not carry the setup request (setup-portal: entering and leaving setup mode), with nothing to read or select before it, and SHALL keep running it until it restarts. The bridge SHALL NOT start Bluetooth.

#### Scenario: Power-up
- **WHEN** the bridge powers up
- **THEN** it starts WiFi drive, its access point comes up and no Bluetooth device can connect

#### Scenario: Leaving setup mode
- **WHEN** the operator leaves setup mode from the portal
- **THEN** the bridge restarts into WiFi drive

## MODIFIED Requirements

### Requirement: Emergency stop in WiFi drive
The bridge's command frames SHALL carry the emergency stop when the handheld's newest accepted frame carries its emergency-stop flag. The handheld's flag SHALL stay in effect through a liveness lapse until an accepted frame clears it. The bridge has no emergency-stop control of its own.

#### Scenario: Handheld e-stop
- **WHEN** the handheld sends frames with the emergency-stop flag set
- **THEN** the bridge's command frames carry the emergency stop

#### Scenario: Bridge button in WiFi drive
- **WHEN** WiFi drive runs and the handheld's newest accepted frame carries no emergency-stop flag
- **THEN** the bridge's command frames carry no emergency stop, since the bridge has no button of its own

#### Scenario: Handheld e-stop released
- **WHEN** the handheld's next accepted frame clears the emergency-stop flag
- **THEN** the bridge's command frames no longer carry the emergency stop, and the robot keeps its emergency-stop fault latched until a fault clear

#### Scenario: E-stop then lapse
- **WHEN** the handheld sets its emergency-stop flag and its frames then stop
- **THEN** the bridge's command frames keep carrying the emergency stop until an accepted frame without the flag arrives

## REMOVED Requirements

### Requirement: Drive mode switch
**Reason**: Bluetooth drive is removed (the TrimUI handheld replaces the Bluetooth gamepad), so there is nothing left to select.
**Migration**: None needed: the bridge starts WiFi drive at every power-up (WiFi drive at every power-up). Leave the v1 switch unwired; the v2 electronics mount has no place for it.

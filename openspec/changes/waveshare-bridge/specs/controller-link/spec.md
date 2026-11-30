## MODIFIED Requirements

### Requirement: Physical link
The link SHALL be a 3.3 V UART at 8 data bits, no parity and 1 stop bit, at a fixed baud rate shared by both firmwares. On the robot it SHALL use UART1 on GPIO20 (TX) and GPIO21 (RX), with the RX pull-up enabled. On the bridge it SHALL use GPIO17 (TX) and GPIO18 (RX) of the board's J8 header, with the RX pull-up enabled, and SHALL NOT use the header's TXD and RXD pins (GPIO43 and GPIO44), on which the bridge's boot ROM writes its log. The two boards SHALL share a ground through the robot's logic ground.

#### Scenario: Bridge unplugged
- **WHEN** the bridge is disconnected from the robot
- **THEN** the robot's RX line idles high, no frames are accepted, and the robot goes to Sleep after 1 second

#### Scenario: Robot unplugged
- **WHEN** the robot is disconnected from the bridge
- **THEN** the bridge's RX line idles high, the bridge's decoder counts no frames, and its screen shows the link as lost

#### Scenario: Bridge boot log
- **WHEN** the bridge resets while connected to a running robot
- **THEN** the robot receives none of the bridge's boot log on its RX line, and its count of discarded frames does not rise from it

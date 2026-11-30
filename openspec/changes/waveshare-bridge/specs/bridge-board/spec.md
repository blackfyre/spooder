## ADDED Requirements

### Requirement: Board bring-up at start-up

In both boot paths, after the robot link has started sending command frames and before the display and WiFi start, the bridge SHALL bring up its board over the board's I²C bus: on the AXP2101 power manager it SHALL keep DCDC1 at 3.3 V, set the VBUS input current limit and voltage floor for the 5 V feed, and switch off the camera rails (ALDO1, ALDO2, BLDO1 and BLDO2); it SHALL then make the TCA9554's panel reset pin (EXIO1) an output, leaving every other expander pin an input, and pulse it to reset the panel. Every power-manager write SHALL be read back and compared. A step whose transfer fails or whose read-back differs SHALL be named on the console and in the start-up log; the remaining steps SHALL still run, and the boot path SHALL continue. The bring-up SHALL never delay a command frame. The sequence, the read-back comparison and the failure handling SHALL be hardware-free code covered by a host test against a fake register bus, which `mise run test` runs.

#### Scenario: Bring-up on a working bus

- **WHEN** every transfer succeeds and every read-back matches
- **THEN** the power-manager writes are made in the specified order with the specified values, each followed by its read-back, the panel reset is pulsed through the expander's masked output write, and no step is reported as failed

#### Scenario: A failed power-manager write

- **WHEN** the transfer of one power-manager write fails
- **THEN** that step is named as failed on the console and in the start-up log, the later steps still run, and the boot path continues

#### Scenario: A read-back that differs

- **WHEN** a power-manager register reads back a value other than the one written
- **THEN** that step is named as failed, with the register, the value written and the value read

#### Scenario: Stuck bus

- **WHEN** every I²C transfer times out during the bring-up while the robot is connected
- **THEN** command frames keep leaving at least every 20 ms throughout, every step is named as failed, and the display and WiFi still start

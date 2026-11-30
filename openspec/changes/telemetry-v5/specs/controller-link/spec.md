## MODIFIED Requirements

### Requirement: Telemetry frames
The robot SHALL send a telemetry frame on every link every 40 ms (every second control tick). It SHALL contain:
- body mode and gait;
- whether servo output is on (in bench simulation, the modelled output, with the simulation flag set);
- latched faults;
- supply voltage and current, the newest control tick's readings (in bench simulation, the modelled readings);
- the lowest supply voltage and the highest supply current among the readings of every control tick since the previous telemetry tick, this tick's included (in bench simulation, of the modelled readings), so that the lowest voltage is never above the reported voltage and the highest current never below the reported current;
- link statistics (valid and discarded frames received);
- sensor readings, each with an availability bit and meaningful only while that bit is set: the battery voltage (see Battery voltage sensing), and reserved fields for the body sensors, each marked as unavailable until a sensor fills it.

The window of the lowest voltage and the highest current SHALL restart on every telemetry tick, whether or not each link accepted the frame, and both links SHALL carry the same values for a window. A window SHALL NOT be retried or carried into the next one.

#### Scenario: Telemetry reflects a fault
- **WHEN** an overcurrent fault latches on the robot
- **THEN** the next telemetry frame reports the overcurrent fault and the measured current

#### Scenario: Telemetry in bench simulation
- **WHEN** the robot walks in bench simulation
- **THEN** each telemetry frame sets the simulation flag and reports the modelled output as on and the modelled voltage and current

#### Scenario: Peak between frames
- **WHEN** the tick after a telemetry tick reads 9.89 A and 5.57 V, and the next tick, a telemetry tick, reads 2.10 A and 6.05 V
- **THEN** that telemetry frame reports 2.10 A and 6.05 V, a highest current of 9.89 A and a lowest voltage of 5.57 V, on both links

#### Scenario: Window restarts
- **WHEN** the two ticks after that telemetry frame read 2.0 A and 6.1 V each
- **THEN** the next telemetry frame reports a highest current of 2.0 A and a lowest voltage of 6.1 V

#### Scenario: Frame refused on both links
- **WHEN** both links refuse a telemetry frame whose window held a 9.89 A peak, and the next window's ticks read at most 2.0 A
- **THEN** the next telemetry frame sent reports a highest current of 2.0 A

#### Scenario: Rate
- **WHEN** the robot runs for 1 second with the bridge connected and a host on USB
- **THEN** each link receives 25 telemetry frames, on alternate control ticks

### Requirement: Body run state in telemetry
Every telemetry frame, on both links, SHALL carry a body-stopped flag (bit 6 of the telemetry flags), set while the robot's body is not running and clear while it runs. The body is not running from power-up until it first starts, and from the tick a fault that inhibits servo output stops it until it restarts through the boot sequence. While the flag is set, the reported body mode and gait are the body's last ones and SHALL NOT be taken as live, and the reported gesture SHALL be none. A fault that only forces Sleep SHALL leave the flag clear, since the body keeps running. The flag SHALL NOT change the telemetry frame's layout. The flag dates from link protocol version 4. The version that frames carry is set by Link protocol version 5.

#### Scenario: Before the first start
- **WHEN** the robot has powered up and no request has started the body yet
- **THEN** every telemetry frame sets the body-stopped flag

#### Scenario: Fault stops the body
- **WHEN** the body is walking and an emergency stop inhibits servo output
- **THEN** the next telemetry frame, on both links, sets the body-stopped flag, reports no gesture and still reports Walk and the last gait, and the flag stays set after the fault is cleared while no new mode request has been made

#### Scenario: Restart clears the flag
- **WHEN** a stopped body restarts after the fault is cleared and a new mode request is made
- **THEN** the first telemetry frame after the restart has the body-stopped flag clear

#### Scenario: Sleep-only fault
- **WHEN** a fault that only forces Sleep latches while servo output stays allowed
- **THEN** telemetry keeps the body-stopped flag clear and reports the body's Sleep transition

#### Scenario: Mismatched versions
- **WHEN** a robot with protocol version 5 is connected to a bridge with protocol version 4
- **THEN** each side discards the other's frames, the bridge shows the link as lost, and the robot goes to Sleep after 1 second

## ADDED Requirements

### Requirement: Link protocol version 5
Every frame on every link SHALL carry link protocol version 5. A receiver SHALL discard frames of any other version, so a robot and a front-end of different versions fail safe as a lost link. Version 5 SHALL be the first version with:
- frame rounds every 40 ms;
- the 40-byte telemetry payload: the window extremes, the battery voltage and seven reserved bytes, which are sent as zero.

The command, calibration, pose and diagnostics frames keep their version 4 layouts.

Some requirements name version 3 or version 4 as the version that frames carry or keep: the handheld's command datagrams, the bridge's acceptance of them in WiFi drive, and bench simulation's unchanged version. In each of these, version 5 SHALL apply in its place. Some requirements promise interoperation between builds: of the diagnostics and pose frames, and of the telemetry's reserved bytes between older and newer builds. These SHALL hold among builds of version 5 alike. A build of version 5 and a build of an earlier version SHALL NOT interoperate.

The protocol's golden frame file, `test/golden/protocol_v5.txt`, SHALL replace the version 4 file. It SHALL hold vectors for every frame type, telemetry with and without a battery reading, and version 4 frames marked as rejected. The robot firmware, the bridge firmware, the desktop calibrator, the robot console and the handheld SHALL each decode and re-encode its vectors byte for byte.

#### Scenario: Older calibrator on USB
- **WHEN** a desktop calibrator built for version 4 opens the USB port of a robot with version 5
- **THEN** it accepts no robot frame, shows no live telemetry, and cannot take control

#### Scenario: Golden frames
- **WHEN** an implementation's golden test reads `test/golden/protocol_v5.txt`
- **THEN** every vector decodes to its listed fields and re-encodes to its bytes, and every line marked rejected yields no frame

### Requirement: Battery voltage sensing
The robot SHALL measure the battery (pack) voltage through a resistor divider on the Servo 2040's J6 header: the divider's output on A2 (pin 8, GPIO28, the RP2040's ADC channel 2), its ground on J6 GND (pin 16). The robot SHALL read A2 directly with the RP2040's ADC, not through the board's analogue multiplexer, and SHALL leave the six analogue sensor inputs free (for the end stops) and I²C1 on GPIO26/27 free (for body sensing). The build configuration SHALL state that the divider is fitted on A2 and its ratio, next to the power limits.

- **No divider configured.** Telemetry SHALL report the battery voltage as unavailable: its sensor-availability bit clear and its field zero, never a voltage.
- **Divider configured.** Every telemetry frame SHALL set the bit and report the measured voltage in millivolts. It SHALL do so also when the reading is close to 0 V, as with no pack connected.

The reported value SHALL be the newest control tick's reading. The robot SHALL read A2 as an analogue input with its digital input and internal pull resistors off, since a pull would load the divider. Reading the battery SHALL NOT change the multiplexer's selection, and SHALL NOT shift the 10 s means of the supply voltage and current readings by more than 10 mV and 50 mA, checked with the robot standing still (output on, so the current reads above the board's zero clamp of about 0.1 A) against a build without the divider. In bench simulation the battery voltage SHALL be the measured one, as in live mode, since the modelled supply stands for the servo rail only. A configuration that names any pin other than GPIO28 for the divider, or a ratio not between 0 and 1, SHALL fail the build.

#### Scenario: No divider configured
- **WHEN** the robot is built without a battery divider
- **THEN** every telemetry frame has the battery availability bit clear and the battery field zero, and front-ends show no battery voltage

#### Scenario: Pack measured
- **WHEN** the robot is built with the divider on A2 and a 2S pack at 7.40 V is connected
- **THEN** telemetry reports the battery voltage within 2 % of 7.40 V, as measured with a multimeter at the pack

#### Scenario: No pack on USB power
- **WHEN** the robot is built with the divider and runs on USB power with no pack connected
- **THEN** telemetry sets the battery availability bit and reports a battery voltage of at most 0.10 V

#### Scenario: Bad configuration
- **WHEN** the build configuration names GPIO27 for the divider, or a ratio of 1.2
- **THEN** the robot firmware does not build

#### Scenario: Bench simulation
- **WHEN** the robot is in bench simulation with the divider configured
- **THEN** telemetry reports the measured battery voltage, not a modelled one

#### Scenario: Supply readings unaffected
- **WHEN** the robot is built with the divider on A2 and reads the battery every control tick
- **THEN** with the robot standing still (output on), the mean supply voltage and current that telemetry reports over 10 s differ from those of a build without the divider, on the same supply, by at most 10 mV and 50 mA, and the multiplexer selection is the same as without the battery read

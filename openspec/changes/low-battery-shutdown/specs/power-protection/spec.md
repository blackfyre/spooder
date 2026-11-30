# Spec Delta

## ADDED Requirements

### Requirement: Battery limits
When the build configures the battery voltage measurement (the `telemetry-v5` battery divider), the battery limits SHALL be named, build-time constants beside the other power limits: the battery's cell count, a warning voltage, a shutdown voltage and a restore voltage, each per cell, and a debounce time. A build that configures the battery measurement without the battery limits SHALL NOT compile, nor SHALL a build whose shutdown, warning and restore voltages are not in increasing order, whose restore voltage exceeds 4.2 V per cell, whose shutdown voltage is below 3.0 V per cell, or whose fully charged battery (4.2 V per cell) exceeds the measurement's full scale. The defaults for Spooder's 2S LiPo SHALL be 2 cells, a warning at 3.60 V, a shutdown at 3.50 V and a restore at 3.80 V per cell, and a debounce of 5 s.

#### Scenario: Divider without battery limits
- **WHEN** the battery measurement is configured and the battery limits are not
- **THEN** the firmware build fails, naming the missing battery limits

#### Scenario: Limits out of order
- **WHEN** the configured warning voltage per cell is at or below the shutdown voltage
- **THEN** the firmware build fails

### Requirement: Low-battery warning and shutdown
While battery protection is active, the firmware SHALL average the battery voltage over the last 1 s and compare the average, divided by the cell count, with the battery limits, at least once every 20 ms:
- If the average stays below the warning voltage for the debounce time, a low-battery warning SHALL be raised.
- If the average stays below the shutdown voltage for the debounce time, a low-battery fault SHALL latch. The low-battery fault SHALL force Sleep and SHALL NOT inhibit output by itself: the body folds its legs and servo output then stops, as for the undervoltage fault. A low-battery fault SHALL also raise the warning.
- An average at or above the threshold SHALL restart that threshold's debounce.
The check SHALL run whether or not servo output has been allowed. While battery protection is active and a battery is connected, the body SHALL NOT start (from power-up, or restart after a stop) until a full 1 s average is available and it is at or above the shutdown voltage per cell, so a battery already flat at power-up keeps the body from starting whatever is requested.

#### Scenario: Battery runs down while walking
- **WHEN** the averaged battery voltage of a 2S pack stays below 7.20 V for 5 s while the body walks
- **THEN** the low-battery warning is raised, and the body keeps walking

#### Scenario: Shutdown under load
- **WHEN** the averaged battery voltage of a 2S pack stays below 7.00 V for 5 s
- **THEN** the low-battery fault latches, the body enters Sleep and folds its legs, and servo output then stops

#### Scenario: Load peaks are tolerated
- **WHEN** the battery voltage dips below the shutdown voltage in peaks, as during a hop, while its 1 s average stays at or above the shutdown voltage
- **THEN** no low-battery fault latches

#### Scenario: Heavy load shorter than the debounce
- **WHEN** the averaged battery voltage falls below the shutdown voltage for less than the debounce time and then recovers above it
- **THEN** no low-battery fault latches

#### Scenario: Flat battery at power-up
- **WHEN** the robot starts with a battery whose averaged voltage stays below the shutdown voltage for the debounce time, and Walk is requested from the first tick
- **THEN** the body never starts and stays in Sleep with servo output off, and the low-battery fault latches once the debounce completes

#### Scenario: Start waits for the first average
- **WHEN** the robot starts with a charged battery and the supply settles, and Walk is requested from the first tick
- **THEN** the body starts only once a full 1 s battery average at or above the shutdown voltage is available, and then follows the request

### Requirement: Low-battery recovery
The low-battery warning SHALL stay raised, and the low-battery fault's condition SHALL count as present for clearing, until the averaged battery voltage reaches the restore voltage per cell. The warning SHALL then end by itself; the fault SHALL clear only on a clear request, as every fault does (Fault latching and clearing), and the body SHALL resume only after a new movement request. A restart SHALL end both. A battery reading that falls below the no-battery level (Battery protection inactive or idle) SHALL NOT end either.

#### Scenario: Rested flat pack
- **WHEN** the low-battery fault has latched, the body sleeps, the pack rests and its averaged voltage recovers above the shutdown and warning voltages but stays below the restore voltage, and a clear request arrives
- **THEN** the low-battery fault stays latched and the warning stays raised

#### Scenario: Charged pack while the robot stays powered
- **WHEN** after a low-battery fault the pack is replaced by a charged one while the robot stays powered, the averaged voltage reaches the restore voltage, and a clear request arrives
- **THEN** the warning ends, the fault clears, and the body stays asleep until a new non-Sleep request arrives

#### Scenario: Pack unplugged while USB keeps the robot powered
- **WHEN** after a low-battery fault the pack is unplugged and the robot stays powered from USB
- **THEN** the low-battery fault stays latched and the warning stays raised

### Requirement: Battery protection inactive or idle
With no battery measurement configured, battery protection SHALL be inactive: it SHALL never raise the warning or latch the low-battery fault, and the robot SHALL report it as off on the debug output once at start-up and on every status line. With the measurement configured, a battery voltage below 2.0 V per cell SHALL count as no battery connected: the check SHALL be idle, the debounces SHALL restart, and nothing SHALL latch while it lasts. The status line SHALL report the battery voltage and the battery state: off, no battery, ok, low or flat.

#### Scenario: No divider fitted
- **WHEN** the firmware is built without a battery measurement
- **THEN** the start-up output says battery protection is off, no battery warning or fault ever occurs, and the other protections work as before

#### Scenario: USB power only
- **WHEN** the battery measurement is configured and the robot runs from USB with no pack connected
- **THEN** the status line reports no battery, and no battery warning or fault occurs

### Requirement: Low-battery indication
The low-battery fault SHALL have its own LED indication, distinct from every other fault's, and SHALL be reported once on the debug output when it latches, with the averaged battery voltage that caused it, per cell and for the pack, and the instruction to unplug the battery. The warning SHALL be reported once on the debug output when it is raised and when it ends.

#### Scenario: Shutdown reported
- **WHEN** the low-battery fault latches
- **THEN** the LEDs show the low-battery indication, and the debug output reports the fault, the battery voltage and that the battery should be unplugged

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
The check SHALL run whether or not servo output has been allowed. While the body is not running (before its first start, or stopped after a fault), servo output is off and the battery carries no servo load, so an average below the warning voltage SHALL raise the warning at once, without the debounce.

Start gate: while battery protection is active and a battery is connected, the body SHALL NOT start (from power-up, or a restart after a stop) until a full 1 s average is available, it is at or above the warning voltage per cell, and the warning is not raised. Since the warning stays raised until the restore voltage (Low-battery recovery), a pack that has raised the warning since start-up can start the body again only once it reaches the restore voltage. Below the gate the body SHALL NOT start, whatever is requested. The gate SHALL NOT stop or hold a running body: waking from a requested Sleep is not a start, and the warning and the shutdown govern a running body as above.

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
- **WHEN** the robot starts with a 2S pack at 6.9 V, and Walk is requested from the first tick
- **THEN** the body never starts and servo output stays off, the warning is raised once the first 1 s average is available, and the low-battery fault latches once the debounce completes

#### Scenario: Low pack refused at power-up
- **WHEN** the robot starts with a 2S pack at 7.1 V, and Walk is requested from the first tick
- **THEN** the body never starts and servo output stays off, the warning is raised once the first 1 s average is available, and no low-battery fault latches

#### Scenario: Usable pack allowed
- **WHEN** the robot starts with a 2S pack at 7.4 V and the supply settles, and Walk is requested from the first tick
- **THEN** the body starts once the first 1 s battery average is available, not before, and then follows the request

#### Scenario: No start loop after a warning
- **WHEN** the robot started with a 2S pack resting at 7.25 V, the warning was raised by the sag while walking, a fault then stopped the body and was cleared, the pack rests back at 7.3 V and a new request arrives
- **THEN** the body does not start, and it starts on a new request only once the averaged voltage reaches 7.60 V

#### Scenario: Warning does not stop a running body
- **WHEN** the warning is raised while the body walks, and the operator then requests Sleep and later Stand
- **THEN** the body keeps walking after the warning, folds on Sleep and stands again on Stand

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
The low-battery fault SHALL have its own LED indication, distinct from every other fault's, and SHALL be reported once on the debug output when it latches, with the averaged battery voltage that caused it, per cell and for the pack, and the instruction to unplug the battery. The warning SHALL be reported once on the debug output when it is raised and when it ends, with the instruction to charge the battery. While the start gate holds a start, the robot SHALL report it on the debug output, with the averaged battery voltage and the instruction to charge the battery, rate-limited: once when a start attempt (a mode request with a new request sequence number) is first held, and then at most once a second while further new attempts keep being held. A request repeated with the same sequence number SHALL NOT produce another report, and reports SHALL NOT be one per attempt when attempts come faster than once a second.

#### Scenario: Shutdown reported
- **WHEN** the low-battery fault latches
- **THEN** the LEDs show the low-battery indication, and the debug output reports the fault, the battery voltage and that the battery should be unplugged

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
The check SHALL run whether or not servo output has been allowed. The 1 s window and both debounces SHALL restart, the window holding no full average and no threshold being judged until it has 1 s of new readings, whenever a reading is below the no-battery level (a pack connected or reconnected) and on the tick the body stops running. A raised warning and the low-battery fault's condition for clearing SHALL keep their values through such a restart. While the body is not running (before its first start, or stopped after a fault), servo output is off and the battery carries no servo load; since the window restarts when the body stops, a full average then holds only readings taken at rest, and a full average below the warning voltage SHALL raise the warning at once, without the debounce.

Start gate: while battery protection is active and a battery is connected, the body SHALL NOT start (from power-up, or a restart after a stop) until a full 1 s average is available, it is at or above the warning voltage per cell, and the warning is not raised. Since the warning stays raised until the restore voltage (Low-battery recovery), a pack that has raised the warning since start-up can start the body again only once it reaches the restore voltage. Below the gate the body SHALL NOT start, whatever is requested. While the window is still filling, a start is only deferred, as during the supply's settling: the request held meanwhile starts the body once the gate opens. Once a full average is available and the gate is closed, a start it holds (the body not running, servo output allowed, and a movement request that the fault and resume rules would otherwise start the body on) is refused: the body SHALL then start only on a new movement request made since the gate last refused it; repeating the refused request SHALL NOT start the body when the pack recovers or is replaced. The gate SHALL NOT stop or hold a running body: waking from a requested Sleep is not a start, and the warning and the shutdown govern a running body as above.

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

#### Scenario: Stop under load does not raise the warning
- **WHEN** the averaged voltage of a 2S pack has been below 7.20 V for 4.9 s, and below 7.00 V for less than that, while the body walks, a fault that inhibits output then stops the body, the pack rests at 7.45 V, and the fault is cleared with a new request within 0.5 s of the stop
- **THEN** neither the warning nor the low-battery fault is raised, and the body starts once the window has refilled with rested readings, not before

#### Scenario: Pack connected while USB powers the robot
- **WHEN** the battery measurement is configured, the robot runs from USB with no pack, and a charged 2S pack is connected
- **THEN** no warning is raised, and a start is deferred until 1 s of the pack's readings has been averaged

#### Scenario: Refused start needs a new request
- **WHEN** a start was refused with a 2S pack at 7.1 V while Walk is held, and the pack is replaced by a charged one while USB keeps the robot powered
- **THEN** the body does not start on the held request, and starts on a new request once the gate opens

### Requirement: Low-battery recovery
The low-battery warning SHALL stay raised, and the low-battery fault's condition SHALL count as present for clearing, until the averaged battery voltage reaches the restore voltage per cell. While the low-battery fault is latched, the warning SHALL stay raised. The warning SHALL then end by itself once the averaged voltage has reached the restore voltage and the fault is not latched; the fault SHALL clear only on a clear request, as every fault does (Fault latching and clearing), and the body SHALL resume only after a new movement request. A restart SHALL end both. A battery reading that falls below the no-battery level (Battery protection inactive or idle) SHALL NOT end either.

#### Scenario: Rested flat pack
- **WHEN** the low-battery fault has latched, the body sleeps, the pack rests and its averaged voltage recovers above the shutdown and warning voltages but stays below the restore voltage, and a clear request arrives
- **THEN** the low-battery fault stays latched and the warning stays raised

#### Scenario: Charged pack while the robot stays powered
- **WHEN** after a low-battery fault the pack is replaced by a charged one while the robot stays powered, the averaged voltage reaches the restore voltage, and a clear request arrives
- **THEN** the warning stays raised until the clear, then the fault clears and the warning ends, and the body stays asleep until a new non-Sleep request arrives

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
The low-battery fault SHALL have its own LED indication, distinct from every other fault's, and SHALL be reported once on the debug output when it latches, with the averaged battery voltage that caused it, per cell and for the pack, and the instruction to unplug the battery. The warning SHALL be reported once on the debug output when it is raised and when it ends, with the instruction to charge the battery. While the start gate refuses a start (a full average is available and the gate is closed; a start deferred while the window fills is not reported), the robot SHALL report it on the debug output, with the averaged battery voltage and the instruction to charge the battery, rate-limited: once when a start attempt (a mode request with a new request sequence number, or the request held while the window filled) is first refused, and then at most once a second while further new attempts keep being refused. A request repeated with the same sequence number SHALL NOT produce another report, and reports SHALL NOT be one per attempt when attempts come faster than once a second.

#### Scenario: Shutdown reported
- **WHEN** the low-battery fault latches
- **THEN** the LEDs show the low-battery indication, and the debug output reports the fault, the battery voltage and that the battery should be unplugged

## MODIFIED Requirements

### Requirement: Output held off until the supply is valid
After power-on, and whenever servo output has been inhibited, servo output SHALL stay off until the supply voltage has been continuously between the minimum and maximum voltage for 500 ms. In bench simulation the rule SHALL apply to the modelled supply and the modelled output; the real servo output SHALL stay off whatever the modelled supply reads. While battery protection is active and a battery is connected, the boot sequence SHALL also wait for the battery start gate (Low-battery warning and shutdown).

#### Scenario: Powered from USB only
- **WHEN** the board is powered from USB with no servo supply connected and is not in bench simulation
- **THEN** servo output stays off and the absent supply is reported

#### Scenario: Supply connected
- **WHEN** a servo supply within range is connected and held steady for 500 ms
- **THEN** servo output is allowed and the boot sequence proceeds, once the battery start gate allows it

#### Scenario: Powered from USB only in bench simulation
- **WHEN** the board is powered from USB only and is in bench simulation
- **THEN** the modelled output is allowed 500 ms after entry, and the real servo output stays off

### Requirement: Fault latching and clearing
A latched fault SHALL persist until a clear request is received and the condition that caused it is no longer present. While any fault is latched, every movement command SHALL be treated as a Sleep request, and faults that inhibit output SHALL keep output inhibited. Clearing a fault SHALL NOT move the legs by itself: movement resumes only after a new movement request made since the fault latched. Repeating the request that was in effect when the fault latched does not count. After a fault that only forced Sleep, the body resumes through the normal Sleep wake path. A fault that inhibited output SHALL stop movement altogether, and the body SHALL restart through the boot sequence (Initialise, then Stand) once output is allowed again, a new request has been made and the battery start gate (Low-battery warning and shutdown) allows it.

#### Scenario: Clear while the condition persists
- **WHEN** a clear request arrives while the voltage is still below the minimum
- **THEN** the undervoltage fault stays latched

#### Scenario: Clear after recovery
- **WHEN** the condition has gone and a clear request arrives
- **THEN** the fault is cleared, and the body stays asleep until a new non-Sleep request arrives

#### Scenario: Restart after an output-inhibiting fault
- **WHEN** an overcurrent fault stopped movement, has been cleared, the supply has settled, the battery start gate allows a start, and a new request arrives
- **THEN** the body restarts from Initialise, then Stand, and then follows the request

#### Scenario: Fault before the supply is first accepted
- **WHEN** an overvoltage fault latches before movement has ever started and is then cleared, with no new request
- **THEN** the body does not start and no servo moves

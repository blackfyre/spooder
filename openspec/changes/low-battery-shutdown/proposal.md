# Proposal

## Why

The robot senses only the BEC's 6 V output, never the 2S pack behind it, so it walks a pack flat without noticing: after one session the pack rested at 6.54 V (3.27 V per cell), deeply discharged, while the servo rail still read normal. Once `telemetry-v5` measures the pack voltage through a divider, the robot can warn the operator, sit down before the cells are damaged, and tell the operator to unplug the pack, since the buck converter, the Servo 2040 and the bridge keep drawing a few hundred mA from a pack left plugged in.

## What Changes

- The robot judges the battery voltage that `telemetry-v5` measures, per cell, for a configured cell count (2S now), averaged over 1 s:
  - below the **warning** voltage (3.60 V per cell), it raises a **low-battery warning**: while the body runs, after 5 s below it; while the body is not running, as soon as the first full 1 s average is below it;
  - below the **shutdown** voltage (3.50 V per cell) for 5 s, it latches a new protection fault, the **low-battery fault** (fault bit 7). The fault forces Sleep: the body folds its legs and servo output then stops, as for the existing undervoltage fault.
  - **Start gate:** while a battery is connected, the body starts (at power-up, or a restart after a stop) only once a full 1 s average is at or above the warning voltage and the warning is not raised. A low pack (below 3.60 V per cell at rest) never moves the robot, whatever is requested, and the front-ends show the warning telling the operator to charge it. Once the warning has been raised, a restart needs the restore voltage, so a pack resting just above the gate cannot cycle between starting and stopping. While the 1 s average is being formed (at power-up, after a stop, or after a pack is connected) a start is only deferred; once the gate refuses a start, only a new request made after the refusal starts the body, so a held request never stands the robot by itself when a charged pack is fitted. A running body is not affected by the gate.
  - The warning and the fault's condition end only once the averaged voltage reaches the **restore** voltage (3.80 V per cell), which a rested flat pack does not reach and a charged pack does. The fault then still needs a clear request, and the body a new mode request, as for every fault. A restart clears both.
- The cell count, the three per-cell voltages and the debounce time are build configuration in `power_limits.h`, next to the existing limits and to the divider configuration `telemetry-v5` adds. They are defined in both limits files whether or not the divider is enabled; with a divider configured and no battery limits, the firmware does not build.
- With no divider configured, battery protection is inactive and says so: on the robot's console, and on each front-end as "battery protection off". With a divider fitted but no pack connected (below 2.0 V per cell, as on USB power alone or a lab supply feeding the BEC directly), the check is idle and nothing latches.
- Telemetry carries the fault in its fault bits and the warning as a new telemetry flag, `TELEMETRY_BATTERY_LOW` (bit 7). The frame layout and the protocol version (5, from `telemetry-v5`) do not change: an older version 5 receiver ignores the flag and names the fault by number. The golden frame file gains a vector for both.
- The bridge screen, the handheld and the desktop calibrator show the warning and the fault. The warning is shown with the instruction to charge the battery; the fault as a flat battery with the instruction to unplug it. The robot's LEDs give the fault its own colour, and its console reports it with the battery voltage that caused it.
- Bench simulation keeps the real battery reading: a pack connected during simulation is judged as in live mode; with none connected the check is idle.
- The virtual robot gains a settable battery voltage, so that the end-to-end tests exercise the warning and the shutdown.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `power-protection`: the low-battery warning and fault, their thresholds, debounce and recovery, the inactive and idle states, and their indication on the robot.
- `controller-link`: telemetry carries the low-battery fault and the warning flag, with no protocol version change.
- `status-display`: the bridge screen shows the warning, the fault with the instruction to unplug, and battery protection off.
- `desktop-calibrator`: the calibrator shows the same.
- `handheld-controller`: the handheld shows the same.
- `bench-simulation`: the battery reading stays real in simulation.
- `virtual-robot`: a settable battery voltage.

## Impact

- **Depends on `telemetry-v5`**: the battery voltage measurement, its divider configuration, its absent reporting and protocol version 5 with `test/golden/protocol_v5.txt`. This change does not redefine any of them.
- `core/protection` (a battery guard beside `protection`, the new fault bit, the start gate in `supervisor`), `core/robot/robot_tick` (wiring, the fault's log line, the start-up and status lines, the flag), `core/protocol/protocol.h` (the flag), `core/status/led_pattern` and `core/status/status_screen`; `firmware/servo2040/src/config.h`, `power_limits.h` and `power_limits.example.h`; `firmware/bridge/main/portal_page.h` (the fault's name, and the warning and the flat battery in its hint).
- `tools/virtual-robot` (the battery command).
- `desktop/internal/protocol`, `desktop/internal/session` (fault and flag names), `desktop/internal/ui` (banners and the battery state), `desktop/handheld/internal/app` and `desktop/handheld/cmd/spooder-handheld` (the battery state on the screen).
- Host tests (`test_protection`, a new `test_battery_guard`, `test_robot_tick`, `test_led_pattern`, `test_status_screen`, `test_protocol_golden`), Go tests and the end-to-end tests.
- Only the robot needs flashing for the protection itself; the bridge, the calibrator and the handheld for the names and the warning.
- Sequencing with other open changes: see the design's Sequencing section.

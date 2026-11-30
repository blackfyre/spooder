## Why

Bench sessions on the fully charged 2S pack showed what telemetry cannot see. The HOP gait drew 9.89 A, above the 9.0 A trip current, yet telemetry reports one current sample per 100 ms frame, so the real peaks between samples go unseen. The robot also senses only the BEC's 6 V output, so a pack that ended the session at 6.54 V (3.27 V per cell, deeply discharged) was invisible to it. Telemetry needs a higher rate, the extremes between frames, and the pack voltage. `low-battery-shutdown` needs the pack voltage as its input, and `handheld-session-log` and `waveshare-bridge` are planned on the faster frames.

## What Changes

- **BREAKING** Link protocol version 4 becomes version 5. Flash the robot and the bridge together, and update the desktop calibrator and the handheld pak with them. A mismatched pair fails safe: each side discards the other's frames, so the link looks lost and the robot sleeps.
- Frame rounds go from 10 Hz to 25 Hz: one round every second 20 ms control tick. The pose frame gets one tick of the pair, and telemetry followed by diagnostics gets the other. Calibration reports keep their own schedule.
- The telemetry frame grows from 32 to 40 payload bytes and gains three fields:
  - the lowest supply voltage over the ticks since the previous telemetry frame;
  - the highest supply current over the same ticks;
  - the battery (pack) voltage.
- The robot measures the pack voltage through a resistor divider on J6's A2 (GPIO28, ADC channel 2), read directly by the RP2040's ADC, not through the board's analogue multiplexer. The divider is 107 kΩ over 33.2 kΩ, both 0.1 %, with 100 nF across the bottom resistor: a ratio of 0.2368 and a full scale of about 13.9 V. Whether it is fitted, and its ratio, are build configuration, in `power_limits.h`. A build without a divider reports the battery as unavailable, through the existing sensor-availability bits, never as 0 V. The six analogue sensor inputs stay free for the end stops, and I²C1 on GPIO26/27 for `add-body-sensing`, whose planned IMU interrupt moves from GPIO28 to GPIO19 (user decision, 2026-11-30).
- Diagnostics windows shrink from five ticks (100 ms) to two ticks (40 ms).
- Every consumer of the frame rate moves to 25 Hz:
  - the bridge's power history and its held extremes;
  - the desktop calibrator's history, charts, gap rule and CSV export;
  - the virtual robot's stepped timing;
  - the handheld pak's rate display and tests;
  - the end-to-end tests.
- The bridge's power page MIN and MAX, its traces and its drive-bar held extremes use the window extremes. The calibrator's supply charts and held lines use them as well. The calibrator's telemetry view shows the battery voltage. The robot console's frame view prints the window extremes. The bridge screen and the console already show sensor readings when they are available, so they show the battery voltage under the same rule.
- `test/golden/protocol_v4.txt` is replaced by `test/golden/protocol_v5.txt`. The C++ and Go decoders, their golden tests and the fuzz seeds move to it.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `controller-link`: the telemetry frame changes: its rate, the window extremes and the battery voltage as a sensor reading. Two requirements are added: link protocol version 5, and battery voltage sensing. The body-stopped requirement stops naming version 4 as the version that every frame carries.
- `diagnostics-telemetry`: the window becomes two ticks, the frame goes out on the telemetry tick at 25 Hz on both links, and the protocol version text changes.
- `pose-telemetry`: the frame goes out at 25 Hz on both links, on a tick of its own, and the protocol version text changes.
- `status-display`: the power history keeps the window extremes and states its sampling, the drive-bar held extremes follow the window extremes, and the link page's healthy rates change.
- `desktop-calibrator`: the telemetry view shows the battery voltage, the supply charts and held lines use the window extremes, a battery chart is added, and the CSV export's row rate changes.
- `robot-console`: the frame view's telemetry line shows the window extremes.
- `virtual-robot`: the stepped-timing scenario changes to the 40 ms telemetry period, and the virtual bridge's sustained-flood scenario to the robot's telemetry rate.
- `link-fuzzing`: the decoder fuzz test is seeded from `protocol_v5.txt`.

## Impact

- **Sequencing.** These deltas are written against the requirement text that four earlier changes introduced, and those changes are already archived (2026-11-30):
  - `add-bench-simulation`: Telemetry frames.
  - `body-stopped-telemetry`: Body run state in telemetry, and Fuzzed frame decoder.
  - `relay-pose-diagnostics`: pose and diagnostics on both links, and the Link page.
  - `add-wifi-drive`: the Link page.

  `low-battery-shutdown` depends on this change. `handheld-session-log` logs version 5 frames. If `waveshare-bridge` lands after this change, it builds on these status-display requirements. See design.md, Sequencing.
- **Robot code:**
  - `core/protocol`: the version, the telemetry layout and a new sensor bit.
  - `core/robot/robot_tick`: the schedule, the window extremes and the battery input.
  - `core/robot/bench_model` keeps its per-tick model unchanged: it has no frame-rate dependency, and the battery reading is not modelled.
  - `firmware/servo2040/src/power_monitor`, `main.cpp`, `config.h` and `power_limits*.h`.
  - `firmware/servo2040/src/link.cpp`: its transmit-queue assertions.
- **Bridge code:**
  - `firmware/bridge/main/link.*`: the extremes of every received frame, kept for the display.
  - `firmware/bridge/main/display.cpp`.
  - `core/status/power_history` (with the window-extremes accumulator that the bridge's link task fills), `core/status/peak_hold` (an update for an empty take), `core/status/status_screen` and their bridge-screenshot renders.
- **Desktop, handheld and tools:**
  - `desktop/internal/protocol`: the Go protocol, shared with the handheld through the module replace.
  - `desktop/internal/session`, `desktop/internal/ui` and `desktop/internal/console`.
  - `desktop/handheld/internal/app`: the leave's sequence comparison, which the faster frames would otherwise wrap within its 3 s wait (design D9).
  - The desktop and handheld tests and end-to-end tests.
  - `tools/virtual-robot`.
- **Tests:**
  - Host tests: `test_protocol`, `test_protocol_golden`, `test_robot_tick`, `test_power_history`, `test_peak_hold`, `test_status_screen` and `test_relay_queue`.
  - `test/golden/protocol_v5.txt` replaces the version 4 file.
  - Go golden and fuzz tests.
- **Bandwidth.** The UART link at 115,200 baud carries 195 B per round (47 + 31 + 117), about 4.9 kB/s. That is about 42 % of the line, against about 16 % now.
- **Documentation:** `CHANGELOG.md`, the root and area `CLAUDE.md` files, the `spooder-firmware-shape` and `spooder-hardware-check` skills, and the docs and images that show the power page.
- **Risk tier:** high. The change touches `core/protocol`, `robot_tick`, `power_*` and `link*`.

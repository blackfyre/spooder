# Tasks

## 0. Preconditions

- [x] 0.1 The four changes this one builds on are archived (design, Sequencing). Verify that `openspec validate telemetry-v5 --strict` passes and reports no "Archive would refuse this delta".
- [ ] 0.2 Before archiving this change (after its last code task group, and again if the merge rebase conflicts in `openspec/specs/status-display/spec.md`, `openspec/specs/virtual-robot/spec.md`, `openspec/specs/pose-telemetry/spec.md` or `openspec/specs/diagnostics-telemetry/spec.md`), check whether `waveshare-bridge` has been archived: if it has, rebase this change's Link page (status-display), Virtual bridge in WiFi drive (virtual-robot), Pose frame in the link protocol (pose-telemetry) and Diagnostics frame in the link protocol (diagnostics-telemetry) deltas on the main specs' text, keeping its removals (no GPIO35 `estop`, no Bluetooth drive lines, no drive-mode wording) and changing only what this change changes (design, Sequencing). Verify that `openspec validate telemetry-v5 --strict` passes, and that none of the four deltas contains `estop`, a Bluetooth drive line or drive-mode wording that the main spec no longer has.

## 1. Protocol version 5

- [x] 1.1 In `core/protocol/protocol.h` and `protocol.cpp`:
  - set `VERSION = 5`;
  - set `TELEMETRY_PAYLOAD_SIZE = 40`;
  - add `windowMinVoltageMv`, `windowMaxCurrentMa` and `batteryMv` at bytes 27, 29 and 31, with bytes 33–39 reserved and zero (design D3);
  - add `SENSOR_BATTERY = 1u << 2`;
  - update the rate comments ("every 40 ms", "at 25 Hz", "two ticks") and the golden file name in the header comment.

  Update the version comment in `core/wifi_drive/handheld_controller.h`. Verify with `test/test_protocol` that a telemetry frame with every new field set round-trips, and that bytes 33–39 encode as zero.
- [x] 1.2 Make the same change in `desktop/internal/protocol`: `Version = 5`, `TelemetryPayloadSize = 40`, the three fields, `SensorBattery`, and the field names in `fields.go`. Verify with `go test ./internal/protocol/...` in `desktop/` once 1.3 has written the golden file.
- [x] 1.3 Change `test/test_protocol_golden` to write and read `test/golden/protocol_v5.txt`, and add the D10 vectors:
  - telemetry with a battery reading;
  - telemetry with the bit clear;
  - extremes at the 16-bit limits;
  - a peak window;
  - rejected version 4 command and telemetry frames.

  Then run `SPOODER_WRITE_GOLDEN=1 mise run test`, delete `protocol_v4.txt`, and point `test/golden_frames.h`, the Go golden test, the Go fuzz seeds and `test/test_relay_queue` at the new file. Verify that `mise run test` and `mise run desktop-test` pass, and that `grep -rn protocol_v4 --exclude-dir=openspec --exclude-dir=external --exclude-dir=build .` finds nothing outside `CHANGELOG.md`.

## 2. Robot schedule and window extremes

- [x] 2.1 In `core/robot/robot_tick`:
  - set `TELEMETRY_EVERY_TICKS = 2`;
  - send telemetry and then diagnostics on tick 0, and the pose on tick 1, replacing `POSE_TICK` and `DIAGNOSTICS_TICK` with the new schedule (design D1);
  - update the header comment's per-tick list.

  Verify with `test/test_robot_tick`:
  - over 10 ticks, each link gets 5 telemetry, 5 diagnostics and 5 pose frames;
  - no pose frame shares a tick with telemetry;
  - diagnostics follow telemetry on the same tick;
  - a diagnostics window covers two ticks.
- [x] 2.2 Add the supply window to `RobotState`: `windowMinVoltageV` and `windowMaxCurrentA`. Fold each tick's `protection::Reading` into it, the telemetry tick's included. Encode it in `sendTelemetry`, clamped to 16 bits, and restart it once per telemetry tick before the links' sends (design D4). Verify with `test/test_robot_tick`:
  - a 9.89 A / 5.57 V tick before a telemetry tick at 2.10 A / 6.05 V gives a frame with those point values and extremes, on both links;
  - the next window restarts;
  - a window refused on both links is not carried into the next frame;
  - the extremes bracket the point values in bench simulation.
- [x] 2.3 Add a `test/test_robot_tick` test of the lost-link path for a version mismatch: with the body walking under version 5 command frames on the bridge link, feed only version 4 command frames (otherwise valid, with the controller-connected flag set and Walk requested) for more than 1 s. Verify that the robot's discarded-frame count rises and its valid-frame count does not, that the command goes stale and the body is requested Sleep once the 1 s staleness time has passed, and that before 1 s it is still walking (controller-link, Body run state in telemetry, scenario Mismatched versions). In the same file, feed version 4 command frames with the controller-connected flag set and a mode request on the USB link while the bridge link drives: verify that USB never becomes the source in control, that the robot keeps following the bridge, and that the USB link's discarded-frame count rises (controller-link, Link protocol version 5, scenario Older calibrator on USB).
- [x] 2.4 In `firmware/servo2040/src/link.cpp`, replace the transmit-queue `static_assert`s with "report + telemetry + diagnostics fit" and "report + pose fit", and update the comment's byte counts (design D2). Verify with `mise run build` and `mise run build --serial`.

## 3. Battery voltage

- [x] 3.1 Add the battery reading type `{present, voltageV}` next to `protection::Reading` in `core/protection`, and `Inputs::battery` in `robot_tick`. Set `SENSOR_BATTERY` and `batteryMv` from it in `sendTelemetry`, and leave both zero when the battery is absent (design D5, D6). Verify with `test/test_robot_tick` that:
  - an absent battery gives the bit clear and the field zero;
  - a present 7.40 V battery gives the bit set and 7400 mV;
  - a present 0 V battery gives the bit set and 0 mV.
- [x] 3.2 In `firmware/servo2040/src/config.h`, accept the optional `SPOODER_BATTERY_ADC_PIN` and `SPOODER_BATTERY_DIVIDER_RATIO`, with `static_assert`s for "both or neither", the pin being 28 (A2, ADC channel 2) and 0 < ratio < 1. Document the 107 kΩ / 33.2 kΩ / 100 nF divider on J6 pin 8 (A2) and pin 16 (GND) in `power_limits.example.h`, as a commented-out example. Leave Spooder's `power_limits.h` unconfigured (design D6). Verify that `mise run build` passes with and without the macros, and fails with the pin set to 27 or the ratio set to 1.2.
- [x] 3.3 In `firmware/servo2040/src/power_monitor`, when the divider is configured, construct an `Analog` on GPIO28 with the ratio as its gain (its constructor runs `adc_gpio_init`: digital input off, no pulls). After the current and voltage reads on channel 3, read the battery on channel 2: discard one conversion, then average 8 samples. Leave the mux selection untouched, and keep every read selecting its own channel (design D6). Return the battery reading to `main.cpp`, which passes it as `Inputs::battery` in live mode and in bench simulation alike. Verify with `mise run build`, with and without the macros, and on the board in task 9.3 (the divider wired and configured, including the loop time).
- [x] 3.4 In `tools/virtual-robot`, pass the battery as absent. Verify that `mise run virtual-robot` builds and that its telemetry has `SENSOR_BATTERY` clear, in the desktop end-to-end test (task 6.3).

## 4. Bridge

- [x] 4.1 Add the window-extremes accumulator to `core/status` (design D7): fold a frame's window lowest voltage and highest current, and take-and-reset, which returns the extremes folded since the previous take and whether any frame was folded. Add it to the host tests' source list and, if it has a `.cpp`, to `firmware/bridge/main/CMakeLists.txt` and `tools/bridge-screenshots/CMakeLists.txt`. In `firmware/bridge/main/link.*`, hold two of them under the `Status` lock and fold every received telemetry frame into both: one for the power history and one for the held extremes. Verify with `test/test_power_history` that:
  - three frames folded between two takes, only the first holding the lowest voltage and only the second the highest current, give both extremes in the next take (status-display, scenario Frames while the screen is busy);
  - a take resets the accumulator, so the next take holds only later frames;
  - a take with no frame folded reports itself empty, with no extremes.

  Verify the bridge with `mise run build-bridge`, and on the board in task 9.2.
- [x] 4.2 In `core/status/power_history`, make each sample the lowest voltage and the highest current that it is given, and have `display.cpp` feed it, and both `peak_hold`s, from the accumulators. Keep the drive page's values and bars at the newest point values. Verify with `test/test_power_history` and `test/test_status_screen` that:
  - a 9.89 A window extreme between two samples shows as the power page's MAX and in the trace;
  - three frames between two updates count in one sample;
  - the drive-bar mark takes a 6.0 A extreme that arrived with a later 1.0 A frame;
  - a sample due with nothing pending holds the newest frame's extremes again (status-display, scenario No frame since the previous sample);
  - a 9.89 A take given on a call when no sample is due, then a 1.0 A take on another such call, gives the next sample 9.89 A (design D7, Where the choice is made).

  In `core/status/peak_hold`, add the update for an empty take (design D7): it falls back towards the newest frame's extreme and ends an expired warning, but neither re-arms the hold nor starts or keeps a warning. Have `display.cpp` pass each take through to `power_history` and `peak_hold` without choosing itself, and feed `tools/bridge-screenshots`' `benchMinute` through the same accumulator and calls. Verify with `test/test_peak_hold` that:
  - a 4.3 A mark followed by a 0.9 s pause of empty takes, then frames at 0.4 A, starts to fall back 3 s after the 4.3 A frame (status-display, scenario No frame between screen updates);
  - a mark already falling at 2 A per second keeps falling through empty takes at that rate;
  - a warning set before a pause of empty takes ends 1 s after it was set.
- [x] 4.3 In `core/status/status_screen`:
  - change the power page note to `100 MS EXTREMES · 60 S`;
  - show the battery as `BAT <V>V`, first on the drive page's sensor line, when `SENSOR_BATTERY` is set (design D5);
  - update the test that checks for `10 HZ`, and the comment that names telemetry, pose and diagnostics at 10 Hz.

  Verify with `test/test_status_screen`, then run `mise run bridge-screenshots` and check that the note and the widest sensor line (battery, ToF and attitude at their widest) fit. Refresh `docs/images/bridge-*.png`.

## 5. Desktop calibrator and robot console

- [x] 5.1 In `desktop/internal/session` and `desktop/internal/ui`, make these changes (design D8):
  - `HistorySamples = 15000`, `sampleGap` = 0.15 s, and the 10 Hz comments to 25 Hz;
  - the voltage and current charts draw the window extremes, and the held lines follow them;
  - add the battery chart, which says so when no battery is measured;
  - the telemetry view shows the battery voltage, or that none is measured;
  - the CSV export gains the three columns.

  Verify with Go tests in `desktop/internal/ui` and `desktop/internal/session`:
  - a 9.89 A window extreme is drawn and held;
  - an unavailable battery gives the chart's no-data text;
  - a minute of 25 Hz samples exports about 1500 rows with the new header columns, and the battery cell is empty in rows whose `SENSOR_BATTERY` is clear and holds 7.40 V where it is set at 7400 mV;
  - the telemetry view shows 7.40 V for a frame with `SENSOR_BATTERY` set and 7400 mV, and that no battery is measured for a frame with the bit clear (desktop-calibrator, Telemetry view scenarios);
  - samples 40 ms apart draw no gap and samples 200 ms apart draw one.
- [x] 5.2 In `desktop/internal/console`, print the window's lowest voltage and highest current, and the battery voltage when `SENSOR_BATTERY` is set, on the telemetry line. Verify with `desktop/internal/console` tests for the robot-console scenarios (Telemetry line, Battery reading).
- [x] 5.3 In `desktop/internal/wifiprobe`, update any rate or layout expectations that assume 10 Hz or a 32-byte telemetry payload. Verify with `go test ./internal/wifiprobe/...`.

## 6. Handheld and end-to-end tests

- [x] 6.1 In `desktop/handheld`, update the tests and fixtures that assume 100 ms frame spacing or version 4 (`feedback_test`, `receiver_test`, the `e2e` bridge test) where the spacing matters to the test. Move `TestSustainedFlood`'s telemetry bounds from 8 to 12 to 20 to 30 frames in 1 s (virtual-robot, Virtual bridge in WiFi drive). Keep `StaleAfter` and `LeaveConfirmations` (design D9). In `desktop/handheld/internal/app`, advance the leave's reference to each newer frame taken during the wait (design D9, The leave's comparison), and add a test that feeds 75 frames per second of one baseline, with Sleep reported from 2 s after the press: verify that the leave is confirmed on the second Sleep frame, before `LeaveTimeout`. Verify that the existing leave tests (renumbering, rejoin, late frames) still pass, and that `mise run handheld-test` and `mise run handheld-build` pass.
- [x] 6.2 Run `mise run handheld-package`. Verify that the arm64 build and `build/handheld/Spooder.pak.zip` are produced.
- [x] 6.3 Update `desktop/e2e` (diagnostics "at about 10 Hz" and the rate expectations) to 25 Hz. Add a check that the virtual robot's telemetry reports the battery as unavailable. Add a test that starts the virtual robot with `--stepped`, sends `step 10`, and verifies that robot time advanced by exactly 200 ms and that each link received five telemetry, five diagnostics and five pose frames (virtual-robot, Timing modes, scenario Stepped). Verify that `mise run e2e` and `mise run e2e --wifi-bridge` pass, and that the WiFi bridge run shows no relay drops.
- [x] 6.4 Run every verification gate: `mise run lint`, `mise run test`, `mise run build` (with and without `--serial`), `mise run build-bridge`, `mise run desktop-test`, `mise run desktop-build`, `mise run e2e`, `mise run handheld-test`, `mise run handheld-build` and `mise run handheld-package`. Verify that all pass.

## 7. Documentation

- [x] 7.1 Update the following for version 5, the 25 Hz rounds, the telemetry fields, `SENSOR_BATTERY` and the battery configuration:
  - `CLAUDE.md` (`protocol::VERSION`, now 5);
  - `core/CLAUDE.md`, `firmware/servo2040/CLAUDE.md`, `desktop/CLAUDE.md` and `test/CLAUDE.md`;
  - the `spooder-firmware-shape` skill: the frames and their rates; the J6 table, with pin 8 / GPIO28 as the battery divider (ADC2, read directly) and pin 12 / GPIO19 as the I²C sensors' interrupt (planned); and the ADC row, with channel 2 (GPIO28) for the battery beside channel 3 (the mux) for `power_monitor`, and the rule that every ADC read selects its own channel from core 0;
  - the `spooder-hardware-check` skill (flash both boards and reinstall the pak and calibrator together; reading the battery voltage);
  - the docs that describe the power page or the rates.

  Verify that `grep -rn -E "now 4|VERSION = 4|Version = 4|protocol_v4|10 Hz|10 HZ|100 ms|fifth tick|five ticks|about 30 by the bridge" --include="*.md" --exclude=CHANGELOG.md --exclude-dir=openspec --exclude-dir=external --exclude-dir=build --exclude-dir=worktrees .` (every `CLAUDE.md` at any depth, the skills and the docs) finds no stale rate or version text. A `100 ms` match that is not the telemetry period (the power page's sample interval, a switch debounce) stays.
- [x] 7.2 Add `CHANGELOG.md` entries under Unreleased:
  - the version 5 break, and flashing both boards together with the pak and the calibrator;
  - the 25 Hz rounds;
  - the window extremes;
  - the battery voltage and its configuration;
  - the power page's 100 ms extremes;
  - the handheld's leave confirmed on time at 25 Hz (design D9).

  Verify that the entries exist in the commit with the change.

## 8. Review

- [x] 8.1 Run the high-risk review per `REVIEW.md`: protocol, `robot_tick`, `power_monitor`, `config.h`, `link.cpp` and bridge `link.*`. Answer every finding. Verify that the review record lists each finding as fixed or closed.

## 9. On-board checks

- [ ] 9.1 Flash both boards from this build, reinstall `Spooder.pak` and start the rebuilt calibrator on USB. Run 60 s standing and 60 s walking (TRI and HOP). Verify:
  - the bridge link page shows about 50 accepted by the robot and about 75 by the bridge, none rejected;
  - the calibrator shows no false chart gaps;
  - the diagnostics' mean and longest tick times stay within 50 µs of v1.0.0's, measured the same way, as `relay-pose-diagnostics` did;
  - the pak shows about 25 frames per second per type and drives as before;
  - Menu pressed while walking: the pak exits on the Sleep confirmation once the body has folded, before the 3 s timeout.
- [ ] 9.2 On the bench supply, walk HOP. Verify that the bridge's power page MAX and the calibrator's current chart show the peaks above the point values (the 9.89 A class seen before). Verify that MIN shows the walking sag, and that the drive bar's mark holds the peak.
- [ ] 9.3 Wire the divider (107 kΩ / 33.2 kΩ, both 0.1 %, 100 nF across the bottom) to J6 pin 8 (A2) and pin 16 (GND), and configure it in `power_limits.h`. Then verify:
  - with the divider configured, the diagnostics' mean and longest tick times, measured as in task 9.1 for 60 s standing and 60 s walking, stay within 50 µs of task 9.1's (which ran without it), and the longest stays well under the 20 ms period;
  - with a 2S pack at rest, the reported battery voltage is within 2 % of a multimeter reading at the pack. Record the error; if it is larger, set the corrected ratio in `power_limits.h`, record it (design D6), and repeat the measurement until it is within 2 %;
  - on USB power with no pack, the voltage reads at most 0.10 V with the bit set;
  - in bench simulation, the reading is the measured one;
  - with the robot standing still (output on: below about 0.1 A the board's current reading clamps to 0 A), the mean supply voltage and current over 10 s differ by at most 10 mV and 50 mA between the builds with and without the divider configured, on the same supply;
  - with the pack plugged in and the Servo 2040's logic unpowered, the board does not come up partly powered from the divider (design, Risks);
  - with the divider unwired but configured, record what the floating A2 reads (Open Questions).
- [ ] 9.4 Connect a version 4 bridge, or a version 4 calibrator, to the version 5 robot. Verify that the link shows as lost, the robot sleeps after 1 s, and the calibrator shows no live telemetry.

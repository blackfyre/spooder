## Context

See proposal.md (Why) for the measurements behind the change.

**Robot.**
- `robot_tick::tick` counts ticks in `telemetryTick`, from 0 to 4 with `TELEMETRY_EVERY_TICKS` = 5. Telemetry goes to every link on tick 0, the pose on tick 2 (`POSE_TICK`) and diagnostics on tick 4 (`DIAGNOSTICS_TICK`).
- Calibration reports go out on any tick, on each link's own schedule (`link_receiver::reportDue`), at least `MIN_REPORT_INTERVAL_MS` (200 ms) apart.
- `sendTelemetry` takes the tick's `protection::Reading`: the point current and voltage of that tick, each an average of 8 ADC samples. Nothing records the readings of the ticks between frames.

**Robot link transmit.**
- UART1 (`firmware/servo2040/src/link.cpp`) queues whole frames in a 256-byte queue and refuses a frame that does not fit. It drains about 11.5 B/ms at 115,200 baud, about 230 B per 20 ms tick.
- USB (`usb_link.cpp`) writes a frame only when the 256-byte CDC buffer (`CFG_TUD_CDC_TX_BUFSIZE`) holds it whole.
- Version 4 frame sizes: telemetry 39 B, diagnostics 31 B, pose 117 B, calibration report 135 B.

**Power sensing.**
- `power_monitor::read` selects the current and voltage sense channels on the Servo 2040's analogue mux and reads the shared ADC (GPIO29).
- The same mux addresses the six sensor inputs (`servo2040::SENSOR_1_ADDR` to `SENSOR_6_ADDR`), which stay free for the end stops.
- The RP2040 has one ADC with an input selector: channels 0–2 are GPIO26–28 (J6's A0–A2), channel 3 is GPIO29, the mux output. pimoroni's `Analog` selects its channel on every read (`adc_select_input(pin − 26)`), and its constructor runs `adc_gpio_init` on its pin (digital input off, no pulls). The mux address lines (GPIO22/24/25) are separate from the ADC selector.
- J6 today: GPIO26/27 are reserved for I²C1 (`add-body-sensing`), GPIO28 was planned as the IMU interrupt and GPIO19 is spare. By the user's decision (2026-11-30) GPIO28 becomes the battery divider (A2), and the IMU interrupt moves to GPIO19.

**Bench simulation.**
- In simulation, `main.cpp` hands the tick the modelled supply from `bench_model::Supply::read`, in place of `power_monitor::read()`.
- The virtual robot uses the same model.

**Bridge.**
- The link task decodes frames every 20 ms (`COMMAND_PERIOD_MS`) and keeps the newest telemetry in `robot_link::Status`.
- `display::update` runs from `loop()` and does three things with the newest telemetry:
  - samples it into `power_history` every 100 ms (`SAMPLE_MS`, 600 samples);
  - feeds the drive bars' `peak_hold`;
  - computes rates.
- A frame that arrives and is replaced between two `loop()` calls is never seen by the screen.
- In WiFi drive every decoded frame is relayed through an 8-frame `relay_queue`.

**Desktop and handheld.**
- The desktop calibrator keeps 10 minutes of samples (`HistorySamples` = 6000, sized for 10 Hz) and breaks chart lines after `sampleGap` = 0.35 s.
- Its joint speeds are averages over the pose interval.
- The handheld pak shares `desktop/internal/protocol` through a module replace. Its timers are `StaleAfter` = 500 ms (time) and `LeaveConfirmations` = 2 (frames).

## Goals / Non-Goals

**Goals:**

- Telemetry that shows every control tick's supply extremes, at 25 Hz, with the pack voltage.
- No frame refused in steady state on either link, and no measurable cost to the control loop.
- Every implementation of the protocol moves to version 5 in this change, with no mixed versions on `main`.

**Non-Goals:**

- Acting on the battery voltage: warnings, shutdown, limits and their display (`low-battery-shutdown`).
- A settable battery in the virtual robot, and the battery's treatment in bench simulation beyond the reading itself (`low-battery-shutdown`).
- Logging the frames (`handheld-session-log`, `bridge-sd-log`). Showing the battery voltage on the handheld (`low-battery-shutdown` shows the battery state there).
- The 480×320 screen (`waveshare-bridge`). Wiring the divider into the electronics mount (`electronics-mount-v2`).
- A faster UART. Rates that are not 25 Hz.

## Decisions

### D1. Schedule: pose alone, telemetry with diagnostics

- `TELEMETRY_EVERY_TICKS` becomes 2. On tick 0 the robot sends telemetry and then diagnostics, to every link in the existing order (the bridge, then USB). On tick 1 it sends the pose. Calibration reports keep their own schedule on any tick.
- The robot builds the diagnostics window, and the new supply window (D4), once per tick 0, whether or not a link sends the frame. This is the existing rule: a refused frame's window is not retried.
- Alternatives rejected:
  - Telemetry with the pose on one tick and diagnostics on the other. A tick would carry 47 + 117 = 164 B, and with a report 299 B, more than the 256-byte queue holds.
  - Three ticks, one per frame type. That gives 16.7 Hz, not 25 Hz.

### D2. Transmit budget

| Tick | Frames | Bytes | With a report |
|---|---|---|---|
| 0 | telemetry (47) + diagnostics (31) | 78 | 213 |
| 1 | pose (117) | 117 | 252 |

- The steady stream is 195 B per 40 ms, about 4.9 kB/s, or 42 % of the UART line (16 % in version 4).
- The worst tick is a report on the pose tick: 252 B, which takes about 21.9 ms to send. The next tick starts with about 22 B still queued. That tick cannot also carry a report, since reports on a link are at least ten ticks apart, so it adds 78 B: 100 B in all. Every tick therefore starts with at most about 22 B queued and fits, so nothing is refused in steady state.
- The `static_assert`s in `link.cpp` become two:
  - a report, telemetry and diagnostics fit together (213 ≤ 256);
  - a report and a pose fit together (252 ≤ 256).

  The queue size stays 256.
- USB carries the same frames. The CDC buffer is 256 B and a full-speed host drains it far faster than the UART. A host that does not read gets frames dropped whole, as now.
- The bridge receives about 2 frames per 20 ms link-task period. Its 1,024-byte UART RX buffer holds about 0.2 s of the stream. The relay queue (8 frames) is drained by the UDP task. The end-to-end WiFi bridge test checks that the relay drops no frame at 25 Hz.
- The loop-time cost is two more frame encodes per 40 ms against one now, a few microseconds each. The on-board task compares the diagnostics' tick times with v1.0.0, as `relay-pose-diagnostics` did.

### D3. Telemetry payload, version 5

| Bytes | Field | Note |
|---|---|---|
| 0–26 | unchanged | as in version 4 |
| 27–28 | `windowMinVoltageMv` | lowest supply voltage over the window (D4) |
| 29–30 | `windowMaxCurrentMa` | highest supply current over the window |
| 31–32 | `batteryMv` | battery voltage; meaningful only with `SENSOR_BATTERY` set (D5) |
| 33–39 | reserved | zero |

- The payload grows from 32 to 40 bytes, and the frame to 47 B. Version 4 had five reserved bytes (27–31), too few for three 16-bit fields.
- The seven reserved bytes leave room for a later field without a layout change, following the precedent of bytes 23–26. `low-battery-shutdown` plans to use a telemetry flag and a fault bit, not new bytes.
- `protocol::VERSION`, the Go `Version` and their comments become 5. `MAX_FRAME_SIZE` stays the calibration report's 135 B.
- Alternative rejected: an exact 33-byte payload. It saves 7 B per frame (3.5 % of the stream) but leaves no reserved room.

### D4. Window extremes on the robot

- `RobotState` gains `windowMinVoltageV` and `windowMaxCurrentA`. Every tick folds in the same `protection::Reading` that protection sees, which in bench simulation is the modelled one.
- The tick that sends telemetry folds its own reading in first, so the extremes always bracket the point values. `sendTelemetry` then encodes them (clamped to 16 bits like the point values) and restarts the window, once per telemetry tick and before either link's send.
- At 25 Hz a window is two ticks: the telemetry tick and the one before it. Every tick's reading reaches some frame, so the only peaks still unseen are those shorter than the 8-sample ADC average within a tick. Protection judges the same per-tick readings.
- A `--serial` build sends no telemetry and never restarts the window. A minimum and a maximum cannot overflow, so nothing grows.
- Host tests in `test_robot_tick`:
  - a peak on the tick before a telemetry tick appears in the frame, on both links;
  - the window restarts;
  - a frame refused on both links does not carry its window into the next;
  - the extremes bracket the point values in simulation as in live mode.
- **Implementation assumptions (task group 2).**
  - The window starts empty as `FLT_MAX` (lowest voltage) and `-FLT_MAX` (highest current), and restarts to them. It is never encoded empty, since the telemetry tick folds its own reading in first.
  - Every tick folds its reading in, in a `--serial` build too, right before the protection step and with the same reading. Entering bench simulation restarts the window, so a simulated frame's extremes are of modelled readings only.
  - `sendTelemetry` sends telemetry on every link and then the tick sends the diagnostics on every link, so a link's order on tick 0 is its telemetry, then its diagnostics: the calls run bridge telemetry, USB telemetry, bridge diagnostics, USB diagnostics.
  - The version 4 tests patch the version byte of a version 5 command frame and recompute its CRC, as the golden file's `reject_version_4_command` vector does.

### D5. The battery is a sensor reading

- `protocol::SENSOR_BATTERY` = bit 2 of `sensorsAvailable`. The byte already means that each field is meaningful only while its bit is set. `batteryMv` is zero when the bit is clear, so the canonical encoding stays unique (link-fuzzing's canonical-bytes rule).
- The bridge's drive page (status-display, Status content) and the robot console (robot-console, Frame view) already show sensor readings once their bits are set, so the battery voltage needs no new display requirement there.
- The bridge's sensor line becomes `BAT 7.40V` first, then ToF and attitude. The `bridge-screenshots` render checks that the widest line still fits on the 240-px screen. If it does not, the ToF and attitude text drops its spaces first. The body sensors are suspended, so in practice only the battery shows.
- Alternatives rejected:
  - Telemetry flag bit 7 for presence. It is the last flag bit, and `low-battery-shutdown` plans it for its warning.
  - A sentinel value of 0xFFFF. It is a second absence convention beside the availability bits.

### D6. Measuring the pack

```mermaid
flowchart LR
  pack[2S pack] --> top[107 kΩ 0.1 %]
  top --> node((J6 pin 8, A2 / GPIO28))
  node --> bot[33.2 kΩ 0.1 %]
  node --> cap[100 nF]
  bot --> gnd[J6 pin 16, GND]
  cap --> gnd
  node --> ch2[ADC channel 2]
  mux[analogue mux: current, voltage, sensors 1-6] --> ch3[ADC channel 3, GPIO29]
  ch2 --> adc[RP2040 ADC]
  ch3 --> adc
  adc --> pm[power_monitor::read]
  pm --> tick[robot_tick Inputs::battery]
```

- **Pin (user decision).** The divider's output goes to A2 on J6 (pin 8, GPIO28, ADC channel 2), its ground to J6 pin 16. All six sensor inputs stay free for the end stops. GPIO26/27 stay I²C1 for `add-body-sensing`, whose IMU interrupt moves to GPIO19 (J6 pin 12, pimoroni `I2C_INT`).
- **Configuration.** Two optional macros in `power_limits.h`, beside the limits: `SPOODER_BATTERY_ADC_PIN` (must be 28) and `SPOODER_BATTERY_DIVIDER_RATIO` (bottom ÷ (top + bottom)). `config.h` checks them:
  - both or neither, or the build fails;
  - the pin is 28: GPIO26/27 are I²C1, and GPIO29 is the mux output;
  - a ratio greater than 0 and less than 1.

  Naming the pin, rather than only a "fitted" switch, keeps the configuration readable against the wiring and makes a wrong pin a build error. Without the macros the battery is not measured, GPIO28 is left as it is, and telemetry reports the battery unavailable. `power_limits.example.h` documents the 107 kΩ / 33.2 kΩ / 100 nF divider on A2: ratio 0.2368, full scale about 13.9 V at 3.3 V.
- **Initialisation.** When configured, `power_monitor.cpp` constructs an `Analog` on GPIO28 whose gain is the ratio, as a file-scope static beside the current and voltage `Analog`s, so during static initialisation, before `power_monitor::setup` and the first tick. Its constructor runs `adc_gpio_init(28)`: digital input disabled, no pulls. A pull would sit in parallel with the 33.2 kΩ bottom resistor; the RP2040's 50–80 kΩ pull-down would lower the ratio by a quarter to a third.
- **Switching inside the tick.** `power_monitor::read` keeps its order and adds the battery last:
  1. the current (mux address 7, ADC channel 3), 8 samples;
  2. the voltage (mux address 6, ADC channel 3), 8 samples;
  3. the battery: the ADC selector moves to channel 2, one conversion is discarded, then 8 samples are averaged;
  4. back to channel 3: one conversion of the voltage (mux address 6) is discarded, so the ADC ends the read where a build without the divider leaves it, and the next tick's first current sample never follows a channel change (review finding, task 8.1).

  The mux selection is left at the voltage address, untouched by the battery read. Every `Analog` read selects its own channel, so the next tick's current and voltage reads are on channel 3 whatever ran before. Nothing else uses the ADC (the sensor inputs are not read yet), and `power_monitor::read` runs on core 0 only, from `main.cpp` before `robot_tick::tick`, so no other code can switch the ADC in between. A future reader of the sensor inputs (the end stops) must use the same rule: select the channel on every read, from the same core.
- **Settling.** The divider's source impedance is 25.3 kΩ. The RP2040 samples for 96 ADC clocks (2 µs), and its few-pF sample capacitor is charged from the 100 nF capacitor, so the node droops by about 0.005 % per conversion: no visible error. The discarded first conversion after the switch absorbs the ADC's own settling after a channel change (its input selector and the previous channel's residual charge). The RC filter of the divider (τ ≈ 2.5 ms, about 63 Hz) is fast enough for walking sag at 25 Hz.
- **Budget.** The battery adds two channel switches (to channel 2 and back to 3) and 10 conversions at 2 µs each, about 20 µs, plus the soft-float scaling and averaging of its 8 samples on the M0+, estimated (not measured) at 1–2 µs a sample: about 30–40 µs per tick, against today's power reading of two mux settles (10 µs each) and 16 converted and scaled samples. The whole power reading, on the same estimate, is of the order of 100–150 µs, under 1 % of the 20 ms period. The on-board loop-time check runs with the divider configured and wired: task 9.3 repeats task 9.1's tick-time measurement after wiring it, and compares it with task 9.1's.
- **Standing drain.** The divider takes about 53 µA from a plugged-in pack, which is negligible against the electronics' few hundred mA.
- **Headroom.** A full 2S pack (8.4 V) puts 1.99 V on A2. A 3S pack (12.6 V) would still be within range.
- **Delivery to the tick.** The reading travels as `Inputs::battery` = `{present, voltageV}`, a type next to `protection::Reading` in `core/protection`. It is not a field of `protection::Reading`, so protection, its tests and `bench_model` stay unchanged. `low-battery-shutdown` decides how protection consumes it.
- **Availability bit.** The bit stays `SENSOR_BATTERY` (D5). It describes a reading in the sensor-availability byte, not a sensor header, so the move to A2 does not rename it, and `low-battery-shutdown`'s references stay valid.
- **Bench simulation.** `main.cpp` keeps passing the measured battery while the supply reading is modelled. This matches the controller-link requirement and `low-battery-shutdown`'s plan.
- **Virtual robot.** It passes the battery as absent: it is a build without a divider, until `low-battery-shutdown` makes the battery settable.
- **Spooder's own `power_limits.h`.** It stays unconfigured until the divider is wired to A2 (by the operator or `electronics-mount-v2`).
- **Accuracy.** The ADC's LSB is 3.4 mV at the input scale. The error is dominated by the 3.3 V reference and the ADC's nonlinearity, not by the 0.1 % resistors. The 2 % figure in the spec is a judgement: 0.15 V at 7.4 V, or 0.074 V per cell, small against the 0.1 V-per-cell gap between `low-battery-shutdown`'s warning and shutdown levels. The on-board task measures the error against a multimeter at one voltage. If it is larger, the configured ratio can absorb a measured correction. `low-battery-shutdown`, which acts on the reading, deliberately tightens this to 0.05 V per cell at several voltages (its task 7.1 and Risks); this change only reports the reading.

- **Implementation assumptions (task group 3).**
  - The type is `protection::BatteryReading {present, voltageV}`. `power_monitor::read` returns `power_monitor::Readings {supply, battery}`, and `main.cpp` passes `supply` on as today and `battery` as `Inputs::battery`.
  - The discarded conversion is `read_raw()`, which selects channel 2 and converts once.
  - `config.h`'s checks (both or neither, pin 28, ratio between 0 and 1) are tested by `firmware/servo2040/scripts/test_battery_config.py` in `mise run test-robot-build` (so in `mise run test`), which compiles `config.h` with the host compiler against each configuration. The pin is checked on the macro itself, so a non-integer pin such as 28.7 fails.
  - The tick time in diagnostics (`previousTickUs`) is measured from after `power_monitor::read` in `main.cpp`, as before this change, so it does not include the supply or the battery read. Task 9.3's loop-time comparison therefore bounds the rest of the tick, not the battery read itself; the read's cost rests on the Budget estimate above. Moving the measurement would change the baseline that task 9.1 compares with v1.0.0, so it is left for a later change.

### D7. The bridge sees every frame

- The accumulator is a hardware-free type in `core/status` (beside `power_history`): it folds a frame's `windowMinVoltageMv` and `windowMaxCurrentMa` in, and a take returns the lowest voltage and highest current folded since the previous take, and whether any frame was folded at all, then resets it. An empty accumulator has no extremes to give, never a sentinel value. Host tests in `test_power_history` check the fold, the take-and-reset and the empty take.
- The link task folds each received telemetry frame into two such accumulators in `robot_link`, under the same lock that guards `Status`:
  - one for the power history;
  - one for the drive bars' held extremes.

  `firmware/bridge/main/link.*` only holds them under the lock and calls the fold; it has no folding logic of its own.
- `display::update` takes each accumulator when it uses it. The 100 ms history sample and every `peak_hold` update therefore cover all the frames since the previous one, however late `loop()` ran.
- **No frame since the previous take.** While the link is up (telemetry less than 1 s old) a take can be empty: on the samples before a link loss is shown, or when several frames in a row are lost. The history sample then holds the newest telemetry frame's window extremes again, as today's sampling repeats the newest telemetry. `peak_hold` gets an update for an empty take: it falls back towards the newest frame's extreme at the normal rate once the hold has run out, and ends a warning whose 1 s has passed, but it neither re-arms the hold nor starts or keeps a warning, so a repeated old frame does not keep a held extreme from falling back. Today's `peak_hold::update` re-arms on a reading at or beyond the held value, so it gains this case (a function or a parameter); `test_peak_hold` tests it.
- **Where the choice is made.** `power_history` and `peak_hold` take the accumulator's take (empty or not) and the newest frame's extremes, so the empty-take rules live in `core/status`, under the host tests. `display.cpp` only passes them through, on every `loop()` pass (about every 1 ms). `power_history` therefore folds every take it is given into pending extremes and writes them in the next sample due, then clears them; only a sample with nothing pending repeats the newest frame's extremes. A take given on a call when no sample is due is never lost.
- `power_history::Sample` keeps its size: `voltageMv` becomes the sample's lowest voltage, and `currentMa` its highest current. A column's range is the range of those. The window's MIN and MAX are the lowest of the sample minima and the highest of the sample maxima.
- The drive page's numbers and bars stay the newest point values. Supply bands colour the point values as now, and the power page's MIN and MAX by their own band.
- `SAMPLE_MS` stays 100 ms and `SAMPLE_COUNT` 600. The power page note becomes `100 MS EXTREMES · 60 S`, checked to fit by the screenshot render.
- Alternative rejected: one sample per frame (40 ms, 1,500 samples). The 240-px trace (60 s, 0.25 s per column) cannot show 40 ms resolution. It would take 2.5 times the memory and still need the extremes. Keeping 100 ms also decouples the history from the frame rate.
- The link page rates follow from the decoder counts, about 75 accepted by the bridge per second. Its scenario changes; the code does not.
- **Implementation assumptions (task group 4).**
  - The accumulator is `window_extremes` (`core/status/window_extremes.{h,cpp}`): `Accumulator`, `fold` (a window's two values, a telemetry frame, or an earlier take) and `take`, which returns a `Take {any, minVoltageMv, maxCurrentMa, warnVoltageMv, warnCurrentMa, firstVoltageMv, firstCurrentMa}`, zero when empty.
  - `robot_link::status(true)` takes both accumulators in the same critical section as the rest of the snapshot, so a take always agrees with the snapshot's freshness and newest frame. Only the drive modes' screen loops (Bluetooth drive and WiFi drive) pass `true`; setup mode's calls take nothing, and its accumulators only fold (a minimum and a maximum cannot grow).
  - `power_history::History` keeps the pending extremes as an accumulator. `record` folds each take in and writes them to the samples due on that call (all the backfilled ones, on a late call), then clears them; a gap sample also clears them.
  - `peak_hold::updateWithoutReading` is the empty-take update. It starts no hold when nothing is held, and does not move to a newest extreme beyond the held value (that would re-arm it without its hold). `peak_hold::updateCurrent` and `updateVoltage` choose between it and `update` from the take, so `display.cpp` makes no choice.
  - A take of several frames also carries warn values (`Take::warnVoltageMv`, `warnCurrentMa`): the most extreme frame among those that beat every earlier frame of the take by more than `peak_hold`'s margin, the first frame included. With nothing held (at boot or after a link loss), the hold starts from the take's first frame (`firstVoltageMv`, `firstCurrentMa`), so a later frame of that take past the margin warns. `peak_hold` judges the margin on it, so a warning starts exactly when one frame, judged after the frames before it, beats the held extreme by more than the margin, as the Held extremes requirement says, however many frames one screen update takes.
  - The hold and the warning are timed from the screen update that takes a frame, not from its arrival, as before this change: a redraw delays them by its length (tens of milliseconds) against a 3 s hold and a 1 s warning.
  - The power page's newest values are the newest telemetry's point values, no longer the newest sample (which is now an extreme), as the Power history page requirement says.
  - The sensor line has its own field, `SensorLine`, of `SENSOR_LINE_CHARS` = 38: the widest line `BAT 65.53V TOF 65535MM P-327.6 R-327.6` is 228 px at the 6 px font, exactly the row's width, so no spaces are dropped. The other fields keep `TEXT_CHARS` = 28. `bridge-screenshots` measures the widest sensor line and the power page note with the panel font and fails the render if either is wider than the row. The line drops its trailing space.
  - The screenshots' healthy state shows a 7.40 V battery and a bridge rate of 75 per second.

### D8. Desktop calibrator

- `HistorySamples` becomes 15000: 10 minutes at 25 Hz, per kind.
- `sampleGap` becomes 0.18 s, "more than three missed frames" at 25 Hz: three missed frames make a 160 ms interval, and 20 ms more allows for the host's arrival jitter (0.15 s, first chosen, broke the line at three missed frames, against this rule; changed in the verification review). A host that reads the USB port in bursts can stall delivery longer than that, which would show false gaps. The end-to-end test against the virtual robot and the on-board task check that a healthy link shows none. If they do, the gap rule moves to a multiple of the median interval rather than back to 0.35 s.
- The voltage chart draws `windowMinVoltageMv` and the current chart `windowMaxCurrentMa`, so a peak between ticks shows. The held lines follow the same values. A battery chart draws `batteryMv` while `SENSOR_BATTERY` is set, and otherwise says that no battery is measured.
- The telemetry view shows the battery voltage, or "no battery measurement".
- The CSV export gains three columns: the window's lowest voltage, its highest current, and the battery voltage (empty when unavailable).
- The joint speeds become averages over 40 ms instead of 100 ms, so the fastest-speed chart is noisier. No smoothing is added; see Open Questions. Each angle change is divided by the whole 40 ms periods between the frames' arrivals (at least one), not by the arrival gap: at 40 ms the host's arrival jitter is a large share of the interval, and two frames read in one chunk would otherwise read as thousands of degrees per second (verification review).
- A new frame rebuilds the charts model at most every 6000th of the window (100 ms in the 10 minute window, under a pixel), so 75 frames a second do not each copy the whole 15000-sample history under the session's lock (verification review).
- **Implementation assumptions (task group 5).**
  - The voltage chart's series is named "lowest voltage" and the current chart's "highest current", since they draw the window extremes, not the point values. The point values stay in the header and the CSV.
  - The battery chart is third, after current, as the Charts requirement lists it. It says "no battery measurement on this robot" when no telemetry frame in the window has `SENSOR_BATTERY` set; a frame with the bit clear is a break in its line, not 0 V.
  - The telemetry view's battery cell reads the voltage (`7.40 V`) or `not measured`.
  - The CSV columns follow `current_a`: `window_min_voltage_v`, `window_max_current_a`, `battery_v`.
  - The console prints `low <V> V  high <A> A` after the point values, and `battery <V> V` first among the sensor readings, before ToF and attitude, as on the bridge's sensor line.
  - Task 5.3: `internal/wifiprobe` holds no 10 Hz or 32-byte assumption (it decodes through `internal/protocol` and reads datagrams into a 2048-byte buffer), so it needs no change.

### D9. Handheld pak

- No requirement changes. The code is unchanged but for the leave's comparison below:
  - The version comes from the shared protocol package.
  - `StaleAfter` stays 500 ms. It is a time, now about 12 frames.
  - `LeaveConfirmations` stays 2. It means two consecutive telemetry frames newer than the press, not a duration.
  - The frames-per-second display shows about 25 per type.
- **The leave's comparison.** The robot numbers every frame on a link from one 8-bit counter, so the bridge link's 75 frames per second wrap its 128-frame half-range in about 1.7 s, less than the 3 s `LeaveTimeout` (at 30 frames per second it took 4.3 s). `leave.observe` (`desktop/handheld/internal/app/app.go`) compares each telemetry frame with the reference fixed at the press, so from about 1.7 s after the press no frame would count, and a fold that takes longer would always wait the full 3 s. The leave therefore advances its reference to every frame of the same baseline that it takes during the wait and that is newer than the reference, of any type, so the comparison is always with a frame at most a few frames old. A frame newer than the advanced reference is newer than every frame taken before the press, which is what the handheld-controller requirement asks; late frames still neither count nor break the run, and a renumbering still counts as after the press. A host test in `desktop/handheld/internal/app` confirms a leave whose Sleep arrives 2 s after the press, at 75 frames per second, without the full 3 s wait.
- The udplink event queue (256) holds over 3 s of the 75 frames/s.
- Tests and fixtures that assume 100 ms spacing (`feedback_test`, `receiver_test`, the end-to-end bridge test) move to 40 ms where the spacing matters to the test. The end-to-end sustained-flood test's 8 to 12 telemetry frames per second become 20 to 30 (virtual-robot, Virtual bridge in WiFi drive).
- **Implementation assumptions (task group 6).**
  - The leave advances its reference to any frame numbered after it, a later baseline's included, not only to frames of the reference's baseline: a later baseline is after the reference whatever its numbers, so advancing to it keeps the comparison short there too and changes nothing else. A late frame neither advances it nor counts.
  - The end-to-end rate floors move from 5 (half of 10 Hz) to 15 frames a second per type: above anything 10 Hz could give, with room under 25 for a loaded test machine. The desktop diagnostics rate window moves from 7–13 Hz to 18–32 Hz.
  - `mise run e2e` ran the handheld's end-to-end tests against the virtual robot's `--wifi-bridge` already, but `--wifi-bridge` was not an argument of the mise task: passed to it, it reached `go test` and failed. Task 6.3 names `mise run e2e --wifi-bridge` as a gate, so the task now takes the flag and runs only the handheld's end-to-end tests, those through the virtual bridge. The virtual bridge does not print its relay queue's drop count, so the end-to-end bridge test checks for relay drops as gaps in the robot's sequence numbers among the frames the handheld receives in the driving second.
  - The handheld's screenshot fixtures show 25 frames per second per type, and the `docs/images/handheld-*.png` states whose fixture changed (driving, driveview, simulation, fault, leaving, gestures) are re-rendered. The host has no SDL2 development packages, so the drawing test (`go test ./cmd/spooder-handheld/` with `SPOODER_SCREENSHOTS`) ran in the handheld's device build image (arm64 under Podman); its font rasterisation and PNG compression differ slightly from the earlier renders.
  - Tasks 6.1 and 6.4 stay open: `mise run handheld-test` and `mise run handheld-build` stop at `handheld-deps` on this host, which lacks the SDL2 development packages (installing them needs root). The same checks ran without `cmd/spooder-handheld` on the host (gofmt, go vet, staticcheck and go test of every other package), and `cmd/spooder-handheld`'s tests ran in the device build image; `mise run handheld-package` passed.
  - The stepped test opens the robot's two terminals (USB, and the bridge link with `--bridge-pty`) and counts decoded frames by type; the virtual robot's `step` answer (`tick t=…`) is taken as an answer by `virtualrobot.Robot.Do`.

### D10. Golden file and fuzzing

- `test/golden/protocol_v5.txt` is generated from the C++ encoder (`SPOODER_WRITE_GOLDEN=1 mise run test`), and `protocol_v4.txt` is deleted. `test/golden_frames.h`, the C++ golden test, the Go golden test, `fields.go` (the new field names) and the fuzz seeds move to the new file.
- New vectors:
  - telemetry with a battery reading;
  - telemetry with the bit clear;
  - extremes at the 16-bit limits;
  - a peak window;
  - rejected version 4 command and telemetry frames.
- The Go fuzz corpus holds no saved version 4 inputs (`desktop/**/testdata/fuzz` is empty), so nothing else moves.

- **Implementation assumptions (task group 1).**
  - The encoders, C++ and Go, write `batteryMv` as given, like the ToF and attitude fields, and do not zero it when `SENSOR_BATTERY` is clear: the sender keeps it zero (task 3.1). The fuzz test's canonical rule therefore counts only bytes 33–39 as reserved, as it counted only the unused bytes 27–31 in version 4.
  - The new golden vectors are `telemetry_battery_7400`, `telemetry_battery_absent`, `telemetry_peak_window`, `telemetry_window_limits` (lowest voltage 0 and highest current 65535, with a 0 V battery reading present), `reject_version_4_command` and `reject_version_4_telemetry` (the version 4 length, 32 bytes). `telemetry_extremes` also sets the three new fields to 65535. The version 2 and 3 rejected vectors stay.
  - Task 1.3's grep must find no `protocol_v4` outside `CHANGELOG.md`, so the file name in `core/CLAUDE.md`, `desktop/CLAUDE.md`, `test/CLAUDE.md` and the `spooder-firmware-shape` skill moves with it; their version and rate text is left to task 7.1.
  - The robot console's expected lines for the new vectors keep the version 4 telemetry line format until task 5.2 adds the new fields.

### Documentation

- **Implementation assumptions (task group 7).**
  - The wiring docs (`docs/wiring.md`, `docs/bom.md`, the `spooder-hardware-check` skill's power diagram) described the planned 100 kΩ / 33 kΩ divider into a sensor input; they move to the A2 divider of D6, since they would otherwise contradict the firmware. The J6 tables in `docs/wiring.md` and the skill move pin 8 to the divider and pin 12 to the planned I²C interrupt.
  - `tools/CLAUDE.md` and `docs/getting-started.md`, not named by task 7.1, get one sentence each (the virtual robot reports no battery; how to configure the divider), since they describe the affected behaviour.
  - The handheld's leave change (D9) is recorded under Changed, not Fixed: no release had the faster frames, so no released behaviour was wrong.
  - The remaining `100 ms` matches of task 7.1's grep are the power page's sample interval, the drive mode switch's debounce and two movement constants, none the telemetry period.

### Sequencing

```mermaid
flowchart TD
  bs[add-bench-simulation archived] --> t5[telemetry-v5]
  bst[body-stopped-telemetry archived] --> t5
  rpd[relay-pose-diagnostics archived] --> t5
  wd[add-wifi-drive archived] --> t5
  t5 --> lbs[low-battery-shutdown]
  t5 --> hsl[handheld-session-log]
  t5 -.if first.-> wb[waveshare-bridge]
  hob[handheld-observations] --> hsl
```

- **Archived before.** This change's deltas use requirement text that four earlier changes introduced, and all four were archived on 2026-11-30, so the main specs hold that text and `openspec validate telemetry-v5 --strict` passes with no refusal:
  - `add-bench-simulation`: Telemetry frames.
  - `body-stopped-telemetry`: Body run state in telemetry, and Fuzzed frame decoder.
  - `relay-pose-diagnostics`: pose and diagnostics on both links.
  - `add-wifi-drive`: Link page (merged with `relay-pose-diagnostics`' text in the main spec when they were archived).
- **Implementation order.** Implementation does not have to wait, since the code is already there.
- **After this change.** `low-battery-shutdown` builds on D5 and D6 and on `protocol_v5.txt`. `handheld-session-log` records version 5 frames.
- **`waveshare-bridge`.** Its controller-link delta (Physical link) does not overlap this change's. Two requirements are modified by both changes: status-display's Link page and virtual-robot's Virtual bridge in WiFi drive. `waveshare-bridge` words their rates as the protocol's telemetry rate, so its text holds at 25 Hz; it also removes Bluetooth drive and the GPIO35 `estop` from them. Whichever archives second rebases its delta on the other's text: if `waveshare-bridge` archives first, this change's two deltas take its text, keeping its removals, and change only the rates (task 0.2); if this change archives first, `waveshare-bridge`'s rate-neutral text replaces these numbers without loss. If it lands after this change, it builds its screen on these status-display requirements. If it lands first, this change's bridge work targets the new board, and the sensor-line fit check moves to the 480×320 screen.

## Risks / Trade-offs

- [The 4 → 5 break strands a stale handheld pak or calibrator] → Both fail safe as a lost link, and their decoders count the rejected frames. The changelog and `spooder-hardware-check` say to flash both boards and reinstall the pak and calibrator together. The bridge screen already shows a lost link.
- [The UART line goes from 16 % to 42 % load] → D2 shows that every tick fits the queue in steady state. A late tick can still have a frame refused, and it is dropped whole as now. The on-board task watches the bridge's and the robot's rejected rates for 60 s of walking.
- [A configured but unwired A2 floats with the pull off, and reads an arbitrary voltage] → The build configuration is the source of truth for "fitted". Spooder's `power_limits.h` enables the divider only once it is wired. The on-board task records what an open input reads. `low-battery-shutdown` decides how to treat an implausible reading.
- [The pack is plugged in while the Servo 2040's logic is unpowered: A2 is then above the RP2040's rail, and about 65 µA flows through the 107 kΩ resistor into the pin's clamp diode] → Small against the clamp's rating and limited by the resistor; in the v2 power chain the buck converter powers the logic whenever the pack is plugged in. The on-board task checks that the board does not come up partly powered from the divider.
- [Bursty USB delivery makes the desktop's tighter gap rule show false gaps] → D8: checked end to end and on the board, with a fallback rule.
- [Noisier joint-speed chart at 40 ms] → Accepted. The data is truer, and smoothing can come later.
- [The sensor line overflows the 240-px screen] → Battery first, with the screenshot check (D5).

## Migration Plan

1. Merge with every implementation at version 5.
2. Flash the robot (`mise run upload`) and the bridge (`mise run upload-bridge`) together.
3. Reinstall `Spooder.pak` on the TrimUI, and rebuild the desktop calibrator.
4. Add the battery divider configuration to `power_limits.h` only once the divider is wired.

Rollback: flash both boards and install the pak from the v1.0.0 tag. A mismatched pair fails safe as a lost link.

## Open Questions

- **Is 2 % right?** The 2 % accuracy is a judgement (D6). If the on-board measurement shows a larger systematic error, the fix is a measured ratio in the build configuration, not a design change.
- **What does an open A2 read?** A configured but unwired A2 floats with the pull off. Its reading is unknown until measured on the board (on-board task 9.3).
- **Does the joint-speed chart need smoothing at 40 ms?** To be judged from use.
- **Interpretation of the brief.** "Not fitted → reported as absent, not 0 V" is implemented as "not configured in the build → unavailable". A configured divider with no pack connected reports the measured voltage, close to 0 V, as `low-battery-shutdown` expects for its idle rule ("fitted but no pack").

## Review record (task 8.1)

The high-risk review covered the implementation diff `df760be..8ad35f8` (protocol, `robot_tick`, `power_monitor`, `config.h`, the robot's `link.cpp` and the bridge's `link.*`, with the desktop, handheld, virtual robot, bridge screen and docs). Codex had reached its usage limit, so round 1 ran with the `code-review` skill at high effort, given the same instructions and `REVIEW.md`. Every finding:

| # | Severity | Finding | Outcome |
|---|---|---|---|
| 1 | Important | `power_monitor::read` left the ADC on channel 2 after the battery, so the next tick's first current sample followed a channel change without the discard D6 gives the battery: the supply current could differ from a build without the divider. | Fixed: the read ends with one discarded conversion back on channel 3 (the voltage, mux unchanged), as a build without the divider leaves the ADC (D6, step 4). |
| 2 | Important | "Supply readings unaffected" ("match") and "No pack on USB power" ("close to 0 V") had no limit that a measurement could fail. | Fixed: the 10 s means differ by at most 10 mV and 50 mA (standing still, after round 3); no pack reads at most 0.10 V (controller-link delta, task 9.3, the `spooder-hardware-check` step). |
| 3 | Nit | The calibrator's frame rates (charts and CSV) came from consecutive telemetry samples, so at 40 ms a steady 50 per second swung with the whole-frame steps and the host's arrival jitter; the backstop rate, from consecutive diagnostics, had the same class. | Fixed: every count rate is taken over about the last second (`session.RateBase`, `RateWindow`), with `TestRateBase` and `TestRatesOverASecond`. |
| 4 | Nit | The changelog entries landed in the Documentation commit, not with each code commit. | Intentional: task 7.2 placed them in the documentation group, and the branch merges as one change. |
| 5 | Nit | `robot_link::status(true)` is a getter that also takes the window-extremes accumulators. | Intentional: the take must be in the same locked snapshot as the newest telemetry, so the history's and the held extremes' fallback for an empty take is the frame the take ended at; exactly one caller per boot mode (the screen loop) passes `true`, as `link.h` documents. |
| 6 | Nit | The handheld end-to-end `Missing()` summed sequence steps minus one, so a repeated frame (step 0) could cancel a drop. | Fixed: a step of 0 or of 128 or more counts as one anomaly. |
| 7 | Nit | On a late `power_history::record` call the pending take fills every backfilled sample. | Intentional: D7 decides it ("all the backfilled ones, on a late call"). The take carries no per-frame times, so no sample could be chosen truthfully, and no peak is lost; the plateau is bounded by the 500 ms backfill. |

Round 2 (the `code-review` skill again, Codex still at its usage limit) reviewed only the fixes:

| # | Severity | Finding | Outcome |
|---|---|---|---|
| 8 | Important | D6's Budget still said "one channel switch"; the read now switches twice. | Fixed: two channel switches (to channel 2 and back to 3). |
| 9 | Nit | The charts got a history cut at the window's left edge, so the rates in its first second were not over a second. | Fixed: `chartsModelFor` fetches `RateWindow` more, and `buildCharts` uses it only as the rates' base. |
| 10 | Nit | `TestRatesOverASecond` passed on NaN rates and never required the rejected frame to show. | Fixed: it fails on NaN, needs the rejected rate to reach about 1 per second, and covers the window's left edge. |
| 11 | Nit | No test covered the CSV's rates over a second. | Fixed: `TestCSVRatesOverASecond`. |
| 12 | Nit | The requirement body still said the battery read "SHALL NOT change" the supply readings, without the scenario's limit. | Fixed: the requirement states the scenario's limit and condition. |

Round 3 (the `code-review` skill, the last round) reviewed the round 2 fixes; it gave no severities, so they are assigned here:

| # | Severity | Finding | Outcome |
|---|---|---|---|
| 13 | Important | With the servo output off the 20 mA current limit could never fail: below about 97 mA pimoroni's current reading clamps to 0 A (`CURRENT_OFFSET` −0.02 V, gain 69, 0.003 Ω). | Fixed: the robot stands still (output on) and the limit is 50 mA (requirement, scenario, task 9.3). |
| 14 | Important | `CountRate` read a restarted counter (a rebooted bridge) as about 25,000–65,000 per second, and with the rate base a second back that now lasted a whole second. | Fixed: a rate above `MaxCountRate` (10,000 per second, far beyond what the links carry) is a restart and gives no rate; tested. |
| 15 | Nit | D6's Budget left out the soft-float scaling of each sample. | Fixed: stated as an estimate with it (about 30–40 µs for the battery, of the order of 100–150 µs for the whole power reading). |
| 16 | Nit | The requirement body named single readings where the scenario names 10 s means. | Fixed: the body names the 10 s means. |
| 17 | Nit | In the 10 min window the history holds no second before the left edge. | Fixed in the comment: the exception is stated; the history keeps ten minutes as the spec says. |
| 18 | Nit | No test covers `chartsModelFor` fetching `RateWindow` more. | Didn't matter: a one-line fetch whose effect is the left edge's first second; `buildCharts`' use of it is tested. |
| 19 | Nit | `fromIndex` duplicates the unexported `session.firstAt`. | Didn't matter: four lines on `sort.Search`; exporting the session helper would be a refactor the change does not need. |

## Verification review

The whole change (`f3aa423..HEAD`, with the spec deltas) was reviewed again in the delivery workflow's verification stage. Codex had reached its usage limit, so the round ran with the `code-review` skill at high effort, given the same instructions and `REVIEW.md`.

| # | Severity | Finding | Outcome |
|---|---|---|---|
| V1 | Important | The calibrator's joint speed divided each angle change by the host arrival gap: at 40 ms frames, two poses read in one chunk (about 50 µs apart) gave speeds like 160,000 deg/s. | Fixed: divided by the whole `PosePeriod`s the gap spans, at least one (`posePeriods`), with `TestJointSpeedIgnoresArrivalJitter`. |
| V2 | Important | Every frame (75 per second) rebuilt the charts model, copying up to 15000 samples per kind under the session's lock in the 10 minute window. | Fixed: a newer history rebuilds at most every 6000th of the window (`chartsRebuildDue`), a new window or leg at once, with `TestChartsRebuildThrottled`. |
| V3 | Nit | `sampleGap` = 0.15 s broke lines at three missed frames (160 ms), against its comment and D8's "more than three". | Fixed: 0.18 s, D8 and the test updated. |
| V4 | Nit | `MaxCountRate` = 10,000 read a flood of start markers (one rejected candidate per byte: 12,800 a second on USB, 11,520 on the UART) as a restart. | Fixed: 20,000, above the robot's byte intake, the comment corrected, tested. |
| V5 | Nit | `power_history::newest()` has no shipped caller since the power page shows the point values, and its comment could read as a point value. | Fixed in the comment (each sample is its 100 ms extremes); kept, as the tests read `record`'s output through it. |


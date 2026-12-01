---
name: spooder-firmware-shape
description: Structural rules for the Spooder firmwares (robot on the Pimoroni Servo 2040, bridge on the Waveshare ESP32-S3-Touch-LCD-3.5) — core/ versus firmware/ split, the core 0 control loop, the power-protection layer between commands, movement and servo output, the bridge link boundary, J6 pin allocation, PIO/DMA/UART usage, the bridge's boot paths (WiFi drive, setup mode) and its emergency-stop rule, task layout and WiFi drive UDP task, the SD log's writer task and its zero-wait rule, state machines, named constants and failure handling. Use before adding a module or sensor, moving code, using the second core, changing the link, or reviewing a change for structure.
---

# Spooder firmware shape

Adapted from architecture guidance on modules, explicit state machines, named constants, input validation and output encoding, origin checks and polling (for the setup portal), shrink-only baselines for new gates and test boundaries, applied to a single-binary microcontroller firmware. Intended behaviour lives in OpenSpec (`openspec/specs/`); this skill covers structure.

## Two layers

| Layer | Where | Rules |
|---|---|---|
| Hardware-free core | `core/` (`movement/`, `protection/`, `robot/`, `protocol/`, `gamepad_mapping/`, `status/`, `setup/`, `identity/`) | Only `<math.h>`, `<stdint.h>` and other `core/` headers (`status/status_screen`, `setup/calibration_export` and `setup/access_point` also use `<stdio.h>` for `snprintf`). No SDKs, no globals with hidden state; pass state structs explicitly. Every behaviour change needs host tests (`test/`, `mise run test`). Built into the robot as `spooder_core` with `-Wall -Wextra -Werror`; the bridge compiles the parts it uses into its `main` component. |
| Hardware adapters | `firmware/servo2040/src/`, `firmware/bridge/main/` | Thin: read hardware into core inputs, or apply core outputs to hardware. No decisions that could live in `core/`. Each adapter exposes `setup()`/`start()` plus a small API in its header; file-local state is `static`. |

New logic goes into `core/` unless it truly needs hardware. A controller mapping, a filter or a protocol parser is core logic.

## The control loop (core 0)

`main.cpp` runs a 20 ms period loop (`robot_tick::LOOP_PERIOD_MS`, `sleep_until`; an overrun restarts the period). It only reads `link::read`, `usb_link::read` (or `serial_commands::poll`) and `power_monitor::read`, then calls `robot_tick::tick` in `core/robot/robot_tick`, which holds the loop's logic and drives the adapters through its `Hardware` interface. The virtual robot (`tools/virtual-robot`) runs the same tick on the host; change the loop there, never in `main.cpp`, and test it in `test/test_robot_tick`.

```
input   = readInput(now)                      // decode both links' bytes, then link_receiver::arbitrate;
                                              // or the serial keys. Bounded, never blocks
measured = power_monitor::read()             // {supply, battery}: the battery only with the divider configured
in.bench = bench_sim::step(entry, {now, USER button, measured.supply.voltageV, real output on, USB host}).bench
                                              // main.cpp, before the tick; on entry: board.enterSimulation()
reading = simulated ? bench_model::Supply::read(model servos) : measured.supply
in.battery = measured.battery                // measured in bench simulation too
fold reading into the supply window          // every tick, the telemetry tick's included
pack    = protection::step(battery, in.battery, now, run state was Running)   // battery_guard: 1 s average,
                                              // debounces; a stop restarts its window
prot    = protection::step(state, reading, now, input.clearFaults, input.emergencyStop, in.bench.supplyFault,
                           pack.shutdown, pack.belowRestore)                   // LOW_BATTERY, fault bit 7
hw.setInhibited(!prot.allowOutput)            // Hardware: BenchBoard's, routed to servo_output or the model
gate    = protection::status(battery, LOW_BATTERY latched)  // warning, state, average, start gate
requested = command fresh (≤ 1 s) ? input.mode : Sleep
run     = protection::supervise(supervisor, prot, requested, input.requestSeq, gate.gate)
if run.stopBody:  hw.stopServos()                      // output-cutting fault: body stops
if run.startBody: body::init(bodyState)                // boot, and restart after such a fault
link::processCalibration / usb_link::processCalibration(requested table, calibrating, prot.allowOutput)
joint_calibration::step(applied, requested, dt)        // 60°/s towards the requested table
if run.runBody:   body::setOffsets(applied offsets); body::step(bodyState, cmd with run.mode, now);
                  hw.applyServos(bodyState, applied, legsOn)
status_leds::show(...)
every second tick (tick 0 of the pair, 25 Hz): telemetry, then diagnostics, on both links
                                              // non-blocking, whole frames or nothing; the supply window
                                              // (lowest voltage, highest current) and the diagnostics window
                                              // (motion share, backstop, tick time, limits) cover the pair's
                                              // two ticks, are built once and restart here
the other tick (tick 1, 25 Hz): pose on both links   // link_receiver::makePose
reports due (after a set, 1 Hz in Calibrate, ≤ 5 Hz): calibration report on each link
```

- **Input, then protection, at the top of the tick.** Input comes first so an emergency stop in a frame that has already arrived acts in this tick (within 20 ms). Both sources are bounded and non-blocking (`MAX_CHARS_PER_POLL`; the link drains at most its 256-byte ring), so they cannot meaningfully delay a trip.
- **Input sources count explicit mode requests (`requestSeq`).** After any fault, nothing moves until the count changes, so clearing a fault never restarts motion by itself.
- **Recovery:**
  - Faults that cut output stop the body; it restarts through Initialise once output is allowed and a new request has been made.
  - Sleep-only faults (sustained current, undervoltage, the low-battery fault) wake through Stand.
  - **The battery start gate** (`battery_guard`'s `status`, passed to `supervise`) holds a start only, never a running body: pending while the 1 s battery window fills (at power-up, after a stop, after a pack is connected), refused below the warning voltage or while the warning is raised (then until the restore voltage), open with protection off or no pack. A refused start arms the resume gate, so a held request never starts the body once the pack is charged; a new request does.
  - `core/protection/supervisor` owns this, with the body's run state (`RunState`: NotStarted, Running, Stopped); the telemetry flag, the LED input, the gesture field and the status line derive from it. Don't add parallel start/stop logic or a running flag elsewhere.

- **Protection rewrites requests and gates output, but never changes body mode itself.** Movement owns all transitions (`locomotion` spec).
- **The body starts only when output is allowed,** so Initialise runs with the servos live.
- **Nothing in the loop may block.** Debug output is USB stdio with `PICO_STDIO_USB_STDOUT_TIMEOUT_US=1000`, so a host that isn't reading drops output instead of stalling the loop. Don't add `sleep_ms` or blocking I/O.
- **The board boundary and bench simulation.** The tick reaches the servos only through `robot_tick::Hardware`. On the robot, `Board` derives from `bench_sim::BenchBoard` (`core/robot/bench_sim`), whose servo methods (`setInhibited`, `stopServos`, `applyServos`, `servosOn`, `servoPulses`) are `final` and call the real port through protected hooks that `Board` forwards to `servo_output`. `enterSimulation()` sets a flag that is never cleared, then calls the `realForceOff` hook once (`servo_output::forceOff`, sticky until restart: `apply()` returns at once, `setInhibited(false)` does nothing); from then on every servo call goes to a `bench_model::Servos`, `setInhibited` and `stopServos` still keep the real port inhibited and stopped, and nothing reaches `realApply`. So the no-pulse rule is held twice: in core, host-tested with a fake board (`test_bench_sim`), and in `servo_output`, checked on the bench. Never add a path to `servo_output::apply` outside `realApply`. Entry is a per-tick decision in core (the 3 s window, the USER button edge on GPIO23, the supply below 1 V since boot, output off, a USB host at the press), held in a static `bench_sim::Entry` in RAM only; the virtual robot leaves `Inputs::bench` zero.
- **One core today.** The `add-body-sensing` change introduces core 1 for sensor I/O. Data then crosses cores only through a single-writer seqlock snapshot that is never shared mutably. Construct `ServoCluster` and everything else that allocates on core 0, *before* launching core 1 (pimoroni's `pwm_alloc` warning).

## Hardware resources

| Resource | User |
|---|---|
| PIO 0 SM 0 + 1 DMA channel + `DMA_IRQ_0` (shared handler) | `ServoCluster` (`servo_output`) |
| PIO 1 SM 0 + DMA + a repeating timer | WS2812 LEDs (`status_leds`, 10 fps) |
| GPIO23 (`USER_SW`, the BOOT/USER switch, active low, internal pull-up) | bench simulation's entry button, read each tick in `main.cpp`; held through reset it is BOOTSEL |
| ADC channel 3 via the 74LV4051 mux (GPIO22/24/25 address, GPIO29 `SHARED_ADC`) | `power_monitor` (current at address 7, voltage at 6); sensor headers at 0–5 |
| ADC channel 2 (GPIO28, A2 on J6, read directly) | `power_monitor`'s battery read, only when the divider is configured (`SPOODER_BATTERY_ADC_PIN`, `SPOODER_BATTERY_DIVIDER_RATIO` in `power_limits.h`): after the current and voltage, one discarded conversion, then 8 samples, then one discarded conversion back on channel 3 |
| USB | stdio console, plus link frames (`usb_link`) in default builds; `CFG_TUD_CDC_TX_BUFSIZE=256` so a whole report fits |
| UART1 on GPIO20/21 + `UART1_IRQ` | the bridge link (`link`): RX ring and a 256-byte whole-frame TX queue under the interrupt |
| UART0 / stdio UART | **none**: GPIO0/1 are servos; never enable stdio UART |

J6 header (unpopulated; solder a header) allocation:

| J6 pin | GPIO | Use |
|---|---|---|
| 14 / 13 | 20 / 21 | UART1 TX/RX to the bridge (`link`); RX pull-up enabled in `link::setup` |
| 10 / 9 | 26 / 27 | I²C1 SDA/SCL to the sensors (`add-body-sensing`); needs external pull-ups |
| 8 | 28 | the battery divider (A2, ADC channel 2, read directly): 107 kΩ / 33.2 kΩ, both 0.1 %, 100 nF across the bottom; its ground to pin 16 |
| 12 | 19 | the I²C sensors' interrupt (`I2C_INT`; planned, `add-body-sensing`) |
| 15 / 16 / 17 | — | 3V3 / GND / 5V |

The board has no pull-ups on GPIO19–21 or 26–28. Check for clashes before claiming any pin or PIO resource.

**Every ADC read selects its own channel, from core 0.** The battery (channel 2) and the mux (channel 3) share the one ADC. Each `Analog` read selects its channel, so the next tick's current and voltage reads are on channel 3 whatever ran before, and the battery read ends with one discarded conversion back on channel 3, so the next current read never follows a channel change; `power_monitor::read` runs on core 0 only, from `main.cpp` before the tick. A future reader of the sensor inputs (the end stops) follows the same rule. No pull on GPIO28: a pull-down would sit in parallel with the divider's bottom resistor.

## The links

- **Boundary:** `core/protocol` owns framing (versioned, CRC-16/CCITT-FALSE, fixed little-endian payloads, incremental decoder). `core/protocol/link_receiver` owns what a decoded frame means to the robot. The adapters (`link` on both boards, `usb_link` on the robot) only move bytes. Both firmwares compile the same protocol code; change it in one place, bump `protocol::VERSION` when the layout changes, regenerate `test/golden/protocol_v5.txt` (`SPOODER_WRITE_GOLDEN=1 mise run test`) and flash both boards together.
- **Frames (version 5):** command (front-end to robot, 20 ms; bytes 11 and 12 the gesture request and its counter), telemetry (robot, 40 ms, 40-byte payload; byte 21 holds the source flags and, bits 3–4, the bridge link up and its gamepad, bit 5 bench simulation (`TELEMETRY_SIMULATED`); byte 22 the gesture playing; bytes 23–26 the bridge link's frame counts, on every link, so USB sees the bridge. Those fields went into reserved bytes without a version bump: an older robot sends zero. Bit 7 of byte 21, the low-battery warning (`TELEMETRY_BATTERY_LOW`, set while the battery guard's warning is raised, so also while fault bit 7, `LOW_BATTERY`, is latched), and fault bit 7 went in without a version bump, as bench simulation's flag (bit 5) and fault (bit 6) did: an older version 5 receiver ignores the flag and names the fault by number. The flags byte is then full: a further flag needs a new field and a version change. Bit 6 of byte 21, the body stopped (`TELEMETRY_BODY_STOPPED`: set while the supervisor's run state is not running, before the first start and after a fault stop, with the body mode and gait then the last ones; front-ends show `STOPPED`/`Stopped` in place of the mode), did bump the version, to 4, so that a front-end that does not know it discards the frames instead of showing a stale mode as live. Version 5 grew the payload from 32 to 40 bytes: bytes 27–28 the window's lowest supply voltage and 29–30 its highest current (mV, mA, clamped to 16 bits), over the ticks since the previous telemetry frame, its own tick's reading included, so they bracket the point values; bytes 31–32 the battery voltage (mV), meaningful only with `SENSOR_BATTERY` (bit 2 of the sensor-availability byte) set and zero without it, never 0 V for an absent battery; bytes 33–39 reserved, zero), calibration set (front-end, one joint), calibration report (robot, the whole table, 135 bytes) and pose (type 5, robot to every link, 117 bytes: per joint the commanded angle, the servo angle and the pulse). The pose was added without a version bump: it is additive, and the bridge decodes it as a valid frame, counts it as accepted and ignores it in setup mode; in WiFi drive the bridge relays it to the handheld unchanged, with every other robot frame. Diagnostics (type 6, robot to every link, 31 bytes) followed the same rule; each window is built once per telemetry tick and sent with the same values on both links, each link's frame with that link's own sequence number, and a refusal on one link does not stop the other. On UART1 each tick's frames fit the robot's 256-byte transmit queue with a calibration report: report, telemetry and diagnostics (213 B), and report and pose (252 B), each a `static_assert` in `firmware/servo2040/src/link.cpp`. The steady stream is 195 B per 40 ms, about 42 % of the line. Twelve 16-bit fields cover the last two ticks and the configuration:
  - the smallest motion share the joint speed budget allowed (‰);
  - the backstop tick count;
  - the tick's longest and mean working time (µs; `Inputs::previousTickUs`, measured by `main.cpp` and the virtual robot, so each tick reports the previous one's time together with its motion share);
  - the averaged current;
  - the trip and sustained currents, and the minimum, maximum and brown-out voltages;
  - the profile's budget and rated speed.
- **Two links on the robot:** the bridge on UART1 and a computer on USB, each with its own `Decoder` and `link_receiver::Receiver`. `link_receiver::arbitrate` picks the one reporting a fresh, connected controller; both at once is a conflict (Sleep, `TELEMETRY_SOURCE_CONFLICT`). The e-stop is either link's; a fault clear and `requestSeq` come only from the source in control.
- **USB shares the port with `printf`.** Frames and text are both written from the core 0 loop, so neither lands inside the other. `usb_link` writes a frame only when the CDC buffer has room for all of it. Keep debug text printable ASCII.
- **Calibration:** sets are queued per link and processed after protection, only in Calibrate with output allowed (`processCalibration`, clamps in `joint_calibration::clampJoint`); a repeated request id is a retransmission. Reports carry the requested table; `ReportSchedule` sends one after each set and at 1 Hz in Calibrate, at most 5 Hz per link.
- **Frames carry desired state, never events.** Counters stand in for events: the fault-clear counter (one clear per change) and the mode-request counter (advances `requestSeq` for the resume gate). After a link gap of 200 ms or more, the first frame only sets the counter baselines, so a restarted bridge cannot clear faults or count as a request.
- **Staleness:** commands are stamped on arrival; the body's 1 s stale rule turns a silent link into Sleep, and a stale command never starts a stopped body.
- **Decoder false starts:** the earliest candidate is kept until its CRC is checked. Each side calls `Decoder::idle()` when the line has been quiet longer than one frame, so a false start cannot hide a frame behind it.
- **Rates:** commands every 20 ms (bridge); telemetry, diagnostics and pose every 40 ms each (robot, 25 Hz, so about 75 frames per second reach the bridge); 115200 8N1 on UART1. A report takes about 11.7 ms on UART1, a report and a pose about 21.9 ms.

## The bridge (Waveshare ESP32-S3-Touch-LCD-3.5, ESP32-S3)

Two boot paths, chosen once in `app_main` before WiFi starts (`bridge_boot_mode_select`, the decision in `core/wifi_drive/drive_mode`): WiFi drive at every power-up, setup mode only after a restart that asked for it. The build has no Bluetooth (`CONFIG_BT_ENABLED=n`; Bluetooth drive, Bluepad32, BTstack, the GPIO32 drive mode switch and the GPIO35 e-stop button were removed after v1.0.0). The bridge leaves a path only by restarting. Both paths start the same way: Arduino, `robot_link::start` (so command frames never wait on what follows), the board bring-up (`board_power`: the AXP2101's settings, read back, and the panel reset through the TCA9554, over `board_i2c`, the board I²C bus's one owner; failures are reported and the path carries on), the SD log (`sd_log::start`), then the display and WiFi.

The boot mode has one representation, `drive_mode::Mode` (`Wifi`, `Setup`), from the decision to every branch: `bridge_boot_mode_select` converts it with the exhaustive `toBootMode()` to the C mirror `bridge_boot_mode` (each value pinned by `static_assert`) for `app_main`'s exhaustive `switch`, and each path starts the link with `robot_link::start(drive_mode::Mode)`, whose branches are exhaustive `switch` statements without `default:`, so a new boot mode fails the build (`-Werror=switch`) until every branch handles it.

**The emergency stop:** the stop the command frames carry is one shared rule, `handheld_controller::commandStop(mode, controller)`: in WiFi drive the handheld's flag, kept through a lapse; in setup mode none. The bridge has no e-stop button of its own; never add a stop source to one path without the rule. The link computes the stop only in `commandedStop()`, for the frames and for `robot_link::status()`, and the virtual robot's WiFi bridge calls the same rule. In setup mode the portal's Sleep, the robot's USB link and the robot's protection stop the robot, and the portal and the setup screen show the robot's latched emergency-stop fault from fresh telemetry.

```mermaid
flowchart TD
  A[app_main] --> B{RTC magic and software restart?}
  B -- yes --> S[setup mode: setup network, portal]
  B -- no --> W[WiFi drive: drive network, UDP task]
  W -- BOOT held during logo --> R[restart with RTC magic]
  S -- portal Exit or reset --> A
  R --> A
```

- Pins: link UART1 TX GPIO17, RX GPIO18 (with its pull-up), on J8; panel ST7796 on SPI2, SCLK 5, MOSI 1, DC 3, no CS, reset through the TCA9554's EXIO1, backlight PWM on GPIO6; board I²C SCL GPIO7, SDA GPIO8 (AXP2101 0x34, TCA9554 0x20; only `board_i2c` touches it). GPIO0 (BOOT) is a strapping pin: it is read while the logo is shown (setup mode) and once the status screen is up (`page_button`), never at reset. GPIO43/44 (UART0) carry the ROM boot log and stay unused; GPIO9–11 (also on J8) are the TF slot's 1-bit SD bus (D0 9, CMD 10, CLK 11), the SD log's SDMMC host (`sd_log.cpp`), and stay unwired on J8. The pins are named constants in their adapters (`link.cpp`, `display.cpp`, `board_i2c.cpp`, `sd_log.cpp`).
- Shared state between a boot path's tasks and the link task is copied under the link's one spinlock (`portMUX`); nothing else is shared.
- The screen must never delay command frames: keep drawing in the boot path's screen task, below the link task's priority, never in the link task.
- Console output uses `printf` on the ESP32-S3's USB-Serial-JTAG (the USB-C port); output before a host opens the port is lost.

### WiFi drive

WiFi drive is the bridge's only drive mode (`wifi_drive_start`, `main/wifi_drive.cpp`). A handheld (or `spooder-wifi-probe`) sends link-protocol command frames over UDP; the bridge builds its own command frames to the robot every 20 ms from them, and relays the robot's frames back while the session is live.

| Context | Core | Work |
|---|---|---|
| WiFi, lwIP | 0 | the access point `spooder-drive-XXXX` (WPA2, channel 1, 192.168.4.1, one station; password in NVS `spooder`/`drive_pass`, separate from setup mode's) |
| `robot_link` task, priority 5 | 1 | every 20 ms (`xTaskDelayUntil`): a command frame whose desired state is `handheld_controller::desired(now)` judged every period, its stop `handheld_controller::commandStop` (the handheld's flag, kept through a lapse); telemetry (each frame's window extremes folded into the two accumulators under the `Status` lock) and calibration reports decoded; the robot's raw frames go into `relay_queue` (8 frames, never waiting: a full ring drops and counts) |
| `udp` task, priority 2 | 1 | UDP port 52040: `recvfrom` with a one-window timeout, each datagram stamped on receipt inside the link lock and passed to `handheld_controller::accept`; at most 8 per 20 ms window, the rest left in lwIP's mailbox (`CONFIG_LWIP_UDP_RECVMBOX_SIZE=6`, below the budget); then the relay, `sendto(MSG_DONTWAIT)` to `relayTarget` |
| `sd-log` task, priority 1 | 0 | the SD log's writer (see SD log below) |
| `wifi-drive` task, priority 1 | 1 | the screen (≤ 4 Hz, changed regions only; it takes the link task's window-extremes accumulators, `core/status/window_extremes`, for the power history and the held extremes), the logo hold into setup mode, the page button, the outcome counts on the console |

- **The handheld's datagrams are untrusted input**, validated in `core/wifi_drive/handheld_controller`: exactly one version 5 command frame of 21 bytes with a valid CRC, from the locked sender (the first valid one, until its 150 ms liveness lapses), with a sequence number 1–8 ahead of the last (0 or 128–255 behind is stale; 9–127 is a jump, which ends the session).
- **The bridge owns the link's safety rules for the handheld:** the first frame of a session only sets the counter baselines; each later change of the handheld's fault-clear, mode-request or gesture-request counter advances the bridge's own by one; a session starts in Sleep until its first mode request; a lapse reports no controller.
- The relay sends a frame only to the live session's sender, and a session change clears the ring (`epoch`); after a session change, frames are dropped and counted until a link poll of the new session ends with the decoder empty (`relay_queue::beginPoll`/`endPoll`: until then they may have reached the UART during the previous session), so no frame crosses sessions. The bridge never sends its own command frames to the handheld.

### Setup mode

Setup mode is a boot path of its own.

- **Entry:** GPIO0 held 1 s while the logo is shown (`setup_entry::update`, in the `wifi-drive` task; the logo stays up while the button is down). `setup_mode::restartIntoSetup()` writes `setup_entry::MAGIC` to an `RTC_NOINIT_ATTR` variable, ends the SD log's file in order (`sd_log::stop()`, at most 1.5 s) and calls `esp_restart()`; leaving setup mode does the same.
- **Boot:** `app_main` calls `setup_mode_requested()` first. Only the magic **and** `ESP_RST_SW` start setup mode, and the magic is cleared either way, so a power-up or reset always starts WiFi drive. `setup_mode_start()` calls `initArduino()` and starts the link, the board bring-up, the access point, the DNS and HTTP servers and the setup task.
- **Leaving:** the portal's Exit or RST; both restart into WiFi drive.

| Context | Core | Work |
|---|---|---|
| WiFi, lwIP (`CONFIG_LWIP_TCPIP_TASK_AFFINITY_CPU0`), DNS server (async UDP) | 0 | the access point (one station), every DNS name → 192.168.4.1 |
| `robot_link` task, priority 5 | 1 | as in WiFi drive, but the desired state is `portal_controller::desired()` judged every period and the stop none; at most one calibration set per period after the command frame; reports into `calibration_sync` |
| `sd-log` task, priority 1 | 0 | the SD log's writer, as in WiFi drive |
| `setup` task, priority 1 | 1 | `WebServer::handleClient()` and the setup screen (≤ 4 Hz) |

- The HTTP handlers reach the portal controller and calibration sync only through `robot_link`'s portal functions, under the link's spinlock. `GET /api/state`, mode posts and joint posts count as polls; captive-portal probes do not.
- The portal page (`main/portal_page.h`) is one hand-written HTML file with plain JavaScript and no external resources, under 16 KB (a `static_assert`). It shares no code with the desktop calibrator.
- The password is made once with `bootloader_random_enable()` and `esp_random()` (WiFi is not running yet) and kept in NVS (`spooder`/`ap_pass`).
- **Safe methods change nothing**: `GET` handlers and captive-portal probes only read or redirect; every state change is a `POST`. Nothing changes on page load.
- **Origin check on state-changing requests**: the portal has no cookies or sign-in (the WPA2 password is the authentication), but a `POST` should still be refused with `403` unless its `Origin` (or `Referer`) is `http://192.168.4.1`, failing closed when both are missing. *Not implemented yet*: today the `POST` handlers accept any origin. The risk is small (password-protected access point, no internet), the check is about ten lines.
- **Polling, not push**: the page polls `GET /api/state`; keep it that way unless a measured freshness need says otherwise.

### SD log

The bridge records its wired link to a microSD card in both boot paths (`main/sd_log`, the hardware-free decisions in `core/session_log`; spec `bridge-sd-log`). Each boot path starts it with `sd_log::start(mode)` after the board bring-up.

- **The link task never waits for the log.** It offers every frame it sends and every frame the decoder accepts, and the decoder's counts at every poll, unconditionally; the producer encodes only while a file is open and sends each record to the 32 KiB message buffer with a zero timeout (`SEND_TIMEOUT_TICKS = 0`, pinned by a `static_assert`). A refused record is dropped and counted, and written as one records dropped event before the next record. Never give that send a timeout, never call the card, the file system or `board_i2c` from the link task, and never measure the command interval again: `robot_link::takeLongestCommandIntervalMs()` is the one measurement.
- **The writer task** (`sd-log`, priority 1, on core 0, so it shares no core with the link and UDP tasks; WiFi's and lwIP's tasks on core 0 preempt it) drains the buffer into a 4 KiB DMA-capable staging block, writes at 4 KiB or 1 s, syncs every 2 s and rolls to the next file before 64 MiB. It never takes the link spinlock; the screen reads a briefly locked copy of its view. The SDMMC driver blocks on a semaphore during DMA, so the task yields while the card is busy.
- **Card detect** is a build setting (`SD_CARD_DETECT`, off): V1 cannot be told from V2 in firmware. The writer reads EXIO3 only through `board_i2c::expanderReadInputs`, never configures or writes the expander, and treats any error as unknown and probes.
- **The card is untrusted too:** never format, repair, overwrite or delete; open files create-new; a failure to start a file is Full, CardError or NoCard by the same rule as a failed write, and a card in Full or CardError is not mounted again until it has been removed.
- The log's state is shown on the link page and the setup screen and as a header mark, never in the status strip.

## Untrusted input and output

Every byte that arrives from outside the board is untrusted: link and USB frames, serial keys, portal requests, WiFi drive datagrams.

- **Decode, then validate in `core/`.** `core/protocol` checks framing (version, length, CRC) and discards what fails; the meaning is then checked against allow-lists in core before anything acts on it: enum and index ranges (mode, gait, gesture, joint), calibration guards (`link_receiver`, `joint_calibration::clampJoint`), command ranges (`body::clampCommand`).
- **Reject, or clamp visibly; never repair silently.** A value outside a defined set (unknown mode, joint index, portal field) is rejected. Clamping is reserved for physical ranges where it is the safety rule (stick deflection, joint travel), and is reported: a clamped calibration set comes back as `CalibrationResult::Clamped`, so the front-end shows what was applied.
- **Rejections do not echo the input.** Portal handlers answer `400` with a fixed message; the robot's console reports rejections once per event with values it parsed, never raw bytes.
- **Encode output for its context.** Debug text on the robot's USB port stays printable ASCII (it shares the port with frames). The portal builds JSON from internal values only, and its page sets text with `textContent`, never `innerHTML`. CSV exports and `calibration_defaults.cpp` are written from parsed numbers in a fixed format.
- **Parse as data.** Frames are fixed little-endian layouts read field by field; portal arguments are parsed to numbers and checked. Nothing untrusted becomes code, a format string or a file path.
- **Test the boundary.** Host tests show that invalid frames and out-of-range values are rejected or reported clamped (`test_protocol`, `test_link_receiver`, `test_calibration_guards`); add one when a new input appears. *Known gap*: the portal's argument checks (`/api/joint`, `/api/mode`) live in the adapter (`setup_mode.cpp`) and have no host test; moving their parsing into `core/setup` would make them testable.

## State and constants

- **Mode-dependent behaviour is an explicit state machine:** one `enum class`, one transition function with its guards. Examples are `body::Mode` with `resolveMode()`, `gamepad_mapping::ModeState` with `next()` (the only writer is `applyModeEvent()`; its Go port in `desktop/handheld/internal/padmap` has the same states and transition function), and protection's latched-fault bitmask.
- **No flags that duplicate a state**, and no timestamp, counter or sentinel standing for one; no state written from outside its transition function (`REVIEW.md`: implicit state machine).
- The desktop calibrator's Go code follows the same rule in its Go form (a named integer type with `iota` constants and one transition function), stated in `desktop/CLAUDE.md` (*Explicit state*).
- **No fallback into another mode:** a branch on a mode is a `switch` naming every enumerator, without `default:` (`-Wswitch` is fatal in Spooder's sources, so a new enumerator fails the build). A C mirror of a C++ enum converts through one exhaustive `switch`, each value pinned with `static_assert`, never a cast. Code after such a `switch`, reachable only from an out-of-range value, aborts (or, where stopping is the safe answer, stops) instead of returning another mode's answer. Example: the bridge's `toBootMode()`, `relays()` and `app_main`.
- **Hardware constants are named:** pins come from `servo2040::*`; limits come from `config.h`/`power_limits.h`. Tunable rates are `constexpr` in the module that owns them.
- **Safety limits are configuration, not code:**
  - `power_limits.h` is required at build time;
  - `config.h` checks order and range with `static_assert`;
  - never add a default that would let the firmware build without deliberate limits.

## Failures

- **Hardware set-up failure** (for example, `servo_output::setup()` can't claim PIO or DMA): report, show it on the LEDs, and never move.
- **A low pack:** judged only by `core/protection/battery_guard`, from the pack voltage `power_monitor` measures, never by a front-end or the bridge, so a robot on USB or with a lost link stays protected. Without the divider configured it is off and says so; it never cuts output itself, it latches the Sleep-forcing `LOW_BATTERY` and gates the start.
- **Out-of-range supply:** handled only by `core/protection`, and never bypassed. Code that could switch servo output on must go through `BenchBoard` and its hooks to `servo_output`, which honours the inhibit and, after `forceOff()`, refuses everything until restart.
- **Invalid IK targets** are rejected before they're recorded, and reported once (`newlyRejected`).
- **Reporting:** debug output on USB stdio, plus the status LEDs. No `printf` in hot paths beyond the once-per-second report and once-per-event messages.

## Verification

- **Gates:** `mise run lint` (clang-format over Spooder's own C++, clang-tidy on `core/`); `mise run test`; `mise run build` with limits configured, with and without `--serial`; `mise run build-bridge`. Warnings in Spooder's own sources (`core/`, `firmware/servo2040/src/`, `firmware/bridge/main/`, `test/`) fail all three; fix them in the code, never with `-Wno-…`, and suppress an SDK header's warning only at its include (`firmware/bridge/main/lovyangfx_include.h`). `mise run build` also fails when the robot image exceeds its flash or static RAM budget (`firmware/servo2040/scripts/image_budget.py`). No clang-tidy finding without a fix or a `NOLINTNEXTLINE(check)` with its reason.
- **Logic tests** live with `core/`. Each bug fix there gets a regression test that fails without the fix, at the boundary where the failure lives (core logic, the protocol, an adapter's mapping), not only end to end.
- **Place tests at the smallest boundary that proves the behaviour**: rules and state machines in `core/` host tests; wiring across the tick in `test_robot_tick`; the real link and session end to end against the virtual robot (`mise run e2e`), kept to a few journeys.
- **Deterministic tests:** time is passed in (`nowMs`), never read from a clock in `core/`; no network, no test-order dependence, no shared mutable fixtures between tests.
- **New gates in existing code**: when a new mandatory check is added that the code does not yet pass (for example clang-tidy or `govulncheck`), commit a machine-readable baseline of today's violations next to its configuration, fail on anything not in it, and let it only shrink. Security gates must reach an empty baseline; hygiene gates may keep one. Record the baseline's owner and target in the change that adds it.
- **Hardware behaviour** is checked with the `spooder-hardware-check` skill.

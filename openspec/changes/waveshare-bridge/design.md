# Design

## Context

See proposal.md (Why). Today the bridge (`firmware/bridge/`) has three boot paths chosen once in `app_main` (`main/main.c`, decision in `core/wifi_drive/drive_mode`): Bluetooth drive (BTstack and Bluepad32, then Arduino's `setup()`/`loop()` in `main/bridge.cpp`), WiFi drive (`main/wifi_drive.cpp`) and setup mode (`main/setup_mode.cpp`). `robot_link` (`main/link.*`) sends a command frame every 20 ms, samples the GPIO35 e-stop toggle and decodes the robot's frames; the stop the frames carry is `handheld_controller::commandStop(mode, controller, toggle)`. GPIO32 is the drive mode switch, sampled while running for the `SWITCH MOVED: RESTART` notice.

The build takes ESP-IDF's components from the pinned Bluepad32 template (`external/bluepad32-template`, 5.0.0-beta0): the Arduino core (`components/arduino`, arduino-esp32 3.3.12 at commit 94afccf), Bluepad32, `bluepad32_arduino` and BTstack (`external/btstack`), with the pioarduino platform release 55.03.31-2 (ESP-IDF 5.5) and LovyanGFX 1.2.32 from `external/LovyanGFX`. `dependencies.lock` pins the Arduino core's managed components for target `esp32`.

Who uses `core/gamepad_mapping` (checked with `git grep`):
- `gamepad_mapping::Desired`, `toCommand` and `START_GAIT`: `core/wifi_drive/handheld_controller`, `core/setup/portal_controller`, `core/status/status_screen`, the bridge's `link.cpp`, `tools/virtual-robot` (`sim.cpp`, `wifi_bridge.cpp`), `tools/bridge-screenshots`.
- The mapping itself (`Mapper`, `update`, `next`, `stickToVector`): only `bridge.cpp` in firmware, but it is the C++ side of `test/golden/gamepad_mapping.txt` (`test/test_gamepad_mapping_golden`), against which the handheld's Go port (`desktop/handheld/internal/padmap`) is tested, and the handheld-controller spec's input mapping cites gamepad-control's input mapping, stick modes and dead zone.
- `rumble`: only `bridge.cpp` and `test/test_rumble`; `desktop/handheld/internal/feedback` cites it in comments only.

Board facts for the Waveshare ESP32-S3-Touch-LCD-3.5 come from the user's notes (HESTORE listing, Waveshare's wiki and pinout image), checked against the Rev 2.0 schematic's GPIO table and Waveshare's example code (`waveshareteam/ESP32-S3-Touch-LCD-3.5`, `08_gfx_helloworld`, `02_axp2101_example`):
- ESP32-S3R8 (8 MB octal PSRAM by Espressif's part naming), 16 MB flash, USB-C on the chip's own USB (GPIO19/20).
- Panel: 3.5" IPS 320×480 (ST7796) on SPI: MOSI GPIO1, MISO GPIO2, DC GPIO3, SCLK GPIO5, backlight GPIO6 (driving a low-side MOSFET, active high); CS is tied to ground through 10 kΩ (always selected); reset is TCA9554 EXIO1, shared with the touch controller's reset. Waveshare's example drives it as `Arduino_ST7796` with colour inversion on, rotation 0, and resets it through the TCA9554 (address 0x20) before `begin()`.
- One I²C bus on GPIO7 (SCL) and GPIO8 (SDA), also on J8: AXP2101, TCA9554, touch (FT6336 per the listing), ES8311 codec, PCF85063 RTC, QMI8658 IMU, camera SCCB.
- TCA9554 expander (interrupt on GPIO4): EXIO0 camera power-down, EXIO1 LCD and touch reset, EXIO2 touch interrupt, EXIO3 SD card-detect and IMU INT1, EXIO4 RTC interrupt, EXIO5 AXP2101 IRQ, EXIO6 the PWR button's state (SYS_OUT), EXIO7 the amplifier enable.
- AXP2101: DCDC1 makes VCC3V3, which feeds the ESP32-S3 and the panel; ALDO1, ALDO2, BLDO1 and BLDO2 feed the camera rails; VBUS (from USB-C through ferrite L9, and from J8's 5 V pin) and an MX1.25 battery feed VSYS; PWRON is the PWR button and J8; PWROK drives ESP_EN.
- TF slot: SD_CLK GPIO11, SD_CMD GPIO10, SD_D0 GPIO9 (also on J8 as ESP_SCLK, ESP_MOSI and ESP_MISO), card-detect EXIO3. I²S codec on GPIO12–16.
- J8: 2×16 female header, 2.54 mm, carrying 5 V (VBUS), BAT, GND, 3V3, USB D−/D+, GPIO0, 7–11, 17, 18, 21, 38–42, 45–48, UART0 TXD/RXD (GPIO43/44), RST (ESP_EN) and PWR (PWRON). GPIO17 and GPIO18 are used on the board only by the camera connector (CAM_VSYNC, CAM_HREF), with no camera fitted.
- Buttons RESET, BOOT (GPIO0) and PWR. Size 92.44 × 61 × 11.5 mm, four M2 mounting holes (positions in Waveshare's 2D drawing).
- Two board revisions, V1 and V2 (V2 adds the TF card-detect, battery reverse protection, a PWR pull-up and a 4-layer PCB); Waveshare states the same firmware runs on both.

Where these disagree with the user's notes, see "Contradictions with the notes" below. Facts that neither source settles are on-board tasks (group 8).

## Goals / Non-Goals

**Goals:** the bridge's WiFi drive and setup mode on the Waveshare board with the same behaviour as v1 apart from the removals; a build that no longer depends on the Bluepad32 template; every removal complete across code, tests, tools, docs and skills.

**Non-goals:** touch input (the brief makes it optional; no pin is needed for it, so it can come later without hardware change); the TF slot (`bridge-sd-log`); the IMU, RTC, audio and battery charger; an e-stop control on the portal (open question Q2); a protocol change; the electronics mount (`electronics-mount-v2`); renaming `core/gamepad_mapping` or `core/wifi_drive/drive_mode` (no renames without need).

## Decisions

### D1. Two delivery stages in one change

Stage 1 (task groups 1–3) removes Bluetooth drive, rumble, the switch and the GPIO35 e-stop on the T-Display, with the existing build reduced to the template's Arduino component. It is board-independent, needs no hardware, and is checked by the build and host gates alone (task 3.3), so it can merge alone. The T-Display is a board the finished change no longer supports, so its on-board exercise (task 3.4) is optional: run if a T-Display is at hand, otherwise skipped, and never a gate for stage 1 or for the change. Stage 2 (groups 4–9) moves to the new board and build, lays the screen out for 480×320, and finishes the docs and on-board checks. The proposal records how stage 1 splits off as its own change if the delivery workflow needs it. Alternative considered: one big delivery; rejected because stage 2's last tasks wait on a board in hand, and stage 1 alone already shrinks the bridge and settles the spec removals.

### D2. The gamepad mapping stays in `core/`, its Bluetooth parts go

`core/gamepad_mapping/rumble.*`, `test/test_rumble` and their entries in the native test env go. `gamepad_mapping.*` stays unchanged: its desired state and `toCommand` serve every remaining boot path, and its mapping keeps the golden contract with the handheld's Go port. The spec keeps Stick modes, Input mapping, Stick dead zone and Gesture layer, reworded as "the gamepad mapping" (the reference the handheld follows), and removes Supported controllers, Controller connection, Bridge emergency-stop button and Rumble feedback. The `static_assert`s that pin the mapping's button bits to Bluepad32's go with `bridge.cpp`; the bit values stay as they are (the golden file and the Go port use them).

Alternative considered: move the mapping requirements into handheld-controller and delete the C++ mapping, leaving the Go port as the only implementation and the golden file a Go-only test. Rejected for this change: it rewrites handheld-controller's input mapping requirement, which `handheld-observations` (open) and `handheld-session-log` (proposed in parallel) also touch, and it gives up the two-implementation cross-check. Open question Q1.

### D3. The boot mode keeps one type with two values

`drive_mode::Mode` becomes `{ Wifi, Setup }`, WiFi first so a zero-initialised value is WiFi drive; `select(setupRequested)` returns `Setup` or `Wifi`. `Notice`, `NOTICE_MS`, `update()`, `drive_switch_closed()` and the GPIO32 configuration in `bridge_boot_mode_select` go, and `test/test_drive_mode` shrinks to the decision. The C mirror keeps `BRIDGE_BOOT_WIFI` and `BRIDGE_BOOT_SETUP`, pinned by `static_assert`, and `app_main`, `relays()` and `syncsCalibration()` stay exhaustive switches without `default:` (bridge-build: every bridge boot mode has exactly one boot path). The brief lists `core/wifi_drive/drive_mode` for removal; only its switch half goes, because the boot-mode type is what that requirement and `commandStop` rely on. Alternative considered: a bare `bool setupRequested` through the bridge; rejected because it reintroduces the implicit two-way branching the explicit-state rule removed. Open question Q3.

### D4. The emergency stop without GPIO35

`handheld_controller::commandStop(mode, controller)`: in `Wifi` the handheld's flag (kept through a lapse, as now), in `Setup` false, exhaustive switch. `robot_link` loses `ESTOP_PIN`, `sampleEmergencyStop()` and the toggle state; `Status::emergencyStop` stays "the stop the frames carry", computed only in `commandedStop()`. The virtual robot's WiFi bridge calls the same rule without `gpioStop`, and its `estop` command is refused while the virtual bridge runs (the simulated UART bridge keeps its `estop`, which models a generic bridge for the desktop's end-to-end tests). In setup mode the portal's `/api/state` drops its `estop` field and the page shows its e-stop banner from the robot's latched emergency-stop fault alone (it already ORs that bit in); the setup screen's e-stop line shows `E-STOP` while fresh telemetry reports that fault.

Stage 1 can merge before `electronics-mount-v2`'s servo power switch is fitted, so the removal does not rely on it. With the GPIO35 button gone, the stops left are: the handheld's e-stop in WiFi drive, the portal's Sleep in setup mode, the USB link's e-stop, the robot's own protection, and the battery's XT60 plug, which the v1 mount keeps reachable with the cover on (electronics-mount: the XT60 socket's mating face is reachable from outside). The user decided to drop the bridge e-stop with the board change (2026-11-30); whether the portal gains an e-stop control stays Q2.

### D5. Bluetooth leaves the build in stage 1

`main.c` keeps only the two boot paths (no BTstack or Bluepad32 includes, no `goto`); `bridge.cpp` goes; `wifi_drive_start` and `setup_mode_start` lose `esp_bt_controller_mem_release`. `firmware/bridge/CMakeLists.txt` drops `BTSTACK_ROOT`, the BTstack project include and the template's `components` directory, listing only `${BP32_TEMPLATE}/components/arduino` and LovyanGFX as extra components (ESP-IDF builds every component it finds, so Bluepad32 must not be on the path once Bluetooth is off). `main/CMakeLists.txt` drops `bridge.cpp` and `rumble.cpp` (`gamepad_mapping.cpp` stays listed: it defines `toCommand`) and the `bluepad32`, `bluepad32_arduino`, `btstack` and `bt` requirements. `sdkconfig.defaults` loses the BTDM, Bluepad32 and BTstack options and sets `CONFIG_BT_ENABLED=n`; `CONFIG_ESP_WIFI_IRAM_OPT=n` and `..._RX_IRAM_OPT=n` existed only because Bluetooth shared IRAM, and return to ESP-IDF's defaults once the link is shown to fit (image-size check). Console output already uses `printf` in the two remaining paths.

### D6. The build in stage 2: plain ESP-IDF with the Arduino core as a component

- The Arduino core becomes the project's own submodule, `external/arduino-esp32`, at the tag of the version the template carries today (3.3.12; task 4.1 checks that the tag resolves to commit 94afccf, or records the difference), so stage 2 changes the board, not the Arduino version. The `bluepad32-template` submodule is removed (`.gitmodules`, `mise run setup`).
- `platformio.ini`: the same pioarduino platform URL (55.03.31-2); one environment, `waveshare-s3-lcd35`, on `board = esp32-s3-devkitc-1` with `board_build.flash_size = 16MB`, `board_upload.flash_size = 16MB`, `board_build.flash_mode = qio`, the partitions file and the two extra scripts as now; the `embed_txtfiles` lines stay while the Arduino component's managed components need them.
- `sdkconfig.defaults` (target ESP32-S3): `CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`, `CONFIG_SPIRAM=y`, `CONFIG_SPIRAM_MODE_OCT=y`, `CONFIG_ESP_CONSOLE_USB_SERIAL_JTAG=y`, `CONFIG_BT_ENABLED=n`, and the existing Arduino, FreeRTOS, lwIP and partition options. The generated `sdkconfig.waveshare-s3-lcd35` stays git-ignored (as `sdkconfig.*` is today).
- `dependencies.lock` is regenerated for target `esp32s3` and committed; no version in it changes except as the target requires.
- `mise.toml`: `build-bridge` and `upload-bridge` as now; `upload-bridge` and `monitor-bridge` take `BRIDGE_PORT`, and when it is unset resolve the one `/dev/serial/by-id/usb-Espressif*` device, failing when there is none or more than one, instead of a fixed `/dev/ttyACM0` that could be the Servo 2040. The choice is a pure function in `firmware/bridge/scripts/bridge_port.py` over the directory listing and `BRIDGE_PORT`, called by both tasks and host-tested by `mise run test-bridge-build` with injected listings (none, one, several Espressif devices, a Servo 2040 alone, `BRIDGE_PORT` set). `tools/sbom.py` reads the bridge's submodules from `firmware/bridge/CMakeLists.txt`, so it follows the new submodule; its test and `mise run sbom` confirm it. CI's cache key keeps hashing `platformio.ini` and `dependencies.lock`.

Alternative considered: Arduino as a managed component from the ESP component registry; rejected because the project pins SDKs as submodules at fixed tags (root `CLAUDE.md`, dependency rule), and the registry copy would add a second pinning mechanism. Alternative considered: drop Arduino and use ESP-IDF's own WiFi, HTTP and UART drivers; rejected as a rewrite of WiFi drive and setup mode outside this change's scope.

### D7. Partition table and checks for 16 MB

`partitions.csv`: `nvs` 0x9000/0x6000, `phy_init` 0xF000/0x1000, `factory` 0x10000/0x600000 (6 MB, about four times today's image), `coredump` 0x610000/0x10000; the remaining 9.9 MB stay unallocated for later use (none planned: `bridge-sd-log` writes to the TF card). The image-size check (`scripts/image_size.py`) is board-independent and keeps its tests; its comments and `CLAUDE.md` lose the 4 MB wording.

The new configuration check (bridge-build: the built configuration is the board's) is a pure function over the build's `config/sdkconfig.json` in `scripts/`, called from `check_image_size.py`'s post action (always built, a dependency of `upload` and `erase_upload`), with a host test beside `test_image_size.py` that `mise run test-bridge-build` runs. It reads the build's own configuration rather than `sdkconfig.defaults`, because a generated `sdkconfig.<env>` silently overrides the defaults (`firmware/bridge/CLAUDE.md`).

### D8. Pins and peripherals on the Waveshare board

| Function | Pins | Notes |
|---|---|---|
| Robot link, UART1 | TX GPIO17, RX GPIO18 (J8, the pins Waveshare's image numbers 16 and 18) | `Serial1.begin(115200, SERIAL_8N1, 18, 17)`; RX pull-up enabled. Free on the board apart from the unfitted camera connector. Not GPIO43/44 (UART0, ROM boot log). |
| Panel, ST7796 | SPI2: SCLK 5, MOSI 1, MISO 2 (unused, not readable), DC 3, CS none (tied low); reset TCA9554 EXIO1; backlight GPIO6 (PWM, active high) | 320×480 native, rotated to landscape 480×320 with LovyanGFX 1.2.32's `Panel_ST7796`; colour inversion on as in Waveshare's example; orientation and colours confirmed on the board. Write clock 40 MHz as now, raised only after an on-board check. |
| Board I²C | SCL GPIO7, SDA GPIO8 | One owner, `board_i2c` (D12), on ESP-IDF's I²C master driver: the AXP2101 and the TCA9554 at start-up (D11), later the TF card-detect input for `bridge-sd-log`; nothing else on the bus is driven. |
| Setup and page button | BOOT, GPIO0 | Read during the logo and after; never at reset (strapping pin). Same `setup_entry` and `page_button` logic. |
| Console | USB-Serial-JTAG on the USB-C port | `printf`; output before a host opens the port is lost, so `monitor-bridge` is opened before resetting. |
| Power | J8 5 V (VBUS) pin, GND on J8 | The same net as USB-C VBUS through a ferrite bead (L9): D3 is a TVS to ground, not a series diode (see Contradictions). |
| Unused | touch, codec and amplifier (GPIO12–16, EXIO7), camera, IMU, RTC, TF (GPIO9–11, EXIO3), GPIO19/20 (USB), J8's other GPIOs | Left to their board functions; TF is `bridge-sd-log`'s, so J8's GPIO9–11 pins stay unwired. |

The pin numbers stay named constants in the adapters (`link.cpp`, `display.cpp`, the board bring-up adapter, `wifi_drive.cpp`, `setup_mode.cpp`), with the start-up log naming the link pins (`Robot link: UART1 17/18`).

### D9. The 480×320 layout

The screen keeps its structure (header, body, status strip, page marker; three pages; the setup screen's text beside the QR code) and its Blackfyre palette and fonts' faces; only sizes change. `core/status/status_screen`'s width constants (`TEXT_CHARS`, `STRIP_LINE_CHARS`, `HEADER_CONTROLLER_CHARS`, `LINE_CHARS`, `SETUP_LINE_CHARS`, `SETUP_TEXT_WIDTH_PX`) and `screen_draw`'s regions (`WIDTH`, `HEIGHT`, `HEADER`, `BODY`, `STRIP`, `MARKER`, its `static_assert` that the regions fill the screen) are set for 480×320; `scripts/make_fonts.py` generates the four smooth fonts at the sizes the layout needs; `logo.h` is regenerated for the larger panel; the QR code is drawn at a module size that gives at least 200 px with its quiet zone.

The spec's text-fit check (status-display: screen layout on the 3.5-inch panel) needs the fonts' real advance widths, which only LovyanGFX has on the host. `tools/bridge-screenshots` gains a check mode that composes every page with the longest texts each field can hold (all faults, the source state, widest values, the longest network name and password) and fails when a text's `textWidth` exceeds its field; the same check fails when the setup screen's QR code, with its quiet zone, is drawn smaller than 200 px square, measured from the bounds the setup screen's drawing reports. `mise run test` runs it as a new step, `test-bridge-screen`. Alternative considered: character counts against a fixed advance in a `core/` test; rejected because Archivo is proportional, so a count does not bound the width.

The region sprite stays in internal RAM while it fits (the largest region at 480 px wide and 16 bits per pixel); otherwise it moves to PSRAM, which LovyanGFX sprites support, and the redraw time is checked on the board against the 250 ms refresh.

A larger panel and a PSRAM sprite could stall the link task (status-display: the display does not delay control). `robot_link` therefore records the longest interval between consecutive command frames since its last report, and the console's outcome-count line every 10 s prints it; on the board (task 8.3), with every page redrawn in full and the handheld driving, it stays at 20 ms plus one tick of the FreeRTOS scheduler (21 ms at the default 1 kHz tick) or less. The measurement is a few lines in the link task and prints nothing from it (the outcome-count line is printed by the drive task).

### D10. What the status screen loses

`status_screen::Inputs` loses `gamepadConnected`, `gamepadBattery`, `driveMode` and `switchNotice`; `batteryPercent`, `SWITCH_NOTICE` and the Bluetooth-drive branches of the header, drive and link pages go; the header's controller field and the link page show the handheld always; the drive page shows the stride mode alone. `display::update` and `Drive` lose the matching fields. `test/test_status_screen` drops the gamepad, battery and switch-notice cases and keeps the WiFi drive ones.

```mermaid
flowchart TD
  A[app_main] --> B{RTC magic and software restart?}
  B -- yes --> S[setup mode: setup network, portal]
  B -- no --> W[WiFi drive: drive network, UDP task]
  W -- BOOT held 1 s during logo --> R[restart with RTC magic]
  S -- portal Exit or reset --> A
  R --> A
```

### D11. Board bring-up: the AXP2101 and the TCA9554

A small adapter in `firmware/bridge/main/` (`board_power`) runs in both boot paths right after `robot_link::start` and before the display and WiFi, through the shared I²C adapter `board_i2c` (D12), which it starts (bridge-board: board bring-up at start-up). The link starts first because it needs no I²C and its frames must flow throughout start-up: with a stuck bus, every transfer runs to its 50 ms timeout (about a dozen transactions, under 1 s with the reset pulse), which would otherwise be a command gap; the link task never calls the adapter, so it keeps its 20 ms schedule while the bring-up runs at a lower priority. The steps:
1. **AXP2101.** Keep DCDC1 at 3.3 V (it powers the chip and the panel, and is on from power-up); set the VBUS input limits for the 5 V feed (the VBUS current limit raised from its default so WiFi and the panel do not brown out VSYS; the VBUS voltage floor); switch off the camera rails (ALDO1, ALDO2, BLDO1, BLDO2), which nothing uses; leave the charger to the PMIC's defaults (no battery is planned) unless the on-board checks show otherwise. Each write is read back; a failure is printed on the console and shown in the start-up log, and the bridge carries on (the chip runs on DCDC1's power-up default), since the robot link must not depend on it.
2. **TCA9554** (address 0x20). Through `board_i2c`'s expander functions: EXIO1 made an output, pulsed low then high (Waveshare's example: 10 ms high, 10 ms low, 200 ms settle) to reset the panel and the touch controller; every other pin left an input.
3. Then the display, as today.

The sequence, the register values (named constants with their source, the AXP2101 datasheet and Waveshare's example, in a comment), the read-back comparison and the continue-on-failure rule live in hardware-free `core/board/power_bringup.{h,cpp}`, which runs the steps against an injected bus (function pointers for a PMU register read and write, the expander's configure and masked output write, and a delay) and returns each step's outcome (ok, transfer error with its code, or read-back mismatch with register, written and read values). `board_power` binds the bus to `board_i2c` and `vTaskDelay`, and prints and logs the outcomes. `test/test_power_bringup` drives it with a fake bus: the writes and read-backs in the expected order with the expected values (spelled out in the test from the datasheet's register addresses), the reset pulse through the masked output write only, a failing write reported while later steps run, a mismatched read-back reported with its values, and an all-timeout bus reporting every step. The writes go straight to the registers through `board_i2c`, a few lines each, rather than adding XPowersLib and a TCA9554 library as dependencies (root `CLAUDE.md`: no dependency for what a few lines do). The schematic shows that the panel runs on DCDC1, which is on at power-up, so the AXP2101 step is not what makes the panel work; it comes first so that the input limits apply before WiFi and the backlight draw their current. Alternative considered: XPowersLib, as Waveshare's example uses; rejected as a new pinned dependency for about ten register writes.

### D12. The shared I²C adapter (`board_i2c`), published for `bridge-sd-log`

The board has one I²C bus (GPIO7/8) carrying the AXP2101, the TCA9554 and devices the bridge leaves alone. `bridge-sd-log` reads the TF card-detect contact through the TCA9554 (EXIO3) from its writer task, while this change uses the same expander for the panel reset. So the bus gets one owner, one lock and one interface, defined here and used as is by `bridge-sd-log`.

**Owner and driver.** `firmware/bridge/main/board_i2c.{h,cpp}`, owned by this change. It owns `I2C_NUM_0` on SCL GPIO7 and SDA GPIO8 through ESP-IDF's I²C master driver (`driver/i2c_master.h`: `i2c_new_master_bus`, `i2c_master_bus_add_device`, `i2c_master_transmit`, `i2c_master_transmit_receive`), at 100 kHz (Waveshare's examples run the bus at Arduino's default 100 kHz; nothing here needs more), with the internal pull-ups enabled beside the board's. Nothing in the bridge calls Arduino's `Wire`: both would claim the same controller, and the bridge's sources are checked for it (task 6.3). ESP-IDF's driver rather than `Wire` because it gives each transfer its own timeout, returns an `esp_err_t` the caller can act on, is safe to call from any task, and is what `bridge-sd-log`'s design already builds on; `Wire` is a single global object whose use from several tasks has no documented contract in the bridge.

**Lock.** One FreeRTOS mutex, created by `start()`, held for every transaction the adapter issues (each AXP2101 register access, each expander register access including the whole read-modify-write of the output register) and for nothing else: never across a delay, a log line or another bus. Every function takes a `timeoutMs` for the mutex and returns `ESP_ERR_TIMEOUT` instead of waiting longer; each transfer has a 50 ms driver timeout. The robot link task never calls the adapter, so I²C can never delay a command frame.

**Interface** (namespace `board_i2c`; all functions return `esp_err_t`; none may be called before `start()` has succeeded):

| Function | Who calls it | What it does |
|---|---|---|
| `start()` | `board_power`, after `robot_link::start` in each boot path, once | Creates the bus, the AXP2101 (0x34) and TCA9554 (0x20) devices and the mutex; reads the expander's output register and seeds the adapter's `expander_output::State` with it (`seed`). A second call does nothing and returns `ESP_OK`. |
| `pmuRead(uint8_t reg, uint8_t &value, uint32_t timeoutMs)`, `pmuWrite(uint8_t reg, uint8_t value, uint32_t timeoutMs)` | `board_power` only | One AXP2101 register, under the lock. |
| `expanderConfigure(uint8_t outputMask, uint32_t timeoutMs)` | `board_power` only, at start-up | Makes the pins in `outputMask` outputs and every other pin an input (configuration register 0x03). Only the bring-up sets directions. |
| `expanderWriteOutputs(uint8_t mask, uint8_t levels, uint32_t timeoutMs)` | the owner of each output pin | Under the lock, calls `expander_output::State::write(mask, levels, transmit, &ctx)` with a transmit callback that writes the candidate to the output register (0x01) through the real `i2c_master_transmit` and keeps its `esp_err_t` in `ctx`; returns that error. The state commits the candidate only when the transmit reported success, so callers owning different pins never undo each other's levels, and after a failed write the next write is computed from the last value the TCA9554 accepted. |
| `expanderReadInputs(uint8_t &levels, uint32_t timeoutMs)` | any task | Reads the input port register (0x00) under the lock. |

**Pin ownership** (named constants in `board_i2c.h`, each a one-bit mask): `EXIO_LCD_RESET` (EXIO1, output, `board_power` and the display bring-up), `EXIO_SD_DETECT` (EXIO3, input, `bridge-sd-log`; on V1 the pin has no card-detect contact, which `bridge-sd-log` handles); the other six pins stay inputs and unused. A `static_assert` that the output pins and the input pins named by their owners do not overlap fails the bridge build if a pin is given to two owners.

**The cache-commit helper.** The read-modify-write and its commit rule live in one hardware-free place that both the firmware and the host test use, `core/board/expander_output.{h,cpp}` (core rules: `<stdint.h>` only, no SDK):
- `class State`, whose cached output value is a private member; the only ways to change it are `seed(uint8_t readBack)` (from `start()`'s read) and `write(...)`; `value()` reads it.
- `uint8_t candidate(uint8_t mask, uint8_t levels) const`: `(value & ~mask) | (levels & mask)`.
- `int write(uint8_t mask, uint8_t levels, Transmit transmit, void *ctx)`, where `Transmit` is `int (*)(void *ctx, uint8_t value)` returning a status code with `expander_output::OK` (0, equal to `ESP_OK`, asserted by a `static_assert` in `board_i2c.cpp`) meaning success: computes the candidate, calls `transmit` with it, commits it as the new value only when the status is `OK`, and returns the status unchanged. The production callback returns `i2c_master_transmit`'s `esp_err_t` as it is, so no Boolean conversion exists anywhere to get backwards.
- The EXIO pin masks (`EXIO_LCD_RESET`, `EXIO_SD_DETECT`) and the ownership `static_assert`.

`board_i2c::expanderWriteOutputs` holds a `State` and calls `write` with its callback around the real `i2c_master_transmit`; it never computes or stores the value itself. Because the value is private, `board_i2c.cpp` cannot assign it (a compile error), and a grep check (task 6.2) confirms the file has no output-value variable of its own: no `uint8_t` cache or `outputs` member beside the `State`, and no `|`/`&~` read-modify-write expression.

**Testing.** `test/test_expander_output` drives `State::write` with fake transports: a succeeding one (the value becomes the candidate, only the masked bits change, two owners' writes keep both levels); a failing one (the value is unchanged, and the next write with a succeeding transport is computed from the old value, so the bits of the failed write that were outside the new mask are not carried over); and one that records what it was asked to send (the transmitted byte equals the candidate). It also checks `seed` and that the owned masks do not overlap. The firmware side is the bridge build, the grep check, and a check that no bridge source includes `Wire.h` (task 6.3). The fake transports return status codes, not Booleans: `OK` (0) commits, and non-zero codes (`ESP_FAIL` -1, `ESP_ERR_TIMEOUT` 0x107 and 1) leave the value unchanged and are returned as they are; a test with a transport returning 1 catches a helper that treats non-zero as success.

Alternative considered: testing the commit rule in a model beside the adapter (round-one plan); rejected because the adapter could then assign its own cache before the transfer returns and still pass every check. Alternative considered: Arduino's `Wire` with a mutex of our own around it; rejected for the reasons above, and because `bridge-sd-log`'s writer would then depend on an Arduino object from an ESP-IDF task. Alternative considered: each user creating its own device handle on a bus handle exposed by the adapter; rejected because the TCA9554's output register is shared state, so its read-modify-write must sit in one place under one lock.

## Sequencing

- **Archive first.** The deltas here are written on the specs as they stand after these unarchived changes, all implemented in v1.0.0 with only on-board tasks open: `relay-pose-diagnostics`, `add-wifi-drive` (creates `wifi-drive`; modifies `setup-portal` and `status-display`), `firmware-build-identity`, `add-gestures`, `add-handheld-controller` (the virtual bridge requirement), `add-handheld-gesture-overlay`, `handheld-observations`, `handheld-network-check`, `handheld-start-screen`, `explicit-state-handheld`, `add-bench-simulation`, `body-stopped-telemetry`, `explicit-state-firmware` and `wave-default-gait`. Archiving them in that order in a scratch copy of `openspec/`, then this change, succeeded with every requirement and scenario carried over; against today's main specs, `openspec validate --strict` passes and reports, as information, the five deltas whose base requirements those changes add.
- **Their v1 on-board tasks.** Several of those open tasks check v1 hardware that this change removes: `add-wifi-drive` 6.1 (the GPIO32 switch, Bluetooth drive), `explicit-state-firmware` 4.1 (Bluetooth drive, GPIO35), `firmware-build-identity` 5.2 and `body-stopped-telemetry` 6.1 on the T-Display. They are run on the v1 boards before stage 1 merges, or closed as superseded (open question Q4).
- **`telemetry-v5`.** Independent: no protocol change here. The Link page and virtual bridge scenarios here state rates in terms of the protocol's telemetry rate, so they hold at 10 Hz and at 25 Hz. If both changes modify the Link page requirement, the second to archive rebases its delta on the other's text (the scenarios themselves need no new numbers).
- **`bridge-sd-log`** uses `board_i2c` (D12) exactly as defined here for its card-detect input; any change to that interface is made here and in `bridge-sd-log` together.
- **`low-battery-shutdown`.** If it adds a bridge-screen state, its status-display delta and layout follow whichever of the two lands second; stage 2's text-fit check covers its texts once they exist.
- **`bridge-sd-log`** builds on stage 2 (board, build, boot paths, layout).
- **`electronics-mount-v2`** needs the facts recorded by group 8: the board revision, the four M2 holes' positions (from Waveshare's 2D drawing, checked on the board), the 11.5 mm height with J8's mating plugs, which J8 pin is 5 V and which is BAT, and that J8's 5 V pin is the USB-C VBUS net (so the feed back-feeds a computer).
- **`handheld-session-log`, `handheld-observations`:** no requirement overlap (this change does not modify handheld-controller). The comment in `desktop/handheld/internal/feedback` that cites the removed rumble is updated here.

## Risks / Trade-offs

- [Bluepad32's components still on the component path break the stage 1 build once Bluetooth is off] → D5 lists only the Arduino component from the template; the build-bridge gate shows it.
- [The Arduino core 3.3.12 does not build for the ESP32-S3 with `CONFIG_BT_ENABLED=n` (BLE libraries pulled in by WiFi provisioning)] → selective compilation as today (`CONFIG_ARDUINO_SELECTIVE_*`); if a library still needs Bluetooth, exclude it the same way and record it in `sdkconfig.defaults`.
- [A generated `sdkconfig.<env>` from an earlier configuration wins over the defaults] → the new configuration check fails the build (D7).
- [`/dev/ttyACM0` is also the Servo 2040 on the same computer] → port resolution by the Espressif USB identity (D6).
- [USB-Serial-JTAG console output blocks or is lost without a host] → ESP-IDF drops console output when no host reads; nothing time-critical prints (the link task never prints); boot lines before the monitor opens are lost, so the monitor is opened first.
- [GPIO17 or GPIO18 does not carry the UART on the revision in hand] → on-board task 8.3; J8 has other free GPIOs (GPIO21, 38–42, 47, 48; not 45/46, strapping pins), and a change of pin is surfaced to the user with the reason before it is made.
- [5 V fed into J8's BAT pin instead of its 5 V pin, since the two sources number the header differently] → task 8.1 identifies the 5 V pin by continuity with USB-C VBUS on an unpowered board before any wire is connected.
- [The 5 V feed back-feeds a computer plugged into USB-C, since nothing on the board blocks it] → the 5 V feed is always disconnected before the USB-C port goes to a computer, as `electronics-mount-v2` requires; this rule does not depend on any measurement. Task 8.1 confirms the path with the board unpowered (continuity between J8's 5 V pin and the USB-C VBUS pin) and never powers J8 with a computer connected. A diode in the buck's feed does not prevent back-feed (it sits on the other side of the board's VBUS); preventing it needs a USB cable or adapter without VBUS, or a decision by the user.
- [The AXP2101 keeps the board off when 5 V appears, waiting for PWR, or switches it off on a VBUS dip] → task 8.1; the PMIC's power-on and power-off settings are then set in D11's step 1.
- [Removing the bridge e-stop removes a stop the operator could reach at the bridge in setup mode] → the robot's protection, the USB link's e-stop and the battery's XT60 plug remain, and the servo power switch once `electronics-mount-v2` is fitted; the portal's Sleep stops motion (D4). Q2 asks whether the portal should gain an e-stop control.
- [The board bring-up delays command frames when the I²C bus is stuck] → the link starts before the bring-up (D11); bridge-board's stuck-bus scenario and the longest-interval report (D9) check it.
- [Larger fonts and logo grow the image] → 6 MB factory partition and the image-size check's headroom report.

## Migration Plan

Stage 1: flash the T-Display with the stage 1 bridge; it starts WiFi drive at every power-up; the switch and GPIO35 button, if wired, do nothing. Stage 2: mount the Waveshare board, wire 5 V to J8's 5 V pin (identified in task 8.1) and the link to GPIO17 (TX) and GPIO18 (RX) with ground, all with Dupont jumpers on the 2.54 mm header, and flash it over USB-C (`mise run upload-bridge`) with the 5 V feed always disconnected while USB-C goes to a computer. The robot firmware is unchanged. Rollback: v1.0.0's bridge image on the T-Display.

## Open Questions

Decisions taken on a default and to be confirmed by the user (each would change specs or tasks if answered otherwise):

- **Q1. Where the gamepad mapping lives.** Default (D2): `core/gamepad_mapping` and gamepad-control's four mapping requirements stay, as the handheld's reference. Alternative: move them into handheld-controller and keep only the Go port. Either way, gamepad-control's Purpose ("How the gamepad bridge turns a Bluetooth gamepad's input…") is stale after archive; task 3.5 rewrites it in the main spec at archive time, since a delta cannot change a Purpose.
- **Q2. An e-stop in setup mode.** Default: none on the bridge; the portal shows the robot's e-stop fault. Alternative: an e-stop toggle on the portal, carried in the command frames (a setup-portal requirement and portal work).
- **Q3. The boot-mode type.** Default (D3): `drive_mode::Mode` reduced to two values, against the brief's "remove core/wifi_drive/drive_mode".
- **Q4. The open v1 on-board tasks** of the changes listed under Sequencing that exercise Bluetooth drive, the switch or GPIO35: run on the v1 boards before stage 1, or close as superseded.

Deferrable unknowns (answered on the board, group 8, without changing the specs or the approach):

- Which revision ships (V1 or V2, on the back label); HESTORE does not say.
- BOOT is GPIO0 with a pull-up; the USB-C port is the ESP32-S3's own USB-Serial-JTAG; the PSRAM is octal (boot log).
- Which J8 pin is 5 V and which is BAT (continuity with USB-C VBUS); the board starts from 5 V on J8 with no battery fitted; whether it powers on when 5 V appears or needs the PWR button; what PWR does with no battery; that J8's 5 V pin and the USB-C VBUS pin are one net (continuity on the unpowered board; D3 is a TVS, so the 5 V feed back-feeds a computer and is always disconnected first).
- GPIO17 and GPIO18 carry UART1 at 115200 in both directions.
- The panel's orientation in landscape (which rotation is upright with the board as mounted), its colours (inversion, RGB order), the backlight's polarity and the highest reliable SPI write clock.
- The four M2 holes' positions and the board's height with J8's plugs fitted, for `electronics-mount-v2`.
- The AXP2101 settings the board needs beyond D11's (power-on on VBUS, power-off key time, charger with no battery).
- Whether Waveshare's schematic, 2D/3D files and drawings may be copied into `hardware/` (licence), or only linked.

## Contradictions with the notes

- **J8 numbering.** The notes and Waveshare's pinout image give pin 1 as BAT and pin 2 as 5 V, with GPIO17 on pin 16 and GPIO18 on pin 18. The Rev 2.0 schematic's J8 symbol gives pin 1 as VBUS and pin 2 as VBAT, with IO17 on pin 15 and IO18 on pin 17: the same pairs of signals in each row, with the two columns swapped. The plan names the header's pins by signal (5 V, GPIO17, GPIO18, GND), never by number alone, and task 8.1 identifies the 5 V pin with a meter before wiring. A wrong pin would put 5 V on the battery input.
- **D3.** The notes say D3 sits between USB-C VBUS' and VBUS and might block back-feed. In the schematic, D3 is a bidirectional TVS from VBUS' to ground, and VBUS' joins VBUS through ferrite bead L9 only. Nothing blocks 5 V on J8 from reaching a computer's USB port. The on-board check is a continuity check on the unpowered board, and the 5 V feed is always disconnected before USB-C goes to a computer.
- **AXP2101 before the display.** The panel and the chip both run on DCDC1 (VCC3V3), which is on from power-up, and Waveshare's display example does not touch the AXP2101. Configuring it first is kept (D11), for the input limits and the unused rails, not because the panel needs it.
- **J8's GPIO9–11** are the TF card's lines (SD_D0, SD_CMD, SD_CLK), shown on J8 as ESP_MISO, ESP_MOSI and ESP_SCLK; the notes list them as plain GPIOs. They must stay unwired while the TF slot is used (`bridge-sd-log`).
- **Touch controller.** The notes name the FT6336; the schematic shows only an unnamed touch connector (`HXR35014C30_TOUCH`) on the shared I²C bus with its reset on EXIO1. Not used here, so it does not matter for this change.
- **Flash part.** The listing says W25Q128JVSIQ, the schematic XM25QH128: both 16 MB, so the configuration is unaffected.

- Terminology: other specs (usb-link, desktop-calibrator, pose-telemetry, the virtual robot's simulated bridge) still say "gamepad" for the bridge's controller. They describe the robot's view of a connected controller, which is unchanged, so they are left as they are.

## Implementation assumptions

Decisions taken during implementation where the artefacts left a detail open.

- **Group 1 lands before its consumers (task group 1).** Group 1 changes `core/` only, as `tasks.md` orders it. Until group 2's commit, the bridge firmware (`bridge.cpp`, `link.cpp`, `wifi_drive.cpp`, `display.cpp`), the virtual robot's `wifi_bridge` and `tools/bridge-screenshots` still call the removed `rumble`, `drive_mode::Mode::Bluetooth`, `Notice`, the three-argument `commandStop` and the gamepad and switch fields of `status_screen::Inputs`, so `mise run build-bridge`, `mise run virtual-robot`, `mise run e2e` and `mise run bridge-screenshots` do not build between the two commits on the delivery branch. That is acceptable only because stage 1 merges after task 3.3's gates. For the same reason, tasks 1.1's and 1.2's whole-repository `git grep`s still find the uses in `firmware/bridge/main/` and `spooder-hardware-check`'s rumble paragraph, which tasks 2.1–2.3 and 3.1 remove. In group 1 the greps were run over `core/ test/ desktop/ platformio.ini` and found nothing.
- **The setup screen's e-stop line while the link is down (task 1.4).** D4 says the line shows `E-STOP` while fresh telemetry reports the robot's emergency-stop fault. Without fresh telemetry the fault is unknown, so the line shows `E-stop: --` in the muted tone, the placeholder used for every absent robot value. It shows neither `E-STOP` nor `E-stop: off`.
- **Field names kept (task 1.4).** `status_screen::Header::gamepad` keeps its name, now commented as the controller field (the handheld's state). Renaming it would touch `display.cpp` and the screenshots for no change in behaviour. `LinkBody::gamepad`, which held only Bluetooth drive content, is removed.

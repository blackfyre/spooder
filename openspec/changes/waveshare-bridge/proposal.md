## Why

The bridge moves from the TTGO T-Display (ESP32, 240×135 screen, 4 MB flash, micro-USB) to the Waveshare ESP32-S3-Touch-LCD-3.5 (ESP32-S3R8, 3.5" 480×320 IPS panel with an ST7796 controller, 16 MB flash, 8 MB PSRAM, AXP2101 power management, USB-C, TF slot), which the user has ordered and around which the v2 electronics mount and the bridge's SD log are designed. The TrimUI handheld has replaced the Bluetooth gamepad, so Bluetooth drive, its drive mode switch and the bridge's own e-stop button go with the old board rather than being carried over to it.

## What Changes

- **New board.** The bridge firmware targets the Waveshare ESP32-S3-Touch-LCD-3.5 (V1 or V2 board revision; Waveshare states both run the same firmware): the robot link on UART1, GPIO17 (TX) and GPIO18 (RX) on the 2×16 2.54 mm header J8 (used on the board only by the unfitted camera connector; not GPIO43/44, where UART0 carries the ROM boot log), 5 V in on J8's 5 V (VBUS) pin, the ST7796 panel on the board's fixed SPI pins used landscape at 480×320, the BOOT button (GPIO0) as the setup and page button, the console on USB-Serial-JTAG (`/dev/ttyACM*`). At start-up the firmware configures the AXP2101 power manager and resets the panel through the TCA9554 I/O expander, both on the board's I²C bus. Touch, the IMU, the RTC, audio, the camera connector and the TF slot stay unused (the TF slot is `bridge-sd-log`'s). **BREAKING** for the hardware: the T-Display is no longer supported (v1.0.0 keeps it).
- **New build.** The bridge leaves the Bluepad32 template, which today also supplies ESP-IDF and the Arduino core: a plain ESP-IDF project with the Arduino core as a component, pinned (the same pioarduino platform release and Arduino core version as today, now as the project's own submodule), for the ESP32-S3 with 16 MB flash, octal PSRAM and the USB-Serial-JTAG console, with LovyanGFX 1.2.32 unchanged. A partition table for 16 MB. The build checks the configuration it built with (target, flash, PSRAM, console, no Bluetooth).
- **WiFi drive is the only drive mode.** **BREAKING:** Bluetooth drive, Bluepad32 and BTstack, the gamepad's rumble (`core/gamepad_mapping/rumble`) and the drive mode switch on GPIO32 with its restart notice are removed. A power-up without the setup request always starts WiFi drive.
- **No bridge e-stop button.** **BREAKING:** the GPIO35 toggle is removed. In WiFi drive the stop the command frames carry is the handheld's flag (kept through a lapse, as now); in setup mode the bridge carries none. The servo power switch (KCD4 rocker, `electronics-mount-v2`) cuts the servos at the robot, and the robot's protection, the handheld's e-stop and the USB link's e-stop are unchanged.
- **The gamepad mapping stays as the handheld's reference.** `core/gamepad_mapping` is not removed: its desired state and command encoding serve WiFi drive, setup mode, the screen and the virtual robot, and its mapping is the C++ side of `test/golden/gamepad_mapping.txt`, against which the handheld's Go port is tested and which the handheld-controller spec cites. The `gamepad-control` spec loses its Bluetooth requirements and keeps the mapping, no longer described as the bridge's (open question in the design).
- **Screen layout for 480×320.** The status pages, the start-up log and the setup screen are laid out for the larger panel: `core/status/status_screen`, `firmware/bridge/main/screen_draw` and `display`, the fonts, `tools/bridge-screenshots` and the screenshots in `docs/images/`.
- **Delivery in two stages** (recorded here rather than as separate changes):
  1. *Removals, on the T-Display.* Bluetooth drive, Bluepad32 calls, rumble, the switch and the GPIO35 e-stop go; WiFi drive becomes the only drive mode. Board-independent and checked by the build and host gates alone, so it is mergeable on its own with every gate green; an on-board run on a T-Display is optional (run it if one is at hand) and never blocks the change.
  2. *Board and build.* The Waveshare board, the new build environment without the Bluepad32 template, the pins and power bring-up, the 480×320 layout, the docs and the on-board checks. Needs a board in hand for its last tasks.
  If the delivery workflow requires one change per merge, stage 1 can be split off as its own change carrying the removal deltas (the `gamepad-control` removals and rewording, the `wifi-drive`, `virtual-robot` and boot-mode deltas, and the switch, gamepad and e-stop parts of `status-display` and `setup-portal`); the board deltas (`controller-link`, the board-configuration requirement, the BOOT button and the 480×320 layout) stay here. The design's task groups follow this cut.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `bridge-build`: the boot-mode requirement names two boot modes; a new requirement checks the built board configuration (ESP32-S3, 16 MB flash, octal PSRAM, USB-Serial-JTAG console, no Bluetooth).
- `controller-link`: the physical link on the bridge moves to GPIO17 (TX) and GPIO18 (RX) on the board's J8 header.
- `gamepad-control`: Supported controllers, Controller connection, Bridge emergency-stop button and Rumble feedback are removed; Stick modes, Input mapping, Stick dead zone and Gesture layer describe the shared mapping rather than the bridge.
- `setup-portal`: setup mode entered with the BOOT button from WiFi drive and left into WiFi drive; no Bluetooth at all; setup mode's safety without a bridge e-stop button.
- `status-display`: no gamepad or stick mode on the pages; the drive mode switch notice is removed; the emergency stop shown is the handheld's; the BOOT button pages; the screen fills the 480×320 panel.
- `wifi-drive`: the drive mode switch is removed and WiFi drive starts at every power-up; the emergency stop in WiFi drive is the handheld's flag alone.
- `virtual-robot`: the virtual bridge's `estop` command no longer stands for a GPIO35 button.

## Impact

- `firmware/bridge/`: a board bring-up adapter (AXP2101 and TCA9554 over I²C), `platformio.ini`, `CMakeLists.txt`, `sdkconfig.defaults`, `partitions.csv`, `dependencies.lock`, `main/CMakeLists.txt`, `main/main.c` (no BTstack), `main/bridge.cpp` (removed), `main/link.*`, `main/wifi_drive.*`, `main/setup_mode.*`, `main/display.*`, `main/screen_draw.*`, `main/fonts/`, `scripts/` (image-size and configuration checks), `CLAUDE.md`.
- `core/`: `gamepad_mapping/rumble` removed; `wifi_drive/drive_mode` reduced to the two-value boot mode (no switch, no notice); `wifi_drive/handheld_controller::commandStop` without the GPIO35 toggle; `status/status_screen` without gamepad, battery, stick mode and switch notice, and sized for 480×320; the host tests for each, and the test source lists in `platformio.ini`.
- `tools/`: `bridge-screenshots` (480×320), `virtual-robot` (the virtual bridge's `estop`).
- `external/`: the `bluepad32-template` submodule is replaced by the Arduino core as a submodule at the same version; `mise.toml` (`setup`, `build-bridge`, `upload-bridge`, `monitor-bridge` ports), `tools/sbom.py`'s bridge component, CI's cache key.
- `desktop/`: comments that cite the removed rumble code (`internal/feedback`); no behaviour change.
- Docs and skills: the architecture diagrams under `.archify/` (regenerated for the new board and the removals, superseded snapshots removed), `Readme.md`, `docs/` (getting started, wiring, BOM, handheld, screenshots), `spooder-firmware-shape`, `spooder-hardware-check`, the root `CLAUDE.md`, `CHANGELOG.md`; a `hardware/` reference folder for the Waveshare board.
- No protocol change and no robot firmware change. Only the bridge is flashed. If `telemetry-v5` lands first, this change builds on protocol 5 and the screen shows its fields; otherwise it is independent of it.
- Dependencies: `bridge-sd-log` builds on this change (board, build, boot paths, layout); `electronics-mount-v2` needs the board's facts confirmed here (92.44 × 61 × 11.5 mm, the four M2 holes' positions, the 5 V input and back-feed). Sequencing with the open changes is in the design.

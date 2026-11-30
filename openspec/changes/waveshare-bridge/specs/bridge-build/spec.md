## ADDED Requirements

### Requirement: The built configuration is the board's

The bridge build SHALL check the configuration the image was built with and SHALL fail, naming each option that differs, unless: the target is the ESP32-S3; the flash size is 16 MB; PSRAM is enabled in octal mode; the console is the USB-Serial-JTAG port; and Bluetooth is disabled. The check SHALL run on every bridge build and before every bridge upload, including when nothing was recompiled, so that a configuration file generated for another board or left over from an earlier configuration cannot pass unseen. The checking logic SHALL be covered by a host-side test that needs no ESP-IDF or board, and `mise run test` SHALL run it.

#### Scenario: Board configuration

- **WHEN** the bridge is built for the Waveshare ESP32-S3-Touch-LCD-3.5 from a clean checkout
- **THEN** the configuration check passes

#### Scenario: Stale configuration

- **WHEN** a generated configuration left over from the ESP32 build sets a 4 MB flash and enables Bluetooth
- **THEN** the build fails, naming the flash size and Bluetooth, and nothing is flashed by an upload

#### Scenario: Check tested on the host

- **WHEN** `mise run test` runs
- **THEN** the configuration check's test runs over crafted configurations, at least one passing and one per required option failing, and passes

## MODIFIED Requirements

### Requirement: Every bridge boot mode has exactly one boot path

The bridge firmware SHALL represent its boot mode with one type, the mode decided at boot (WiFi drive or setup mode), from that decision through the robot link. Every branch on the boot mode in the bridge's sources SHALL name each mode explicitly, with no fallback that maps an unhandled or unknown mode to another one. A C mirror of the boot mode, where C code needs one, SHALL have one value per boot mode, converted from the boot mode without a fallback and pinned to it at compile time. `mise run build-bridge` SHALL fail when a boot mode is added without being handled in every such branch or mirrored in C, or when a mirrored value no longer equals its boot mode.

#### Scenario: Drive mode without a boot path

- **WHEN** a boot mode is added to the boot decision and the robot link, the conversion to the C mirror or `app_main` does not handle it, even when the others do
- **THEN** `mise run build-bridge` fails and names the unhandled mode

#### Scenario: Mirror value out of step

- **WHEN** a value of the C boot-mode mirror is changed so that it no longer equals its boot mode
- **THEN** `mise run build-bridge` fails

#### Scenario: Boot paths unchanged

- **WHEN** the bridge starts with the setup request, or without it
- **THEN** it enters setup mode or WiFi drive respectively

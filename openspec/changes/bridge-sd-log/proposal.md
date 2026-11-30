# Proposal

## Why

The handheld's session log (`handheld-session-log`) records what reaches the handheld over WiFi: robot frames the relay could drop, received with WiFi jitter, and nothing while no handheld is joined. The bridge sits on the wired link itself and sees every frame the robot sends and every command frame it sends, at full rate, in every boot mode. The Waveshare ESP32-S3-Touch-LCD-3.5 board that `waveshare-bridge` introduces has a TF (microSD) slot, so the bridge can keep a second, complete record of the link for power, gait and fault investigation, with no extra hardware.

## What Changes

- With a microSD card in the bridge's TF slot, the bridge records the robot link to a file on the card: every valid frame its decoder accepts from the robot, every frame it sends to the robot (command frames, and calibration sets in setup mode), each stamped with the bridge's time; its decoder's accepted and rejected counts once a second when they change; and the log's own events (start, records dropped, end).
- The file is a session log (`splog`, version 1) in the format that `handheld-session-log` defines, written as writer 2 (the bridge), so one reader and the `spooder-log` converter read both logs. Sent frames of any type (kind 2, so calibration sets too) and the records dropped (8) and log end (9) events are already every writer's. The format gains, without a version change, what only the bridge writes: the bridge's link counts (kind 6) and a bridge log started event (128) with the boot mode.
- Files are `Spooder/logs/bridge-NNNNNN.splog`, numbered by a session number taken from the card (the highest number already there, plus one), because the bridge's clock is not set.
- Without a card, the bridge does nothing and shows nothing alarming. A card can be inserted or removed while the bridge runs. A full, unreadable or failing card stops logging on that card and is shown on the screen, never in the status strip, and never affects command frames.
- Logging never delays command frames: the link task only queues records, never waiting; a lower-priority task writes them to the card in blocks, flushing at least every 2 seconds, so a sudden loss of power loses seconds of log, not the file.
- The bridge screen shows the log's state: a recording mark while a file is being written, and the log's file, size and state on the link page.
- The handheld's log stays the primary log. The bridge does not log the handheld's datagrams.

## Capabilities

### New Capabilities

- `bridge-sd-log`: the bridge's recording of the robot link to a microSD card: what is recorded, the file and its name, card detection and hot-plug, the flush policy, full and failing cards, and the guarantee that logging never delays command frames.

### Modified Capabilities

- `status-display`: a new requirement for showing the log's state (the recording mark and the link page's log line).
- `session-log` (added by `handheld-session-log`, not yet archived): a new requirement for the bridge's records (bridge link counts kind 6, event 128 bridge log started; calibration sets go in the existing sent frame kind 2) and the reader's and converter's handling of them.

## Impact

- New hardware-free code in `core/` (the session log encoder for the bridge, the session-number rule, the card state machine and the write and flush policy), host-tested, with a bridge fixture `test/golden/session_log_bridge.txt` that the desktop reader (`desktop/internal/sessionlog`) also reads.
- `desktop/internal/sessionlog` and `desktop/cmd/spooder-log`: record kind 6 and event 128 (read and converted), with their fuzz seeds.
- `firmware/bridge/main/`: a new SD log adapter (SDMMC host, FAT file system, the writer task); the link task queues records; the screen shows the log state. `sdkconfig.defaults` gains the FAT options the log needs.
- `core/status/status_screen` and `firmware/bridge/main/screen_draw` (the recording mark and the link page line), `tools/bridge-screenshots` and the docs images.
- Docs (`docs/`, the `spooder-hardware-check` and `spooder-firmware-shape` skills, `firmware/bridge/CLAUDE.md`) and `CHANGELOG.md`.
- No robot change, no protocol change: the boards need not be flashed as a pair.
- **Depends on** `waveshare-bridge` (the board, its TF slot on a 1-bit SD bus on GPIO9/10/11 with card detect through the TCA9554 expander on board revision V2, the shared I²C adapter `board_i2c` it publishes (its design D12) for reading the card-detect input, the ESP32-S3 build environment, its screen layout and boot paths) and on `handheld-session-log` (the `session-log` capability, its reader and converter), which is archived before this change. Its data-rate budget assumes `telemetry-v5`'s 25 Hz rounds.

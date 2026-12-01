# Design

## Context

See proposal.md for the motivation. The behaviour is in `specs/bridge-sd-log/spec.md` and `specs/status-display/spec.md`.

Observed in the code today (T-Display bridge, v1.0.0):

- `firmware/bridge/main/link.cpp` runs one FreeRTOS task, priority 5 on `ARDUINO_RUNNING_CORE`, with a fixed 20 ms period (`xTaskDelayUntil`): sample the e-stop, `sendCommand` (encode, `Serial1.write`), `sendCalibration` in setup mode, then `receive`, which drains the UART and, for each frame the decoder accepts, hands it to the rest of the bridge. `Decoder::frameBytes()`/`frameLength()` already give the raw bytes of each accepted frame; WiFi drive's relay (`relay_queue`) copies them under the link spinlock and never waits, dropping and counting when full. The bridge log follows the same pattern.
- The UDP task (priority 2) and the screen task (priority 1) share the link task's core in WiFi drive; Bluetooth's stack is on core 0.
- `core/` includes only `<math.h>`, `<stdint.h>` and `<stdio.h>`; FreeRTOS, ESP-IDF and the file system stay in `firmware/bridge/main/`.
- The bridge's clock is never set: the T-Display has no real-time clock, and the Waveshare 3.5 board's PCF85063 is unused by `waveshare-bridge` (see Open Questions).

What this change takes from the changes it depends on. `waveshare-bridge` and `handheld-session-log` appeared under `openspec/changes/` while this change was written, with proposals and spec deltas but no design or tasks yet; what they do not settle is marked as assumed.

- `waveshare-bridge` (being retargeted to the **Waveshare ESP32-S3-Touch-LCD-3.5**): ESP32-S3R8 with 8 MB PSRAM and 16 MB flash, a pinned plain ESP-IDF + Arduino build, the robot link on UART1 GPIO17 (TX) / GPIO18 (RX) on header J8, Bluetooth drive and the GPIO35 e-stop gone, WiFi drive and setup mode the only boot paths, the ST7796 panel (320x480, used landscape), and the board bring-up it owns: the I²C bus on GPIO7 (SCL) / GPIO8 (SDA), shared by the AXP2101 PMIC, the TCA9554 expander (address 0x20; EXIO1 is the LCD reset), touch, RTC and IMU, with one owner, the shared adapter `board_i2c` (its design D12): ESP-IDF's I²C master driver, one mutex held for each transaction, every function taking a `timeoutMs` and returning `esp_err_t` (`ESP_ERR_TIMEOUT` instead of waiting longer), `expanderReadInputs(uint8_t &levels, uint32_t timeoutMs)` callable from any task, and the pin mask `EXIO_SD_DETECT` (EXIO3) owned by this change as an input. The TF slot is left for this change. Assumed: a header on every page and a link page after the new layout, and the link task keeping its 20 ms period and priority.
- **The 3.5 board's TF slot** (Rev 2.0 schematic, `sch_v2.pdf` in the coordinator's notes, and Waveshare's examples `examples/esp-idf/*/components/esp_port/esp_sdcard_port.cpp` and `examples/arduino/examples/07_sd_card_test`): a 1-bit SD bus, CLK GPIO11, CMD GPIO10, D0 GPIO9, with 10 kΩ pull-ups on the board; the slot's D3 line is pulled up and not wired to a GPIO, so SPI mode is not possible. GPIO9/10/11 also appear on header J8 (pins 14, 12, 10, the schematic's ESP_MISO, ESP_MOSI and ESP_SCLK) and must stay unconnected there; they are not strapping pins and do not collide with the link (GPIO17/18), the LCD (GPIO1, 3, 5, 6), I2C (GPIO7/8) or BOOT (GPIO0). Card detect: on V2 the slot's CD contact (SD_CD, 10 kΩ pull-up R62) reaches TCA9554 EXIO3 through a 0 Ω option R60 whose other position is the IMU's INT1; which position is fitted, and the signal's polarity, are read from this schematic and not yet confirmed on a board. Waveshare's examples do not read card detect. V1 has no card detect. The shop does not say which revision ships.
- `handheld-session-log` (its final `session-log` spec and design): the `splog` format version 1. A header (`SPLG`, format version, writer with 2 the bridge, link protocol version, flags, 32-bit session counter, 64-bit wall-clock start or 0, build identity, CRC); records of kind (8 bits), payload length (16 bits, at most 1024), time in milliseconds since the log's start, an instant the writer takes when it opens the log (32 bits), payload and CRC: 9 bytes around each payload. Kinds 1 robot frame and 2 sent frame (any frame type), raw; 3 handheld link quality; 4 event, codes 8 (records dropped) and 9 (log end) every writer's, 1 to 7 and 10 to 127 the handheld's (10 is its sync timed out, which the bridge does not use), 128 to 255 the bridge's. New kinds and codes do not change the version. The reader stops at a torn tail and skips unknown kinds; `spooder-log` converts to CSV, sent frames by type (command, calibration set); the fixtures are `test/golden/session_log_common.txt` (the primitives every writer encodes identically: headers for both writers, records with opaque payloads, damaged items), which `bridge-sd-log`'s C++ writer also tests against, and the handheld-only `test/golden/session_log_handheld.txt`; `SPOODER_SESSION_LOG_GOLDEN_DIR` names another copy of the fixture directory. Handheld files are `Spooder/logs/handheld-NNNNNN.splog`, flushed and synced every 2 s.
- `telemetry-v5`: robot frames in 25 Hz rounds, 195 B per round (pose on one tick; telemetry and diagnostics on the other). The budget (D6) uses these rates; with protocol 4 the rates are lower and the budget holds with more room.

## Goals / Non-Goals

**Goals:**
- A complete record of the wired link, both directions, at full rate, readable by the handheld log's decoder and converter.
- No effect on command frames, whatever the card does.
- No user action needed beyond inserting a FAT32 card; no alarm without one.

**Non-Goals:**
- Logging the handheld's datagrams, the WiFi network, or bytes the decoder rejected (only its counts).
- Real dates and times on files, or setting the bridge's clock from the handheld.
- Reading, deleting or managing logs from the bridge (screen, portal or link); the card is read on a computer.
- Aligning the bridge's and the handheld's logs of one session in the converter.
- exFAT cards (see Open Questions).

## Decisions

### D1. The link task records; a writer task writes

```mermaid
flowchart LR
  subgraph link["link task (prio 5, 20 ms)"]
    S[sendCommand / sendCalibration] -->|frame sent| P
    R[receive: accepted frame bytes] -->|frame received| P
    C[decoder counts, 1 s, on change] --> P
    P["session_log producer (core):<br/>encode splog record, pending drops first"]
  end
  P -->|"send, 0 ticks wait"| MB[(message buffer<br/>32 KiB, internal RAM)]
  MB --> W
  subgraph writer["SD writer task (prio 1)"]
    W[staging block 4 KiB] -->|"write ≥4 KiB or 1 s"| F[(FAT file on card)]
    W -->|"sync every 2 s"| F
  end
  W --> V[log view: state, session, size, drops]
  V --> D[screen: header mark, link page line]
```

The link task encodes each record (a frame of at most 135 B plus the record header) and sends it to a FreeRTOS message buffer with a zero timeout. A message buffer is the platform's own variable-length queue, safe for one writing task and one reading task without a further lock, and its send never waits with a zero timeout. Every record comes from the link task (frames sent, frames received, decoder counts), so it is the single writer; the writer task is the single reader. The writer task's own records (file start, end) go straight into its staging block, never through the buffer.

Records are queued only while a file is open (an atomic flag the writer sets after the header and clears before it stops), so nothing is encoded, queued or counted as dropped without a card. The producer reads the flag itself: the link task offers it every frame it sends and every frame its decoder accepts, unconditionally, and the producer returns at once while no file is open, so which frames are recorded from a file's opening onwards is decided in hardware-free code and host-tested (task 1.2), not by a condition in `link.cpp`.

**Record times and the file's start.** A record's time is milliseconds since its file's start, the `session-log` format's log start, on the bridge's millisecond clock since power-up (the clock event 128 reports). The producer holds the start and stamps each record as its time minus the start when it encodes it in the link task. For the first file after a card is found, the writer takes the start when it opens the file, before writing the header, and publishes it with the recording flag, so the producer can time no record of that file before its start. Rolling to the next file at the size limit (D4) must not leave records queued against the earlier file's start and written into the next one, so the switch is made by the producer, in queue order: when the file reaches 64 MiB less a 64 KiB reserve (more than the 32 KiB buffer and the 4 KiB staging block together), the writer sets an atomic roll request; at its next record the producer takes the new start (now), sends a file boundary message carrying it and the drops pending at that moment (an internal message of the buffer, not a `splog` record), clears its pending count once the boundary is accepted, and only then times records against the new start. Carrying the pending drops in the boundary keeps the producer's work per record at two sends at most (D2b) even when a roll and pending drops coincide: the boundary, then the record. When the buffer refuses the boundary message, the producer keeps the earlier start, counts the record as dropped as for any refusal and tries the boundary again at the next record.

This is the bridge opening its next log, in `session-log`'s terms: the start is taken when the bridge decides to open the log and before any of its records is timed, and the file itself is created afterwards by the writer task, as the handheld's recorder takes its log's start and its writer goroutine writes the header later (`handheld-session-log` design: Time). Event 128's time since power-up is that start, so a slow close of the earlier file does not shift the next file's times. The writer, on reading the boundary, writes to the earlier file, at the boundary's time on that file's clock (the new start minus the earlier start), first the records dropped event with the boundary's count when it is above zero (the refused records were timed against the earlier start, so their gap belongs to the earlier file, and the drop record precedes the next record written, the end event), then the end event; it syncs and closes the file, opens the next file with its header and event 128 at time 0 (the new start as the time since power-up), and goes on draining into it. Everything queued before the boundary lands in the earlier file, which therefore grows at most by what the buffer and the staging block held when the roll was requested, inside the reserve. The producer's stamping and boundary rule are hardware-free and host-tested (task 1.2), the writer's split by the state machine's tests (task 1.4).

Alternatives: `relay_queue`'s fixed ring of 135-byte entries (an existing pattern, but fixed-size entries waste most of 32 KiB on 21-byte command frames, and the ring is tied to handheld sessions); writing to the file from the link task (a card stall would stop command frames); a ring in `core/` (new code for what the platform already provides).

### D2. Drops are counted and written in place

The producer in `core/session_log` keeps a pending drop count. When the buffer refuses a record, the count rises. Before the next record, if the count is above zero, the producer first sends a dropped-records record carrying the count; only when that succeeds is the count cleared and the record sent. So the gap is marked exactly where it happened, in time order, and a drop record is never itself lost silently: if it is refused, the count keeps growing. The view's total drops since the file started is a separate counter for the screen. The producer is hardware-free (it takes the send as a function), so host tests drive refusals directly.

### D2a. Decoder counts: changed, and at most once a second

The link task offers its decoder's accepted and rejected counts to a hardware-free sampler in `core/session_log` at every poll, with the poll's time. The sampler writes the first offer after a file starts (the file's baseline), and afterwards an offer only when the counts differ from the last written ones and at least 1000 ms have passed since that record; the record holds the counts of the poll that writes it. Unchanged counts write nothing, and any number of changes within a second write one record. It is clock-driven in host tests (spec: Recorded content, Unchanged counts and Several changes within a second).

### D2b. Never waiting, checked two ways

- **Host:** the producer's work per record is bounded: at most two sends (a pending drop record, then the record) and no loop or retry, whatever the send returns. A host test drives it with a send that refuses everything for 10,000 records and checks the send-call count (at most two per record), the drop count and that the producer never calls the send again after a refusal within one record.
- **Firmware:** the send wrapper passes a named zero timeout to `xMessageBufferSend`, pinned by a `static_assert`. The command-frame interval is not measured again here: `waveshare-bridge` (its task 6.5 and design D9) already has the link task record the longest interval between consecutive command frames in scheduler ticks (`xTaskGetTickCount()` at each send, reset on read), printed by the boot paths' 10 s console reports, so the link task carries one measurement and one bound. A test-only build setting, `SD_LOG_STALL_MS` (0, off, by default), makes the writer task sleep that many milliseconds before the first card write after each whole minute of recording, while its staged block is pending, so the card path is held once a minute and drains at full speed in between: at 1000 it stands for the spec's 1 s stall (about 7 kB queued, nothing must drop), at 10000 the 32 KiB buffer (about 4.6 s, D6) saturates and drops on demand. The sleep models the writer being held, not a card driver holding a resource: the link task shares no resource with the card path (it never calls the SDMMC driver or FatFS, never takes a lock the writer holds, and sends to the message buffer with a zero wait), so a stall inside the driver can hold only the writer; the default-build run on the slowest card at hand checks the real driver path on the board. The on-board task records the longest interval from that report over 10 minutes against the spec's bound, the 20 ms command period counted in scheduler ticks (a send held past its tick by another task shows as 21 ticks or more and fails; jitter within a tick is below the bound's resolution), with no card, with the stall setting at 1000 and at 10000 ms, and with the slowest card.

### D3. Card access: SDMMC 1-bit, FAT through FatFS; card detect where the board has it, probing otherwise

The TF slot is wired as a 1-bit SD bus (Context), so the bridge uses the ESP32-S3's SDMMC host in 1-bit mode through the GPIO matrix on GPIO11 (CLK), GPIO10 (CMD) and GPIO9 (D0), as Waveshare's own examples do. The SDMMC host is a peripheral of its own, so it shares no bus with the display's SPI. ESP-IDF's `esp_vfs_fat_sdmmc_mount` mounts the card with `format_if_mount_failed = false` (the bridge never formats a card); file writes and syncs use FatFS's own calls on that volume, so a short write (card full) and an error are told apart. There is no SPI-mode fallback: the slot's D3 is not on a GPIO.

**Probing (every board, and the default).** Without card detect the writer task probes:

- **No card:** initialise the card every 1 s. A probe without a card fails at its first command; host tests do not cover this, the on-board tasks time it.
- **Recording:** writes happen at least every 1 s (D5); a removed card makes a write or sync fail.
- **Full, error or names used up:** ask the card for its status every 1 s; when it no longer answers, it was removed.

**Card detect (V2, when enabled).** A build setting (`SD_CARD_DETECT`, off by default, beside the board's other pin constants) enables reading the slot's CD contact every 250 ms from the writer task, through `waveshare-bridge`'s shared adapter exactly as its D12 publishes it: `board_i2c::expanderReadInputs(levels, CARD_DETECT_LOCK_TIMEOUT_MS)` (a named 20 ms), then the bit `board_i2c::EXIO_SD_DETECT` of `levels`. The writer calls nothing else in `board_i2c`: not `start()` (the bring-up owns it), not `expanderConfigure` (only the bring-up sets directions) and not `expanderWriteOutputs` (it owns no output pin), so it can never disturb the LCD reset on EXIO1. The adapter's mutex serialises its read with every other bus transaction; the robot link task never calls the adapter, so a slow bus can delay only the writer. With it enabled, "no card" stops probing altogether, "card" probes at once, and a change to "no card" while recording ends the file at once instead of waiting for a write to fail. Any result other than `ESP_OK` (`ESP_ERR_TIMEOUT` on the lock, a bus error, or the bring-up's `start()` not having succeeded, which the writer learns from the same error) counts as "unknown", and the writer probes as above, so the probe stays the fallback.

It is a build setting rather than detected at run time because V1 cannot be told from V2 in firmware: on V1 EXIO3 has no CD contact, and the expander's input would read a constant level, which with card detect enabled would look like a card never inserted (or always inserted). The on-board tasks find which revision ships, the R60 position and the polarity, and enable the setting only for a confirmed V2 (task 6.1).

The mount does not count free space (on a large FAT32 card a free-cluster count can scan the whole FAT for many seconds); a full card is found by the short write.

The spec's 5 s bounds for insertion and removal hold with probing alone: a 1 s probe, the mount and folder scan, and the driver's command and data timeouts on a pulled card, which this design has not measured. The on-board tasks measure them, and the driver's timeouts are set so that removal is noticed within the bound. Card detect only shortens these times.

Alternatives: card detect always on (wrong on V1, and unconfirmed on V2); detecting the revision at run time from the expander (no reliable signature); SDSPI (not possible: D3 is not wired to a GPIO).

### D4. The format: `splog`, writer 2, with the bridge's records added

The bridge writes `splog` version 1 as the `session-log` capability defines it:

| Bridge need | In `session-log` | This change |
|---|---|---|
| Header: writer, protocol version, session number, build identity | yes (writer 2, the session counter, wall-clock start 0 with its flag clear) | — |
| Robot frame received, raw | kind 1 | — |
| Command frame sent, raw | kind 2, sent frame | — |
| Calibration set sent, raw (setup mode) | kind 2, sent frame (any frame type) | — |
| Decoder accepted and rejected counts | no: kind 3 is the handheld's link quality | kind 6, bridge link counts |
| Boot mode and time since power-up | no header field | event 128, bridge log started, first record of every file |
| Records dropped | event 8, every writer's | — |
| End of file | event 9, every writer's | — |

The additions are in this change's `session-log` delta (spec: Bridge records); `session-log` allows new kinds and codes without a version change, and its reader already skips kinds it does not know, so a reader without this change still reads a bridge log's frames.

Record times are milliseconds since the file's start (32 bits; a file of at most 64 MiB lasts about 2.6 h at D6's rate, far from the wrap; D1 gives how the start is taken). A received frame carries the time of the link poll that decoded it, so its resolution is the 20 ms poll, not the byte's arrival; the spec says so. Rolling to a new file (64 MiB) writes a new header and a new event 128 with the new file's own start (D1), so each file stands alone.

The C++ encoder lives in `core/session_log` and uses the link protocol's CRC from `core/protocol`. It has two layers, tested separately. The common primitives (a header from its fields, and a record from its kind, time and payload bytes, with the length and CRC) know nothing of payload layouts, so they are tested against the shared vectors in `test/golden/session_log_common.txt`: every header and record item, its payload passed as opaque bytes, with the damaged items left to the readers. The bridge's payload encoders (kind 6, event 128, events 8 and 9) and the bridge's whole record sequence are tested against `test/golden/session_log_bridge.txt`, which the Go reader also reads. The bridge never encodes the handheld's payloads, so it does not read `session_log_handheld.txt`. Both C++ tests find the fixtures through `SPOODER_SESSION_LOG_GOLDEN_DIR` when it is set, as the Go tests do. The bridge writes no event code below 128 other than the shared 8 and 9.

### D5. Flush policy: 4 KiB blocks, written at least every 1 s, synced every 2 s

The writer drains the message buffer into a 4 KiB staging block (internal, DMA-capable RAM) and writes it when full or 1 s after the last write, whichever comes first, then syncs the file (FatFS `f_sync`: data, FAT and directory entry with its size) at least every 2 s. When the volume mounts and the file reads after a cut, it so loses at most the 2 s since the last sync; a cut during any card or file system update in progress (a write, a sync, a FAT or directory update, the card's own housekeeping) is the integrity risk under Risks. Whole 4 KiB writes keep FatFS on full sectors; the 1 s partial write costs a read-modify-write of one sector at most.

Alternatives: sync after every write (twice the metadata writes for 1 s less loss); sync every 10 s (fewer writes, 10 s lost). 2 s matches the brief's "loses seconds, not the file" for the pak. Card wear from a sync every 2 s (about 1,800 directory and FAT sector updates an hour) is within what an SD card's wear levelling absorbs; it is not measured here.

### D6. Budget

Per second, with `telemetry-v5`:

| Stream | Records/s | Bytes/s (frames) |
|---|---|---|
| Robot frames (pose, telemetry, diagnostics; 25 rounds) | 75 | 4,875 |
| Command frames (21 B, every 20 ms) | 50 | 1,050 |
| Record framing (9 B each: kind, length, time, CRC) | — | about 1,130 |
| Decoder counts (at most 1/s) | ≤ 1 | about 20 |
| **Total** | **about 126** | **about 7.1 kB/s, about 25 MB/h** |

Setup mode adds at most one calibration set (16 B) per 20 ms and calibration reports (135 B) when the robot sends them.

- **Link task:** about 126 encodes (a CRC over at most about 150 B) and buffer sends a second, each a copy of at most about 150 B inside the buffer's short critical section, against a 20 ms period: negligible, and never a wait. The figure matches `handheld-session-log`'s 25 MB an hour.
- **Card:** 7.1 kB/s is well under 1 % of a 1-bit SDMMC bus at 20 MHz (about 2 MB/s) and of any card's sequential write speed. The risk is latency, not throughput: a card can hold a write busy for hundreds of milliseconds (garbage collection, FAT cluster allocation). The 32 KiB buffer holds about 4.6 s of records, so a 1 s stall (spec scenario) drops nothing.
- **Writer task:** priority 1, on the core away from the link task (core 0 on the S3 with WiFi; the final placement follows `waveshare-bridge`'s task layout). The SDMMC driver blocks on a semaphore while its DMA runs, so the task yields during card waits; the link (5), the UDP task (2) and WiFi's own tasks preempt it. It never takes the link spinlock.
- **Memory:** 32 KiB buffer, 4 KiB staging, FatFS's per-volume and per-file windows (about 1 KiB each), the task stack (4 KiB): about 42 KiB of internal RAM. Flash: the FAT and SDMMC code, tens of kilobytes against 16 MB.

### D7. States

```mermaid
stateDiagram-v2
  [*] --> NoCard
  NoCard --> NoCard: probe fails (every 1 s), or card detect says no card
  NoCard --> Recording: probe, mount, scan, open, header
  NoCard --> CardError: mount fails (not FAT16/32)
  NoCard --> NamesUsedUp: no session number left
  NoCard --> Full: folder, file or header write finds no space
  NoCard --> CardError: folder, listing, file or header fails, card answers
  Recording --> Recording: boundary after roll request: end record, next file
  Recording --> Full: short write (no space): sync, close
  Recording --> NoCard: write or sync fails and card gone, or card detect says no card
  Recording --> CardError: write or sync fails, card answers
  Full --> NoCard: card no longer answers
  CardError --> NoCard: card no longer answers
  NamesUsedUp --> NoCard: card no longer answers
```

The state machine and its timing (probe every 1 s, the card detect input when enabled with its unknown value, write at 4 KiB or 1 s, sync at 2 s, the size limit) are hardware-free in `core/session_log`, driven by the writer task with the card's results, the card detect reading and the time, and host-tested with a fake card: refused probe, failing mount, short write, failing write with the card present or absent, card detect changes and failed reads, the size limit. After a write error the writer closes the file without waiting for success, unmounts and probes once: a card that still answers is in error (and is not retried until removed, so a failing card cannot spawn a file per second); one that does not was removed. Starting a file after a successful mount (creating `Spooder/logs`, listing it, opening the file with create-new, writing the header and event 128) is handled the same way: no space is Full; any other failure unmounts and probes once, CardError when the card answers, NoCard when it does not. A failure to start a file never leaves the writer probing and mounting the same card every second.

### D8. Names: highest on the card, plus one

Files go in `Spooder/logs/` (created if missing), named `bridge-NNNNNN.splog`, as the handheld names its own `handheld-NNNNNN.splog`, so the converter and the user see one scheme. These are long names, so FatFS's long-name support is enabled (`CONFIG_FATFS_LFN_HEAP`, names up to 255 characters, buffer on the heap); FAT matches names without regard to case, so `Spooder` and `SPOODER` are one folder. At each new file the writer lists the folder, takes the highest number among names that match `bridge-` plus six digits plus `.splog` exactly (ignoring case), and opens the next one with create-new (fail if it exists), so an existing file is never overwritten. Number 999999 taken means names used up. The name rule (parse, next number, format) is hardware-free and host-tested.

Alternatives: 8.3 names without long-name support (smaller, but a name scheme of its own beside the handheld's); an NVS counter on the bridge (keeps numbers rising across cards, but a card from elsewhere could already hold that number, and it writes flash every session); FAT timestamps (the clock is not set: files get FatFS's fixed early date, left as is).

### D9. The screen

`status_screen::Inputs` gains the log's view (state, session number, file size, drops since the file started). The header carries a recording mark, a dot, while recording and nothing otherwise (first planned as the text `REC`, which the header has no room for: see the Screen assumptions); the link page carries one line (`SD NONE` muted; `SD 000013 2.4M` good; `SD FULL`, `SD ERROR`, `SD NAMES USED`, or `SD 000013 DROP 25` warn). Setup mode shows the setup screen, not the status pages, so the setup screen carries the same line beside the setup text, as one more setup line: the longest text, `SD 000013 DROP 25` or `SD 000013 64.0M`, is at most 17 characters, `SETUP_LINE_CHARS`, and `tools/bridge-screenshots --check` checks it fits. The status strip never carries the log, so the log can never cut a fault from it. Exact positions follow `waveshare-bridge`'s layout for the 3.5 board's landscape panel; `tools/bridge-screenshots` gains the recording and full-card views.

## Assumptions recorded after review

- **Time origin (Codex review before implementation).** The spec first timed records from the header's writing; `session-log` times them from the log's start, taken when the writer opens the log. The bridge follows `session-log` (D1), and the roll to a new file is made in queue order by the producer, so records queued before the switch keep the earlier file's start.
- **Failures starting a file.** A mount that succeeds followed by a failure to create the folder or file or to write the header is Full, CardError or NoCard by the same rule as a failed write (D7); the spec states it.
- **Setup screen.** Setup mode has no header or link page, so the log line goes on the setup screen (D9).
- **Corrupted frames.** The firmware hands the producer only frames `Decoder::next` accepted, at the same point the WiFi drive relay takes them. On the host, a test feeds a bad-CRC frame between good ones through the real decoder into the producer and sampler (task 1.2a); on the board, a test-only build setting, `SD_LOG_CORRUPT_TEST` (off by default), makes the link task every 10 s, at a poll where the decoder holds no partial frame (`Decoder::pending()` is 0), push a copy of the last accepted frame with one CRC byte inverted into the decoder before draining the UART. The file must then show the rejected count one higher per injection, the reader must count no skipped robot frame record (a logged bad frame would be one), and no received record may carry the same frame type and sequence number as the received record of that type just before it (a frame logged again on a rejection would; sequence numbers are 8 bits and wrap, so only neighbours are compared) (task 6.3).
- **Sent frames on the board.** The link task hands the producer the same bytes, `frame` and `n`, it passes to `Serial1.write`. Command frames and calibration sets share one sequence counter, so on the board the converted sent frames must advance by exactly one sequence number each, with no gap and no repeat (task 6.3), which a missing, extra or stale record breaks.
- **Command interval.** The longest command-frame interval is `waveshare-bridge`'s measurement (`robot_link::takeLongestCommandIntervalMs()`, its task 6.5); this change adds none.
- **Sequencing at implementation (task 0.1).** When implementation started (base `88133cd`), `waveshare-bridge`'s code was on the base branch, but neither it nor `handheld-session-log` was archived: each still has open tasks that need the boards, the TrimUI or gate runs (`waveshare-bridge` 3.3 to 3.6, 4.4, 8.1 to 8.4, 9.4; `handheld-session-log` 7.1 and 7.2). So `openspec/specs/session-log/spec.md` does not exist yet, and `handheld-session-log`'s delta (`openspec/changes/handheld-session-log/specs/session-log/spec.md`) stands for it. That delta and the code that implements it (`desktop/internal/sessionlog/format.go`) were re-read against D4's table and this change's `session-log` delta, and the format has not moved: kinds 1 to 4 are taken and 6 is free; event codes 128 to 255 are reserved for the bridge and 8 (records dropped, a 32-bit count) and 9 (log end) are every writer's; the header has the writer (2 the bridge), the flags byte (bit 0 the wall-clock start), the 32-bit session counter, the 64-bit wall-clock start and the build identity, as D4 assumes. So neither D4 nor the delta changes. The other pieces this change builds on exist: `desktop/internal/sessionlog`, `desktop/cmd/spooder-log`, `test/golden/session_log_common.txt` and `session_log_handheld.txt`, `board_i2c::expanderReadInputs` with `board_i2c::EXIO_SD_DETECT`, and `robot_link::takeLongestCommandIntervalMs()`. Implementation therefore goes ahead; the order that matters is the archive order: `handheld-session-log` (which creates `session-log`) and `waveshare-bridge` are archived before this change, and at this change's archive its `session-log` delta is re-checked against the archived spec (task 0.2, left open until then); task 0.1 was revised to check the unarchived delta now. The link protocol is at version 5 (`protocol::VERSION`), which the common fixture's headers already carry.
- **Log core interfaces (task group 1).** `core/session_log` splits into `splog` (the common primitives and the bridge's payloads), `producer` (the producer and the decoder count sampler), `names` and `writer`. The firmware implements three small interfaces: `Sink` (the message buffer's zero-wait send), `Gate` (the producer's snapshot of the writer's publication: open, a file id, the start and a roll count) and `Publisher` (the writer's side of the same state), and `Card` (mount, unmount, a status probe, the folder, its listing, create-new, write, sync, close). Decisions the design left open, taken here:
  - The file id changes at every file opened after none was open, not at a roll; a changed id (or a closed-to-open change) makes the producer take the published start and clear its pending and total drops, so drops refused while the earlier file was closing never reach the next card's file. A roll count rising is answered once, so a boundary the writer has not read yet is not sent twice.
  - `Publisher::publishOpen` discards whatever is still queued before it sets the flag (the writer task is the buffer's only reader), so a record encoded just before a removal cannot land in the next file.
  - The boundary message is tagged by a first byte of 0, which no record kind uses; it is never written to a file. Besides the start and the pending drops it carries the producer's dropped total at that moment: the producer's total runs from a card's first file across rolls (cleared when no file is open), and the writer's view shows the total less the value its file's boundary carried. The firmware publishes the producer's `DropCounts` (that total, the boundaries sent and the total at the last of them) for the view: while a boundary the writer has not read yet waits in the buffer, the view counts only up to it, so the screen's drops stay with the file the writer is still writing, and drops after the boundary show with the next file.
  - The sampler counts a record as written only when the producer handed it over, so a refused baseline or change is offered again at the next poll.
  - The writer syncs right after the header and event 128, so a file start that fails is found at once (and the empty file is visible on the card).
  - In Full, CardError and NamesUsedUp the card is asked every 1 s only while card detect is unknown (or disabled); card detect saying card keeps the state without asking, saying no card returns to NoCard at once.
  - The 64 KiB reserve keeps a file under 64 MiB; should a record still find too little room for it and the two closing records, the writer does not write it and adds it to the records dropped count written before the end record at the boundary.
- **Bridge adapter (task group 2).** Decisions the design left open, taken in `firmware/bridge/main/sd_log`:
  - Build settings (`SD_CARD_DETECT`, `SD_LOG_STALL_MS`, `SD_LOG_CORRUPT_TEST`) are preprocessor macros, 0 by default, set for a build with `PLATFORMIO_BUILD_FLAGS="-D<NAME>=<value>" mise run build-bridge` (PlatformIO applies them to every source, so the whole project rebuilds).
  - The SDMMC host's `command_timeout_ms` is a named 1000 ms, which ESP-IDF 5.5 applies to every command, data transfers included (its defaults: 1 s for commands, 5 s for writes). A pulled card fails a write within about three such timeouts and the writer's one status check takes one more, inside the spec's 5 s with the 1 s write interval; 1000 ms keeps an SDXC card's 500 ms write busy time from reading as an error. The on-board tasks measure it (task 6.4).
  - "Does the card still answer" (`Card::answers`) starts the host and sends one status command (CMD13) to the card last initialised, then stops the host; with none known (a mount that failed) it initialises the card instead. A card removed, or removed and inserted again, does not answer the status at its old address, so the writer returns to NoCard and the next probe mounts it afresh.
  - Mount results: `ESP_OK` is Mounted; `ESP_FAIL`, which `esp_vfs_fat_sdmmc_mount` returns when the card initialised but `f_mount` failed (no FAT16/FAT32 volume, exFAT among them), is Unusable; any other error (the card did not initialise) is NoCard. FatFS's `FR_DENIED` from `f_mkdir` or a create-new `f_open` is no space; `f_write` returning fewer bytes than asked is the short write.
  - The card detect polarity is assumed active low (the CD contact closes to ground with a card in, R62 pulling it up otherwise) until task 6.1 confirms it; it is the named `CARD_DETECT_ACTIVE_LOW`.
  - The writer task's stack is 6 KiB rather than D6's 4 KiB: the mount path (ESP-IDF's VFS, SDMMC initialisation and its logging) and a `FILINFO` with a 255-character name run on it. The message buffer's storage (32 KiB) and the staging block (4 KiB, DMA-capable) are allocated from internal RAM by `sd_log::start`; when either allocation fails the log does not start and says so on the console.
  - The writer task waits at most 50 ms for a message before it runs the writer's timers and refreshes the screen's view; during a test stall (`SD_LOG_STALL_MS`) it refreshes the view every 50 ms, so the screen shows drops while the buffer fills.
  - The link's UART pins (`robot_link::TX_PIN`, `RX_PIN`) moved from `link.cpp` to `link.h`, so the SD slot's `static_assert` checks against the link's own constants.
  - `SD_LOG_CORRUPT_TEST` injects a copy of an accepted frame with the last byte (the CRC's high byte) inverted, pushed byte by byte and taking frames after each byte as the UART drain does. Only a copy with no start marker after its first byte is kept (`session_log::corruptedCopy`, host-tested): the decoder resumes its search after a rejected candidate's start marker, so an embedded marker could be counted as a second rejection and break the one-per-injection check (Codex review of group 2).
  - When the writer task cannot be created, `sd_log::start` frees what it allocated and says so on the console; nothing is published open, so the producer records nothing.
  - Deliberate restarts end the file in order (review of the whole change): leaving setup mode and BOOT held through the logo call `sd_log::stop()` before `esp_restart()`. The writer task takes every queued message, ends the file with `Writer::finish` (the records dropped at the size limit, if any, and the log end, then written, synced, closed and unmounted) and suspends itself; `stop()` waits at most `STOP_TIMEOUT_MS` (1500 ms), so a stalled card or a mount in progress cannot hold the restart, and such a file is then cut off as after a power cut. The stop closes the producer's gate before the drain, so no record is encoded after it; drops the producer still holds unreported at that moment are not written (the restart follows at once). After a card stall the drain may write up to eight 4 KiB blocks before the sync, which a slow card may not finish within the 1.5 s; and a drain that crosses the roll threshold starts the next file inside the same budget. Both are bounded by the timeout and end, at worst, as a power cut does; neither is worth delaying the restart further. `Writer::finish` leaves the writer in NoCard; the writer task suspends itself at once, so no poll follows (the restart is the only way on). Without this, a calibration saved within 2 s of Exit would be lost with the unsynced records, against the Setup mode scenario.
  - A card the driver cannot initialise (any mount error but `ESP_FAIL`) stays NoCard and is probed again every second (review of the whole change, closed): without card detect, initialising the card is the only way to tell a card from an empty slot, so such a card cannot be told from none, and `Card::answers` would fail on it the same way, so showing it as a card error would only alternate with NoCard each second. The spec's card error covers a card that answers but holds no FAT16/FAT32 volume (`ESP_FAIL`) and a failed write; a card that never initialises is not usable and shows as absent, which the spec's muted absent state allows. With `SD_CARD_DETECT` on, a present card that does not initialise is likewise probed every second.
- **Screen (task group 3).** Decisions the design left open, taken in `core/status/status_screen` and `firmware/bridge/main/screen_draw`:
  - The header's recording mark is a dot (10 px, in the good tone) at the header's right edge, not the text `REC` first planned: the header's widest case (`INITIALISE · RIPPLE` in mono20, 228 px, beside `WF CTRL` and `CONFLICT`) leaves 8 px spare, and `REC` with its gap (48 px) would leave the mode chip room for 15 characters, cutting most Initialise, Calibrate and Perform texts, which the spec forbids (no field's place taken); even a smaller font's `REC` needs more than 8 px. The dot takes the right padding and those 8 px (`REC_MARK_ROOM`), and `tools/bridge-screenshots --check` checks every header with and without it. Its colour carries nothing beyond its presence, and the recording is named in words by the link page's log line (and the setup screen's), so the status display's rule that every state shown in colour is named in text holds; the `status-display` delta says so (revised after the Codex review of group 3, which found `REC`'s absence against "in words"). The dot shows only that a file is being written, always in the good tone (the tone of the log line recording with no drops), so it does not read as a fault; drops are the log line's, in the warning tone, while the dot stays as it is.
  - The link page's log line shares the telemetry age's row, right-aligned, each in half the row: the body's 200 px hold seven rows of mono20 at 27 px and no eighth. The age's longest text (`AGE 4294967295 MS`) and the log's (17 characters) each fit their half.
  - The setup screen has nine lines (`status_screen::LINE_COUNT`), the log's last, 34 px apart instead of 38, each still holding its whole mono24 cell (33 px).
  - The log line is one text for both screens (`status_screen::logLine`), at most `SETUP_LINE_CHARS` (17): the size is in MiB with one decimal, cut (at most `63.9M`); drops above 99 show without the session number, as `SD DROP 612` (up to `SD DROP 999999999`, which fills the line), since `SD 000013 DROP 25` already fills it and the spec requires the number of drops, not the session, in the warning tone; the session number is clamped to 999999.
  - The view is fed in `firmware/bridge/main/display`, which every boot path's screen updates go through (`update` in WiFi drive, `setupUpdate` in setup mode), from `sd_log::view()`, NoCard before the log starts.
- **One converter (task group 4).** Decisions the design left open, taken in `desktop/internal/sessionlog` and `desktop/cmd/spooder-log`:
  - The reader decodes kind 6 and event 128 whatever the header's writer: the kind and the code are allocated once for every writer, so a handheld log never holds them.
  - The bridge link counts go to `<log>-bridge-link-counts.csv` with the columns `time_s,accepted,rejected`. The events file gains two columns, `mode` (`wifi_drive` or `setup`, the fixtures' names; the number for any other value) and `uptimeMs`, filled only for event 128, so a handheld log's events file has them empty.
  - The summary's record line counts the bridge link counts after the events (`…, N events, N bridge link counts`), as the spec's count of each record kind asks.
  - The Go writer encodes kind 6 (`EncodeBridgeLinkCounts`) and event 128 (`EncodeEvent`) too, so the desktop tests write the bridge fixture byte for byte as the C++ encoder does, and fail against a copy of it with one byte changed.

## Risks / Trade-offs

- [A pulled card's driver timeouts may exceed the 5 s removal bound] → Set the SDMMC command and data timeouts explicitly; measure on the board (task 6).
- [Hot insertion can dip the 3.3 V rail and reset the ESP32-S3] → On-board task inserts and removes a card repeatedly while driving; if it resets, document "insert before power-up" and surface the spec conflict.
- [A worn or counterfeit card stalls writes for longer than the buffer holds] → Drops are counted, written in place and shown; command frames are unaffected by construction (zero-wait send).
- [Times have 20 ms resolution for received frames] → Stated in the spec; enough for 25 Hz rounds. Finer stamps would need the UART driver's events, out of scope.
- [A cut during any card or file system update in progress (an ordinary 4 KiB write, a sync, a FAT or directory update, or the card's internal update) can damage the open file or the volume (a FAT chain or directory entry half written, or a card that loses its mapping)] → The spec promises only that records committed by a completed sync read back when the volume mounts and the file reads. The bridge cannot repair a volume (FatFS has no check), so it never tries: at the next start a card that does not mount is a card error, left unchanged; one that mounts gets a new file and the earlier ones are left alone. The docs tell the user to check a card on a computer (`fsck.vfat`, `chkdsk`) after a power cut. The reader's torn-tail handling reads a cut file up to its last whole record.
- [Two logs of one session (bridge and pak) have unrelated clocks] → Both carry the robot's raw frames with their sequence numbers, which a later converter could align; out of scope here.

## Migration Plan

No migration: a new feature on the new bridge board, off without a card. No protocol change, so the robot is not reflashed. Rollback is the previous bridge build; cards keep their files.

## Sequencing

- **After `waveshare-bridge` is applied:** the board, the S3 build environment and its `sdkconfig.defaults`, the boot paths without Bluetooth drive, and the screen layout this change draws into. Card detect uses its `board_i2c` (D12) as published; a change to that interface is made in both changes together, as `waveshare-bridge` states.
- **After `handheld-session-log` is archived:** this change's `session-log` delta adds to the capability it creates, and the reader, converter and fixture convention it extends must exist. `handheld-session-log` itself says it is archived before this one.
- **`telemetry-v5`:** not a dependency; the budget uses its rates.
- **`status-display`:** this change only adds a requirement, so it does not conflict with the unarchived deltas that modify `Status content` and `Link page` (`add-wifi-drive`, `relay-pose-diagnostics`), but `waveshare-bridge` will reshape those pages; the header and link page this change names must still exist after it.

## Open Questions

- **Board revision and card detect:** which revision ships (V1 or V2, on the back label), and on V2 the fitted position of R60 (EXIO3 to SD_CD or to the IMU's INT1) and the CD polarity. Until confirmed, `SD_CARD_DETECT` stays off and probing alone meets the spec (task 6.1).
- **exFAT:** cards above 32 GB ship as exFAT, which this design treats as a card error. Whether the pinned ESP-IDF's FatFS can enable exFAT, and whether it is worth it, can be decided later; until then the docs tell users to use a FAT32 card of 32 GB or less.
- **Driver timeouts and probe cost** on the board (D3), within the spec's 5 s bounds.
- **Writer core and priority:** final placement follows `waveshare-bridge`'s task layout for the 3.5 board, which is not written yet (D6).
- **The board's RTC:** the 3.5 board has a PCF85063 on the shared I2C bus (backup from the AXP2101's VBACKUP), which `waveshare-bridge` leaves unused; whether it keeps time without a battery fitted is not known. Session numbers do not depend on it. Setting the bridge's clock (for the header's wall-clock start and file dates), for example from the handheld, would be a later change.

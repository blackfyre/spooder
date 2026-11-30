# Design

## Context

See proposal.md for the motivation. What exists, read from the code at `99b7f78`:

- **Receive path.** `desktop/handheld/internal/udplink.Link.receive` reads each datagram into a buffer one byte larger than the largest robot frame and calls `Link.datagram(b, time.Now())`, which hands it to `Receiver.Datagram`. That accepts it only as exactly one valid robot frame (`classify`, over `desktop/internal/protocol.Decoder`) and queues an `Event` holding the decoded `protocol.Frame`, not its bytes. The raw bytes and the receive time exist only inside `datagram`.
- **Send path.** `Link.Run` calls the app's `Step` every 20 ms; `Link.send` encodes with `protocol.EncodeCommand(cmd, seq)` and writes, counting `Sent` or `SendErrors`. A held tick (off the bridge's network) sends nothing.
- **Quality.** `udplink.Quality` holds sent, send errors, invalid, lost, late, dropped, the per-type counts of the last whole second and the newest sequence number with its baseline. `app.Session.Run` already samples `wlan0` once a second (`SampleWLAN`: network and signal level) on its own goroutine.
- **Events.** The leave state machine is in `internal/app` (`Press`, `Step`, `act`, `resume`); the network lost and regained are `SampleWLAN`'s `offNetwork` and `rejoined`. Gesture accepted and refused are judged by `internal/feedback.Detector` on the screen model at the drive screen's redraw (20 Hz), and only when an audio device opened (`cmd/spooder-handheld/sound.go`: `fb` is nil otherwise); detected events then pass the sound's 1 s repeat guard and priorities, which drop some.
- **Start.** `cmd/spooder-handheld/main.go` runs `join`: the start screen shows the check under way, `app.Start` checks the network, turns WiFi power saving off and makes the link's socket, and on success the pak drives at once (`drive`); only a failed start waits on the start screen (A retry, B or Menu quit). Every screen is the pak's own drawing (`screen.go`, `startscreen.go`); gabagool is used only for `Init`, the window and the patched power-button hook. Before driving, the power button acts at once.
- **Settings kept today.** The sound toggle is the file `sound-off` beside the binary (`internal/feedback/setting.go`), saved when `Select` + `B` changes it.
- **Paths.** The pak runs from `Tools/tg5040/Spooder.pak/` on the SD card; NextUI's suspend script is already addressed as `/mnt/SDCARD/.system/tg5040/bin/suspend`. `launch.sh` sends output to `$LOGS_PATH/Spooder.txt` when NextUI sets `LOGS_PATH`.
- **Link protocol.** `desktop/internal/protocol` decodes the version it was built for only (4 today, 5 after `telemetry-v5`); `protocol.Fields` lists a frame's fields with the golden file's names, and `protocol.CRC16` is the link CRC. The desktop module's CSV export (`internal/session/csv.go`) merges telemetry with the latest diagnostics for the calibrator's ten-minute history.
- **The bridge** will write the same log on an SD card (`bridge-sd-log`, C++ on the Waveshare ESP32-S3 board), so the format must be easy to write from C++ without a library.

## Goals / Non-Goals

**Goals:**
- A log that keeps everything the handheld saw and sent, lossless and replayable through the link decoder, with receive and send times.
- Driving is never slowed or stopped by the card: logging is best effort, driving is not.
- One format and one reader for the handheld's and the bridge's logs, its byte layout pinned by a common fixture both writers test against.
- Damage limited to the tail: a log cut by a power loss or a torn write reads up to the damage.

**Non-Goals:**
- A calibrator view of logs, plotting, or replaying a log into the calibrator's charts.
- A round-trip time: the robot's frames do not echo the command sequence, so it cannot be measured (the `Link quality` requirement still says no round-trip is shown); see the open questions.
- Logging on the bridge (`bridge-sd-log`), protocol or firmware changes, compression, rotation or upload.
- Reading logs of another link protocol version than the converter's.

## Decisions

### D1. A binary record format with per-record CRCs

The log is binary, little-endian, as the link protocol is: a header, then records of kind, length, time and payload, each closed by the link CRC (session-log: log file format gives the layout). Frames are stored as the bytes received or sent, so the reader decodes them with the same decoder as the link and nothing is converted on the device.

- **Time** is milliseconds since the header on the writer's monotonic clock, 32 bits (49 days). At 25 Hz frames 40 ms apart and commands 20 ms apart, millisecond resolution is enough for gait and power analysis; microseconds in 32 bits would wrap after 71 minutes. The origin is the log's start, an instant the recorder takes synchronously when it opens the log, before the tap is set or any record can be stamped (a time before it is written as 0); the writer goroutine writes the header later. Each record carries the time its frame was received or sent or its event happened, taken by the goroutine that hands it over (the receive goroutine, the 20 ms tick, the once-a-second sampler, the drive loop) before its enqueue; the writer keeps queue order, so a time can be a few milliseconds earlier than the record before it. Stamping in the writer goroutine would make times monotonic but turn receive times into queue times, so the format keeps the true times and the reader accepts a time that steps back. Go's monotonic clock on Linux (`CLOCK_MONOTONIC`) does not advance during a suspend, so times stay continuous across one; the resumed event carries the wall-clock time when the device knows it.
- **Per-record CRC** (2 bytes) lets the reader tell a torn or half-written tail from data, and the length lets it skip unknown kinds. The reader stops at the first bad record rather than resynchronising: damage comes from a power loss at the tail, and a resync marker would cost bytes in every record for a case that does not arise in practice.
- **Header.** Magic, format version, writer, the writer's link protocol version, session counter, wall-clock start (0 when the clock is unset: the TrimUI has no battery-backed clock guarantee under NextUI, and the bridge has none) and the build identity (`git describe`, as the firmwares report theirs), closed by a CRC.
- **Size.** Record overhead is 9 bytes. With `telemetry-v5` (pose, telemetry and diagnostics, 187 bytes a round at 25 Hz, 75 frames a second) and commands at 50 Hz (21 bytes): 4.7 kB/s of robot frames, 1.05 kB/s of commands, 1.1 kB/s of record overhead, and about 40 bytes a second of quality, about 6.9 kB/s, 25 MB an hour. The brief's 17 MB/h counted the robot frames alone; either is small against a card of gigabytes.
- **Extensibility.** New kinds, event codes and fields appended to a payload do not change the format version, because the reader skips what it does not know and ignores appended bytes. Event codes 8 (records dropped) and 9 (log end) are shared by every writer, 128 to 255 are the bridge's, and the sent frame record takes any frame type, so the bridge can record the calibration sets it sends in setup mode as well as commands. Record kinds and event codes are allocated only in the `session-log` capability, one meaning per number for every writer (`bridge-sd-log` adds kind 6 there), so the reader decodes by number alone.

Alternatives: CSV on the device (the brief rules it out: lossy, larger, and it fixes the columns at record time); length-prefixed records without a CRC (a torn tail could decode as garbage records); pcap (made for packets, needs a link-type and per-record headers of 16 bytes, and carries no events or quality without a custom dissector); a serialisation library such as protobuf (a new dependency on both Go modules and on the bridge's C++, for a format of five record kinds).

### D2. The format in the desktop module, pinned by a fixture

`desktop/internal/sessionlog` holds the format's constants, a writer (`Writer`: header, then one record per call, over an `io.Writer`) and a reader (`Reader`: the header, then records until the end or the first bad record, with the counts and the cut-off offset). The handheld imports it as it imports `desktop/internal/protocol` (the nested module's `replace`); the converter uses the reader.

The fixtures are written by hand, in the style of `protocol_v4.txt`: one line per item, its bytes as lowercase hex and its fields as `name=value`. They are split by who must reproduce them:

- `test/golden/session_log_common.txt`: the format's primitives, which every writer must encode identically: headers (writer 1 and writer 2, with and without a known clock, an empty and a 64-byte identity) and record framings (a kind, a time and payload bytes given as hex, giving the framed bytes with the CRC, including a zero-length payload and the 1024-byte maximum), and `rejected` items (a bad header CRC, a higher format version, a record cut short, a torn record) a reader must refuse or stop at. A framing item treats the payload as opaque bytes, so reproducing it needs no knowledge of any writer's record kinds.
- `test/golden/session_log_handheld.txt`: a whole handheld log (writer 1): the handheld's quality record, each handheld event code and the shared ones, robot frames and sent frames (a command and a calibration set), an unknown kind and a known payload with appended bytes. Only the Go writer reproduces it; the reader reads it.

The Go writer's tests encode both fixtures and compare the bytes; the reader's tests read both back and check every field; `SPOODER_SESSION_LOG_GOLDEN_DIR` names a directory with other copies, as the other fixtures' variables do. `bridge-sd-log`'s C++ encoder tests its header and record primitives against `session_log_common.txt` and its whole output against its own `session_log_bridge.txt`, which the Go reader must also read; it never reproduces the handheld fixture, whose payloads the bridge never writes. The handheld fixture's frames are taken from `protocol_v5.txt` (after `telemetry-v5`) so the reader's frame decoding is exercised on real frames.

Alternative: the format defined in `core/` with a C++ writer first and a Go port. Nothing on the robot or the current bridge writes a log, so the first writer is Go; `bridge-sd-log` adds the C++ writer against the common fixture and its own.

### D3. The handheld's recorder: a goroutine between the tick and the card

`desktop/handheld/internal/recorder` owns the log file. Callers (the link's tap, the app, the drive loop) hand it records through a bounded queue without blocking: when the queue is full the record is dropped and counted, and when the queue next has room the recorder writes a records dropped event with the count. One goroutine takes records off the queue and writes them through a 64 KiB buffer; every 2 s it flushes the buffer and calls `fsync`, so a power loss costs at most the last 2 s. `Sync` is called by the app before it runs the suspend script, and `Close` before it powers off, both bounded (D3a); `Close` writes the log end event, flushes, syncs and closes, waiting for it at most 1 s as `Sync` does (on a timeout the writer goroutine is abandoned and the log may end without the log end event), and runs from the session's close, which every exit through the pak reaches (`sessionHolder.close`, the signal backstop included), after the link is closed and WiFi power saving is restored, so a stalled card neither holds the exit nor keeps power saving off.

- The queue holds 1024 records, about 8 s of a run at 125 records a second, enough for the card's occasional long write.
- A failed write or a full card stops the recorder for the run: it drops everything after, closes the file as far as it can, and reports the reason, which the drive screen shows. Driving goes on.
- At open the recorder checks the free space on the card's file system (`statfs`); below 64 MB (more than two hours at 25 MB/h, and room for NextUI's own files) it does not log and reports why.
- The file is created with `O_EXCL`, so a log never replaces another, and the directory is synced after the create so the file survives a power loss.
- A return from suspend continues the same file: the app records the resumed event with the wall-clock time.

### D3a. The bounded sync before a suspend, and close before a power-off

Before a power-off the app calls `Close` (log end, flush, `fsync`, close) rather than `Sync`, because the session's own close runs only after the power-off command, racing init's shutdown; a healthy power-off so ends cleanly. The order is: restore power saving (as today, before the power-off command), then `Close`, then the power-off, so a stalled card never delays the restore. `Close` is bounded to 1 s as `Sync` is; on a timeout the device powers off and nothing more is enqueued, so the log, as synced when the power-off runs, reads as cut off (the abandoned writer may still finish if the shutdown is slow, which only makes the log end cleanly). After `Close` the 20 ms tick and the sampler may still hand records over until the process ends: a closed recorder drops them without blocking or writing, and the session's own `Close` afterwards returns at once. The rest of this section describes `Sync` before a suspend, and the power-off case where it differs.

`Sync(timeout)` asks the writer goroutine to flush and `fsync` everything enqueued so far and waits for it at most 1 s. When the sync (or, before a power-off, the close) completes in time, the suspend or power-off goes ahead with every record up to the press durable. When it has not completed after 1 s (the card stalled inside `write` or `fsync`), it returns a timeout and the app goes ahead anyway: the suspend script runs or the device powers off at about 1 s after the leave's confirmation, never later. After a suspend's timeout the app enqueues a sync timed out event (code 10, the milliseconds waited), which the writer writes behind the stalled sync once the card takes records again after the resume, so the log shows where durability was not reached. A power-off has no resume: the device powers off with the close still stalled, nothing more is enqueued, the log end event does not reach the card, and the log reads as cut off. The reader's cut-off report is the record of that case; nothing tries to write after the power-off command runs. The loss is bounded as follows. A suspend loses nothing by itself: the unsynced records stay in the page cache and the writer goroutine finishes the sync after the resume. Power lost while suspended, or a power-off, loses the records not yet synced: those since the last completed sync, at most the last 2 s when the card keeps up, and everything since the last sync that completed when the card has stalled (the stall itself is what makes the bound larger). Neither a suspend nor a power-off is cancelled or delayed past 1 s for the log: the leave exists to put the robot to Sleep and hand control back to the user, and the log is best effort.

Alternatives: waiting for the sync without a bound (a card stalled for seconds would hold a suspend the user asked for, and the power button's hold would seem broken); cancelling the suspend on a timeout (the user would have to press again, for a log they did not ask about); a shorter bound (a healthy card's `fsync` of 2 s of data takes tens of milliseconds, so 1 s is reached only by a stall).

Alternatives: writing from the sender's goroutine (a card that stalls for 100 ms would delay commands past the bridge's 150 ms liveness timeout and make the robot sleep); `O_SYNC` writes (one sync per record, 125 a second, wearing the card and slowing every write); syncing only at close (a dying handheld would lose everything since the last flush the kernel chose to do).

### D4. Where the records come from

- **Frames.** `udplink.Link` gains an optional tap, set before `Run`, with two calls: a robot frame accepted (the datagram's bytes and its receive time, called from `datagram` once `Receiver.Datagram` accepts it) and a command frame sent (the encoded bytes and the send time, after a successful write). The tap copies the bytes into the record and enqueues without blocking, outside the link's lock. Rejected datagrams are not logged; they are counted in the quality records. Held ticks send nothing and log nothing; the network lost event marks the hold.
- **Quality.** `Session.Run`'s once-a-second sampling goroutine records `udplink.Quality` with the signal level and whether `wlan0` is off the run's network, after `SampleWLAN`.
- **Events.** The app records a leave started (in `Press`), a leave ended with its action and whether it was confirmed or timed out (in `Step`), the resumed event (in `resume`), and the network lost and regained (where `SampleWLAN` sets `offNetwork` and where `Step` rebaselines on `rejoined`). Gesture accepted and refused are judged by `feedback.Detector`, which gains an observer of each event as detected, before the sound's repeat guard and priorities, and runs in the drive loop whether or not an audio device opened and whether the sound is on or off. The log then has every judgement, at the redraw's 50 ms resolution.

Alternative: logging the decoded `Event` from `TakeEvents` instead of the raw datagram (the app takes events only at its 20 ms tick, so receive times would be quantised to the tick, and a frame dropped from a full event queue would be lost from the log too).

### D5. Files, the counter and the logging setting

Logs go to `Spooder/logs/` at the card's root: the card's root is `$SDCARD_PATH` when set and `/mnt/SDCARD` otherwise (the mount point the suspend script's path already assumes). A folder at the root is easy to find when the card is in a computer, and survives replacing `Spooder.pak` with a new version. Names are `handheld-NNNNNN.splog` (`bridge-NNNNNN.splog` in `bridge-sd-log`), so logs from both devices can sit in one folder.

The session counter is kept in `Spooder/logs/counter` (decimal text, written atomically by temporary file and rename) and the next log takes one more than the higher of it and the highest existing `handheld-NNNNNN.splog` number (a bridge's logs copied into the folder do not count): deleting logs on the settings screen leaves the counter, so numbers do not restart and copies already on a computer do not collide, and losing the counter file does not reuse a number still on the card.

The logging setting is kept as `sound-off` is: a file `logging-off` beside the binary, its presence meaning off, so logging is on by default. The rule is copied rather than moving the sound setting into a shared package, which would be a refactor this change does not need. Like `sound-off`, it is lost when the pak's folder is replaced by a new version, so an upgrade turns logging back on; the drive screen's log chip shows it, and `docs/handheld.md` says so. Keeping the setting beside the logs instead would split the two kept settings between two places.

Off the device (desktop Linux, the e2e), the handheld logs only with `--log-dir <dir>`, into that directory with the same names and counter. `--log-dir` is parsed by `app.ParseFlags` into `app.Config`, and the recorder is opened by `Session.Run` when driving starts and closed by `Session.Close` (after the link is closed and power saving restored), so the e2e, which drives through `app.ParseFlags`, `app.Start` and `Session.Run`, exercises the shipped wiring; `cmd/spooder-handheld` only shows the recorder's state.

The card's FAT file system ignores case, so names are matched without regard to case (as `bridge-sd-log` matches its own), and a create that finds the name taken (`EEXIST`: a file made after the folder was read, tested with an injected file system) tries the next counter, up to 16 times, then drives without a log and says why.

### D6. The start screen's ready state and the settings screen

To reach settings without driving, the start screen gains a ready state after a passed check: it names the network (or, off the device, the address) with A DRIVE, X SETTINGS and B QUIT. `app.Start` makes the socket and turns power saving off, and the ready state and the settings screen can last minutes, so they hold nothing: once the check passes, `join` keeps the network's name for the screen and closes the session (`Session.Close`: socket closed, power saving restored), and a press of A runs `app.Start` again and drives on the new session when its network is the one the ready state names; a failed check shows the join message, and another bridge's network closes that session and shows the ready state naming it, so a second robot's bridge is never driven without a press made while its name shows. The check runs twice (an `iw` call and a socket, tens of milliseconds), but the network is current when driving starts, the power button, a signal, B and Menu act on these screens as on the join message (nothing to restore), and a suspend from them returns to the screen as it was, with a fresh check due on A. Driving then starts with every control held ignored until released, as after a resume, so the A that started it does not reach the mapping. Only presses (key-down events without repeat) act on the start and settings screens, so a B held from the settings screen does not quit the start screen; during a pending delete, B only cancels. The failed state gains X SETTINGS too, so the sound and logging can be set without a bridge in range.

The start screen's states (checking, failed, ready, settings) become one state type with one transition function in `cmd/spooder-handheld`, following the explicit-state rule `explicit-state-handheld` applied to the handheld. The settings screen's model (its rows, the selection, the delete confirmation with its 3 s window, the log count and size) lives in an SDL-free package, `desktop/handheld/internal/settings`, so its tests run on the host; `cmd/spooder-handheld` draws it with the start screen's parts. Deleting removes only files matching `handheld-NNNNNN.splog` in the log folder, and the count and size cover only those.

`Select` + `B` stays: switching the sound off mid-session is still useful, and removing it would change the input mapping requirement. The settings screen switches the same kept setting.

Alternatives: settings reachable only from the failed state (unreachable whenever the bridge is in range); holding a button at launch to open settings (hidden, and easily confused with the A still held from launching the pak, which the start screen already has to ignore); a settings page while driving (the brief rules it out: no menus while the robot moves).

### D7. The converter: `spooder-log`

`desktop/cmd/spooder-log` (no cgo, built by `mise run desktop-build` to `build/desktop/spooder-log`) takes log paths, `-o <dir>` and `-f` (overwrite). For each log it writes, beside it, `<name>-telemetry.csv`, `-pose.csv`, `-diagnostics.csv`, `-calibration-report.csv`, `-commands.csv`, `-calibration-set.csv`, `-quality.csv` and `-events.csv`, only those with rows, each whole through a temporary file and a rename, as `SaveCSV` does. Frame columns are `time_s`, `seq` and the payload fields from `protocol.Fields`, named and valued as the golden file has them (raw integers: millivolts, milliamps, the protocol's angle units), so there is one source of field names and no second unit table to keep in step; `type` and `version` are left out, constant within a file and in the header. Quality and events columns are named in the converter. It prints the summary the spec lists. A log the reader refuses, another link protocol version among the reasons, gets no CSV file and an error naming the file and the reason; the others are converted and the exit code is non-zero.

Alternatives: one merged CSV as the calibrator's export does (it forces a sampling choice and drops the pose and the commands); converted units (a second table of scales beside `internal/session`'s, recorded as an open question).

### D8. Gates and tests

- `desktop/internal/sessionlog`: both fixtures both ways, truncation at every byte of the handheld fixture's log (every prefix reads as cut off at the right offset with the records before it), a torn record, unknown kinds and codes, a short known payload, appended bytes, another protocol version; `FuzzReader` (session-log: fuzzed log reader), added to `mise run fuzz`'s list.
- `desktop/internal/sessionlog` also reads a log whose times step back without reporting it cut off.
- `desktop/cmd/spooder-log`: conversion of a written log to the expected CSV text, no overwrite without `-f`, a cut-off log, a refused file (a bad header, and a log of protocol version 4) among good ones and the exit code.
- `desktop/handheld/internal/recorder`: the counter rule (a bridge log ignored, names matched without regard to case, a taken name skipped), a record stamped before the log's start getting time 0 and one stamped after the start but before the header is written keeping its offset, records handed over after `Close` dropped without blocking and a second `Close` returning at once, `O_EXCL`, the 2 s flush and sync on an injected clock and file, drops with a blocking file and the dropped event, a write error stopping it, the free-space check, close writing the log end, and close returning within 1.2 s on a file whose writes block.
- `internal/udplink`: the tap gets accepted datagrams' bytes and sent frames, not rejected datagrams or held ticks.
- `internal/app`: the leave, resume and network events, `Sync` before a suspend and `Close` before a power-off (on the injected runner; a healthy power-off's log ends cleanly), `--log-dir` in `ParseFlags`, and with a fake file whose `fsync` blocks 2 s, two cases: a suspend (the suspend command runs between 1.0 and 1.2 s after the confirmation, the runner returns as a resume, and once `fsync` returns the log holds the sync timed out event before the resumed event) and a power-off (the power-off command runs between 1.0 and 1.2 s after the confirmation, no resume follows, nothing is enqueued after the timeout, and the file as synced before the stall reads as cut off, with no log end event).
- `internal/settings`: selection, toggles kept, the delete confirmation and its timeout, deleting only logs.
- `cmd/spooder-handheld`: the start states' transitions (no session held in the ready and settings states, A in the ready state running the check again, a held B ignored on returning from settings), the held A ignored when driving starts, gesture events reaching the observer with no audio device, the ready and settings screens in the drawing test and the layout test, the log chip.
- `desktop/handheld/e2e`: a run against the virtual robot with `--log-dir` of at least 5 s, then the log read back: a clean end, robot frames of every type the virtual robot sends, 45 to 55 sent command frames in every whole second after the first, and quality records 0.5 to 1.5 s apart, as many as the run's whole seconds plus or minus one.

## Risks / Trade-offs

- [The TrimUI's card stalls for longer than the queue holds] → records are dropped and counted, never the tick; the dropped event makes the gap visible in the log and the CSV.
- [FAT on the card loses the file's metadata on a power loss, though its data were synced] → the directory is synced after the create and the file every 2 s; the on-device check (task 7) pulls power during a run and reads the log back.
- [The ready state adds a press to every start] → it also means nothing is sent until the operator chooses to drive; recorded as an open question in case the user prefers driving at once.
- [`SDCARD_PATH` is not set by NextUI for tool paks, or the root differs] → the fallback `/mnt/SDCARD` matches the path the pak already relies on for the suspend script; the on-device check confirms where the logs land.
- [Logs made before a protocol change cannot be converted by a newer converter] → the header names the protocol version and the converter says which converter version to use; keep an older `spooder-log` build for old logs. Acceptable while logs serve one evaluation each.
- [The gesture judgement for the log runs at the redraw rate] → 50 ms resolution against a 600 ms window; good enough to tell accepted from refused.
- [More work in the drive loop on a 4-core ARM device] → a copy and a non-blocking enqueue per frame; the writer is its own goroutine; `SPOODER_DRAW_TIMING` shows any effect on the redraw.

## Migration Plan

Nothing to migrate: logs are new files in a new folder. Installing the new `Spooder.pak` brings logging on by default; switching it off on the settings screen, or installing the previous pak, stops it. Deleting `Spooder/logs/` removes every log and the counter.

## Sequencing

- **After `telemetry-v5`** (merged): the converter decodes with `desktop/internal/protocol`, so its columns and the fixture's frames are protocol 5's; the size estimate assumes 25 Hz. The recorder itself is version-agnostic.
- **Archive after `handheld-start-screen` and `handheld-observations`**: this delta modifies `Blackfyre screens` on the former's text and `Sound feedback` on the latter's. `add-handheld-controller` (which adds the capability) and the other unarchived changes touching `handheld-controller` (`add-handheld-gesture-overlay`, `handheld-network-check`, `explicit-state-handheld`, `body-stopped-telemetry`) modify other requirements and must also be archived first, since the capability does not exist in `openspec/specs/` until `add-handheld-controller` is archived.
- **Before `bridge-sd-log`**: it builds on the `session-log` capability and the common fixture added here, with a bridge fixture of its own, adding the bridge's writer, its event codes (128 and up) and its own records as new kinds. Its design (D4) lists the bridge's needs; this format meets the raw received and sent frames (any frame type, so calibration sets), records dropped, the log end, the build identity, the protocol version and the session counter. The bridge's boot mode, uptime at file start and decoder counts are not in the header or the handheld's quality record: `bridge-sd-log` adds them as a bridge event (128 and up) or a new record kind, which needs no format version change.
- **`low-battery-shutdown`** may add a fault or state that the log will carry inside telemetry frames without any change here; if it adds a handheld event worth logging, it adds an event code.

## Open Questions

To confirm with the user; each was decided as written above so the plan is complete, and a different answer changes the named spec text:

1. **Ready state.** Is one more press (A DRIVE) on every start acceptable as the way to reach the settings screen, or should the pak keep driving at once and offer settings only on the failed start screen (changes `Blackfyre screens`)?
2. **Logging on by default.** Logging starts on with a fresh install (changes `Session log` and `Settings screen` if off by default).
3. **Delete on the settings screen.** The brief said "maybe"; it is included with a confirmation. Drop it if the card will only be cleared from a computer (changes `Settings screen`).
4. **`Select` + `B`.** Kept beside the settings row. Retire it if the user wants the sound switched only on the settings screen (changes `Input mapping` and `Sound feedback`).
5. **Round-trip time.** The brief lists round-trip under link quality, but neither protocol 4 nor `telemetry-v5` as briefed echoes the command sequence, so the log cannot measure it. Should `telemetry-v5` (or a later change) carry the last command sequence the robot applied? The log format would need no change: the frames are stored raw and the converter would gain the field.
6. **CSV units.** Raw protocol integers (D7) or converted units (volts, amps, degrees) in the CSV.

Deferrable, not changing the specs:

7. Whether NextUI sets `SDCARD_PATH` for tool paks (the fallback covers it); confirmed on the device in task 7.
8. The TrimUI card's worst write stall, which sizes the queue (1024 records assumed); measured on the device in task 7.

# Tasks

Apply after `telemetry-v5` is merged (design: Sequencing). Settle the open questions 1 to 6 in design.md with the user before 4.x and 5.x; record the answers there.

## 1. Log format and fixture

- [ ] 1.1 Write `test/golden/session_log_common.txt` and `test/golden/session_log_handheld.txt` by hand (D2). The common fixture: headers for writers 1 and 2 with a known clock and without, an empty and a 64-byte identity, record framings of opaque payloads (zero-length and 1024 bytes among them), and `rejected` items (a bad header CRC, a higher format version, a record cut short, a torn record). The handheld fixture: a whole handheld log with a record of each kind (a sent command frame and a sent calibration set frame among them), each handheld and shared event code (sync timed out included), frames taken from `test/golden/protocol_v5.txt`, an unknown kind and a known payload with appended bytes. Document both in `test/CLAUDE.md`, saying that other writers reproduce only the common fixture. Verify by reading them against session-log: log file format.
- [ ] 1.2 Add `desktop/internal/sessionlog` (D1, D2): the constants, `Writer` and `Reader` with its counts, clean end and cut-off offset; `SPOODER_SESSION_LOG_GOLDEN_DIR` names a directory with other fixture copies. Verify with `go test ./internal/sessionlog` in `desktop/` that the writer reproduces both fixtures' bytes, the reader returns every field of both, every prefix of the handheld fixture's log reads as cut off at the right offset, a torn record stops the reading, unknown kinds and codes and short payloads are skipped and counted, another protocol version is refused naming both; and that the writer tests fail against scratch copies of each fixture with one byte changed.
- [ ] 1.3 Add `FuzzReader` (session-log: fuzzed log reader) seeded from both fixtures and the handheld log's truncations, and add it to the `fuzz` task's list in `mise.toml`. Verify `mise run desktop-test` replays it and `mise run fuzz --time 30s` runs it without a failure.

## 2. Converter

- [ ] 2.1 Add `desktop/cmd/spooder-log` (D7): CSV files per content, `-o`, `-f`, whole-file writes, the summary, the exit code. Verify with `go test ./cmd/spooder-log` the CSV text of a written log (the telemetry scenario's times and voltage column), no overwrite without `-f`, a cut-off log's files and summary, and a refused file among good ones giving a non-zero exit after the others are converted.
- [ ] 2.2 Build it in `mise run desktop-build` (`CGO_ENABLED=0`, `build/desktop/spooder-log`). Verify `mise run desktop-build` writes the binary and `build/desktop/spooder-log` converts the handheld fixture's log.

## 3. Recorder

- [ ] 3.1 Add `desktop/handheld/internal/recorder` (D3, D5): the log folder from `$SDCARD_PATH` or `/mnt/SDCARD` (or a given directory), the counter rule and its atomic file, `O_EXCL` and the directory sync, the free-space check, the bounded queue with drops and the dropped event, the 64 KiB buffer with flush and `fsync` every 2 s, `Sync` bounded to 1 s (D3a), `Close` with the log end, a write error stopping it with its reason, and the `logging-off` setting. Verify with `go test ./internal/recorder` in `desktop/handheld` each of these on an injected clock and file system, that a blocking file never blocks the enqueue, and that the drop test fails with the queue made blocking.
- [ ] 3.2 Add the tap to `internal/udplink` (D4). Verify with `go test ./internal/udplink` that it receives accepted datagrams' bytes with their receive times and sent frames' bytes, and nothing for rejected datagrams, held ticks or failed writes.
- [ ] 3.3 Record the quality, the leave, resume and network events in `internal/app`, and call `Sync` before the suspend script and the power-off (D3, D4). Verify with `go test ./internal/app` each event on the injected link and runner, `Sync` running before the suspend and power-off commands, the quality record once a second, and, with a fake file whose `fsync` blocks 2 s, that the suspend command and the power-off command each run between 1.0 and 1.2 s after the confirmation and that the log, once `fsync` returns, holds the sync timed out event before the resumed event (D3a); and that this test fails with the bound removed.
- [ ] 3.4 Give `feedback.Detector` an observer of detected events before the repeat guard, and run the detector in the drive loop with or without an audio device (D4). Verify with `go test ./internal/feedback` that the observer sees every gesture accepted and refused, including those the repeat guard drops, and that sound behaviour is unchanged (the existing tests pass).

## 4. Start screen and settings screen

- [ ] 4.1 Add `desktop/handheld/internal/settings` (D6): rows, selection, the logging and sound toggles kept at once, the log count and size, the delete confirmation with its 3 s window, deleting only `handheld-NNNNNN.splog`. Verify with `go test ./internal/settings` each, including that `notes.txt` and the counter file survive a delete.
- [ ] 4.2 Make the start screen's states one state type with one transition function, add the ready state (A DRIVE, X SETTINGS, B QUIT), X SETTINGS on the failed state, and draw the settings screen in `cmd/spooder-handheld` (D6); start the recorder when driving starts, `--log-dir` off the device, and the log chip on the drive screen (recording, or stopped with its reason). Verify with `go test ./cmd/spooder-handheld` (in the device build image, as its SDL tests need) the transitions, that no datagram is sent before A in the ready state, the ready and settings screens and the log chip in the layout and drawing tests.
- [ ] 4.3 Extend `desktop/handheld/e2e` (D8): a run against the virtual robot with `--log-dir`, then the log read with `desktop/internal/sessionlog`. Verify `mise run e2e` passes with the log ending cleanly and holding robot frames of every type, about 50 commands a second and one quality record a second.

## 5. Documentation

- [ ] 5.1 Render `docs/images/handheld-*.png` (the ready state, the settings screen, the log chip) with `SPOODER_SCREENSHOTS`; update `docs/handheld.md` (the ready state, the settings screen, where logs are, fetching them), `docs/development.md` (`spooder-log`), `docs/screenshots.md`, `desktop/CLAUDE.md` (`internal/sessionlog`, `cmd/spooder-log`, `internal/recorder`, `internal/settings`, the tap), `test/CLAUDE.md`, the root `CLAUDE.md` command list (`desktop-build`), the `spooder-hardware-check` skill (the settings screen, fetching and converting logs) and `CHANGELOG.md` under Unreleased. Verify by reading them against the spec deltas.

## 6. Gates

- [ ] 6.1 Run every gate, one at a time: `mise run lint`, `mise run test`, `mise run build` (with and without `--serial`), `mise run build-bridge`, `mise run desktop-test`, `mise run desktop-build`, `mise run e2e`, `mise run handheld-test`, `mise run handheld-build` and `mise run handheld-package`. Verify all pass.

## 7. On the devices

- [ ] 7.1 On the TrimUI with the bridge in WiFi drive and the robot on its supply: the ready state names the network and nothing moves until A; the settings screen switches logging and the sound, kept after restarting the pak, and deletes logs after the second A; a drive of a few minutes with a walk, a gesture, a suspend and resume and a leave writes `Spooder/logs/handheld-NNNNNN.splog` at the card's root (record whether `SDCARD_PATH` was set), and `spooder-log` on a computer converts it with a clean end and the expected counts.
- [ ] 7.2 On the TrimUI: pull the battery (or hold Power past NextUI's forced power-off) 30 s into a logged run; the log reads as cut off and holds at least the first 28 s. Run with `SPOODER_DRAW_TIMING=1` and record the longest redraw and whether any records dropped event appears over a 10-minute drive (sizes the queue, design open question 8).

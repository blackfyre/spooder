## Purpose

The session log: one file format in which a device that sees the link (the handheld now, the bridge in `bridge-sd-log`) records a driving session's frames, link quality and events with their times, and the desktop reader that checks a log and converts it to CSV for evaluating power limits, gaits and faults.

## ADDED Requirements

### Requirement: Log file format
A session log SHALL be a binary file, all multi-byte integers little-endian, made of a header followed by records. The header SHALL be: the four bytes `SPLG`; the format version (1); the writer (1 the handheld, 2 the bridge); the writer's link protocol version; a flags byte (bit 0: the wall-clock start is known); the session counter (32 bits); the wall-clock start in milliseconds since the Unix epoch (64 bits, 0 when not known); the length of the writer's build identity (0 to 64) followed by that many printable ASCII bytes; and a CRC (16 bits, the link protocol's CRC) over every header byte before it. Each record SHALL be: its kind (8 bits); its payload length (16 bits, at most 1024); its time in milliseconds since the log's start, an instant on the writer's monotonic clock that the writer takes when it opens the log, before any record's time can be taken (32 bits; a time before the start is written as 0); the payload; and a CRC (16 bits, the link protocol's CRC) over the kind, length, time and payload. The record kinds SHALL be:
- 1, robot frame: exactly one link frame as the writer received it, byte for byte;
- 2, sent frame: exactly one link frame as the writer sent it, byte for byte (the handheld's command frames; the bridge's command and calibration set frames);
- 3, handheld link quality: the sent, send-error, invalid, lost, late and dropped counts since the run started (32 bits each), the robot frames received in the last whole second for telemetry, pose, diagnostics and calibration report (16 bits each), the WiFi signal level in dBm (signed 8 bits) and a flags byte (bit 0: the signal level is known; bit 1: `wlan0` is off the network the run started on);
- 4, event: an event code (8 bits) and its detail. Codes 8 and 9 are every writer's: 8 records dropped (the count, 32 bits), 9 log end. Codes 1 to 7 and 10 to 127 are the handheld's: 1 leave started (the action: 1 exit, 2 suspend, 3 power off); 2 leave ended (the action, then 1 confirmed or 2 timed out); 3 resumed from suspend (the wall-clock time in milliseconds since the Unix epoch, 64 bits, 0 when not known); 4 network lost; 5 network regained; 6 gesture accepted (the gesture id); 7 gesture refused (the gesture id); 10 sync timed out (the milliseconds waited, 16 bits). Codes 128 to 255 are reserved for the bridge.

Record kinds and event codes SHALL be allocated only by this capability, each number with one meaning for every writer, so that the reader decodes a record by its kind and code alone.

A writer SHALL write the records in the order they are handed to its log, and SHALL end a log it closes normally with the log end event. A record's time SHALL be when its frame was received or sent, or its event happened; records handed over from different parts of a writer (a receive path, a send tick, a sampler) MAY therefore have times earlier than the record before them, and a reader SHALL NOT treat such a time as damage. New record kinds, event codes and fields appended to a payload SHALL NOT change the format version; a change that makes an existing log read differently SHALL.

#### Scenario: Common primitives
- **WHEN** any writer encodes the headers and the record framings listed in `test/golden/session_log_common.txt` (each a header's fields, or a record's kind, time and payload bytes)
- **THEN** its bytes equal the fixture's, byte for byte

#### Scenario: Handheld log bytes
- **WHEN** the handheld's writer writes the log described in `test/golden/session_log_handheld.txt`
- **THEN** its bytes equal the fixture's, byte for byte

#### Scenario: Record time
- **WHEN** a robot frame is received 1.234 s after the log's start
- **THEN** its record's time is 1234

### Requirement: Reading a log
The reader SHALL refuse a file whose header is not a valid version-1 header (magic, length or CRC), naming the reason, and a file of a higher format version, naming the version. It SHALL read the records in order and stop at the first record that runs past the end of the file or fails its CRC, keeping every record before it and reporting the log as cut off at that byte offset; it SHALL NOT read past that point. A log whose last record is the log end event SHALL be reported as ended cleanly, any other as cut off. It SHALL skip a record of an unknown kind, an event of an unknown code, and a robot frame record whose payload is not exactly one valid robot frame or a sent frame record whose payload is not exactly one valid frame, counting each. It SHALL refuse a log whose header's link protocol version is not the reader's own, naming both versions, reading none of its records. Bytes appended to a known payload beyond its layout SHALL be ignored, and a known payload shorter than its layout SHALL be skipped and counted.

#### Scenario: Truncated tail
- **WHEN** a log is cut 5 bytes into its last record
- **THEN** every record before it is read, the log is reported cut off at that record's offset, and no error stops the conversion

#### Scenario: Torn record
- **WHEN** a record in the middle of a log has a payload byte changed
- **THEN** reading stops at that record, the records before it are kept and the log is reported cut off at its offset

#### Scenario: Clean end
- **WHEN** a log's last record is the log end event
- **THEN** the log is reported as ended cleanly

#### Scenario: Unknown kind
- **WHEN** a log holds a record of kind 200 between two robot frame records
- **THEN** both robot frames are read and one unknown record is counted

#### Scenario: Other protocol version
- **WHEN** a log's header names link protocol version 4 and the reader's is 5
- **THEN** the reader refuses the log, naming versions 4 and 5

#### Scenario: Time stepping back
- **WHEN** a sent frame record at 1001 ms is followed by a robot frame record at 1000 ms
- **THEN** both records are read in that order and the log is not reported as cut off

### Requirement: CSV conversion
The desktop module SHALL have a command-line converter that takes one or more logs and, for each, writes CSV files beside it (or in a directory given on the command line), named after the log with a suffix per content: robot frames by type (telemetry, pose, diagnostics, calibration report), sent frames by type (command, calibration set), link quality and events, writing only the files that have rows. Each CSV SHALL start with a header row; its first column SHALL be the record's time in seconds with three decimals, and the frame files' further columns the frame's sequence number and decoded fields, named and valued as the link protocol's golden file names them. The converter SHALL NOT overwrite an existing file unless told to, and SHALL write each file whole or not at all. For each log it SHALL print the writer, the session counter, the wall-clock start when known, the duration (the largest record time), the count of each record kind, the skipped records and whether the log ended cleanly or was cut off. It SHALL write no CSV file for a log the reader refuses (another link protocol version among the reasons) and SHALL exit with an error naming the file and the reason, after converting the others.

#### Scenario: Telemetry to CSV
- **WHEN** a log holding three telemetry records at 0.040 s, 0.080 s and 0.120 s is converted
- **THEN** the telemetry CSV has a header row and three rows, whose first column reads 0.040, 0.080 and 0.120 and whose voltage column holds each frame's voltage field

#### Scenario: Existing output
- **WHEN** a log is converted twice without being told to overwrite
- **THEN** the second run writes nothing for that log and says which file exists

#### Scenario: Cut-off log converted
- **WHEN** a log that is cut off is converted
- **THEN** the CSV files hold every record before the cut, and the summary says the log was cut off and where

#### Scenario: Log of another protocol version converted
- **WHEN** the converter is given a good log and a log whose header names link protocol version 4, with its own version 5
- **THEN** the good log's CSV files are written, no CSV file is written for the other, its error names versions 4 and 5, and the converter exits with an error

### Requirement: Fuzzed log reader
The log reader SHALL have a fuzz test seeded with the fixtures' logs and their truncations. For any input it SHALL check that the reader does not panic, never holds more than one maximum-length record of undecided bytes, returns only records that lie wholly within the input in order, and stops at the first record that fails. `go test` SHALL replay its seeds and saved failures, and `mise run fuzz` SHALL fuzz it with random inputs.

#### Scenario: Seeds replayed
- **WHEN** `mise run desktop-test` runs
- **THEN** the reader's fuzz test runs over its seed corpus and saved failures without random inputs

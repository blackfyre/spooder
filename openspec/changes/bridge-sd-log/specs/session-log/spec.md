## ADDED Requirements

### Requirement: Bridge records
The session log format SHALL define, for the bridge (writer 2), in addition to the record kinds and the shared event codes every writer uses, and without a change of format version:
- record kind 6, bridge link counts: the bridge decoder's accepted and rejected frame counts since the bridge started (32 bits each);
- event code 128, bridge log started: the boot mode (8 bits: 1 WiFi drive, 2 setup mode) and the bridge's time since power-up in milliseconds (32 bits), written as the first record of every bridge log.

The bridge SHALL record the frames it sends, command frames and calibration sets alike, as sent frame records (kind 2), report dropped records with the records dropped event (8), and end a log it closes in order with the log end event (9). The reader SHALL read kind 6 and event 128 with their fields (a shorter payload is skipped and counted, as for every known kind), and the converter SHALL write the bridge link counts to a CSV file of their own and name event 128 and its fields in the events file.

#### Scenario: Calibration set recorded
- **WHEN** the bridge in setup mode sends a calibration set frame while logging
- **THEN** the log holds a sent frame record (kind 2) whose payload equals the frame sent, and the converter writes it to the sent calibration set CSV with its decoded fields

#### Scenario: Bridge link counts converted
- **WHEN** a bridge log holding two bridge link counts records is converted
- **THEN** the bridge link counts CSV has a header row and two rows, each with the record's time and the accepted and rejected counts

#### Scenario: Bridge log start
- **WHEN** a bridge log written in WiFi drive 12.5 s after power-up is converted
- **THEN** the events CSV's first row is the bridge log started event at time 0.000 with WiFi drive and 12500 ms

#### Scenario: Bridge fixture
- **WHEN** the bridge's encoder or the desktop reader changes so that the bridge fixture `test/golden/session_log_bridge.txt` no longer round-trips (the bridge's encoder writes its bytes, the reader reads its records)
- **THEN** a host test or a desktop test fails

#### Scenario: Short bridge payloads
- **WHEN** a bridge log holds a bridge link counts record with a 7-byte payload and a bridge log started event whose payload stops before its time since power-up
- **THEN** the reader skips both and counts each as skipped, and the converter writes neither a bridge link counts row nor a bridge log started event for them

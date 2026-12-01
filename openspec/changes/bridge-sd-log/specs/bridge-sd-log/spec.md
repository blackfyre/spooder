## Purpose

Records what the bridge sees on its wired link to the robot, at full rate, to a microSD card in the bridge's TF slot, so a session's power, gait and faults can be investigated afterwards with the same decoder as the handheld's session log.

## ADDED Requirements

### Requirement: Logging only with a card
The bridge SHALL log only while a usable microSD card is in its TF slot. Without a card it SHALL write nothing, SHALL show no warning or fault for the missing card, and SHALL behave in every other respect as it does with logging. Logging SHALL run in every boot mode the bridge has.

#### Scenario: No card
- **WHEN** the bridge starts with the TF slot empty
- **THEN** the bridge drives the robot as usual, the status strip shows no SD card state, and the screen shows the log as absent in a muted tone only

#### Scenario: Card at power-up
- **WHEN** the bridge starts with a usable FAT32-formatted card in the slot
- **THEN** within 5 seconds of the start a new log file is being written on the card

#### Scenario: Setup mode
- **WHEN** the bridge runs setup mode with a usable card in the slot
- **THEN** it logs the link as it does in drive mode, including the calibration sets it sends and the calibration reports it receives

### Requirement: Recorded content
While logging, the bridge SHALL record, each with the time it was taken in milliseconds since the file's start (the `session-log` format's log start: an instant on the bridge's millisecond clock that the bridge takes when it opens the file, before any of the file's records is timed):
- every frame its decoder accepts from the robot, byte for byte as received, with the time of the link poll that decoded it;
- every frame it sends to the robot (command frames, and calibration sets in setup mode), byte for byte as sent, with the time it was sent;
- its decoder's accepted and rejected frame counts: once at the first link poll after the file starts, and afterwards at a link poll only when the counts differ from the last recorded ones and at least 1 second has passed since that record, holding the counts of that poll;
- the log's own events: the start of the file with the boot mode and the bridge's time since power-up, the number of records dropped since the last record that was written (see Logging never delays control), and the orderly end of the file.

It SHALL NOT record the handheld's datagrams, bytes its decoder rejected, or anything about the WiFi network.

#### Scenario: Robot frames at full rate
- **WHEN** the robot sends telemetry, pose and diagnostics frames for 60 seconds and the decoder accepts all of them
- **THEN** the file holds every one of them, in the order received, each identical byte for byte to the frame on the wire

#### Scenario: Command frames recorded
- **WHEN** the bridge sends a command frame every 20 ms for 10 seconds
- **THEN** the file holds 500 command frame records, each identical to the frame sent, and their times advance by about 20 ms each

#### Scenario: Corrupted frame
- **WHEN** a frame from the robot arrives with a bad CRC
- **THEN** the frame is not recorded, and the next decoder count record shows the rejected count one higher

#### Scenario: Unchanged counts
- **WHEN** the decoder's counts do not change for 10 seconds after a decoder count record
- **THEN** no further decoder count record is written in those 10 seconds

#### Scenario: Several changes within a second
- **WHEN** the counts change at every link poll for 3 seconds, starting just after a decoder count record
- **THEN** three decoder count records are written in those 3 seconds, 1 second apart, each holding the counts of the link poll that wrote it

### Requirement: Log file format
The log file SHALL be a session log in the format of the `session-log` capability, written by the bridge (writer 2), with the bridge's link protocol version, its build identity, the file's session number as the session counter, and the wall-clock start marked as not known. It SHALL use the record kinds and event codes that capability defines for robot frames, sent frames (command frames and calibration sets), the bridge's link counts, the bridge's log start, records dropped and the log end, so that the one reader and converter read both the handheld's and the bridge's logs. The bridge SHALL NOT write a record kind or event code that the `session-log` capability does not define.

#### Scenario: One converter
- **WHEN** a bridge log file is given to the desktop's session log converter
- **THEN** it converts the file as it converts a handheld log, its summary names the bridge as the writer, and a log closed in order is reported as ended cleanly

#### Scenario: Golden bridge log
- **WHEN** the bridge's record encoding changes so that it no longer produces the golden bridge log fixture byte for byte, or the converter no longer reads that fixture
- **THEN** a host test fails

### Requirement: File naming without a clock
Log files SHALL be kept in the folder `Spooder/logs/` on the card, named `bridge-NNNNNN.splog`, where `NNNNNN` is the file's session number in six decimal digits. Each new file SHALL take the highest session number of the bridge's log files already in that folder plus one, starting from 1 when there are none. The bridge SHALL NOT overwrite, rename or delete any file on the card, and SHALL NOT format the card. When session number 999999 is taken, the bridge SHALL NOT log on that card and SHALL show that the card's names are used up.

#### Scenario: Next session
- **WHEN** the card's log folder holds the bridge's files with session numbers 3 and 12
- **THEN** the next file the bridge starts has session number 13

#### Scenario: Card from another bridge
- **WHEN** a card already holding a different bridge's files with session numbers up to 40 is inserted
- **THEN** the next file has session number 41, and no existing file is changed

#### Scenario: Other files left alone
- **WHEN** the card holds other files in its log folder and elsewhere
- **THEN** they are neither changed nor counted as session numbers, including the handheld's `handheld-NNNNNN.splog` files copied into the folder

### Requirement: Card insertion and removal
The bridge SHALL detect a card inserted while it runs, and start a new file within 5 seconds of the insertion. It SHALL detect the removal of the card it logs to within 5 seconds, stop logging, and return to its state without a card. A file cut short by a removal SHALL keep every record that was durable before the removal (see Flush policy). Inserting or removing a card SHALL NOT restart the bridge or delay command frames.

#### Scenario: Card inserted while driving
- **WHEN** a usable card is inserted while the bridge drives the robot
- **THEN** within 5 seconds a new file is being written, and command frames keep leaving every 20 ms

#### Scenario: Card pulled while logging
- **WHEN** the card is pulled out while a file is being written
- **THEN** within 5 seconds the screen shows the log as absent, and, when the card's volume mounts on a computer and the file reads (a removal during a card or file system update in progress may damage either, see Flush policy), the file holds every record committed by the last completed sync before the removal

#### Scenario: Card put back
- **WHEN** the same card is put back after being pulled out
- **THEN** if the card's volume mounts, a new file with the next session number is started and the cut-short file is left as it was; if the removal damaged the volume so that it no longer mounts (see Flush policy), the screen shows the card error and the card is left unchanged

### Requirement: Flush policy
The bridge SHALL write the recorded data to the card at least once a second, and SHALL sync the file (its data and size committed to the file system) at least every 2 seconds. After a sudden loss of power or a removal of the card, when the volume mounts and the file reads, every record that a completed sync committed SHALL read back; records after the last completed sync, at most the last 2 seconds, MAY be lost. A cut that falls during any card or file system update in progress (a data write, a sync, a FAT or directory update, or the card's own internal update) MAY damage the file or the volume, so that it no longer mounts or the file no longer reads, and this requirement promises nothing for such a file or volume. After any cut the bridge SHALL NOT repair, reformat or rewrite a card at the next start; it SHALL mount the card as it does any card, SHALL show a card error if it does not mount, and SHALL otherwise start a new file and leave the earlier files as they are. When a file ends in order (its size limit reached), it SHALL be closed with an end record.

#### Scenario: Power cut while logging
- **WHEN** the bridge's power is cut while it logs, and afterwards the card's volume mounts and the file reads
- **THEN** the file reads back, with the same decoder, every record committed by the last completed sync, which was at most 2 seconds before the cut, and the reader reports the file as cut off

#### Scenario: Card damaged by a cut
- **WHEN** a cut during a card or file system update in progress has left a card that no longer mounts
- **THEN** at the next start the bridge shows a card error and changes nothing on the card

#### Scenario: Next start after a cut
- **WHEN** the bridge starts with a card that mounts and whose newest file was cut off
- **THEN** it starts a new file with the next session number and does not open, extend or repair the cut-off file

### Requirement: File size limit
A log file SHALL NOT grow beyond 64 MiB. Before the next records could take it past the limit, the bridge SHALL end the file and continue in a new file with the next session number, losing no record between the two. Each file's record times SHALL count from that file's own start, taken before any record of that file is timed, so that no record in the new file is timed against the earlier file's start.

#### Scenario: Long session
- **WHEN** a session logs more than 64 MiB
- **THEN** the log continues in a file with the next session number, and the records of both files together are complete and in order

#### Scenario: Times in the next file
- **WHEN** a file ends at its size limit while records are waiting to be written
- **THEN** every record in the earlier file is timed from the earlier file's start, every record in the next file is timed from the next file's start, the next file's bridge log started event is at time 0, and the earlier file's start plus its end record's time equals the next file's start

### Requirement: Logging never delays control
Logging SHALL NOT delay command frames, whatever the card does, including a card that stalls a write for a second or more: while logging, the longest interval between two consecutive command frames SHALL NOT exceed the 20 ms command period, counted in FreeRTOS scheduler ticks (the clock the link task schedules its sends on), as the bridge's longest command-frame interval report gives it. The link SHALL hand records to the log without waiting: handing over a record SHALL return at once, whether or not the log can take it. When the log cannot take a record, the record SHALL be dropped and counted, and the next record written SHALL be preceded by a record of how many were dropped. The screen SHALL show that records were dropped.

#### Scenario: Slow card
- **WHEN** the card stalls a write for 1 second while the bridge drives the robot
- **THEN** no two consecutive command frames are more than 20 ms apart, and no record is dropped

#### Scenario: Log refuses every record
- **WHEN** the log can take no record at all for 10 seconds
- **THEN** every hand-over returns at once, each refused record is counted, and the link's period is unchanged

#### Scenario: Card stalls too long
- **WHEN** the card accepts no data for long enough that the log cannot hold the records
- **THEN** no two consecutive command frames are more than 20 ms apart, the records that do not fit are dropped, the file shows how many were dropped at that point, and the screen shows that records were dropped

### Requirement: Full and failing cards
When the card has no room for the next write, the bridge SHALL make the records it already wrote durable, stop logging on that card and show that the card is full. When the card cannot be read as a FAT16 or FAT32 file system, or a write fails while the card is still present, it SHALL stop logging on that card and show a card error. A card that mounts but on which the bridge cannot start a file (creating the log folder, listing it, creating the file or writing its header fails) SHALL be treated the same way: as full when the card reports no room, as a card error when the card still answers, and as removed when it no longer answers. In both cases it SHALL NOT retry on that card until the card has been removed, and SHALL return to its state without a card on removal. Neither SHALL appear in the status strip or affect command frames.

#### Scenario: Card fills up
- **WHEN** the card runs out of space while a file is being written
- **THEN** the file keeps every record written before, the screen shows the card as full, the status strip is unchanged, and no new file is started until the card is replaced

#### Scenario: File cannot be started
- **WHEN** a card that mounts is inserted, but creating the log folder or the log file on it fails while the card still answers
- **THEN** the screen shows a card error, the bridge does not try again to start a file on that card, and removing the card returns the screen to showing the log as absent

#### Scenario: Unsupported card
- **WHEN** a card that holds neither a FAT16 nor a FAT32 file system (for example an exFAT card) is inserted
- **THEN** the screen shows a card error, nothing on the card is changed, and removing the card returns the screen to showing the log as absent

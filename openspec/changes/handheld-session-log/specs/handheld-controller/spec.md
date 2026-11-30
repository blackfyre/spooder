## ADDED Requirements

### Requirement: Session log
While logging is on (settings screen) the handheld SHALL record each run it drives in a session log (session-log: log file format) on the SD card, in the directory `Spooder/logs/` at the card's root, named `handheld-` and the session counter as six decimal digits, with the extension `.splog`. The handheld SHALL match these names without regard to case wherever it counts, sizes or deletes its logs. The session counter SHALL be one more than the highest of the counter it kept and the counters of the `handheld-NNNNNN.splog` files in that directory (other files, a bridge's logs among them, do not count), and a log SHALL never replace an existing file: when the name is taken, the handheld SHALL try the next counter, and after 16 names taken it SHALL drive without a log, the drive screen saying why. The log SHALL open when driving starts and SHALL hold, each with the time it was received or sent: every robot frame the handheld accepts (Received frames), as received; every command frame it sends; its link quality once a second; and its events: a leave started and ended, a return from suspend, `wlan0` leaving and rejoining the network the run started on, a gesture request accepted or refused (by the rules of sound feedback, whether the sound is on or off), and records dropped. It SHALL write the records in blocks, handing them to the card and syncing them at least every 2 s, so that a handheld that loses power while the card keeps up loses at most the last 2 s of the log. Before it runs the suspend script it SHALL sync the log, and before it powers off it SHALL write the log end event and close the log, waiting for either at most 1 s. When the sync has not completed within 1 s it SHALL go on with the suspend without waiting longer and SHALL enqueue a sync timed out event, written once the card takes records again after the resume. Before a power-off it SHALL restore WiFi power saving first, then close the log, then power off. When the close has not completed within 1 s it SHALL power off without waiting longer and enqueue nothing more: its log MAY then end without the log end event, and then reads as cut off (session-log: reading a log). Records handed to a closed log SHALL be dropped without blocking, and closing a closed log SHALL return at once without writing. A suspend SHALL then lose no record by itself; power lost while suspended, or a power-off, SHALL lose at most the records not yet synced: the last 2 s when the card keeps up, and those since the last completed sync when the card has stalled. A return from suspend SHALL continue the same log. However the run ends through the pak (Menu, a signal, power-off through the pak), the handheld SHALL write the log end event and close the log, except a power-off whose close did not complete within 1 s, after which the log MAY end without it. Closing the log SHALL wait for the card at most 1 s and SHALL come after WiFi power saving is restored: a card that has not completed the close within 1 s SHALL NOT keep the pak from exiting, and its log MAY then end without the log end event. Sending SHALL never wait for the card: records the card cannot take in time SHALL be dropped and counted, and the count logged once the card takes records again. When the card fails a write or is full, the handheld SHALL stop logging for the run and go on driving; when the card has less than 64 MB free at the start, it SHALL drive without a log. The drive screen SHALL show while a log is recorded, and that logging stopped, with the reason, when a problem stopped it or kept it from starting. Off the device the handheld SHALL log only into a directory given on its command line.

#### Scenario: One session, one file
- **WHEN** logging is on, `Spooder/logs/` holds `handheld-000041.splog` and the kept counter is 39, and the user drives and leaves with Menu
- **THEN** `handheld-000042.splog` is written, it holds every robot frame accepted and every command frame sent during the run, each with its time, and it ends with the log end event

#### Scenario: Names matched without regard to case
- **WHEN** `Spooder/logs/` holds `HANDHELD-000050.splog`, the kept counter is 12, and the user drives
- **THEN** the log is `handheld-000051.splog`, and the settings screen counts both files and deletes both

#### Scenario: Name taken at the create
- **WHEN** creating `handheld-000051.splog` finds the name taken (a file made after the folder was read)
- **THEN** the log is `handheld-000052.splog`; had 16 names in a row been taken, the handheld would drive without a log and the drive screen would say why

#### Scenario: Frames as received
- **WHEN** a telemetry frame is accepted during a logged run
- **THEN** its record's payload is the datagram's bytes, unchanged

#### Scenario: Power lost while driving
- **WHEN** the handheld loses power 30 s after driving started in a logged run, while the card keeps up
- **THEN** the log on the card reads as cut off and holds the records of at least the first 28 s after driving started

#### Scenario: Card stalls
- **WHEN** the card takes no record for 10 s while the handheld drives
- **THEN** command frames go on leaving every 20 ms, and once the card takes records again the log holds a records dropped event with the count dropped

#### Scenario: Card full
- **WHEN** a write fails because the card is full
- **THEN** the handheld goes on driving, writes no further record, and the drive screen shows that logging stopped because the card is full

#### Scenario: Logging off
- **WHEN** logging is switched off on the settings screen and the user drives
- **THEN** no file is written in `Spooder/logs/` and the drive screen shows no log being recorded

#### Scenario: Suspend continues the log
- **WHEN** a short Power press suspends the handheld during a logged run and it resumes
- **THEN** the log is synced before the suspend script runs, and after the resume the same log goes on with a resumed event

#### Scenario: Card stalled at a suspend
- **WHEN** a short Power press suspends the handheld during a logged run while the card holds the sync for 2 s
- **THEN** the suspend script runs about 1 s after Sleep is confirmed, not later, and after the resume the log holds a sync timed out event before the resumed event

#### Scenario: Power-off ends the log
- **WHEN** Power is held 2 s during a logged run while the card keeps up
- **THEN** the log on the card ends with the log end event and reads as ended cleanly

#### Scenario: Card stalled at a power-off
- **WHEN** Power is held 2 s during a logged run while the card holds every write and sync for 2 s
- **THEN** the power-off runs about 1 s after Sleep is confirmed, not later, after WiFi power saving is restored, and the log as synced when the power-off runs reads as cut off, holding the records synced before the stall, with no log end event

#### Scenario: Leave recorded
- **WHEN** Menu is pressed during a logged run and two telemetry frames confirm Sleep
- **THEN** the log holds a leave started event with the exit action, then a leave ended event with the exit action confirmed, then the log end event

#### Scenario: Card stalled at exit
- **WHEN** Menu ends a logged run while the card holds every write and sync for 10 s
- **THEN** WiFi power saving is restored and the pak exits about 1 s after Sleep is confirmed, not later

### Requirement: Settings screen
The handheld SHALL have a settings screen, reached by X from the start screen and never while driving, drawn in the Blackfyre look (Blackfyre screens). It SHALL show: logging, on or off; the sound, on or off; the handheld's logs (the `handheld-NNNNNN.splog` files in `Spooder/logs/`), by count and total size; and an action to delete them. The D-pad up and down SHALL move the selection, A SHALL switch the selected setting or start the selected action, and B SHALL return to the start screen as it was left; Menu SHALL quit as it does on the start screen. A switched setting SHALL be kept at once, for this run and the next. Logging SHALL be on unless switched off. The sound setting SHALL be the one Select + B switches (sound feedback). Deleting SHALL ask for a second press of A within 3 s, B or 3 s without it cancelling; while it asks, B SHALL only cancel, leaving the settings screen shown. It SHALL delete only the `handheld-NNNNNN.splog` files in `Spooder/logs/`, leaving everything else there (a bridge's logs and the kept counter among them); the counts SHALL then show what is left. Only presses SHALL act on the settings screen and on the start screen it returns to: a button still held when either screen appears SHALL do nothing until it is pressed again.

#### Scenario: Logging switched off and kept
- **WHEN** logging is selected on the settings screen, A is pressed, and the pak is quit and started again
- **THEN** the settings screen shows logging off, and the next run writes no log

#### Scenario: Sound switched from the settings
- **WHEN** the sound is switched off on the settings screen and the user then drives
- **THEN** no tone plays, the drive screen shows the sound is off, and Select + B switches it on again

#### Scenario: Delete confirmed
- **WHEN** `Spooder/logs/` holds three handheld logs, `bridge-000412.splog` and a file `notes.txt`, the delete action is selected and A is pressed twice within 3 s
- **THEN** the three handheld logs are deleted, `bridge-000412.splog`, `notes.txt` and the counter file are kept, and the screen shows no logs

#### Scenario: Delete cancelled
- **WHEN** the delete action is selected, A is pressed once, and 3 s pass, or B is pressed
- **THEN** no log is deleted, and after B the settings screen still shows

#### Scenario: Back to the start screen
- **WHEN** the settings screen was opened from the start screen's ready state and B is pressed
- **THEN** the start screen shows the ready state again and nothing has been sent; B still held there does not quit until it is pressed again

## MODIFIED Requirements

### Requirement: Blackfyre screens
Every screen the handheld shows, from start-up to exit, SHALL follow the Blackfyre design system's dark app palette and type: the window in `bf-ink`, panels in `bf-ink-raised` with a black outline, wells in `bf-ink-code`, text in `bf-surface`, labels, kickers, chips and keycaps in uppercase tracked JetBrains Mono, labels in `bf-ink-subtle`, what is read in Archivo, `bf-accent` the one accent with `bf-accent-on-dark` for orange text and `bf-on-accent` on orange fills, and status fills (`bf-ok`, `bf-warn`) always with a label. No screen SHALL be drawn by gabagool's or NextUI's own components. The start-up messages (the join message and any other start-up error) SHALL show on the pak's own start screen: the `Spooder.` title, a panel with the message and keycaps to retry (A), open the settings (X) and quit (B); a press of A SHALL retry the start, a press of X SHALL open the settings screen, and a press of B or Menu SHALL quit. While a start check runs, the start screen SHALL say so. When the start check passes, the start screen SHALL show that the handheld is ready, naming the bridge's network it is on (off the device, the address it drives), with keycaps to drive (A), open the settings (X) and quit (B); while the ready state or the settings screen shows, the handheld SHALL hold nothing the check started (WiFi power saving restored, no socket open), so that the power button, a signal, B and Menu act there as on the join message. A press of A SHALL run the start check again and start driving as soon as it passes on the network the ready state names; when it fails the start screen SHALL show the join message, and when it passes on another bridge's network the ready state SHALL name that network and wait for another press of A. A return from a suspend started on the start screen or the settings screen SHALL show the screen as it was; a press of X SHALL open the settings screen, and a press of B or Menu SHALL quit. The handheld SHALL send no command frame before A is pressed in the ready state. Every control held when driving starts, the A that started it among them, SHALL be ignored until released, as after a resume.

#### Scenario: Join message in the Blackfyre look
- **WHEN** the pak starts on a network that is not a bridge's WiFi drive network
- **THEN** it shows the join message on its start screen, in the Blackfyre palette, with the A RETRY, X SETTINGS and B QUIT keycaps, not on a gabagool message screen

#### Scenario: Retry from the start screen
- **WHEN** the join message shows, the user joins the bridge's network and presses A
- **THEN** the start screen shows the check under way, then the ready state naming the network

#### Scenario: Held A from the launcher
- **WHEN** the join message shows while A is still held from launching the pak, and A is released
- **THEN** the start is not retried until A is pressed again

#### Scenario: Ready, then drive
- **WHEN** the start check passes
- **THEN** the start screen shows the ready state with the A DRIVE, X SETTINGS and B QUIT keycaps, no datagram leaves the handheld, and a press of A shows the drive screen and starts sending, the held A acting as nothing in the mapping until released

#### Scenario: Network changed in the ready state
- **WHEN** the ready state names `spooder-drive-1a2b`, `wlan0` then moves to `Home WiFi`, and A is pressed
- **THEN** no datagram leaves the handheld and the start screen shows the join message

#### Scenario: Power saving while ready
- **WHEN** WiFi power saving is on at launch, the start check passes, and the user opens the settings screen and presses Power briefly
- **THEN** WiFi power saving is on when the suspend script runs, the settings screen shows again after the resume, and nothing is sent until A in the ready state has run the start check again

#### Scenario: Another bridge's network in the ready state
- **WHEN** the ready state names `spooder-drive-1a2b`, `wlan0` then moves to `spooder-drive-9f9f`, and A is pressed
- **THEN** no datagram leaves the handheld, and the ready state names `spooder-drive-9f9f` and waits for another press of A

#### Scenario: Settings from the start screen
- **WHEN** the start screen shows the ready state or the join message and X is pressed
- **THEN** the settings screen shows

### Requirement: Sound feedback
The handheld SHALL play a short tone, generated by the pak, for each of these events: a protection fault newly latched in fresh telemetry (the emergency stop's fault excepted), its emergency stop set, its emergency stop released, telemetry turning stale, telemetry fresh again, a gesture request that the robot is not playing 600 ms later, a gesture request that fresh telemetry reports playing, and the start of a leave. Each event SHALL have its own tone, at about -12 dBFS before the device's volume. What is already so when the run starts or resumes from suspend SHALL NOT sound, and the first fresh telemetry since then SHALL NOT sound as telemetry fresh again. During a leave, telemetry turning stale and fresh again SHALL NOT sound; the other events SHALL. One event SHALL sound at most once a second, and an event that cannot sound within a second of happening SHALL be dropped; a fault, the emergency stop set and the link lost SHALL take precedence over the confirmations, replacing one still playing. Select + B while driving, and the sound setting on the settings screen, SHALL switch the sound off and on without changing what is sent; both SHALL switch the same choice, and the choice SHALL be kept for the next run. The screen SHALL show while the sound is off. Without an audio device the handheld SHALL drive without sound.

#### Scenario: Silent start
- **WHEN** the pak starts, or resumes from suspend, and the robot's telemetry arrives 200 ms later
- **THEN** no tone plays; when telemetry then lapses for 500 ms and returns, the link lost and the link regained tones play once each

#### Scenario: Fault during a leave
- **WHEN** Menu starts a leave and a protection fault latches in fresh telemetry before Sleep is confirmed, and telemetry then lapses
- **THEN** the leave's tone and the fault tone play once each, and the lapse plays no tone

#### Scenario: E-stop set sounds once
- **WHEN** Select + Start sets the emergency stop, and Select + Start releases and sets it again within a second
- **THEN** the e-stop tone plays once for the first set, the release tone once, and the second set does not sound

#### Scenario: Gesture refused
- **WHEN** L2 + B requests wiggle and telemetry stays fresh without wiggle playing for 600 ms
- **THEN** the refused tone plays; had telemetry reported wiggle playing first, the accepted tone would have played instead

#### Scenario: Sound off kept
- **WHEN** Select + B switches the sound off and the pak is started again
- **THEN** a fault latching plays no tone, the screen shows the sound is off, and the stick mode is unchanged

#### Scenario: One choice in two places
- **WHEN** Select + B switches the sound off while driving, and the pak is quit and started again
- **THEN** the settings screen shows the sound off

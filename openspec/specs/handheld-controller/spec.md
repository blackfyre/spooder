# handheld-controller Specification

## Purpose
The handheld controller: a NextUI tool pak on a TrimUI Smart Pro that drives the robot through the bridge's WiFi drive and shows what the robot reports, and the rules for joining the bridge, leaving safely and building the pak.

## Requirements

### Requirement: Input mapping
The handheld SHALL map its controls to the same desired movement state as the bridge's gamepad mapping (gamepad-control: input mapping, stick modes and dead zone), with these handheld controls standing for the gamepad's: the sticks for the sticks, A, B, X and Y for `a`, `b`, `x` and `y`, L1 and R1 for `l1` and `r1`, L2 and R2 pressed beyond half travel for `l2` and `r2`, the D-pad for the D-pad and Start for `miscHome`. Select SHALL be a modifier with no function of its own; while it is held, Start, X, Y and B SHALL NOT act as `miscHome`, `x`, `y` and `b`, and a Start, X, Y or B pressed or held with Select SHALL NOT act until it is released, whichever button is released first. Select + Start (press) SHALL toggle the emergency stop. Select + X (press) SHALL switch the drive screen between its panels and the driving view, and SHALL change nothing that is sent. Select + B (press) SHALL switch the sound feedback off or on (sound feedback), and SHALL change nothing that is sent. Select + Y held 1 s SHALL request a fault clear, once per hold, in place of the gamepad's `thumbL` + `thumbR` hold. The handheld SHALL NOT request Calibrate. Menu and Power SHALL NOT reach the mapping. A connected controller SHALL be reported in every command frame while the handheld drives. A run, and a return from suspend, SHALL start with Sleep requested, as the bridge holds it at a session's start, so that Y leaves Sleep for Stand.

#### Scenario: Same state as the gamepad
- **WHEN** the same sequence of stick positions and presses is given to the handheld and to the bridge's gamepad mapping
- **THEN** both produce the same mode, translate, rotate, height, speed, gait, stride, gesture and counters

#### Scenario: Start in Sleep
- **WHEN** the handheld starts driving
- **THEN** its command frames request Sleep, and a Y press then requests Stand with the mode-request counter advanced by one

#### Scenario: Stand and walk
- **WHEN** Start is pressed while the robot is requested to stand
- **THEN** the next command frame requests Walk and the mode-request counter has advanced by one

#### Scenario: Gesture layer on the analogue trigger
- **WHEN** L2 is pressed beyond half travel and A is pressed
- **THEN** the next command frame carries the say-hi gesture with the gesture-request counter advanced by one, and A does nothing else

#### Scenario: Emergency stop
- **WHEN** Select is held and Start is pressed
- **THEN** every following command frame signals the emergency stop until Select + Start is pressed again, and the mode does not change

#### Scenario: Driving view toggle
- **WHEN** Select is held and X is pressed, and Select is released before X
- **THEN** the drive screen shows the driving view, the stride mode does not change, neither then nor when X is released, and X pressed alone afterwards toggles the stride mode

#### Scenario: Select released first
- **WHEN** Select + Start or Select + Y is pressed and Select is released while Start or Y is still held
- **THEN** no mode request and no Sleep toggle follow, neither then nor when Start or Y is released

#### Scenario: Fault clear by hold
- **WHEN** Select and Y are held together for 1 s
- **THEN** the fault-clear counter advances by one, Sleep is not toggled, and holding longer advances it no further

#### Scenario: Short Select + Y
- **WHEN** Select and Y are held together and released after 0.5 s
- **THEN** no fault clear is requested and Sleep is not toggled

#### Scenario: Select + B leaves the stick mode alone
- **WHEN** Select is held, B is pressed, Select is released and then B
- **THEN** the sound feedback switches and the stick mode is unchanged; B alone then switches the stick mode

### Requirement: Command datagrams
The handheld SHALL send one link-protocol version 3 command frame per UDP datagram to 192.168.4.1, port 52040, every 20 ms, with the sequence number advancing by one per frame, except while `wlan0` is off the network it started on (Joining the bridge), when it SHALL send nothing and the sequence number SHALL NOT advance. It SHALL send every datagram of a run from one socket bound once, so from one source port. It SHALL send nothing during the first 150 ms after it starts.

#### Scenario: Rate and sequence
- **WHEN** the handheld runs for 1 s after its start-up wait
- **THEN** a listener on the bridge's address receives about 50 datagrams, each exactly one valid command frame, all from one source port, with sequence numbers rising by one

#### Scenario: Start-up wait
- **WHEN** the handheld starts
- **THEN** no datagram leaves it in the first 150 ms

#### Scenario: Held off the network
- **WHEN** the handheld goes off its network for five ticks between frames with sequence numbers 2 and 3
- **THEN** no datagram leaves it in those ticks, and the next frame has sequence number 3

### Requirement: Received frames
The handheld SHALL accept a datagram only when it comes from the bridge's address and port and holds exactly one valid robot frame (version, type, length and CRC), of a type the robot sends (telemetry, calibration report, pose or diagnostics). It SHALL drop every other datagram, counting as invalid each one from the bridge's address and port, and SHALL never act on the contents of a dropped datagram.

#### Scenario: Valid telemetry
- **WHEN** a datagram from 192.168.4.1:52040 holds exactly one valid telemetry frame
- **THEN** the screen shows its values

#### Scenario: Invalid datagram
- **WHEN** a datagram holds a frame with a bad CRC, a valid frame with one extra byte, two frames, a command frame or a calibration set frame
- **THEN** it is dropped, the invalid count rises by one, and nothing on the screen changes but that count

#### Scenario: Foreign sender
- **WHEN** a valid robot frame arrives from another address or port
- **THEN** it is dropped and nothing on the screen changes

### Requirement: Drive screen
The handheld SHALL show one live screen, with two pages switched by Select + X. The panels SHALL show, from the newest telemetry: the robot's body mode, gait, whether servo output is on, the faults by name, the gesture being played, the supply voltage and the current; from its own state: the requested mode, height, speed, gait, stride mode, stick mode and emergency stop. Beside each requested value's label it SHALL name the controls that change it, and each SHALL show as pressed while its control is held and the press reaches that value (not while Select or L2 turns it to another function), as the controls along the bottom show their presses. The supply voltage and the current SHALL be shown in a colour for their band, from the protection limits the robot reports in its newest diagnostics frame: the fault colour at or past the limit at which protection faults (at or below the undervoltage voltage or at or above the overvoltage voltage; at or above the trip current), the warning colour within the warning band (within the gap between the brown-out and undervoltage voltages of either voltage limit; at or above the sustained current), and the ok colour otherwise; the value SHALL stay shown as the label, the colour SHALL be the screen's normal value colour while no limits have been reported or they are out of order, and muted while the values are stale. The driving view SHALL show the robot from a camera fixed behind it, looking forward and 45° down, in perspective, over a ground grid at the lowest foot, its legs placed from the newest pose frame (a leg never set since the robot started marked at its pivot, joints near or at their servo limits marked), with the body mode, the gesture being played, gait, output, supply voltage and faults from the newest telemetry. Both pages SHALL show the emergency stop and the link's state, and, while the newest telemetry reports bench simulation (bench-simulation: the simulation flag), that the robot is simulated, with its output shown as simulated rather than on. It SHALL show each frame type's values from the frame of that type with the newest sequence number, not replacing them with an older one, except that a type whose last shown frame was taken more than 500 ms ago SHALL be taken again from its next frame. It SHALL redraw at least 10 times a second. When no telemetry has arrived for 500 ms it SHALL mark the robot's values as stale, and when no pose frame has arrived for 500 ms the driving view as stale. While L2 is held beyond half travel, the handheld SHALL show a gesture overlay over either page, and SHALL close it when L2 is released; the overlay SHALL change nothing that is sent. It SHALL hold one tile for each gesture of the L2 layer, placed as their buttons are on the handheld (A, B, X and Y as a diamond, R2 beside it), each with the gesture's name and its button. A tile of a gesture the robot has a script for SHALL loop an animation of the robot playing that gesture, drawn from the joint angles the robot's own script produces; a tile of a gesture without a script SHALL show the standing robot muted and marked as not available yet. A gesture request SHALL light its tile for a moment; while the newest telemetry, not stale, reports a gesture playing, that gesture's tile SHALL stay lit. While the robot cannot start a gesture, because its newest telemetry is missing or stale or reports a body mode other than Stand or Perform, the overlay SHALL say that the robot must stand first. Which gestures have a script, and their animations, SHALL be kept equal to the robot's scripts by a check that fails when either changes without the other.

#### Scenario: Bench simulation shown
- **WHEN** telemetry arrives with the bench simulation flag set and output on
- **THEN** both pages show that the robot is simulated, and the output reads as simulated; after telemetry without the flag, neither does

#### Scenario: Fault by name
- **WHEN** telemetry reports the overcurrent fault
- **THEN** the screen names the overcurrent fault

#### Scenario: Driving view from the pose
- **WHEN** a pose frame arrives with leg 1's joints set and the other legs never set, and the driving view is shown
- **THEN** leg 1 is drawn from its pose and the others are marked at their pivots; 500 ms later, with no further pose frame, the driving view is marked stale

#### Scenario: Older telemetry after a newer frame
- **WHEN** telemetry 10 is shown, then diagnostics 14, telemetry 13 and telemetry 9 arrive
- **THEN** the screen shows telemetry 13's values, not telemetry 9's

#### Scenario: One type lost while the others arrive
- **WHEN** telemetry 10 is shown, then no telemetry arrives for 600 ms while pose and diagnostics keep arriving, and telemetry 140 then arrives
- **THEN** the screen shows telemetry 140's values

#### Scenario: Link lost
- **WHEN** no robot frame has arrived for 500 ms
- **THEN** the robot's values are marked stale and the time since the last frame keeps rising

#### Scenario: Overlay held open
- **WHEN** L2 is pressed beyond half travel on either page, then released
- **THEN** the overlay shows the five gesture tiles with their names and buttons while L2 is held, closes on release, and the command frames sent are the same as without the overlay

#### Scenario: Gesture without a script
- **WHEN** the overlay is open and the robot has scripts for say hi and wiggle only
- **THEN** the say-hi and wiggle tiles animate, and the dance, attack and ball tiles show the still standing robot marked as not available yet

#### Scenario: Request lights its tile
- **WHEN** the overlay is open and A is pressed
- **THEN** the say-hi tile is lit for a moment, and the command frame carries the say-hi request as it does without the overlay

#### Scenario: Playing gesture stays lit
- **WHEN** the overlay is open and fresh telemetry reports wiggle playing
- **THEN** the wiggle tile stays lit until telemetry no longer reports it or turns stale

#### Scenario: Stand first
- **WHEN** the overlay is open and the newest telemetry reports Sleep or Walk, or no telemetry has arrived for 500 ms
- **THEN** the overlay says that the robot must stand first; with fresh telemetry reporting Stand or Perform, it does not

#### Scenario: Scripts and animations in step
- **WHEN** a gesture's script changes in the robot's movement code, or one gains a script, without the handheld's gesture data being regenerated
- **THEN** a host test fails

#### Scenario: Driving view names the gesture
- **WHEN** the driving view is shown and fresh telemetry reports Perform with say hi playing
- **THEN** the driving view names say hi beside the body mode; with telemetry reporting no gesture, it reads none

#### Scenario: Hint key pressed
- **WHEN** the panels page is shown and the up button is held
- **THEN** the up key beside the requested height's label shows as pressed, and no other requested value's key does; with Select and Y held, the Y key beside the requested mode does not show as pressed

#### Scenario: Supply in its band
- **WHEN** the newest diagnostics report a brown-out of 4.8 V, an undervoltage of 5.2 V, an overvoltage of 6.8 V, a sustained current of 6 A and a trip current of 9 A, and fresh telemetry reports 5.4 V and 2 A
- **THEN** the voltage reads 5.40 V in the warning colour and the current 2.00 A in the ok colour; at 5.1 V and 9.5 A both read in the fault colour

#### Scenario: Supply without limits
- **WHEN** fresh telemetry reports 6.0 V and no diagnostics frame has arrived
- **THEN** the voltage reads 6.00 V in the normal value colour

### Requirement: Link quality
The handheld SHALL show the WiFi link's quality: the signal level of `wlan0`, the robot frames received per type in the last second, the invalid datagrams, the lost robot frames (gaps in the robot's sequence numbers) and the late ones (a sequence number behind the newest), counted since start, and the time since the last valid frame. The first valid frame of a run, after a resume and after 500 ms without a valid frame SHALL set the newest sequence number without counting a frame lost or late. It SHALL NOT show a round-trip time.

#### Scenario: Loss counted from sequence numbers
- **WHEN** robot frames arrive with sequence numbers 10, 11, 14
- **THEN** the lost count rises by two

#### Scenario: Late frame
- **WHEN** a robot frame with sequence number 12 arrives after 14
- **THEN** the late count rises by one and the frame is not taken as newer than 14

#### Scenario: Sequence wrap
- **WHEN** robot frames arrive with sequence numbers 254, 255, 0, 1
- **THEN** no frame is counted lost or late

#### Scenario: Gap or robot restart
- **WHEN** robot frames stop for 500 ms or more, or the handheld resumes from suspend, and the next frame's sequence number is any value
- **THEN** that frame is taken as newest and nothing is counted lost or late

### Requirement: Joining the bridge
Before it reports a link, the handheld SHALL read the network `wlan0` is on (`iw dev wlan0 link`) and SHALL check that its name is `spooder-drive-` followed by four lower-case hex digits. If it is not, or `wlan0` is on no network, the handheld SHALL NOT renew the lease. If the name matches, it SHALL check that `wlan0` holds an IPv4 address in 192.168.4.0/24; if it does not, it SHALL renew the lease once (`udhcpc -i wlan0 -n -q -t 5`) and check again. If either check fails, it SHALL tell the user to join the `spooder-drive-XXXX` network (password on the bridge's link page) in NextUI's WiFi settings, naming the network `wlan0` is on if any, and SHALL send no command frame until both checks pass.

While it runs, the handheld SHALL read the network `wlan0` is on at least once a second. While `wlan0` is not on the network the handheld started on, it SHALL send no command frame, its header's link chip SHALL read `OFF NETWORK`, and its robot panel, or on the driving view the view's title, SHALL name the network to rejoin. A read that fails SHALL leave the last verdict unchanged. When `wlan0` is on that network again, the handheld SHALL send again with Sleep requested, every control held at that moment ignored until released, and the next robot frame taken as newest, as after a resume.

#### Scenario: Joined
- **WHEN** `wlan0` is on `spooder-drive-1a2b` and holds 192.168.4.2
- **THEN** the handheld starts its link without running `udhcpc`

#### Scenario: Stale lease
- **WHEN** `wlan0` is on `spooder-drive-1a2b` and holds 192.168.0.23, and the renewal gives 192.168.4.2
- **THEN** the handheld runs `udhcpc` once and then starts its link

#### Scenario: Not joined
- **WHEN** `wlan0` is on `spooder-drive-1a2b` and has no 192.168.4.x address after the renewal
- **THEN** the handheld asks the user to join the bridge's network and sends no command frame

#### Scenario: Another network in the bridge's range
- **WHEN** `wlan0` is on `spooder-1a2b` (the bridge's setup network) or `Home WiFi`, holding 192.168.4.2
- **THEN** the handheld runs no `udhcpc`, asks the user to join the bridge's network naming the network `wlan0` is on, and sends no command frame

#### Scenario: Leaving the network while running
- **WHEN** the handheld started on `spooder-drive-1a2b` and `wlan0` moves to `Home WiFi` or to no network
- **THEN** within about a second it sends no more command frames, the link chip reads `OFF NETWORK`, and the robot panel or the driving view's title names `spooder-drive-1a2b`

#### Scenario: Rejoining
- **WHEN** `wlan0` is back on `spooder-drive-1a2b` after the handheld went inactive, with Y held
- **THEN** the handheld sends again, the first frame requesting Sleep, and Y changes nothing until released and pressed again

#### Scenario: Another bridge
- **WHEN** the handheld started on `spooder-drive-1a2b` and `wlan0` moves to `spooder-drive-9f00`
- **THEN** it stays inactive

### Requirement: Leaving safely
When Menu is pressed, or Power is pressed briefly or held, the handheld SHALL first request Sleep, keep sending command frames (none while `wlan0` is off the network it started on, Joining the bridge), and wait until two telemetry frames in a row, each newer by its sequence number than every robot frame taken before the press, report the body in Sleep or servo output off, for at most 3 s. When the robot frames' sequence numbers are taken afresh during the wait (after a gap of silence, or on rejoining the network), every telemetry frame taken from then on SHALL count as newer than the frames taken before the press (a frame older by its sequence number than the newest taken after the renumbering still SHALL NOT count), even when the frame that started the renumbering is discarded with the frames not yet taken on rejoining. While it waits, no control but Select + Start (the emergency stop) SHALL change what it requests. Only then SHALL it exit (Menu), run NextUI's suspend script (a short Power press) or power off (Power held 2 s). A second press during the wait SHALL NOT start another leave. With no telemetry arriving, it SHALL wait the full 3 s before it acts.

#### Scenario: Leave while walking
- **WHEN** Menu is pressed while the robot walks
- **THEN** the next command frame requests Sleep, and the pak exits only after two telemetry frames in a row report Sleep

#### Scenario: Delayed Sleep frame
- **WHEN** Menu is pressed while the robot walks, and a telemetry frame reporting Sleep then arrives that is older than the newest frame taken before the press, or newer but followed by telemetry reporting Walk
- **THEN** the pak does not exit on that frame

#### Scenario: Rejoin during a leave
- **WHEN** Menu is pressed, `wlan0` leaves the network the handheld started on and rejoins it while the handheld waits, and after the first tick back on it (which discards the frames not yet taken) two telemetry frames in a row report Sleep with sequence numbers at or behind the newest frame taken before the press
- **THEN** the pak exits on the second of those frames, before 3 s have passed since the press

#### Scenario: Late frame after a rejoin during a leave
- **WHEN** Menu is pressed, `wlan0` leaves and rejoins the network while the handheld waits, and after the rejoin a telemetry frame reporting Sleep arrives, then one reporting Sleep that is older by its sequence number than it, then one reporting Sleep that is newer than both
- **THEN** the older frame does not count, and the pak exits on the third frame

#### Scenario: Controls during the wait
- **WHEN** Y, Start or a stick is pressed while the handheld waits to leave
- **THEN** Sleep stays requested

#### Scenario: Robot does not confirm
- **WHEN** Menu is pressed and no telemetry reports Sleep or output off
- **THEN** the pak exits 3 s after the press

#### Scenario: Leave off the network
- **WHEN** Menu is pressed while `wlan0` is off the network the handheld started on
- **THEN** no command frame is sent, and the pak exits 3 s after the press

#### Scenario: Power pressed while standing
- **WHEN** Power is pressed briefly while the robot stands
- **THEN** Sleep is requested and confirmed before the suspend script runs

#### Scenario: Power held
- **WHEN** Power is held for 2 s
- **THEN** Sleep is requested and confirmed, or 3 s pass, before the handheld powers off

### Requirement: WiFi power saving
At start the handheld SHALL read the WiFi power-saving setting of `wlan0` and turn it off. However the pak exits (Menu, a signal, a crash of the binary, or power-off through the pak), it SHALL restore the setting it read, and stop every process it started. It SHALL restore the setting before it runs the suspend script or powers off, and turn power saving off again when a suspend returns.

#### Scenario: Normal exit
- **WHEN** power saving was on at start and the user leaves with Menu
- **THEN** power saving is on again after the pak exits

#### Scenario: Suspend
- **WHEN** power saving was on at start and the user suspends with Power
- **THEN** power saving is on when the suspend script runs, and off again after it returns

#### Scenario: Binary crashes
- **WHEN** the binary exits with an error while power saving is off
- **THEN** the launch script restores the setting it read

### Requirement: Packaging
The handheld SHALL be packaged as a NextUI tool pak, a folder `Spooder.pak` to be copied to `Tools/tg5040/` on the SD card, holding `launch.sh`, the binary for linux/arm64 and the SDL2 add-on libraries the device lacks, and delivered as a zip of that folder. The binary SHALL need no GLIBC symbol version above 2.31. The same program SHALL also build for desktop Linux (amd64), where it uses the address given on its command line instead of the fixed bridge address and skips the WiFi checks.

#### Scenario: Device binary
- **WHEN** the device build finishes
- **THEN** the binary is an aarch64 ELF whose highest required GLIBC version is at most 2.31, and the zip holds `Spooder.pak/launch.sh` and the binary

#### Scenario: Desktop start against the virtual bridge
- **WHEN** the handheld's start-up is given the virtual bridge's address on the command line and no device flag
- **THEN** it runs no WiFi step and no address check, and drives the virtual robot as it would the robot through the bridge

### Requirement: Sound feedback
The handheld SHALL play a short tone, generated by the pak, for each of these events: a protection fault newly latched in fresh telemetry (the emergency stop's fault excepted), its emergency stop set, its emergency stop released, telemetry turning stale, telemetry fresh again, a gesture request that the robot is not playing 600 ms later, a gesture request that fresh telemetry reports playing, and the start of a leave. Each event SHALL have its own tone, at about -12 dBFS before the device's volume. What is already so when the run starts or resumes from suspend SHALL NOT sound, and the first fresh telemetry since then SHALL NOT sound as telemetry fresh again. During a leave, telemetry turning stale and fresh again SHALL NOT sound; the other events SHALL. One event SHALL sound at most once a second, and an event that cannot sound within a second of happening SHALL be dropped; a fault, the emergency stop set and the link lost SHALL take precedence over the confirmations, replacing one still playing. Select + B SHALL switch the sound off and on without changing what is sent, the choice SHALL be kept for the next run, and the screen SHALL show while the sound is off. Without an audio device the handheld SHALL drive without sound.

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

### Requirement: Blackfyre screens
Every screen the handheld shows, from start-up to exit, SHALL follow the Blackfyre design system's dark app palette and type: the window in `bf-ink`, panels in `bf-ink-raised` with a black outline, wells in `bf-ink-code`, text in `bf-surface`, labels, kickers, chips and keycaps in uppercase tracked JetBrains Mono, labels in `bf-ink-subtle`, what is read in Archivo, `bf-accent` the one accent with `bf-accent-on-dark` for orange text and `bf-on-accent` on orange fills, and status fills (`bf-ok`, `bf-warn`) always with a label. No screen SHALL be drawn by gabagool's or NextUI's own components. The start-up messages (the join message and any other start-up error) SHALL show on the pak's own start screen: the `Spooder.` title, a panel with the message and keycaps to retry (A) and quit (B); a press of A SHALL retry the start, and a press of B or Menu SHALL quit. While a start check runs, the start screen SHALL say so.

#### Scenario: Join message in the Blackfyre look
- **WHEN** the pak starts on a network that is not a bridge's WiFi drive network
- **THEN** it shows the join message on its start screen, in the Blackfyre palette, with the A RETRY and B QUIT keycaps, not on a gabagool message screen

#### Scenario: Retry from the start screen
- **WHEN** the join message shows, the user joins the bridge's network and presses A
- **THEN** the start screen shows the check under way, then the drive screen

#### Scenario: Held A from the launcher
- **WHEN** the join message shows while A is still held from launching the pak, and A is released
- **THEN** the start is not retried until A is pressed again

### Requirement: Stopped body on the handheld
While fresh telemetry reports the body stopped, the handheld's screen SHALL show the body as `Stopped` in place of its last body mode, and SHALL treat the body as neither standing nor performing. When it waits to leave safely, a telemetry frame that reports the body stopped SHALL count towards the confirmation as one that reports the body in Sleep or servo output off does.

#### Scenario: Stopped body shown
- **WHEN** a fault stopped the body while it walked and the fault has been cleared without a new mode request
- **THEN** the handheld's screen shows the body as `Stopped`, not `Walk`

#### Scenario: Leaving while stopped
- **WHEN** Menu is pressed and the next two newer telemetry frames report the body stopped
- **THEN** the leave is confirmed and the handheld exits without waiting the full 3 s

#### Scenario: No gestures while stopped
- **WHEN** fresh telemetry reports the body stopped with Stand or Perform as its last mode
- **THEN** the handheld treats gestures as unavailable, as for any body neither standing nor performing

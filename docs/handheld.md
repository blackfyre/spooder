# The handheld controller

`Spooder.pak` is a NextUI tool pak for the TrimUI Smart Pro (Go, gabagool and SDL2, in `desktop/handheld/`). It drives the robot through the bridge's WiFi drive with the shared gamepad mapping (`core/gamepad_mapping`, ported to Go), and shows the robot's state and the WiFi link's quality on its 1280×720 screen.

## Install

1. Build the pak with `mise run handheld-package` (arm64, under rootless Podman). It writes `build/handheld/Spooder.pak.zip`.
2. Unzip it into `Tools/tg5040/` on the TrimUI's SD card, replacing any earlier `Spooder.pak`. Replacing the pak's folder resets its [settings](#settings): the sound and logging are on again. The [session logs](#session-logs) are outside the pak's folder and stay.
3. Put the card back in the TrimUI.

## Join and drive

1. Power up the bridge: it starts in WiFi drive.
2. Join the bridge's `spooder-drive-XXXX` network in NextUI's WiFi settings. The password is on the bridge's link page.
3. Start **Spooder** from Tools.
4. When the start screen shows it is ready, naming the bridge's network, press `A` to drive.
5. Press `Y` to stand the robot, then `Start` to walk it.

The pak starts only on a network named `spooder-drive-` and four hex digits: on another network, the bridge's setup network `spooder-XXXX` included, or on none, it names the network to join; on the bridge's network without a 192.168.4.x address, it renews its address once first. The start screen shows the check, then what to do: `A` checks again, `X` opens the [settings](#settings), `B` or `Menu` quits.

![The start screen: the join message naming the network the TrimUI is on, with the A RETRY, X SETTINGS and B QUIT keys](images/handheld-join.png)

When the check passes, the start screen shows the ready state, naming the bridge's network (off the device, the address it drives): `A` drives, `X` opens the settings, `B` or `Menu` quits. Nothing is sent until `A`, and the ready state holds nothing open (no socket, WiFi power saving as it was), so it can wait as long as you like. `A` runs the check again first: if the TrimUI has moved to a network that is not a bridge's, the join message shows; if it has moved to another bridge's network, the ready state names that network and waits for another `A`, so a second robot is never driven without a press made while its name shows. The `A` that starts driving does nothing in the mapping until it is released. Only presses act on the start and settings screens: a button still held when one appears does nothing until pressed again.

![The ready state: on spooder-drive-1a2b, nothing sent until A, with the A DRIVE, X SETTINGS and B QUIT keys](images/handheld-ready.png)

While it drives, it checks the network once a second: if NextUI's WiFi moves the TrimUI to another network, the pak sends nothing (the robot sleeps, as when the handheld goes out of range), the header's link chip reads `OFF NETWORK` and the robot panel (on the driving view, its title) names the network to rejoin. Back on that network, it sends again with Sleep requested; press `Y` to stand again. Another bridge's network counts as another network: restart the pak to drive that robot. The controls are in [Controls](controls.md#trimui-handheld).

## The drive screen

The panels page shows the robot (body mode, `Stopped` while the body is not running, output, supply voltage and current, gait, gesture, the source in control and the faults by name), what the pak requests, with small keys naming the controls that change each value (each presses down while its control is held, unless `Select` or `L2` turns it to another function), and the link's quality: the signal (also in the header, its dot green from -67 dBm, amber from -80 dBm, orange below), frames per type and second, invalid datagrams, lost and late frames, and the time since the last frame. The keycaps along the bottom press down while their control is held; the fault clear's fills as its hold runs. On both pages the supply voltage and current read green, amber or orange by band against the protection limits the robot reports in its diagnostics: amber within the gap between the brown-out and undervoltage limits of either voltage limit, or from the sustained current; orange at or past undervoltage, overvoltage or the trip current. The figures stay the label; before the robot has reported its limits they read white, and while stale, grey.

![The handheld's panels page while walking: the robot in Walk with output on, 6.04 V and 3.42 A in green, the requested mode, gait, stride, height, speed and stick mode with their keys (the up key pressed), and the link at 25 frames per second per type](images/handheld-driving.png)

`Select` + `X` switches to the driving view: the robot from a chase camera fixed behind it, looking forward and 45° down in perspective over a ground grid at the lowest foot, drawn from the robot's pose frames. Joints near or at their servo limits are ringed, the orange chevron marks the front, and the body mode, the gesture playing, gait, output, supply and faults sit beside it. The camera follows the body, and with no odometry the grid does not move as the robot walks.

![The driving view: the robot mid-stride from behind and above, its legs numbered 1 to 6, two joints ringed at their limits, a ground grid under it, and the body mode, gesture, gait, output, supply and an undervoltage fault beside it, the supply at 5.15 V in orange](images/handheld-driveview.png)

Both pages show the battery: a `BATTERY` cell with the pack voltage (`Off` without a battery measurement, `—` if the reading drops out during a warning or the fault), and a header chip while it needs attention: `BATTERY LOW - CHARGE IT` in the warning colour when the robot raises the low-battery warning, `BATTERY FLAT - UNPLUG IT` in the fault colour as soon as the low-battery fault latches, while the robot sits down or before it has started (unplug the pack, see [battery protection](getting-started.md#battery-protection)), and `BATT OFF` while the robot measures no battery.

While the robot reports bench simulation, a `SIM` chip leads the header on both pages and the output reads as simulated.

![The panels page in bench simulation: the SIM chip in the header, OUTPUT SIM on the robot panel, the modelled 6.00 V supply](images/handheld-simulation.png)

Faults are named chips, the emergency stop in orange. Holding `Select` + `Y` fills the fault clear's keycap until the clear is sent.

![The panels page with the emergency stop and undervoltage faults, the e-stop chip set in the header and the fault clear's hold part way](images/handheld-fault.png)

## Sound

The pak plays short generated tones, at about -12 dBFS, so the driver hears what happens without looking at the screen. The fault, link and gesture tones follow the robot's telemetry; the e-stop and leaving tones follow the pak's own e-stop flag and leave, so they sound even when no frame reaches the robot (off the bridge's network, for example):

| Event | Tone |
|---|---|
| A protection fault latched (the e-stop's excepted) | three short low beeps |
| E-stop set / released | a falling / a rising two-tone |
| Link lost (no telemetry for 500 ms, after it arrived) / regained (not at the start or a resume) | one low / one high tone |
| Gesture refused (not playing 600 ms after the request) | a short low buzz |
| Gesture accepted (telemetry reports it playing) | a short high blip |
| Leaving (Menu or Power) | a falling three-tone |

One event sounds at most once a second, and a safety tone cuts a confirmation short. The device's volume buttons set the level. `Select` + `B` while driving, or the sound row of the [settings](#settings), switches the sound off (a `SOUND OFF` chip shows in the header) and on again; both switch the same choice, kept in the pak's folder as the file `sound-off`. Whether NextUI's mute silences the pak has not been checked on the device yet; `Select` + `B` always does. Without an audio device the pak drives silently.

## Gestures

While `L2` is held beyond half travel, on either page, the gesture overlay covers the drive screen, and it closes when `L2` is released. It only shows the layer: the controls and the command frames are the same with it open. Its five tiles sit as their buttons do on the TrimUI, `A`, `B`, `X` and `Y` as a diamond with `R2` beside it, each with the gesture's name and its keycap, which presses down while the button is held.

- Say hi (`A`) and wiggle (`B`) have scripts: their tiles loop the robot playing them, drawn from the joint angles of the robot's own script every 50 ms, holding the last pose briefly before starting again.
- Dance (`X`), attack (`Y`) and ball (`R2`) have no script yet: their tiles show the standing robot muted and marked `NOT YET`, and the robot does not play them.
- A request lights its tile for a moment, marked `REQUESTED`. While fresh telemetry reports a gesture playing, its tile stays lit, marked `PLAYING`.
- `STAND FIRST` shows while the robot cannot start a gesture: no telemetry, telemetry stale for 500 ms, or a body mode other than Stand or Perform. The robot plays a gesture only from a settled Stand: release `L2`, then press `Y` to stand it from Sleep or `Start` to stop it walking, and wait for it to settle.

![The gesture overlay over the panels page: the five tiles as the TrimUI's buttons, say hi animating, wiggle lit in orange and marked PLAYING, dance, attack and ball muted and marked NOT YET, and L2 · GESTURES beside them](images/handheld-gestures.png)

Which gestures have a script, and the tiles' animations, come from `test/golden/gestures.txt`, which a host test writes from the robot's gesture player and keeps in step with it; the pak embeds a table generated from it (see [desktop/CLAUDE.md](../desktop/CLAUDE.md)).

## Settings

`X` on the start screen (the ready state or the join message) opens the settings screen; it cannot be opened while driving. The D-pad up and down select a row, `A` switches it, `B` returns to the start screen as it was, and `Menu` quits.

![The settings screen: logging on (selected), the sound on, and 3 logs of 4.5 MB to delete, the log folder below, with the select, A SWITCH, B BACK and MENU QUIT keys](images/handheld-settings.png)

- **Logging**: whether runs are recorded as [session logs](#session-logs). On unless switched off; kept as the file `logging-off` in the pak's folder.
- **Sound**: the same choice `Select` + `B` switches while driving.
- **Delete logs**: the count and total size of the handheld's logs. `A` asks to confirm, and a second `A` within 3 s deletes them; `B`, moving the selection or 3 s without the second `A` cancels. It deletes only the `handheld-NNNNNN.splog` files, leaving everything else in the folder (a bridge's logs and the session counter among them), so log numbers never restart.

A switched setting is kept at once, for this run and the next. Both settings live in the pak's folder, so installing a new `Spooder.pak` (which replaces that folder) turns logging and the sound back on. A setting the pak cannot save shows why at the bottom of the screen.

## Session logs

While logging is on, each run the pak drives is recorded in its own file on the SD card: `Spooder/logs/handheld-NNNNNN.splog` at the card's root (`$SDCARD_PATH`, or `/mnt/SDCARD` when NextUI does not set it), numbered by a session counter (kept in `Spooder/logs/counter`) because the TrimUI's clock may be unset. The log holds, each with its receive or send time, every robot frame the pak accepts as received, every command frame it sends, the link quality once a second (counts, frames per type, the signal and whether `wlan0` is on the bridge's network), and its events: a leave started and ended, a resume, the network lost and regained, a gesture accepted or refused, records dropped and the log's clean end. It takes about 25 MB an hour.

Records are written in blocks and synced every 2 s, so a handheld that loses power loses at most the last 2 s while the card keeps up. Before a suspend the log is synced, and it continues after the resume; before a power-off and on every exit through the pak it is ended and closed. The pak waits for the card at most 1 s each time: a sync still pending then is logged as timed out after the resume, and a log whose close did not complete may end without its end, reading as cut off. Sending never waits for the card: records the card cannot take in time are dropped, counted and logged. A full or failing card stops the log for the run and driving goes on; with less than 64 MB free at the start, the pak drives without a log.

While a log is recorded, a `LOG` chip shows in the drive screen's header, its dot muted while the file is made and green once recording. When a problem stops the log or keeps it from starting, the chip reads `LOG STOPPED` and the reason. With logging off there is no chip.

![The panels page while recording: the LOG chip with a green dot first among the header's chips](images/handheld-logging.png)

To fetch the logs:

1. Leave the pak and switch the TrimUI off.
2. Take out the SD card and put it in a computer.
3. Copy the `.splog` files from `Spooder/logs/`.
4. Convert each with `spooder-log` (built by `mise run desktop-build` to `build/desktop/spooder-log`):

   ```sh
   build/desktop/spooder-log handheld-000042.splog
   ```

   It writes CSV files beside the log (or into `-o <dir>`), one per content (`handheld-000042-telemetry.csv`, `-pose.csv`, `-diagnostics.csv`, `-calibration-report.csv`, `-commands.csv`, `-quality.csv`, `-events.csv` and the like, only those with rows), each row starting with the record's time in seconds, and prints a summary: the writer, the session counter, the wall-clock start when known, the duration, the count of each record kind, skipped records and whether the log ended cleanly or was cut off. It does not overwrite existing files without `-f`. Frame fields are raw protocol integers (millivolts, milliamps, the protocol's angle units), named as in `test/golden/protocol_v5.txt`. A log of another link protocol version is refused with both versions named; convert it with a `spooder-log` built from that version.

Delete them from the card on the settings screen, or from the computer.

## Leaving

Menu, a short Power press (suspend) and a 2 s Power hold (power off) first request Sleep, and act once two newer telemetry frames in a row report Sleep, output off or the body stopped, or after 3 s. If the pak stops sending without that, the bridge's 150 ms lapse makes the robot sleep. WiFi power saving is turned off while the pak runs and restored however it exits.

![The leave banner: Sleep requested and the pak waiting for the robot to confirm it](images/handheld-leaving.png)

## Without the board

`build/virtual-robot/virtual-robot --wifi-bridge` runs a virtual bridge in WiFi drive on 127.0.0.1:52040, and `mise run handheld-build` gives a desktop build (`build/handheld/amd64/spooder-handheld`) that drives it with `--addr 127.0.0.1:52040`. Off the device it logs only with `--log-dir <dir>`, into that directory with the same names and counter. On its start and settings screens a desktop keyboard stands in for the buttons: Enter is `A`, Backspace `B`, `x` `X`, the up and down arrows the D-pad, and Escape quits. The handheld's end-to-end tests (`mise run e2e`) drive the same pair.

Installing, joining and the on-device checks are in the [hardware check](../.claude/skills/spooder-hardware-check/SKILL.md).

# Controls

The TrimUI handheld is the robot's controller, through the bridge's WiFi drive. Its mapping is the shared gamepad mapping (`core/gamepad_mapping`, ported to Go and checked against the same golden steps), by the TrimUI's own labels, with `L2` or `R2` pressed beyond half travel for the triggers. The bridge has no controls of its own beyond the BOOT button (GPIO0: the page switch, and setup mode when held during the logo); the Bluetooth gamepad, the drive mode switch and the bridge's e-stop button were removed after v1.0.0.

## TrimUI handheld

| Input | Effect |
|---|---|
| Left stick (steer mode, default) | Y walks forward or back, X steers like a car (mirrored when reversing) |
| Left stick (crab mode) | Walk in any direction, strafing too |
| `B` | Toggle steer / crab |
| Right stick X | Turn, added to the steering in both modes |
| `Start` | Toggle Stand / Walk |
| `Y` | Toggle Sleep |
| `R1` / `L1` | Next / previous gait (starts in Wave) |
| D-pad up / down | Body height |
| D-pad right / left | Speed |
| `X` | Toggle stride: dynamic / fixed |
| `L2` beyond half travel + `A` / `B` / `X` / `Y` / `R2` | Gesture: say hi / wiggle / dance / attack / ball (from Stand; dance, attack and ball have no script yet, so the robot does not play them); while `L2` is held the drive screen shows the [gesture overlay](handheld.md#gestures) |
| `Select` + `Start` | Toggle the emergency stop |
| `Select` + `Y` held 1 s | Clear faults |
| `Select` + `X` | Switch the drive screen between its panels and the driving view (nothing sent changes) |
| `Select` + `B` | Switch the pak's [sound feedback](handheld.md#sound) off or on, kept for the next run (nothing sent changes) |
| `Menu` | Leave: Sleep first, confirmed by telemetry (Sleep, output off or the body stopped) or after 3 s |
| `Power` short / held 2 s | Suspend / power off, after the same Sleep request and wait |

Select is a modifier with no function of its own: a Start, X, Y or B pressed with it acts only as the combination, and not again until released. The pak starts in Sleep, so `Y` stands the robot and `Start` walks it. There is no Calibrate on the handheld; calibration stays on the bridge's portal and the desktop calibrator.

Clearing faults never restarts the body: until a new mode request, the bridge screen shows `STOPPED` (and the calibrator and the handheld `Stopped`) in place of the last mode.

## Stopping the robot

The handheld's `Select` + `Start` is the emergency stop in WiFi drive; it stays set if the handheld's link lapses. In the bridge's setup mode, the portal's Sleep stops the robot. In either mode, the desktop calibrator's e-stop on the robot's USB port, the robot's own power protection and the battery's XT60 plug also stop it.

# Getting started

## Toolchains

[mise](https://mise.jdx.dev) provides every toolchain. The SDKs are pinned git submodules.

```sh
mise install          # Python, PlatformIO, CMake, Ninja, Arm GNU toolchain, Go
mise run setup        # fetch the pinned submodules
```

The robot firmware needs power limits chosen for your servos and supply. Copy `firmware/servo2040/src/power_limits.example.h` to `power_limits.h` and adjust it. To have telemetry report the battery (pack) voltage, wire the divider the example file describes to J6 pin 8 (A2) and pin 16 (GND) and uncomment its two lines; without them the battery shows as not measured and [battery protection](#battery-protection) is off. With them, the battery limits in the same file (the cell count, 2 by default, and the warning, shutdown and restore voltages per cell) must be set too, or the build fails naming them. The servo model sets how fast the joints may turn: `SPOODER_SERVO_PROFILE` names it (default `MG996R`; the table is in `core/movement/servo_profile.h`).

## Try it without hardware

```sh
mise run desktop-sim
```

This builds the virtual robot and the calibrator, runs the robot in your terminal and opens the calibrator on its port. Click **Connect**, then **Calibrate**. In the terminal, `supply 7.5`, `estop on`, `load 5`, `unplug` or `bridge gamepad` exercise the faults and the arbitration, and `battery 7.1` or `battery 6.9` the low-battery warning and shutdown (the simulated pack starts charged, at 8.2 V; `battery 8.0` charges it again). `quit` or closing the window ends both.

The calibrator needs cgo and the Wayland, X11 and EGL development packages on Linux. `mise run desktop-deps` names any that are missing. `mise run desktop-install` adds it to your desktop's launcher with its icon.

The handheld runs without hardware too: `build/virtual-robot/virtual-robot --wifi-bridge` runs a virtual bridge in WiFi drive, and `mise run handheld-build` gives a desktop build that drives it with `--addr 127.0.0.1:52040` (see [the handheld controller](handheld.md)).

## Flash the boards

```sh
mise run build && mise run upload      # robot: copy the .uf2 to the Servo 2040 in BOOTSEL mode
mise run build-bridge                  # bridge: build...
mise run upload-bridge                 # ...and flash over USB-C (BRIDGE_PORT, or the one Espressif USB device)
mise run monitor                       # the robot's USB console; --frames decodes the link
```

Disconnect the bridge's 5 V feed on J8 before its USB-C port goes to a computer: J8's 5 V pin and USB-C VBUS are one net. The bridge's console (`mise run monitor-bridge`) shows only what is printed after it opens, so open it before resetting the board. A RESET also re-enumerates the port, so the first lines may still be missed (to be seen on the board); the board's screen shows the same start-up lines.

Flash both boards together when the link protocol changes. A mismatched pair fails safe: each side discards the other's frames, and the robot sleeps.

## Bench simulation

Bench simulation drives the real robot board end to end without its servo supply: gait, kinematics, telemetry, protection, the e-stop and the fault clear run on a modelled supply and servos, while the servo output stays forced off until restart.

1. Remove the servo supply, and leave the board for about 6 s so the supply sense drains.
2. Connect the Servo 2040 to a computer over USB.
3. Start or reset the board.
4. Watch LED 6: it blinks amber slowly until the computer has enumerated the board (about 1 s), then fast white until 3 s after start-up. Press USER once while it blinks white; a press while it is amber is refused.

LED 6 then shows violet for half of each second. A refusal shows on LED 6 for 3 s: red and amber means a supply was measured, red and blue means no USB host has enumerated the board. Restart the board to leave.

Telemetry flags the simulation, and the calibrator, the bridge screen and the handheld show `SIM`. If the servo supply is connected while simulating, the simulation supply fault latches and only a restart clears it. The [`spooder-hardware-check`](../.claude/skills/spooder-hardware-check/SKILL.md) skill has the details.

## Battery protection

With the battery divider wired and configured, the robot watches the pack, averaged over 1 s so a short sag while walking does not count. The figures are for the default 2S pack (per cell: 3.60, 3.50 and 3.80 V).

- **Warning, below 7.20 V.** Once the robot has started (standing, walking or sitting in Sleep), after 5 s below it; before the first start or after a fault has stopped it, at once. A started robot keeps going and still stands and walks on request, but a stopped one does not start again: the bridge screen shows `LOW BATT - CHARGE`, the calibrator `Battery low`, the handheld `BATTERY LOW - CHARGE IT`. Charge the pack. A pack below 7.20 V at power-up never moves the robot.
- **Shutdown, below 7.00 V for 5 s.** The low-battery fault latches: the robot sits down and switches its servos off, all six LEDs flash violet with red, and the bridge screen shows `BATTERY FLAT - UNPLUG`, the calibrator `Battery flat`, the handheld `BATTERY FLAT - UNPLUG IT`.
- **Unplug the battery** when the robot says so. The electronics keep drawing a few hundred mA from a plugged-in pack, which the robot cannot switch off, and that drains a flat pack into damage. Charge it before driving again.
- **Recovery.** Without the fault, the warning ends by itself once the pack averages 7.60 V or more. With the fault latched, a fault clear at or above 7.60 V clears it and ends the warning (the warning stays until then); the robot then waits for a new mode request, as after every fault. After a restart with a charged pack, the robot starts as at any power-up, on the controller's request once its 1 s battery average is ready.

Without the divider the robot reports battery protection off (`BATT OFF` on the bridge and the handheld, `Battery protection off` in the calibrator) and does not watch the pack: stop and charge it yourself. With no pack connected (USB power alone, or a supply feeding the servo converter directly) the check stays idle. An external low-voltage alarm on the pack remains a reasonable second guard. In bench simulation a connected pack is still judged.

## Wiring the link

| Bridge, header J8 | Servo 2040 (J6) |
|---|---|
| GPIO17 (TX) | J6 pin 13, GPIO21 (RX) |
| GPIO18 (RX) | J6 pin 14, GPIO20 (TX) |
| GND | J6 pin 16 (logic GND) |

3.3 V logic only, and no 5 V on these pins. Find J8's pins by signal: Waveshare's V1 and V2 schematics number them differently ([the board's reference](../hardware/waveshare-esp32-s3-touch-lcd-3.5/README.md)), and the other pin of 5 V's pair (pins 1 and 2) is the battery input. The bridge's power comes in on J8's 5 V pin ([wiring](wiring.md)). Nothing else is wired to the bridge: it starts WiFi drive at every power-up, and the [handheld](handheld.md) is its only controller and its e-stop (v1.0.0's drive mode switch and e-stop button were removed after it). The [hardware check](../.claude/skills/spooder-hardware-check/SKILL.md) covers joining the network and the probe's checks.

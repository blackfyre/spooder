---
name: spooder-hardware-check
description: Workflow for wiring, powering, flashing and bringing up the Spooder firmwares on the Pimoroni Servo 2040 and the Waveshare ESP32-S3-Touch-LCD-3.5 bridge — power and ground rules, J6 header and link wiring, the staged bring-up order (USB only, bench supply, one servo, all servos, then the bridge), what the serial console, LEDs and bridge screen show, bench simulation on USB only (the USER button on GPIO23, its LED patterns, refusal reasons and the simulation supply fault), how to exercise and verify power protection, battery protection (the low-battery warning and shutdown with an adjustable supply at the inlet, and what to do when the robot says unplug) and the emergency stop, the bridge's WiFi drive at power-up with the spooder-wifi-probe checks, the bridge's microSD log (card, files, screen, hot-plug, power cuts, full and bad cards, command timing under a stalled card), the TrimUI handheld controller (installing Spooder.pak, joining the bridge, its ready state and settings screen, its controls, leaving, fetching and converting its session logs, the on-device checks), the bridge's setup mode with the portal calibration workflow, and bench calibration with the desktop calibrator on USB (dialout, Linux packages, workflow). Use when a change must be confirmed on the robot or bridge, when flashing or boot fails, or when the user asks to flash, test on hardware or read a console.
---

# Spooder hardware check

`mise run test` and the firmware build are the automated gates. This workflow is the hardware gate.

- It needs the board connected and, for anything that moves, a person present.
- Tell the user before flashing anything that drives servos. Once the supply is accepted, the robot starts moving.
- Record results in the OpenSpec change being verified.

## Power and wiring rules (read first)

- **Servo supply:** into the screw terminals, rated 10 A continuous, reverse-polarity protected, servos up to 11 V.
  - With the board's "Separate USB and Ext. Power" trace intact, the terminal supply also feeds USB VBUS and J6 pin 17 (5V).
  - For any supply above 5 V, **cut that trace**, then power the logic from USB or a separate 5 V supply on J6 pin 17. J6 pin 17 is the board's 5V net, which is USB VBUS with no diode (schematic, `hardware/pimoroni-servo2040/`): feed it through a Schottky diode, or a computer on the USB port is back-fed.
- **Ground:** connect external logic ground (bridge, sensors) only to **logic GND**, on J6 pins 1, 3, 5, 11 or 16 or the Qw/ST GND.
  - **Never** use the servo-connector ground pins. The current shunt sits in the servo ground return, so current returned through it is mis-measured.
- **3.3 V logic only on J6.** No pin is 5 V tolerant.
- **Pull-ups:** the board has none on GPIO19–21 or 26–28. I²C sensors need breakouts with pull-ups, or 4.7 kΩ resistors to 3V3.
- **Bench supplies:** use a current-limited bench supply for first power-up and protection tests. Set the limit below the firmware's trip current.

J6 (unpopulated 17-pin header), pin → signal: 1 GND, 2 USER_SW (GPIO23, the BOOT/USER button), 3 GND, 4 RESET, 5 GND, 6 SWDIO, 7 SWCLK, 8 GPIO28, 9 GPIO27, 10 GPIO26, 11 GND, 12 GPIO19, 13 GPIO21, 14 GPIO20, 15 3V3, 16 GND, 17 5V. Allocation: see `spooder-firmware-shape`.

**Bridge link wiring** (three wires, 3.3 V on both sides, male-to-female Dupont jumpers: male ends into the bridge's 2×16 female header J8, female ends onto J6's pin header):

| Waveshare J8 | Servo 2040 |
|---|---|
| GPIO17 (TX) | J6 pin 13, GPIO21 (RX) |
| GPIO18 (RX) | J6 pin 14, GPIO20 (TX) |
| GND | J6 pin 16 (logic GND) |

- **Name J8's pins by signal, never by number alone.** Waveshare's V1 schematic and pinout image number GPIO17 as pin 16 and GPIO18 as pin 18, with pin 1 BAT and pin 2 5 V; the V2 (Rev 2.0) schematic swaps the two rows (GPIO17 pin 15, GPIO18 pin 17, pin 1 VBUS, pin 2 VBAT). Before wiring a board, find its 5 V pin with a meter (continuity with the USB-C VBUS pin on the unpowered board): the other pin of its pair (pins 1 and 2, across the two rows) is the battery input, and 5 V there would feed the charger's battery side. `hardware/waveshare-esp32-s3-touch-lcd-3.5/` has both pinouts.
- **5 V into J8's 5 V pin** from the logic buck (in the v2 mount through its inline connector, "Battery wiring" below), the lead ending in a crimped male Dupont pin. No second ground lead: the bridge's ground returns through the link's GND jumper to J6, the one ground point. J8's 5 V pin and USB-C VBUS are one net (D3 is a TVS to ground, not a series diode), so **disconnect the 5 V feed before USB-C goes to a computer**, and never power the bridge from both.
- **Never connect the boards' 5 V rails together.** In the v2 mount the bridge takes 5 V from the logic buck through its own inline connector ("Battery wiring" below), never from the Servo 2040's 5V; on the bench, power it from its own USB with that connector apart.
- Cross TX to RX. With the bridge unplugged, the robot's RX pull-up keeps the line idle.
- J8's GPIO9–11 are the TF card's lines and GPIO43/44 the ROM boot log's UART0: leave them unwired.

The bridge has nothing else wired: it has no drive mode switch and no e-stop button (v1.0.0's T-Display had both; they were removed after it). It starts WiFi drive at every power-up. The printed mount on the frame top still holds v1.0.0's T-Display; the Waveshare board's holder comes with `electronics-mount-v2`.

**Battery wiring** (2S pack in the frame bottom's bay; the rest on the frame top, in the printed electronics mount, `hardware/spooder-electronics-mount/`, whose README gives the cable routes and the assembly order; `docs/wiring.md` draws the same chain):

```mermaid
flowchart LR
    subgraph bay["Frame bottom bay"]
        PACK["2S LiPo 7.4 V<br/>5000 mAh, XT60 plug"]
        BMS["2S BMS 30–40 A<br/>(optional backstop)"]
    end
    subgraph deck["Frame top deck"]
        XT["XT60E-M inlet<br/>(power panel)"]
        FUSE["Inline fuse 15 A"]
        PLUS["WAGO 221-420<br/>+ splitter"]
        MINUS["WAGO 221-420<br/>− splitter"]
        SW["KCD4 rocker<br/>servo power"]
        BEC["Servo converter 20 A SBEC<br/>jumper at 6.0 V"]
        JN["Two WAGO 221-413<br/>one per pole"]
        BUCK["XL4005-M logic buck<br/>set 5.0 V, trimmer sealed"]
        D1["Schottky diode"]
        DISC["Inline connector<br/>(bridge 5 V disconnect)"]
        DIV["Divider 107 kΩ / 33.2 kΩ<br/>with 100 nF"]
        BR["Waveshare 3.5 inch bridge<br/>5 V (VBUS), GND"]
    end
    subgraph s2040["Servo 2040 (USB/ext trace cut)"]
        TERM["EXT screw terminals<br/>servo power"]
        J6["J6: pin 17 5V, pin 8 A2,<br/>GND pins 1, 3, 5, 16"]
    end
    SERVOS["18 × MG996R"]

    PACK -- "+ / −" --> BMS -- "+ / −" --> XT
    XT -- "+" --> FUSE --> PLUS
    XT -- "−" --> MINUS
    PLUS --> SW --> BEC
    MINUS --> BEC
    BEC -- "6 V, two pairs" --> JN -- "6 V + / −" --> TERM -- "servo headers" --> SERVOS
    PLUS -- "+" --> BUCK
    BUCK -- "5 V" --> D1 -- "pin 17" --> J6
    BUCK -- "5 V" --> DISC --> BR
    BUCK -- "IN− pin 1, OUT− pin 3" --> J6
    PLUS -- "+" --> DIV -- "A2 pin 8, GND pin 16" --> J6
    BR -- "GND pin 16" --> J6
```

- **Servo power:** pack → XT60E-M → 15 A fuse → + WAGO 221-420 → KCD4 rocker → servo converter (a JDHMBD 20 A SBEC) → the two WAGO 221-413s → screw terminals, in 12 AWG up to the converter and its own leads after it. The converter's input negative comes from the − 221-420, which takes the inlet's negative and nothing else. Set the converter's jumper to 6.0 V and check its output with a multimeter before connecting the Servo 2040 (the MG996R's limit is 7.2 V). Its heatsink plate's potential is not known yet (`electronics-mount-v2` task 2.5): treat it as live, and let nothing touch it.
- **Splitters:** each WAGO 221-420 is one potential (all ten clamps common), so one carries + and the other −, never both. Before wiring, check with a meter that every pair of each block's ten clamps conducts. The + block carries an orange mark, and the deck's engraved `+` and `−` mark their pockets.
- **The rocker is the servo power switch.** The XT60 is no longer the only switch: with the rocker off, the logic buck still powers both boards and the divider still draws from the pack. Unplug the battery at the XT60 after use.
- **Logic power:** one XL4005-M, the logic buck, from the + splitter (22–24 AWG), not from the 6 V servo rail, which sags under load. Set it to 5.0 V with a multimeter before connecting either board, then seal its trimmer (a dab of varnish or hot glue). It feeds J6 pin 17 through a Schottky diode (a 1N5819 inline on its output lead, in heat-shrink: about 4.7 V reaches the board) and the bridge's 5 V (VBUS) header pin through a single-way inline connector, so the boards' 5 V rails are never joined.
- **The logic buck's acceptance** (`electronics-mount-v2` task 2.4, not yet measured): with a 1.0 A load and 6.0 V in (3.0 V a cell), its output stays at or above 4.75 V. If it does not, record here the lowest input at which it holds 4.75 V; that input must be at most 7.00 V (`low-battery-shutdown`'s shutdown level), or the module is not fitted.
- **Back-feed:** the Schottky diode stops a computer on the Servo 2040's USB from back-feeding the buck. The bridge board has no diode from its USB-C VBUS (a ferrite bead only), so **disconnect the bridge's 5 V inline connector before plugging its USB-C into a computer**, and reconnect it afterwards. Never unplug its J8 jumper instead: J8 faces the holder, and a jumper refitted blind can land 5 V on the neighbouring BAT pin.
- **The bridge's header connections** are named by signal only: 5 V (VBUS), GPIO17 TX, GPIO18 RX and GND. Find the 5 V pin with a meter on the board before any wire goes on (`waveshare-bridge` task 8.1): 5 V on the BAT pin would feed the battery input.
- **One ground path:** the logic buck's IN− on J6 pin 1 and its OUT− on pin 3, the bridge's GND and the divider's ground on pin 16, the I²C sensors' ground on pin 5, pin 11 spare; at most two wires on any J6 pin. The pack's negative reaches the board only through the − splitter, the servo converter and the screw terminals, so servo current never returns through the thin logic wires, and the board's current shunt and reverse-polarity MOSFET stay in its path. At the fit check, confirm with a meter that the − splitter has no continuity to J6 GND with the converter's input wires out of it.
- **Rocker off, the pack reads low:** with no servo supply, the board's reverse-polarity MOSFET Q2 is off and the logic current returns through its body diode, so J6 GND sits about 0.5–0.7 V above the pack's negative and the measured pack voltage reads low by that drop (`low-battery-shutdown` then acts early, at a real pack of about 7.6 V for its 7.00 V level). Measure the drop at the fit check (`electronics-mount-v2` task 11.3) and record it here. With the rocker on, the offset is gone.
- **Battery sense:** 107 kΩ from the + splitter and 33.2 kΩ to logic GND (0.1 %, 100 nF across the 33.2 kΩ), as `telemetry-v5` specifies: its output on J6 pin 8 (A2, GPIO28), its ground on pin 16. 8.4 V reads as about 2.0 V. The firmware reads it only once `power_limits.h` configures it (`SPOODER_BATTERY_ADC_PIN`, `SPOODER_BATTERY_DIVIDER_RATIO`); see **Reading the battery voltage**. With it configured, battery protection (below) sits the robot down at 3.50 V per cell; without it, nothing watches the pack. The six sensor header inputs stay free for the end-stops.
- **Planned I²C sensors** (`add-body-sensing`): an IMU and a distance sensor on GPIO26 (pin 10, SDA) and GPIO27 (pin 9, SCL), their interrupt on GPIO19 (pin 12), 3V3 from pin 15 and ground on pin 5.
- **No fans:** none is fitted or wired. If the servo converter runs too hot with the cover on, one 30 mm fan goes into the cover's provision behind the inlet, its lead to the logic buck's output pads, before the diode, by hand.
- **XT60:** the panel inlet on the robot, the plug on the battery, so a disconnected pack's pins are never exposed.
- **BMS (optional):** between the pack and its plug in the bay, rated above the servos' surges (30–40 A), as a hard cut-off if the firmware or the robot is left on. It drops power at once; the firmware's battery sense is the graceful stop.

## Build and flash

**Robot (Servo 2040):**

```sh
# power_limits.h must exist (copy power_limits.example.h and set the limits for the fitted servos and supply)
mise run build            # commands from the bridge link (default)
SPOODER_SERVO_PROFILE=MG996R mise run build  # the fitted servo model (default MG996R; see core/movement/servo_profile.h)
# put the board in BOOTSEL: hold BOOT/USER, tap RESET; the RPI-RP2 drive must be mounted
mise run upload           # rebuilds, then copies the .uf2
mise run monitor          # USB console, timestamped text; Ctrl+C to exit
mise run monitor --frames # plus one line per link frame (--telemetry-every 10 to thin telemetry)

mise run upload --serial  # the USB serial keys instead of the link
mise run monitor --keys   # the console for that build: typed keys go to the robot
```

- `mise run monitor` only observes: it never sends a frame (no controller, no e-stop), so it can watch the robot while the bridge drives. Without `--keys` it writes nothing at all. `--port PATH` picks another port or a pseudo-terminal. `mise run monitor-raw` is the old raw console, in which frames show as junk.

- The default build ignores serial keys and drives the robot from the bridge or a USB host speaking the link protocol. For movement bring-up without either, use `mise run upload --serial`. `upload` rebuilds first and passes the flag on, so give it to `upload` itself, not only to an earlier `build`.
- In the default build, with no bridge and no USB host in control, the robot never leaves Sleep: LED 6 blinks amber fast (link stale).
- **Flash both boards together** whenever the link protocol version changes (`protocol::VERSION`, 5 now): build and flash the robot and the bridge from the same commit, and from the same commit reinstall `Spooder.pak` on the handheld (`mise run handheld-package`) and rebuild the desktop calibrator (`mise run desktop-build`). A mismatch shows as `Link: LOST` on the bridge and a sleeping robot; an older calibrator or pak shows no live telemetry, since each side discards the other's frames. Roll back all four from the previous commit.

**Bridge (Waveshare ESP32-S3-Touch-LCD-3.5):**

```sh
mise run build-bridge                         # first run downloads ESP-IDF and the toolchain
mise run upload-bridge                        # over USB-C: BRIDGE_PORT, or the one Espressif USB device
mise run monitor-bridge                       # the bridge's console (output only), same port choice
```

- **Disconnect the 5 V feed on J8 first**, every time USB-C goes to a computer (J8's 5 V pin is USB-C VBUS). USB-C alone powers the board while flashing.
- The USB-C port is the ESP32-S3's own USB-Serial-JTAG (`303a:1001`, `/dev/ttyACM*`, listed under `/dev/serial/by-id/usb-Espressif*`): no USB-serial chip, and no driver beyond the kernel's `cdc_acm`. `upload-bridge` and `monitor-bridge` refuse to guess when there is no Espressif device or several, and never pick the Servo 2040; set `BRIDGE_PORT` to choose.
- The console loses whatever was printed before a program opened the port: start `mise run monitor-bridge` first, then press RESET. A RESET also resets the USB-Serial-JTAG, so the port re-enumerates under the monitor; whether the first start-up lines survive that is still to be seen on the board (task 8.2 of `waveshare-bridge`). The screen's start-up log shows the same lines.
- Flashing overwrites whatever the board runs (for example Waveshare's factory demo).
- Buttons: BOOT (GPIO0, the setup and page button), RESET, and PWR (the AXP2101's power key; with no battery fitted, what it does is task 8.1's of `waveshare-bridge` to find).
- If flashing fails to connect, hold BOOT while tapping RESET (ROM download mode), flash, then tap RESET.

- If `upload` reports no RPI-RP2 drive, mount it first. The task looks it up with `findmnt` by its label.
- The console takes a second or two to re-enumerate after a reset.

## What the board shows

**Serial (USB):**
- `spooder robot: build <id>` on the first tick and each time a USB host connects after none was (so a console opened after boot sees it), before any other line of that tick. `<id>` is `git describe --always --dirty --abbrev=12` of the checkout built from (`-dirty`: uncommitted changes to tracked files; `unknown`: no git), with any byte outside printable ASCII shown as `?` and cut at 40 characters (so a long annotated tag can hide the hash and `-dirty`); compare it with the checkout, under the same rules, to tell a stale or mismatched flash;
- once per second: `supply <A> A (avg <A> A), <V> V; output on|off; body not started|running|stopped, mode <n>; faults 0x..; battery ...`, ending `; SIMULATION` in bench simulation (the supply readings are then the modelled ones; the battery stays measured). The battery part is `battery <state>` without a reading (`off`, unless the warning or the fault is latched), `battery <V> V, <state>` while its 1 s average fills (and for as long as no pack is connected: `battery <V> V, no battery`, or `low` or `flat` while the warning or the fault stays latched), then `battery <V> V (avg <V> V), <state>`, the state `no battery`, `ok`, `low` or `flat`;
- on the first tick, `battery protection off: no battery measurement`, or `battery protection: 2 cells; warning 7.20 V, shutdown 7.00 V, restore 7.60 V`;
- `output allowed: starting movement` when the body starts (boot, or restart after a fault);
- `movement stopped: waiting for the fault to clear and a new request` when a fault cuts output;
- `fault latched: <name> (<A> A, <V> V)` once per fault (`simulation supply` for the simulation supply fault), except the low-battery fault: `fault latched: low battery (<V> V, <V> V/cell): unplug the battery`, with the pack's 1 s average;
- `battery low: <V> V (<V> V/cell): charge the battery` when the warning is raised, `battery restored: <V> V (<V> V/cell)` when it ends;
- `start refused: battery <V> V (<V> V/cell): charge the battery` when the battery start gate refuses a start, at most once a second;
- `bench simulation: entered`, `bench simulation refused: servo supply present` or `bench simulation refused: no USB host`, once, on the tick of the USER press that decided;
- `point impossible to reach: (...) leg n` once per rejection;
- `servo profile <name>: joint speed budget <n> deg/s` on the first tick;
- `output rate backstop: <n> ticks held back; most: leg <n> <joint>, <deg> deg behind` after a status line, only when the backstop held a joint back since the last one. Expected only at speed dial 100, rarely: at the default dial it points to a bug or a calibration change made in one jump;
- `operator source: none|bridge|USB|conflict (bridge and USB): sleeping` on each change (default build).

In the default build, a connected USB host also receives binary link frames (telemetry, diagnostics and pose every 40 ms each, calibration reports in Calibrate) between the text lines. `mise run monitor` keeps them out of the text (and decodes them with `--frames`); a plain terminal (`monitor-raw`) shows them as stray characters. A text line marked `[n stray 0xA5]` held a byte 0xA5 outside a frame: debug text must stay ASCII.

**LEDs** (`core/status/led_pattern`; LEDs 1–5 = main indication, LED 6 = command source):

| Pattern | Meaning |
|---|---|
| All six pulsing amber | Waiting for a valid supply (USB only, supply off, or settling) |
| All six alternating a colour with red, brighter | Latched fault: cyan simulation supply (first, ahead of the e-stop), then the e-stop, violet low battery (ahead of the supply faults, so a flat pack that also browns out shows violet), white overcurrent, magenta brown-out, blue overvoltage, orange sustained current, yellow undervoltage |
| LEDs 1–5 slowly breathing blue | Body stopped: supply valid, waiting for a new command (after a fault, or a Sleep request at start) |
| Green, *n* of LEDs 1–5 lit | Running; *n* = mode + 1 (1 Initialise, 2 Stand, 4 Sleep, 5 Calibrate) |
| Load bar on LEDs 1–5 in the gait's colour | Walking: lit segments = supply current against the trip limit (1.8 A each at a 9 A trip); segments past the sustained limit are red. Gait colours: Tri green, Wave sky blue, Ripple violet, Bi yellow, Quad mint, Hop pink |
| LED 6 dim white | Commands from the USB serial hook |
| All six steady red | Emergency stop latched (from the bridge) |
| LED 6 cyan / blinking magenta / fast-blinking amber | Bridge link up with a controller / without one / link stale |
| LED 6 blue | A USB host with a connected controller is in control |
| LED 6 alternating magenta and cyan | Source conflict: the bridge and a USB host both claim control; the robot sleeps until one lets go |
| LED 6 blinking amber slowly (on half of each second), first 3 s after start-up | Bench simulation window open, USB not ready yet (no host has enumerated the board, or it suspended it): wait for white; a press now is refused |
| LED 6 blinking white (250 ms), until 3 s after start-up | Bench simulation offered and USB ready: press USER now to enter it (over whatever LED 6 would show) |
| LED 6 alternating red and amber (250 ms), 3 s | Bench simulation refused: a servo supply was measured (1 V or more on some tick since start-up) |
| LED 6 alternating red and blue (250 ms), 3 s | Bench simulation refused: no USB host (a charger, a host that has not enumerated the board, or one that suspended it) |
| LED 6 violet half of each second, its normal content the other half | In bench simulation, in every state, until the simulation supply fault latches (then all six show cyan and red) |

LED 6 here is the sixth LED, the command source; `core/status/led_pattern` counts from 0 and calls it LED 5 (`INPUT_LED`), as do the `add-bench-simulation` design and tasks.

**Serial keys** (only in a `--serial` build; type them in `mise run monitor --keys`):

| Key | Action |
|---|---|
| `s` | Stand |
| `w` | Walk forward |
| `r` | Walk rotating |
| `x` | Walk with no input |
| `g` | Next gait (starts in Wave) |
| `f` | Toggle fixed stride |
| `z` | Sleep |
| `c` | Calibrate |
| `+` / `-` | Raise or lower body height |
| `!` | Clear faults |
| `p` | Print readings now |

## Staged bring-up

Stop at the first stage that misbehaves.

1. **USB only, no servo supply.**
   - Expect pulsing amber, output off, and a voltage near 0 V with current near 0 A.
   - Expect no faults: an absent supply isn't a fault.
2. **Bench supply, no servos, current-limited.**
   - Raise it into the configured voltage window.
   - Within 500 ms, expect `output allowed: starting movement`, and the LEDs turn green.
   - Check the reported voltage against a meter (±2 %).
3. **Overvoltage and undervoltage.**
   - With no servos: raise the supply above `SPOODER_MAX_V`. Expect an overvoltage fault immediately, with output off. Restore, then `!` clears it.
   - Lower it below `SPOODER_MIN_V` for longer than the debounce time. Expect an undervoltage fault and Sleep.
4. **One servo, on output 1.**
   - Check a 1500 µs pulse on a scope or logic analyser: ±2 %, 20 ms period.
   - Unpowered outputs show no pulse.
5. **Overcurrent.**
   - Stall the servo by hand, briefly, or set the bench limit to just above the trip current.
   - Above `SPOODER_TRIP_CURRENT_A`, expect output off once the current has stayed there for `SPOODER_TRIP_PERSIST_MS` (60 ms: about 80 ms from the rise at worst), and the overcurrent LEDs. A shorter surge, such as all the servos starting together in Stand, does not trip.
   - Above `SPOODER_CEILING_CURRENT_A` (13 A), a single reading cuts output within 20 ms.
   - Clear with `!` once the current is normal. Nothing moves until you also give a new command (for example `s`), and the supply has been valid for 500 ms. The body then restarts from Initialise.
6. **One leg, then all 18,** with the robot on a stand, feet off the ground.
   - Boot runs Initialise, then Stand.
   - Then `w`, `g`, `r`, `z` (legs fold, then go limp), `s` (wakes through Stand) and `c`.
   - Walking is capped at the servo profile's joint speed budget: high speed dial settings walk no faster than the servos can follow, and strides at body height 100 are shorter. If the feet still lag or the current is high, lower the profile's load share (`core/movement/servo_profile.h`) and rebuild.
7. **Geometry and calibration.**
   - Measure the new frame's link lengths, and compare them with `kinematics::COXA/FEMUR/TIBIA_LENGTH`.
   - Recalibrate the joints per the `spooder-leg-kinematics` skill (live calibration in Calibrate, then export to `core/movement/calibration_defaults.cpp`), on the bench with the desktop calibrator (below).

### Reading the battery voltage

Telemetry carries the pack voltage as a sensor reading: `SENSOR_BATTERY` set and the voltage, or the bit clear when the build measures no battery (never 0 V for an absent one). Spooder's own `power_limits.h` leaves the divider unconfigured until it is wired.

1. Wire the divider (see **Battery sense**) to J6 pin 8 (A2) and pin 16 (GND).
2. In `firmware/servo2040/src/power_limits.h`, uncomment the two lines from `power_limits.example.h`: `SPOODER_BATTERY_ADC_PIN 28` and `SPOODER_BATTERY_DIVIDER_RATIO 0.2368f`. Both or neither, the pin 28 and a ratio between 0 and 1, or the build fails. This also switches battery protection on, with the battery limits in the same file (`SPOODER_BATTERY_CELLS` and the rest; the build fails naming them if they are missing).
3. Run `mise run upload`.
4. Read the voltage in one of three places: the calibrator's telemetry view (**Battery**, `not measured` without the divider) and its battery chart, `mise run monitor --frames` (`battery <V> V` on the telemetry line), or the bridge's drive page (`BAT <V>V` on the sensor line).
5. With a 2S pack at rest, compare it with a multimeter at the pack: within 2 %. If not, set the measured ratio in `power_limits.h` and repeat.
6. On USB power with no pack, expect at most 0.10 V with the reading still shown (the bit set).

In bench simulation the battery stays the measured reading; only the servo supply is modelled. Battery protection judges it as in live mode, so a pack connected during simulation can raise the warning and latch the low-battery fault (the modelled body sleeps; real output stays off); with none connected it reads `no battery` and is idle.

### Battery protection

With the divider configured, the robot judges the pack's 1 s average per cell (defaults for 2S in `power_limits.h`; the pack figures below):

| Average | 2S | What happens |
|---|---|---|
| Below 3.60 V per cell | 7.20 V | **Warning**: after 5 s while the body runs (run state Running, Sleep included; it keeps going and still follows requests), at once while it is not started or stopped. Telemetry flag bit 7; `LOW BATT - CHARGE` on the bridge strip, `Battery low` in the calibrator, `LOW BATT - CHARGE` on the handheld. While a pack is connected, a stopped or not yet started body does not start: the start is refused and only a new request after charging starts it |
| Below 3.50 V per cell for 5 s | 7.00 V | **Low-battery fault** (bit 7): the body sits down through Sleep and output stops; all six LEDs violet with red; `BATTERY FLAT - UNPLUG` on the bridge, `Battery flat` in the calibrator, `BATTERY FLAT - UNPLUG` on the handheld |
| At or above 3.80 V per cell | 7.60 V | Without the fault, the warning ends. With it latched, a fault clear clears it and only then ends the warning; the body then waits for a new mode request |
| Below 2.0 V per cell | 4.0 V | No battery (USB alone, or a supply feeding the BEC directly): idle, nothing latches |

Without the divider configured the console says `battery protection off`, the bridge shows `BATT OFF`, the calibrator `Battery protection off` and the handheld `BATT OFF`, and the robot behaves as before.

**When the robot says unplug** (the fault, on any front-end or the console): disconnect the XT60 at once. The buck converter, the Servo 2040 and the bridge keep drawing a few hundred mA from a plugged-in pack, which the firmware cannot stop, so a flat pack left connected is drained further into damage. Charge it before driving again. With the charged pack, a fault clear once the average reads 3.80 V per cell or more, then a new mode request, starts the robot again; after a restart it starts as at any power-up, on the controller's request once the 1 s average is available.

**Exercising it on the bench** (task 7.3 of `openspec/changes/low-battery-shutdown/tasks.md`): an adjustable bench supply at the pack inlet (the XT60, in place of the pack), current-limited above the walk's draw, with the robot on a stand and walking under the handheld (WiFi drive through the bridge) or the calibrator.
1. Lower the supply to 7.15 V. Within about 6 s once the 1 s average is below 7.20 V (the 5 s debounce, then the next telemetry frame), expect the warning on every front-end and `battery low: ...` on the console, the body still walking.
2. Lower it to 6.95 V. Within 6 s, expect the fault: the LEDs violet with red, `fault latched: low battery (...): unplug the battery`, and every front-end telling the operator to unplug. The body then sits down through Sleep and output stops once the legs have folded, about 1 to 2 s later (the fault forces Sleep; it does not cut output at once).
3. Raise it to 7.4 V, wait about 1 s for the average, and clear: the fault stays.
4. Compare the LEDs for the low-battery fault alone with a brown-out alone (the supply below the brown-out voltage at the BEC) side by side: violet against magenta. Record whether an operator can tell them apart.
5. Raise it to 7.7 V, wait about 1 s, and clear: it clears and the warning ends, and the body waits for a new request.
6. Power-cycle with the supply at 7.1 V and request Walk: the body does not start, and every front-end shows the warning telling the operator to charge. At 7.4 V after a power cycle, it starts.

## Bench simulation (USB only)

Bench simulation drives the real Servo 2040 end to end with no servo supply: gait, kinematics, pose frames, telemetry, protection, the e-stop and the fault clear behave as on a powered robot, while servo output is forced off and every servo call goes to a model (`core/robot/bench_sim`, spec `bench-simulation`). Both robot builds have it. It is for the desktop calibrator, the bridge and handhelds on the bench, never for a powered robot.

1. **Remove the servo supply,** and wait until its sense has drained: the 220 µF capacitor behind the voltage sense takes about 5.5 s to fall from 6 V to 1 V. A supply removed just before a reset still reads above 1 V and refuses entry.
2. **Connect the board's USB to a computer** (not a charger), and start it (RESET, or plug in). Do not hold USER while it starts: USER is the BOOT switch, and held through reset it enters BOOTSEL.
3. **Press USER once LED 6 blinks white** (within the first 3 s). Until a host has enumerated the board, about 1 s, LED 6 blinks amber slowly instead, and a press then is refused for no USB host; on a charger or a bare cable it stays amber. The robot runs live from its first tick meanwhile; offering simulation delays nothing.
   - Entered: `bench simulation: entered` on the console, LED 6 violet half of each second, the status line ending `; SIMULATION`. The modelled supply (a steady 6.0 V at load 1) settles for 500 ms like a real one; the body starts on the next new mode request after entry, not on one held from before.
   - Refused, LED 6 red and amber for 3 s, `bench simulation refused: servo supply present`: the supply read 1 V or more on some tick since start-up (connected, still draining, or USB 5 V on the servo rail through an uncut USB/ext trace). Remove it, wait about 6 s, RESET and press again.
   - Refused, LED 6 red and blue for 3 s, `bench simulation refused: no USB host`: no host has enumerated the board (a charger, a bare cable, a host still enumerating) or the host suspended it. When both gates fail, the supply reason is shown.
   - Only the first press after start-up decides; a refusal closes the window, and so does servo output switching on. A button held from start-up counts only once released and pressed again. A press after 3 s does nothing.
4. **In simulation,** telemetry sets `TELEMETRY_SIMULATED` (bit 5 of the flags byte) and reports the modelled output and readings: the desktop calibrator shows the `Bench simulation` banner and `on (sim)`, the bridge screen `SIM` in the status strip and `OUT SIM` on the drive page. USB loss or suspend does not end simulation (the USB gate is read only at the press).
5. **Leave** by restarting (RESET, power, the watchdog or a 1200-baud touch). Nothing records simulation, so the next start is live and offers it again. Unplugging USB powers the board off.

**Simulation supply fault.** If the real servo supply reads above the brown-out voltage during simulation, the simulation supply fault (protection bit 6) latches: all six LEDs alternate cyan and red, the body stops, the console prints `fault latched: simulation supply`, the calibrator names `supply in simulation` and the bridge `SIM SUPPLY`. A fault clear does not clear it; only a restart does, and the next start is live with the supply present. No servo moves either way: real output stays forced off until restart.

**Checks** (tasks 7.1–7.4 of `openspec/changes/add-bench-simulation/tasks.md`):
- **No pulse:** a logic analyser or oscilloscope on the servo signal pins, triggering on any rising edge and armed before the press, captures no edge from entry through Stand, Walk, a calibration change, an e-stop, a fault clear and a new request (with fewer than 18 channels, repeat per group of pins). A multimeter cannot show an isolated pulse.
- **Timing:** the diagnostics' longest tick working time stays below 20 ms during the window, at entry and while walking in simulation (the calibrator's charts tab).
- **Refusals:** the supply reason with the supply connected, then after removing it and an immediate RESET; entry after waiting about 6 s; the USB reason on a charger.
- **Supply fault:** connect the 6 V supply while walking in simulation; expect the fault above, the body stopped and no servo moving.
- **USB loss:** keeping the board on USB power, deauthorise the device (`echo 0 > /sys/bus/usb/devices/<port>/authorized`), authorise it again, then suspend and resume it; the robot stays in simulation throughout.

## Bridge bring-up

Robot on the bench supply with **no servos** until step 4; default (link) robot build.

The status screen has three pages: **drive** (the mode chip, voltage and current with bars, height and speed, the stride mode, `OUT ON`/`OUT OFF`, and the sensor line, `BAT 7.40V` first when the battery is measured, `BATT OFF` when it is not; a white tick on the current bar holds the recent peak and on the voltage bar the recent low, for 3 s before easing back; a value turns amber for a second when it sets a new high or a deeper sag), **power** (the last 60 s of voltage and current, `100 MS EXTREMES · 60 S`: each 100 ms sample the lowest voltage and highest current of every telemetry window since the previous one, so peaks between frames show, with the lowest voltage and highest current; the drive bars' held peak and low take the same window extremes) and **link** (frames per second each side accepts and rejects, the telemetry's age with the SD log's line beside it, the source the robot follows, the network, its password and the handheld's state). A short press of BOOT (GPIO0) shows the next page; the dots at the bottom mark the page. The header (mode, `STOPPED` in its place while the body is not running, the handheld's `WF` state, link state, and a green dot at the right while the SD log writes a file) and the status strip (`NO FAULTS`, or the e-stop, every latched fault, `LINK LOST`, `SOURCE CONFLICT`, `USB IN CONTROL`, `SIM` in bench simulation, and the battery right after the e-stop: `BATTERY FLAT - UNPLUG` for the low-battery fault or `LOW BATT - CHARGE` for the warning alone; filled orange or amber) are on every page.

1. **Bridge alone, on USB-C** (no 5 V feed on J8), with `mise run monitor-bridge` open before a RESET. The header shows `WF NONE` and `LOST`, the strip `LINK LOST`. The console prints `spooder bridge: build <id>` (the same form and rules as the robot's banner), then `spooder bridge: WiFi drive`, `Robot link: UART1 17/18`, the board bring-up (`board: AXP2101 set (DCDC1 3.3 V, VBUS 4.36 V / 1500 mA, camera rails off), panel reset`, or one `board: <step> failed: ...` line per failed step) and `WiFi drive: access point spooder-drive-XXXX, UDP port 52040`. The start-up log on the screen, after the logo, begins with `Build <id>` (`Build ..` and the id's end when it is longer than 32 characters), then `Boot`, the link line and `Board: power, panel ok` (or each failed step). The screen fills the 480×320 panel in landscape.
   - Then on the 5 V feed alone (USB-C unplugged first): the board starts and stays up with WiFi on.
2. **Link on a bench cable.** Wire the three link wires to J8.
   - Within a second the header shows `LINK` and the robot's mode (`STOPPED` until the body first starts), the strip `NO FAULTS`, and the drive page the supply voltage and current and `OUT ON`/`OUT OFF`. `USB IN CONTROL` or `SOURCE CONFLICT` in the strip means a USB host claims control too.
   - The link page shows about 50 frames per second accepted by the robot and about 75 by the bridge (telemetry, pose and diagnostics at 25 Hz each), none rejected.
   - LED 6 on the robot blinks magenta (link up, no controller).
   - Pull the cable: the strip shows `LINK LOST` within about 1 s on whichever page is shown, the power traces stop (a gap), and the robot sleeps (LED 6 fast amber).
3. **Handheld.** Join the handheld (or the probe's laptop) to the bridge's network and start it (next sections).
   - The header shows `WF CTRL`; `Y` on the handheld (or `--mode stand` on the probe) stands the robot (LED 6 cyan). The power page shows the stand's current and the sag it causes.
   - Check every row of the handheld's controls table, including the left stick's forward direction (+Y must walk forward).
   - Leave the pak or stop the probe: the robot sleeps.
4. **Emergency stop.** `Select` + `Start` on the handheld (or a probe run with `--estop`). The bridge has no e-stop button.
   - Screen: `E-STOP` in the strip, on every page. Robot: all six LEDs steady red, output off within 20 ms (scope a servo pulse line against the bridge's TX line).
   - Toggle it off: output stays off. Hold `Select` + `Y` for 1 s to clear: the header still shows `STOPPED`, with output off and no fault. Make a new mode request to move again (`Y` twice: Sleep, then back to Stand); the header shows the mode again.
   - The e-stop is kept through a lapse: see the probe's step 6.
5. **Timing under load.** With a logic analyser on the link TX, confirm a command frame at least every 20 ms while the screen changes many values.
6. **All 18 servos,** robot on a stand: walk through the controls again.

Record results in the OpenSpec change being verified.

## WiFi drive and the probe

WiFi drive, the bridge's only drive mode, turns it into a WiFi access point for one handheld; the build has no Bluetooth. The handheld is the TrimUI Smart Pro with `Spooder.pak` (next section); `spooder-wifi-probe` on a laptop stands in for it in the checks below. The bridge sends the robot a command frame every 20 ms from the handheld's; the emergency stop is the handheld's alone.

- **Boot:** power up or reset the bridge. The console shows `spooder bridge: build <id>`, then `spooder bridge: WiFi drive` and `WiFi drive: access point spooder-drive-XXXX, UDP port 52040`. The start-up log begins with `Build <id>` and names WiFi drive, `Net spooder-drive-XXXX` and `Handheld: UDP 52040`.
- **Screen:** the header's controller field shows `WF NONE` (no handheld), `WF IDLE` (a live handheld that clears its controller-connected flag) or `WF CTRL` (in control). The link page shows `NET spooder-drive-XXXX`, `PASS <password>` and `HANDHELD NONE`, `IDLE` or `IN CONTROL`. The drive page shows no stick mode.
- **Join:** join the laptop (or handheld) to `spooder-drive-XXXX` with the password on the link page. The password is made once, kept by the bridge, and differs from setup mode's. One station at a time: the laptop joins instead of the handheld, not beside it.
- **Setup mode** is the left-button hold during the logo; leaving it returns to WiFi drive.
- **Counts:** every 10 s, when they changed, the console prints the datagrams accepted, rate-limited, malformed, from another sender, stale and jumps, and the relay's drops and failed sends.

**Probe checks** (robot on the bench supply; build it with `mise run desktop-build`, then run `build/desktop/spooder-wifi-probe`; `--help` lists the flags). It sends a connected controller at 50 Hz to `192.168.4.1:52040` (`--addr`), after a 150 ms wait, and prints each second the frames sent, the robot frames received per type, the errors (datagrams that are not exactly one robot frame, with command frames counted among them) and the telemetry's body mode (`Stopped` while the body is not running), outputs and faults.

1. **Telemetry:** `spooder-wifi-probe` alone. About 25 telemetry frames a second arrive, errors and command frames stay at zero; the screen shows `WF CTRL`.
2. **Mode request:** `--mode stand` makes the robot stand (at `--mode-after`, default 300 ms). Restarting the probe gives no fault clear and no mode change until its own mode request.
3. **Lapse:** `--mode stand --pause-after 5s --pause-for 2s`. Within about 150 ms of the pause, plus the robot's own response, the robot sleeps and the screen shows `WF NONE`; after the pause the robot stays in Sleep (a new session requests Sleep until its first mode request).
4. **Flood:** `--mode stand --flood 1000`. The robot stands, the link page still shows about 50 frames per second accepted by the robot, and the bridge console's counts of all outcomes together (rate-limited included) grow by at most 4,000 datagrams per 10 s report while its rate-limited count stays at zero: the UDP task reads only within the budget and lwIP drops the rest. Stopping the probe (Ctrl+C) still makes the robot sleep.
5. **E-stop flag and recovery:** start a `--mode stand` run, wait for the stand, stop it (the robot sleeps with output on), and at once start `--estop --estop-clear-after 5s --clear-after 8s --mode stand --mode-after 10s`. `E-STOP` in the strip and output off at the first frame (within 20 ms); at 5 s the flag clears and output stays off (the emergency-stop fault stays latched); at 8 s the fault clear unlatches it, and the robot still does not move; at 10 s the mode request makes it stand. A mode request made after the latch but before the clear would also count, so keep `--mode-after` after `--clear-after` to see the two apart.
6. **Lapse with the e-stop on:** a `--estop --pause-after 3s --pause-for 2s` run. During the pause the screen shows `WF NONE` and still `E-STOP` (the flag is kept through a lapse), and output stays off. Stop the probe and clear the fault with a `--clear-after 1s` run.
7. **Second sender:** a second probe on the same laptop (another terminal, so another source port) is ignored while the first runs: the bridge counts it as another sender, and the robot follows the first.

Record results in `openspec/changes/add-wifi-drive/tasks.md` (tasks 6.1 and 6.2).

## Bridge SD log (microSD card)

With a card in the TF slot the bridge records the robot link to `Spooder/logs/bridge-NNNNNN.splog` in both boot paths (openspec `bridge-sd-log`; user docs `docs/bridge-sd-log.md`). Use FAT32 cards of 32 GB or less; keep an exFAT card and a nearly full one (a filler file leaving about 1 MB) for the bad-card checks. Convert files with `build/desktop/spooder-log` (`mise run desktop-build`). The build settings below are set with `PLATFORMIO_BUILD_FLAGS="-D<NAME>=<value>" mise run build-bridge`.

- **Console:** `SD log: card mounted, <n> MB`, `SD log: recording Spooder/logs/bridge-NNNNNN.splog`, `SD log: <state>` at each change (`no card`, `recording`, `card full`, `card error`, `names used up`), `SD log: card holds no FAT16/FAT32 volume`; before a deliberate restart `SD log: stopped for a restart`, or `SD log: the file did not end within 1500 ms` (the file then reads as cut off); with `SD_CARD_DETECT=1`, `SD log: card detect on EXIO3` at start. The 10 s report's longest command-frame interval is the timing measurement.
- **Screen:** the header's green dot while a file is written; the link page's line beside the age (and the setup screen's last line): `SD NONE` grey, `SD 000013 2.4M` green, `SD 000013 DROP 25` / `SD DROP 612` (above 99), `SD FULL`, `SD ERROR`, `SD NAMES USED` amber. Never in the status strip.

On-board checks (tasks 6.1 to 6.7 of the change; record results there):

1. **Board revision, bus and card detect.** Note the revision on the board's back label (V1 or V2). With `SD_CARD_DETECT` off, a FAT32 card mounts (the console gives its size) and the first file opens within 5 s of the start. On a V2: check R60's fitted position against the Rev 2.0 schematic, read EXIO3 with and without a card for the polarity (`CARD_DETECT_ACTIVE_LOW` in `sd_log.cpp`), then build with `SD_CARD_DETECT=1`: an insertion starts a file within 1.5 s and a removal shows `SD NONE` within 0.5 s. Record the revision, R60's position and the polarity in the change's design D3. On a V1, or with R60 routing EXIO3 to the IMU, leave it off and record why.
2. **No card,** driving from the handheld for 5 minutes: no recording dot, no SD warning, the strip as on the base build, about 50 frames per second accepted by the robot.
3. **A card, 10 minutes of driving** (stand, walk, hop, a gesture, an emergency stop), then convert. About 75 robot frames and 50 command frames a second; the converted sent frames' sequence numbers each one more than the last (mod 256), no gap or repeat, no two consecutive command frame records more than 30 ms apart; no records dropped; received frames match the pak's log of the same session where both have them; the link page shows about 50 frames per second accepted by the robot throughout. Then 2 minutes with `SD_LOG_CORRUPT_TEST=1`: the bridge link counts' rejected count rises by one each 10 s, the converter counts no skipped record, and no received record repeats the type and sequence number of the received record of that type just before it.
4. **Hot-plug,** 10 insertions and removals while driving and one in setup mode (on a V2 also 10 with card detect off): each insertion starts a new file within 5 s, each removal shows `SD NONE` within 5 s, the bridge never resets, the robot never sleeps from a stale link, and every cut file reads back to within 2 s of its removal. Record the detection times in the change's design D3. A removal that damaged the volume shows `SD ERROR` and leaves the card unchanged; record it.
5. **Power cut,** ten times at random moments while logging. After each, on a computer: does the volume mount, does `fsck.vfat -n` report damage, does the file read (damage is the allowed risk, recorded, not a failure). Where it reads, it holds every record up to its last sync (at most 2 s before the cut) and `spooder-log` reports it cut off; the next start opens a new file and leaves the cut one alone; a card that no longer mounts shows `SD ERROR` and stays unchanged.
6. **Full and bad cards:** the nearly full card shows `SD FULL` with the file intact up to the last write; the exFAT card shows `SD ERROR` with nothing changed; neither shows in the strip; removing either returns the line to `SD NONE`.
7. **Command timing,** 10 minutes each, reading the console's longest command-frame interval: no card (the baseline), `SD_LOG_STALL_MS=1000` (no drop in the file or on the screen), `SD_LOG_STALL_MS=10000` (drops marked in the file where they happened and shown as `DROP`), and the default build with the slowest card at hand (it drops nothing, or marks and shows every drop as the 10000 ms run does). Every run's longest interval is at most 20 ms. A baseline already above 20 ms is a pre-existing link issue: surface it.

## Handheld controller (TrimUI Smart Pro)

The handheld is a TrimUI Smart Pro running NextUI (tg5040) with the tool pak `Spooder.pak` (`desktop/handheld/`). It drives the robot through the bridge's WiFi drive: command frames at 50 Hz in UDP datagrams to `192.168.4.1:52040`, the robot's frames relayed back to its drive screen. Calibration stays on the bridge's setup portal. Rehearse on the desktop first: `mise run virtual-robot`, `build/virtual-robot/virtual-robot --wifi-bridge` in one terminal, and `build/handheld/amd64/spooder-handheld --addr 127.0.0.1:52040` (from `mise run handheld-build`) in another; Escape or closing the window counts as Menu there.

**Build and install:**

1. Run `mise run handheld-package` (rootless Podman with qemu-user-static for arm64; the first run builds the image). It writes `build/handheld/Spooder.pak.zip`.
2. Unzip it into `Tools/tg5040/` on the handheld's SD card, so the card holds `Tools/tg5040/Spooder.pak/launch.sh`, `spooder-handheld` and `lib/libSDL2_gfx-1.0.so.0`.
3. Put the card back. The pak shows as **Spooder** under NextUI's Tools. To remove it, delete `Tools/tg5040/Spooder.pak`. Replacing that folder resets the pak's settings (`sound-off` and `logging-off` live in it): the sound and logging are on again. The logs in `Spooder/logs/` at the card's root stay.

The pak's output goes to `Spooder.txt` in NextUI's logs folder (`$LOGS_PATH`) when NextUI sets one.

**Join the bridge:** with the bridge in WiFi drive, join `spooder-drive-XXXX` in NextUI's WiFi settings with the password from the bridge's link page, then start the pak. It checks that `wlan0` is on a network named `spooder-drive-` and four lower-case hex digits (`iw dev wlan0 link`), then that it holds a 192.168.4.x address, renewing the lease once (`udhcpc -i wlan0 -n -q -t 5`) if not; otherwise it shows a message to join the network, naming the one `wlan0` is on: A retries, X opens the settings screen, B or Menu quits. When the check passes it shows the ready state, naming the network, with A DRIVE, X SETTINGS and B QUIT; it holds nothing there (socket closed, power saving restored), and A runs the check again and drives only on the network it names (another bridge's network shows the ready state naming that one, waiting for another A). The A that starts driving does nothing until released. On another network (the setup network `spooder-XXXX` included) it runs no `udhcpc`. It sends nothing until the check passes, and nothing while `wlan0` is off the network it started on: the link chip reads `OFF NETWORK` until it is back, when it sends again with Sleep requested. One station at a time: the handheld and a laptop running the probe cannot both be joined.

**Power saving:** the pak turns WiFi power saving off for its run (`iw dev wlan0 set power_save off`) and restores the previous setting however it exits: in the binary and in `launch.sh`'s trap, which also stops every process the binary started. It restores the setting before a suspend or power-off and turns it off again after a resume.

**Settings screen** (X from the ready state or the join message, never while driving): logging on or off, the sound on or off (the choice `Select` + `B` switches), and the handheld's logs by count and size with a delete that needs a second A within 3 s (B, moving the selection or 3 s cancels). Up and down select, A switches, B returns, Menu quits. Settings are kept at once in the pak's folder. The delete removes only `handheld-NNNNNN.splog` files, never the counter or a bridge's logs.

**Session logs:** while logging is on, each run writes `Spooder/logs/handheld-NNNNNN.splog` at the card's root (`$SDCARD_PATH`, else `/mnt/SDCARD`; off the device only with `--log-dir <dir>`): every robot frame accepted and command frame sent with its time, the link quality once a second and the pak's events, synced every 2 s, synced before a suspend and ended before a power-off or exit, waiting at most 1 s for the card each time (a timed-out sync is logged after the resume; a timed-out close leaves the log reading as cut off, without its end). The drive screen's `LOG` chip shows it recording, or `LOG STOPPED` and the reason (card full, a write error, under 64 MB free at the start, 16 names taken). To fetch and convert them:

1. Leave the pak and switch the TrimUI off.
2. Take out the SD card and put it in a computer.
3. Copy `Spooder/logs/*.splog` off the card.
4. Run `mise run desktop-build`, then `build/desktop/spooder-log [-o dir] [-f] handheld-NNNNNN.splog...`: CSV files per content beside each log (or in `-o`), raw protocol integers, and a summary per log (writer, counter, wall-clock start when known, duration, record counts, skipped records, ended cleanly or cut off). A log of another protocol version is refused with both versions named; the exit code is non-zero when any log failed.

**Controls** (by the TrimUI's labels; the mapping is `core/gamepad_mapping`'s, ported to Go and checked against the same golden steps, `test/golden/gamepad_mapping.txt`):

| Input | Effect |
|---|---|
| Left stick | Steer mode (default): Y walks forward or back; X steers (right turns clockwise, mirrored when reversing more than 10 % back); 8 % dead zone. Crab mode: walk direction and speed, strafing too |
| Right stick X | Turn |
| `B` | Toggle steer / crab mode |
| `Start` | Toggle Stand / Walk |
| `Y` | Toggle Sleep (the pak starts in Sleep: `Y` stands the robot, then `Start` walks it) |
| `R1` / `L1` | Next / previous gait (starts in Wave) |
| D-pad up / down | Body height ±10 |
| D-pad right / left | Speed ±10 |
| `X` | Toggle stride: dynamic / fixed |
| `L2` beyond half travel + `A` / `B` / `X` / `Y` / `R2` | Gesture: say hi / wiggle / dance / attack / ball, from a settled Stand (dance, attack and ball are not scripted yet); holding `L2` shows the gesture overlay |
| `Select` + `Start` | Toggle the emergency stop (no mode change) |
| `Select` + `Y` held 1 s | Clear faults (once per hold) |
| `Select` + `X` | Switch the drive screen between its panels and the driving view (nothing sent changes) |
| `Select` + `B` | Switch the pak's sound feedback off or on, kept for the next run (nothing sent changes) |
| `Menu` | Leave the pak |
| `Power` short / held 2 s | Suspend / power off, after the Sleep request and wait below |

- `Select` alone does nothing. A `Start`, `X`, `Y` or `B` pressed with `Select` does nothing more until it is released, whichever button is released first. There is no Calibrate.
- The e-stop toggles, and it is the bridge's only e-stop in WiFi drive: releasing it leaves the emergency-stop fault latched; hold `Select` + `Y` for 1 s to clear it, then make a new mode request.

**Leaving:** `Menu`, a short `Power` press or a 2 s hold first request Sleep, keep sending, and show `Leaving (...)` on the drive screen until two newer telemetry frames in a row report Sleep, output off or the body stopped, or 3 s pass; only then does the pak exit, suspend or power off. While it waits, only `Select` + `Start` changes what it sends, and a second press is ignored. After a resume it is back on the drive screen with Sleep requested. If the pak dies without leaving, the bridge's 150 ms lapse makes the robot sleep.

**Drive screen:** left, the robot from its telemetry (body, `Stopped` while the body is not running, gait, output, faults by name, gesture, supply voltage and current; `ROBOT (stale)` after 500 ms without telemetry) and the leave banner or a notice; right, what the pak requests (mode, height and speed, gait, stride, stick mode, e-stop) and the link: the signal on `wlan0`, telemetry, pose and diagnostics frames per second, invalid datagrams, lost and late frames by the robot's sequence numbers, and the time since the last frame. There is no round-trip time: the bridge echoes nothing. `Select` + `X` shows the driving view in the panels' place: the robot from its pose frames as a chase camera behind it sees it, 45° down in perspective over a ground grid at the lowest foot (muted when output is off or the pose is stale, `DRIVING VIEW · STALE` after 500 ms without a pose frame), with the body, gait, output, supply and faults beside it. In bench simulation a `SIM` chip leads the header on both pages and the output reads `OUTPUT SIM` (`On (sim)` beside the driving view). While `L2` is held beyond half travel, the gesture overlay covers either page until it is released: five tiles placed as the buttons (`A`, `B`, `X`, `Y` as a diamond, `R2` beside it) with each gesture's name and keycap; say hi and wiggle loop an animation of the robot's own script, the others show a muted standing robot marked `NOT YET`; a request lights its tile for a moment, the gesture fresh telemetry reports playing stays lit, and `STAND FIRST` shows while the robot is neither in Stand nor Perform or its telemetry is stale. `SPOODER_DRAW_TIMING=1` prints the longest draw and sampling gap each second on stderr.

**On-device checks** (task 7.1 of `add-handheld-controller`): bridge in WiFi drive, robot board on USB power with no servos.

1. **Libraries:** over a shell on the device (SSH or ADB), in `Tools/tg5040/Spooder.pak`, `LD_LIBRARY_PATH=/usr/trimui/lib:/usr/lib:$PWD/lib ldd ./spooder-handheld` lists no library as not found.
2. **Joining:** joined to another network, and to the bridge's setup network (`spooder-XXXX`), start the pak: its start screen, in the drive screen's Blackfyre look with the `A` RETRY, `X` SETTINGS and `B` QUIT keycaps, names that network and `spooder-drive-XXXX` without running `udhcpc`; `Menu` quits as `B` does. Join the bridge's network and retry: the ready state names the network and nothing is sent (task 7.1 of `handheld-session-log`); press A: the drive screen appears, and the bridge's link page shows `HANDHELD IN CONTROL` (`WF CTRL` in the header). Then switch NextUI's WiFi to another network while driving: within about a second the link chip reads `OFF NETWORK`, the bridge's link page shows `HANDHELD NONE` and the robot sleeps; switch back: the pak requests Sleep and `Y` stands the robot again (task 3.3 of `handheld-network-check`).
3. **Frames:** telemetry, pose and diagnostics at about 25 a second each; invalid, lost and late stay at zero over a minute.
4. **Controls:** the screen's REQUESTED block shows the mode, height and speed, gait, stride, stick mode and e-stop, so `Y`, `Start`, `B`, `X`, `L1`/`R1`, the D-pad and `Select` + `Start` each change it as the table says; `Select` released before `Start` or `Y` changes nothing. The pak shows no stick or trigger values, and the gestures and the fault clear only through the robot, which on USB power alone stays stopped: with the bench supply on its terminals (still no servos), watch its telemetry on the drive screen's ROBOT block (body mode Walk under the left stick after `Start`, the gesture playing after `L2` + `A` from Stand, the emergency-stop fault gone after `Select` + `Y` held 1 s), and judge full stick travel by the robot's stride (step 8.1, or the desktop calibrator's legs pane observing on USB).
5. **Power saving:** `iw dev wlan0 get power_save` reads `off` while the pak runs; the previous value after `Menu`, and after `kill` of the binary; and `off` again after a suspend through `Power` and the resume.
6. **Leaving:** `Menu`, a short `Power` press and a 2 s `Power` hold each request Sleep and act only once telemetry reports it.
7. Confirm also what the design leaves to the device: the SDL controller table (the TrimUI's `A` is SDL's B, its `Y` SDL's X), `setsid` in NextUI's BusyBox with the binary still getting the display and the controls, and the press that wakes the device from suspend not reaching the pak as a fresh press.

**On the robot** (task 8.1), assembled, on the bench supply, on a stand first: `Y` stands it and `Start` walks it; the sticks steer and crab as the controls table says; gestures play from the `L2` layer; `Select` + `Start` stops the servos at once, and `Select` + `Y` held 1 s clears the fault once the e-stop is released; `Menu` while walking sits the robot down before the pak exits; `kill` of the binary makes the robot sleep within about 200 ms; the signal level and link counts stay plausible across the room.

**Gesture overlay** (task 6.1 of `add-handheld-gesture-overlay`), bridge in WiFi drive, robot board in bench simulation: holding `L2` opens the overlay on both pages and releasing it closes it; say hi and wiggle animate with all six legs readable, the others read `NOT YET`; with the overlay open and `SPOODER_DRAW_TIMING=1`, the screen redraws at least 10 times a second and the longest sampling gap stays at most 25 ms; `STAND FIRST` shows in Sleep and goes after `Y` stands the robot; `L2` + `A` lights the say-hi tile, which stays lit while telemetry reports say hi playing.

**Settings and session log** (tasks 7.1 and 7.2 of `handheld-session-log`), bridge in WiFi drive, robot on its supply: the ready state names the network and nothing moves until A; the settings screen switches logging and the sound, kept after restarting the pak, and deletes logs after the second A; a drive of a few minutes with a walk, a gesture, a suspend and resume and a leave writes `Spooder/logs/handheld-NNNNNN.splog` at the card's root (record whether `SDCARD_PATH` was set), and `spooder-log` converts it with a clean end, robot frames of every type, 45 to 55 command frames a second while driving, quality records 0.5 to 1.5 s apart and the leave, gesture, resumed and log end events. Then pull the battery about 30 s into a logged run, filmed: the log reads as cut off, its last record no earlier than the pull minus 2.5 s (a records dropped event in it gives no verdict: repeat). Over a 10-minute drive with `SPOODER_DRAW_TIMING=1`, record the longest redraw and whether records were dropped.

Record results in `openspec/changes/add-handheld-controller/tasks.md` (tasks 7.1 and 8.1), `openspec/changes/add-handheld-gesture-overlay/tasks.md` (task 6.1) and `openspec/changes/handheld-session-log/tasks.md` (tasks 7.1 and 7.2).

## Setup mode and portal calibration

Setup mode turns the bridge into a WiFi access point with a captive portal in place of WiFi drive. The link works as in WiFi drive; the bridge carries no e-stop of its own here (the portal's Sleep, the robot's USB link and the robot's protection stop it).

- **Enter:** power up or reset the bridge, and once the logo is up, hold BOOT (GPIO0) for 1 s. Never hold it while pressing RESET or plugging in: that enters the ROM download mode instead. The bridge restarts and shows `SETUP MODE`, the network name (`spooder-` and four hex digits), the password, `192.168.4.1`, `Portal: yes/no`, the link state, the e-stop and the body mode (`Stopped` while the body is not running), with a joining QR code on the right.
- Setup mode shows the setup network (`spooder-XXXX`), not the WiFi drive one.
- **Leave:** Exit on the portal, or RESET. Both restart into WiFi drive; a power-up always starts in it.
- **Join:** scan the QR code with the phone's camera, or type the password. The password is made once and kept by the bridge. The phone's sign-in page opens the portal by itself (on Android, tap the "sign in to network" notification if it does not); otherwise browse to `http://192.168.4.1/`. One phone at a time.
- **Console:** `mise run monitor-bridge` shows `spooder bridge: build <id>`, then `spooder bridge: setup mode`, `Robot link: UART1 17/18`, the board bring-up (`board: AXP2101 set ...`, or one `board: <step> failed: ...` line per failed step, which setup mode also shows on screen before the setup screen) and the access point line.

**Calibration workflow** (robot on a stand, one servo, then one leg, then all):

1. Press **Calibrate** on the portal. The robot reports its table, and the joint editor and table fill in. Edits are refused until the first report, and the robot rejects them outside Calibrate.
2. Pick a leg and joint. Nudge the offset (±0.5°, ±1°, ±5°; a coxa's is shown from the servo centre, stored minus 90°), the 0° and 180° pulses (±10, ±50 µs) or the direction. `Waiting for the robot...` shows until a report confirms the change; the shown values are always the robot's, and `Last change: clamped` or `rejected` says the robot changed or refused it. The joint follows at 60°/s at most.
3. **E-stop:** the bridge has no e-stop button. An e-stop from the desktop calibrator on the robot's USB (Space) stops output and latches the robot's emergency-stop fault: the portal shows `EMERGENCY STOP` and the setup screen `E-STOP` from the next telemetry (`E-stop: --` while the link is down). Release it in the calibrator, then press **Clear faults** (the portal shows `Body Stopped` until a new request; the banner and `E-STOP` go) and a mode button to move again.
4. **Phone away:** close or lock the phone, or walk out of range. Within about 1 s the portal stops counting as a controller, and the robot sleeps. The portal's mode stays Sleep when it comes back, until a mode button is pressed.
5. **Export:** press Export, then Copy (or select the text by hand). Paste it over `core/movement/calibration_defaults.cpp` whole (leave `test/golden/` alone: its files are format fixtures), and run `mise run test`. Rebuild and flash the robot, then check in Calibrate that the robot reports the same table.

Record results in `openspec/changes/archive/2026-10-20-add-bridge-setup-portal/tasks.md` (task 3.2).

## Desktop calibrator (bench calibration over USB)

The desktop app in `desktop/` speaks the link protocol on the robot's USB port. It needs the default (link) robot build: in a `--serial` build the USB link is not compiled.

**Set-up (Linux):**
- Build dependencies: `mise run desktop-deps` names what is missing. On Fedora: `sudo dnf install wayland-devel libxkbcommon-devel libxkbcommon-x11-devel libX11-devel libXcursor-devel libXfixes-devel mesa-libEGL-devel vulkan-headers`.
- Port access: `sudo usermod -aG dialout $USER`, then log in again. Without it the header says `no access to /dev/ttyACM0: add yourself to the dialout group`.
- Close `mise run monitor` first: the port can be open in one program only.
- `mise run desktop-run` from the checkout. The export pane then offers that checkout (or pass `--checkout DIR` to the binary, `build/desktop/spooder-calibrator`).

**Bench workflow,** robot on a stand, bench supply, one servo first:
1. **Connect.** The Servo 2040 (USB ID 2e8a:000a) is preselected; press Connect.
   - The debug log shows the robot's text lines and the telemetry strip its mode, supply and faults. Frames go to the frames pane, never into the log.
   - A `Stray 0xA5` banner means a text line held a byte 0xA5 outside a frame: debug text must stay ASCII.
2. **Observe.** The **Bridge** cell shows the bridge link from the robot's side: `down`, or `up · no pad` / `up · pad` with its frame counts (`mise run monitor --frames` prints the same as `bridge up (...)`). With the bridge running, `up` and rising counts confirm the UART link both ways without a handheld. The app reports no controller: with the handheld driving, nothing changes on the robot (LED 6 stays cyan). Space (or E-stop) still stops it: all six LEDs steady red, output off. Press Space again to release the app's e-stop; the fault stays latched.
3. **Take control** with the handheld off and the app's e-stop released. Clear fault (`F`; the fault cannot clear while any e-stop is still signalled), then Calibrate (`2`; `1` Stand, `3` Sleep). From Stand, keys `4`–`8` (or the gesture buttons) play say hi, wiggle, dance, attack and ball; rehearse them on the virtual robot first (`mise run desktop-sim`). The keys are listed under the mode buttons while in control. LED 6 shows blue (USB in control) once the fault is cleared, and the source shows `USB (this app)`.
4. **Drive.** In control, from Stand (`1`):
   - **Drive keys:** hold `W`/`S` to walk forward and back, `A`/`D` to steer (turning on the spot without `W`/`S`, mirrored when reversing), and `Q`/`E` to step sideways. The first press requests Walk. Releasing every key holds the feet, and `1` stands again.
   - **Settings:** `Z`/`X` set the speed dial, `C`/`V` the height (steps of 10), `G` the next gait (starting in Wave) and `T` the stride mode. The line under the mode buttons shows what is sent.
   - **Stopping:** losing the window focus stops the input, and Space is the e-stop.
   - Rehearse on the virtual robot first, and keep the robot on a stand until the gait looks right.
5. **Calibrate.** Select a joint with the arrow keys or the pointer; `=`/`-` nudge fine, Shift coarse, `R` flips the direction. A change shows `pending` until the robot's report confirms it; clamped or rejected changes are marked and show the robot's value. The joint moves at 60°/s at most.
   - **4 views** (top bar) opens a second window with the whole robot from the pose: top, front, left and isometric. The body is a schematic plate, and the ground is at the lowest foot. The selected leg is in the accent and limits are ringed. Put it on a second screen to judge a stance, a gait or a gesture while driving or calibrating.
   - The **charts** tab shows, on one time axis, the last 30 s, 2 min or 10 min of:
     - power: the supply's lowest voltage against its limits, and its highest current and the averaged current against the trip and sustained limits, both from each telemetry frame's window extremes (so a peak between frames shows), each with its held extreme (`low` voltage, `peak` current: held 3 s, then easing back to the reading); then the battery voltage, or `no battery measurement on this robot` without a configured divider;
     - links: frames accepted and rejected on the robot's, the bridge's and the host link;
     - a mode, output and fault timeline;
     - joints: the fastest joint speed per kind against the budget and rated speed, and the selected leg's servo angles;
     - the robot's internals: the budget's motion share, the control tick's time against 20 ms, and backstop hits.

     Hover reads every chart at one moment; Save CSV writes the kept history to the downloads folder. Use it to see supply sag under load, links dropping frames, or the servos being asked for more than they can do.
   - The **legs** pane draws the selected leg as the robot commands it (calibration pose: coxa straight out, femur straight up, tibia horizontal outward), each joint's pulse, and all six legs from above. Compare the real leg with the drawing: a joint that differs needs its offset changed. Rings mark joints near or at the 0°/180° servo limits. The top view's leg placement (legs 1–3 left; legs 1 and 6 the front pair, 3 and 4 the rear) matches the gait code and is confirmed on the robot. The body outline is a simple schematic.
6. **Release control.** The robot sleeps (LED 6 fast amber without a bridge). Closing the window or pulling the cable does the same within about 1 s.
7. **Conflict.** Take control while the handheld drives: the app and the bridge screen show the conflict, LED 6 alternates magenta and cyan, and the robot sleeps until one side lets go.
8. **Export.** Show difference, check it, Write file: only `core/movement/calibration_defaults.cpp` changes. Or Copy text. Run `mise run test` (it checks the file's format and round trip, not its values), rebuild and flash, then confirm the robot reports the same table in Calibrate. Leave `test/golden/` alone: its files are format fixtures.

Record results in `openspec/changes/archive/2026-10-20-add-desktop-calibrator/tasks.md` (task 4.2).

**Rehearse without the board first.** The virtual robot (`tools/virtual-robot`) runs the robot's own control tick (`core/robot/robot_tick`) behind a pseudo-terminal: `mise run desktop-sim` (debug text echoed in this terminal, the calibrator opened on the robot's USB port; closing either ends both). Type commands into the robot's terminal: `supply 7.5` (overvoltage), `estop` / `estop off` (the simulated bridge's e-stop, a generic bridge for these checks), `bridge gamepad` (a bridge controller, for a conflict), `load 5` (overcurrent), `unplug` / `plug`, `status`. Steps 1–6 behave as on the board, minus the LEDs and the servos; `mise run e2e` checks them automatically. It proves the logic and the protocol, not timing, wiring or power: the steps above still need the board.

## Report

- State what was flashed: the commit or "working tree", plus the limits file.
- List each stage and its result, and anything not checked.
- Quote serial lines rather than paraphrasing them.
- If the user did the steps, ask for their output rather than assuming it.

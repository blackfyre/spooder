# Wiring

How Spooder's power and signals are wired. The parts are in the [bill of materials](bom.md). The cable routes on the deck are in [the electronics mount's README](../hardware/spooder-electronics-mount/README.md#cable-routes), and the staged bring-up (set the converters, then power on one stage at a time) is in the [`spooder-hardware-check`](../.claude/skills/spooder-hardware-check/SKILL.md) skill. Where this page and that skill disagree, the skill wins.

## Rules

- **Cut the Servo 2040's "Separate USB and Ext. Power" trace** before connecting the 6 V servo rail. With it intact, the terminal supply also feeds USB VBUS and J6 pin 17.
- **Set the converters before connecting a board:** the servo converter's jumper to 6.0 V (the MG996R's limit is 7.2 V) and the XL4005-M to 5.0 V, each checked with a multimeter. Seal the XL4005-M's trimmer once it is set.
- **External ground goes only to logic GND:** J6 pins 1, 3, 5, 11 or 16, at most two wires on a pin. Never use the servo connectors' ground pins: the current shunt is in the servo ground return.
- **J6 is 3.3 V logic only.** No pin is 5 V tolerant.
- **Never join the two boards' 5 V rails.** Each takes 5 V from the XL4005-M by its own path: the Servo 2040's through the Schottky diode, the bridge's through its inline connector to J8's 5 V pin, which is the same net as its USB-C VBUS.
- **Disconnect the bridge's 5 V inline connector before its USB-C goes to a computer**, or the XL4005-M back-feeds the computer's port: nothing on the bridge board blocks 5 V fed into its header. Flash and monitor the bridge on USB-C alone.
- **The rocker switches the servo power only.** The logic stays on while the battery is plugged in, so unplug the battery at the XT60 after use.

## Power

```mermaid
flowchart LR
    subgraph bay["Battery bay, under the frame"]
        PACK["2S LiPo 7.4 V<br/>5000 mAh, XT60 plug"]
        BMS["2S BMS 30–40 A<br/>(optional)"]
    end
    subgraph deck["Electronics mount, on the frame top"]
        XT["XT60E-M inlet<br/>(power panel)"]
        FUSE["Inline fuse 15 A"]
        PLUS["WAGO 221-420<br/>+ splitter"]
        MINUS["WAGO 221-420<br/>− splitter"]
        SW["KCD4 rocker: servo power<br/>(power panel)"]
        BEC["Servo converter<br/>20 A SBEC, jumper at 6.0 V"]
        JN["Two WAGO 221-413<br/>one per pole"]
        BUCK["XL4005-M<br/>set to 5.0 V"]
        D1["1N5819<br/>Schottky diode"]
        DISC["Inline connector<br/>(bridge 5 V disconnect)"]
        DIV["Divider 107 kΩ / 33.2 kΩ<br/>with 100 nF"]
        BR["Waveshare ESP32-S3-Touch-LCD-3.5<br/>5 V (VBUS) and GND"]
        I2C["I²C sensors (planned)"]
    end
    subgraph s2040["Servo 2040, trace cut"]
        TERM["EXT screw terminals"]
        J6["J6: pin 17 5V, pin 8 A2,<br/>GND pins 1, 3, 5, 16"]
    end
    SERVOS["18 × MG996R"]

    PACK -- "+ / −" --> BMS -- "+ / −" --> XT
    XT -- "+ 12 AWG" --> FUSE -- "+ 12 AWG" --> PLUS
    XT -- "− 12 AWG" --> MINUS
    PLUS -- "+ 12 AWG" --> SW -- "+ (its lead)" --> BEC
    MINUS -- "− (its lead)" --> BEC
    BEC -- "6 V, two pairs" --> JN -- "6 V + / −" --> TERM -- "servo headers" --> SERVOS
    PLUS -- "+ 22–24 AWG" --> BUCK
    BUCK -- "5 V" --> D1 -- "about 4.7 V to pin 17" --> J6
    BUCK -- "5 V" --> DISC -- "5 V (VBUS)" --> BR
    BUCK -- "IN− to pin 1, OUT− to pin 3" --> J6
    PLUS -- "+" --> DIV -- "A2 to pin 8, GND to pin 16" --> J6
    BR -- "GND to pin 16" --> J6
    I2C -- "GND to pin 5" --> J6
```

- **Servo current** flows pack → XT60 → fuse → + splitter → rocker → servo converter → the two 221-413 junctions → EXT → servos, and back through the converter's input negative to the − splitter. The pack's negative reaches the board only through the − splitter, the servo converter and the screw terminals, so servo current never returns through the thin logic wires. The − splitter takes only the inlet's negative and the servo converter's input.
- **The rocker is the servo power switch,** and the XT60 is no longer the only switch. With the rocker off, the XL4005-M still powers both boards and the divider still draws from the pack: unplug the battery after use.
- **One ground path, as in v1:** the XL4005-M's IN− on J6 pin 1 and its OUT− on pin 3, the bridge's GND and the divider's ground on pin 16, the I²C sensors' ground on pin 5, pin 11 spare. No pin takes more than two wires.
- **Rocker off: the pack reads low.** The Servo 2040's reverse-polarity MOSFET Q2 is gated from the screw terminal's positive, so with the rocker off the logic current returns through Q2's body diode and J6 GND sits about 0.5–0.7 V above the pack's negative. The pack voltage then reads low by that drop (the fit check, task 11.3 of `electronics-mount-v2`, measures it), so `low-battery-shutdown` acts early. With the rocker on the offset is gone.
- **Back-feed:** the Schottky diode on the XL4005-M's feed to J6 pin 17 stops a computer on the Servo 2040's USB from back-feeding the buck. The bridge board has no such diode: its USB-C VBUS joins its header's 5 V through a ferrite bead only, so its 5 V feed is disconnected at the inline connector before its USB-C goes to a computer.
- **The XL4005-M's acceptance:** at least 4.75 V out at 1.0 A with 6.0 V in (3.0 V a cell). Not yet measured (task 2.4 of `electronics-mount-v2`): if it falls short, the lowest pack voltage at which its output holds 4.75 V is recorded here, and must be at most 7.00 V, `low-battery-shutdown`'s shutdown level.
- **Battery sense:** 107 kΩ from the + splitter and 33.2 kΩ to logic GND (0.1 %, with 100 nF across the lower resistor), as `telemetry-v5` specifies: its output on J6 pin 8 (A2, GPIO28, read directly by the RP2040's ADC), its ground on pin 16. 8.4 V reads as about 2.0 V. The firmware reads it once `power_limits.h` configures it ([Getting started](getting-started.md)); telemetry then reports the pack voltage and [battery protection](getting-started.md#battery-protection) watches it, sitting the robot down at 7.00 V and telling you to unplug the pack. Power protection watches the servo rail, not the pack: without the divider configured, stop and charge before the pack gets low. All six sensor header inputs stay free for the end-stops.
- **Planned I²C sensors** (`add-body-sensing`): an IMU and a distance sensor on I²C1, GPIO26 (pin 10, SDA) and GPIO27 (pin 9, SCL), their interrupt on GPIO19 (pin 12), 3V3 from pin 15 and ground on pin 5.
- **The bridge's header connections** are named by signal only, 5 V (VBUS), GPIO17 TX, GPIO18 RX and GND: their pin numbers are confirmed on the board with a meter (`waveshare-bridge` task 8.1) before any wire goes on.
- **No fans** are fitted or wired. The cover keeps a provision for one 30 mm fan behind its inlet, wired by hand to the XL4005-M's output if the servo converter runs too hot.

## Signals

```mermaid
flowchart LR
    subgraph td["Waveshare bridge, header J8"]
        TX["GPIO17 TX"]
        RX["GPIO18 RX"]
        TDGND["GND"]
    end
    subgraph j6["Servo 2040 J6"]
        P13["pin 13<br/>GPIO21 RX"]
        P14["pin 14<br/>GPIO20 TX"]
        P16["pin 16 GND"]
        P10["pin 10<br/>GPIO26 SDA"]
        P9["pin 9<br/>GPIO27 SCL"]
        P8["pin 8<br/>GPIO28 A2: battery divider"]
        P12["pin 12<br/>GPIO19 I²C interrupt"]
        P15["pin 15 3V3"]
    end
    subgraph planned["Planned: add-body-sensing"]
        IMU["LSM6DSO"]
        TOF["VL6180X"]
    end
    subgraph outputs["Servo 2040 servo outputs"]
        OUT["outputs 1–18<br/>GPIO0–17"]
    end
    SERVOS["18 × MG996R signal leads"]

    TX --> P13
    P14 --> RX
    TDGND --- P16
    IMU -- "SDA / SCL" --- P10
    IMU --- P9
    IMU -- "INT" --> P12
    TOF -- "SDA / SCL" --- P10
    TOF --- P9
    P15 -- "3V3, GND" --- IMU
    P15 --- TOF
    OUT --> SERVOS
```

### Bridge link

| Bridge, header J8 | Servo 2040 (J6) |
|---|---|
| GPIO17 (TX) | pin 13, GPIO21 (RX) |
| GPIO18 (RX) | pin 14, GPIO20 (TX) |
| GND | pin 16 (logic GND) |

Cross TX to RX, with male-to-female Dupont jumpers: the male ends into J8 (a 2×16, 2.54 mm female header), the female ends onto J6's pin header. The XL4005-M's 5 V lead to the bridge ends, after its inline connector, in a crimped male Dupont pin in J8's 5 V socket; the bridge's ground returns through the link's GND jumper to J6, the one ground point. With the bridge unplugged, the robot's RX pull-up keeps the line idle.

J8's pins are named here by signal. Waveshare's V1 schematic and pinout image put GPIO17 on pin 16 and GPIO18 on pin 18, with pin 1 BAT and pin 2 5 V; the V2 schematic swaps the two rows. Find the 5 V pin with a meter before wiring (continuity with USB-C VBUS on the unpowered board): the other pin of its pair (pins 1 and 2, across the header's two rows) is BAT, the battery input. Leave J8's GPIO9–11 (the TF card's lines) and GPIO43/44 (the ROM boot log) unwired. The [board's reference](../hardware/waveshare-esp32-s3-touch-lcd-3.5/README.md) has both pinouts.

The bridge has no other wires: it starts WiFi drive at every power-up and has no e-stop button. v1.0.0's bridge, a TTGO T-Display, had a drive mode switch and an e-stop button; both were removed after it.

### J6 header

| Pin | Signal | Use |
|---|---|---|
| 1, 3, 5, 11, 16 | GND | logic ground |
| 2 | USER_SW (GPIO23) | the BOOT/USER button: bench simulation's entry |
| 4 | RESET | |
| 6, 7 | SWDIO, SWCLK | debug |
| 8 | GPIO28 | A2: the battery divider, read directly on ADC channel 2 |
| 9 | GPIO27 | I²C1 SCL (planned) |
| 10 | GPIO26 | I²C1 SDA (planned) |
| 12 | GPIO19 | the I²C sensors' interrupt (planned) |
| 13 | GPIO21 | link RX, from the bridge's TX |
| 14 | GPIO20 | link TX, to the bridge's RX |
| 15 | 3V3 | sensor supply (planned) |
| 17 | 5V | logic supply in, through the Schottky diode |

The board has no pull-ups on GPIO19–21 or 26–28. The I²C sensors need breakouts with pull-ups, or 4.7 kΩ resistors to 3V3.

### Servos

Leg *i* (0–5) and joint *j* (0 coxa, 1 femur, 2 tibia) plug into board output 3*i* + *j* + 1 (GPIO 3*i* + *j*). Legs 0–2 are on the left, front to rear, and legs 3–5 on the right, rear to front.

| Leg | Position | Coxa | Femur | Tibia |
|---|---|---|---|---|
| 0 | left front | 1 | 2 | 3 |
| 1 | left middle | 4 | 5 | 6 |
| 2 | left rear | 7 | 8 | 9 |
| 3 | right rear | 10 | 11 | 12 |
| 4 | right middle | 13 | 14 | 15 |
| 5 | right front | 16 | 17 | 18 |

The servo leads come up from inside the frame through the deck's two side openings, nine through each, to the header.

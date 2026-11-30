# Wiring

How Spooder's power and signals are wired. The parts are in the [bill of materials](bom.md). The cable routes on the deck are in [the electronics mount's README](../hardware/spooder-electronics-mount/README.md#cable-routes), and the staged bring-up (set the converters, then power on one stage at a time) is in the [`spooder-hardware-check`](../.claude/skills/spooder-hardware-check/SKILL.md) skill. Where this page and that skill disagree, the skill wins.

## Rules

- **Cut the Servo 2040's "Separate USB and Ext. Power" trace** before connecting the 6 V servo rail. With it intact, the terminal supply also feeds USB VBUS and J6 pin 17.
- **Set the converters before connecting a board:** the SZBK07 to 6.0 V (the MG996R's limit is 7.2 V), the LM2596 to 5.0 V, each with a multimeter.
- **External ground goes only to logic GND:** J6 pins 1, 3, 5, 11 or 16. Never use the servo connectors' ground pins: the current shunt is in the servo ground return.
- **J6 is 3.3 V logic only.** No pin is 5 V tolerant.
- **Never join the two boards' 5 V rails.** Each takes 5 V from the LM2596 by its own path. The Servo 2040's comes through a Schottky diode; the bridge's goes straight to J8's 5 V pin, which is the same net as its USB-C VBUS.
- **Unplug the bridge's 5 V feed before its USB-C port goes to a computer**, or the LM2596 back-feeds the computer's port. Flash and monitor the bridge on USB-C alone.
- **The XT60 is the power switch.** Unplug the pack before opening the cover.

## Power

```mermaid
flowchart LR
    subgraph bay["Battery bay, under the frame"]
        PACK["2S LiPo 7.4 V<br/>5000 mAh, XT60 plug"]
        BMS["2S BMS 30–40 A<br/>(optional)"]
    end
    subgraph deck["Electronics mount, on the frame top"]
        XT["XT60 socket"]
        FUSE["Inline fuse 15 A"]
        BUCK["SZBK07<br/>set to 6.0 V"]
        LOGIC["LM2596<br/>set to 5.0 V"]
        D1["1N5819<br/>Schottky diode"]
        DIV["Divider 107k / 33.2k<br/>0.1 %, 100 nF"]
        TD["Bridge J8<br/>5V pin"]
        FANS["3010 5 V fans<br/>(optional)"]
    end
    subgraph s2040["Servo 2040, trace cut"]
        TERM["Screw terminals"]
        J6["J6: pin 17 5V,<br/>pin 16 GND"]
        A2["J6 pin 8: A2, GPIO28"]
    end
    SERVOS["18 × MG996R"]

    PACK -- "+ / −" --> BMS -- "+ / −" --> XT
    XT -- "+ 14–16 AWG" --> FUSE
    FUSE -- "+ 14–16 AWG" --> BUCK
    XT -- "− 14–16 AWG" --> BUCK
    BUCK -- "6 V + / − 14–16 AWG" --> TERM -- "servo headers" --> SERVOS
    FUSE -- "+ 22–24 AWG" --> LOGIC
    FUSE -- "+" --> DIV
    LOGIC -- "5 V" --> D1 -- "about 4.7 V" --> J6
    LOGIC -- "5 V, no diode" --> TD
    LOGIC -- "5 V and OUT−" --> FANS
    LOGIC -- "IN− and OUT−" --> J6
    DIV -- "about 1.99 V at 8.4 V" --> A2
    DIV -- "GND" --> J6
```

- **Servo current** flows pack → XT60 → fuse → SZBK07 → screw terminals → servos. The pack's negative reaches the board only through the SZBK07 and the screw terminals, so servo current never returns through the thin logic wires.
- **One ground point:** the LM2596's input and output negatives, the bridge's GND (J8) and the divider's ground all go to J6 logic GND. The fans' negatives go to the LM2596's OUT−.
- **Battery sense:** 107 kΩ from the fused pack to J6 pin 8 (A2, GPIO28), 33.2 kΩ and 100 nF from pin 8 to pin 16 (GND), the resistors 0.1 %. A full 2S pack reads as about 1.99 V. The firmware reads it once `power_limits.h` configures it ([Getting started](getting-started.md)); telemetry then reports the pack voltage and [battery protection](getting-started.md#battery-protection) watches it.
- **The fans** take 5 V from the LM2596's output pads, before the diode, so their current does not pass through it.
- **Near an empty pack** (about 6.4 V), the LM2596's output sags to about 4.9 V and J6 pin 17 to about 4.6 V. Power protection watches the servo rail, not the pack. With the battery divider configured, battery protection sits the robot down at 7.00 V and tells you to unplug the pack, before it gets that low; without it, stop and charge before the pack gets that low.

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

Cross TX to RX, with male-to-female Dupont jumpers: the male ends into J8 (a 2×16, 2.54 mm female header), the female ends onto J6's pin header. The LM2596's 5 V lead to the bridge ends in a crimped male Dupont pin in J8's 5 V socket; the bridge's ground returns through the link's GND jumper to J6, the one ground point. With the bridge unplugged, the robot's RX pull-up keeps the line idle.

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

The servo leads go down from the header through the deck's two lead slots to the frame below.

# Bill of materials

Everything needed to build Spooder: the electronics, the power train, the controllers, and the printed parts with their hardware. Two detailed tables stay with their parts and are summarised here: [Aecert's hardware list](../hardware/aecert-hexapod-v1/BOM.md) (bearings, inserts, screws, derived from the STLs) and [the electronics mount's hardware](../hardware/spooder-electronics-mount/README.md#hardware). Where this page and those tables disagree, those tables win.

**Status:** *fitted* parts are in the current build; *optional* parts are not needed to walk; *planned* parts belong to OpenSpec changes not yet done (`add-body-sensing` is suspended).

## Electronics

| Item | Qty | Notes | Status |
|---|---|---|---|
| Pimoroni Servo 2040 (RP2040) | 1 | the robot board; cut its "Separate USB and Ext. Power" trace (the servo rail is above 5 V) | fitted |
| 2.54 mm pin header for J6 | 1 | J6 has 17 pins and is unpopulated; solder a header | fitted |
| Waveshare ESP32-S3-Touch-LCD-3.5 (ESP32-S3R8, V1 or V2) | 1 | the bridge (WiFi drive and setup mode), 92.44 × 61 × 11.5 mm, four M2 holes; [reference files](../hardware/waveshare-esp32-s3-touch-lcd-3.5/README.md). It replaces v1.0.0's LilyGO TTGO T-Display v1.1, which the current firmware no longer supports; the v1 mount holds only the T-Display. In the v2 mount it lies screen up under the cover's bezel on its printed holder, four M2 screws from behind into its standoffs, fed 5 V (VBUS) from the XL4005-M through an inline connector | planned |
| Dupont jumpers, 2.54 mm, male to female | 3 | the bridge link: male ends into J8 (a female header) at GPIO17, GPIO18 and GND, female ends onto J6 pins 13, 14 and 16 | planned |
| Male Dupont pin, crimped | 1 | on the logic 5 V lead to the bridge (the LM2596's in the v1 mount, the XL4005-M's after its inline connector in v2), plugged into J8's 5 V socket (the bridge's ground returns through the link's GND jumper) | planned |
| MG996R servo, 180° | 18 | 4.8–7.2 V; check each clone's pulse end points before fitting horns | fitted |
| 3010 fan, 5 V, 2-pin | 1 | only if the servo converter runs too hot: in the cover's provision behind the inlet, blowing in, wired by hand | optional |
| LSM6DSO IMU breakout, with I²C pull-ups | 1 | on its pad on the deck, its interrupt on J6 pin 12 (GPIO19) | planned |
| VL6180X distance sensor breakout, with I²C pull-ups | 1 | under the frame, wired through the deck's pass-through | planned |
| Leg end-stops | 6 | to the sensor header, with one shared ground | planned |

## Power

| Item | Qty | Notes | Status |
|---|---|---|---|
| 2S LiPo, 7.4 V, 5000 mAh, XT60 plug | 1 | Yowoo 5000 mAh 100C graphene, 284 g; fills the cavity under the frame | fitted |
| XT60E-M panel inlet | 1 | in the mount's power panel, screwed by its flange (screw size to measure); the pack carries the plug | planned (`electronics-mount-v2`) |
| KCD4 rocker switch, 30 × 22 mm snap-in | 1 | the servo power switch, in the power panel; the logic stays on while the pack is plugged in | planned (`electronics-mount-v2`) |
| Inline ATO fuse holder, with a 15 A ATO fuse | 1 | on the inlet's + tail, before the + splitter; essential, because a 100C pack delivers hundreds of amps into a short | fitted |
| WAGO 221-420 lever connector (ten conductors, one potential) | 2 | the + and − splitters, one per polarity, in keyed pockets on the deck | planned (`electronics-mount-v2`) |
| WAGO 221-413 lever connector (three conductors) | 2 | one per pole, joining the servo converter's two output pairs before EXT | planned (`electronics-mount-v2`) |
| JDHMBD 20 A SBEC (servo converter) | 1 | the servo rail: 6–50 V in, 20 A, output jumper at 6.0 V; flying leads; replaces the SZBK07 | planned (`electronics-mount-v2`) |
| XL4005-M step-down module | 1 | the logic rail: set to 5.0 V and its trimmer sealed, fed from the + splitter, not from the servo rail; replaces the LM2596 | planned (`electronics-mount-v2`) |
| 1N5819 Schottky diode, in 6 mm heat-shrink | 1 | inline from the XL4005-M to J6 pin 17, so a computer on the Servo 2040's USB is not back-fed | fitted |
| Single-way inline connector (a Dupont housing pair, or keyed) | 1 | on the bridge's 5 V lead, tied outside the board's footprint: disconnected before the bridge's USB-C goes to a computer | planned (`electronics-mount-v2`) |
| Resistors 107 kΩ and 33.2 kΩ, both 0.1 %, and a 100 nF capacitor | 1 each | the battery sense divider, from the fused pack (the + splitter in v2) to J6 pin 8 (A2) with its ground on pin 16, the capacitor across the 33.2 kΩ, in heat-shrink; the firmware reads it once `power_limits.h` configures it | planned |
| SZBK07 (SPX-20A) step-down converter and LM2596 module | 1 each | the v1 mount's servo and logic converters (`v1.0.0`) | fitted, until `electronics-mount-v2` |
| 2S BMS, 30–40 A | 1 | in the battery bay, a hard cut-off backstop | optional |
| Wire, 12 AWG silicone | about 0.5 m red and black | the inlet, the fuse, the splitters and the rocker | planned (`electronics-mount-v2`) |
| Wire, 14–16 AWG silicone | about 0.5 m red and black | the v1 mount's servo runs (`v1.0.0`) | fitted, until `electronics-mount-v2` |
| Wire, 22–24 AWG | about 1 m in several colours | the logic rail, the divider, the bridge link | fitted |
| Cable ties, at most 3 mm wide and 1.8 mm thick | 6 | the − splitter's wires, the Schottky diode, the fuse holder, the divider, the 221-413s and the bridge's 5 V connector, through the mount's tie slots | planned (`electronics-mount-v2`) |

For bring-up, a current-limited bench supply replaces the pack (the `spooder-hardware-check` skill).

## Controllers

| Item | Qty | Notes | Status |
|---|---|---|---|
| TrimUI Smart Pro running NextUI | 1 | the controller, through the bridge's WiFi drive, with `Spooder.pak` ([the handheld controller](handheld.md)); the Bluetooth gamepad and the bridge's drive mode switch were removed after v1.0.0 | fitted |
| USB-C cable | 1 | the robot's USB port: flashing, the console and the desktop calibrator | fitted |
| USB-C cable | 1 | flashing the bridge | fitted |

## Printed parts

| Set | Parts | Where |
|---|---|---|
| Walking robot (Aecert's Hexapod V1) | frame, six legs (coxa, femur, tibia links) and the sprung feet | [`hardware/aecert-hexapod-v1/`](../hardware/aecert-hexapod-v1/README.md#parts); armour, roll cage, spikes, cup holder and stand are not needed |
| Electronics mount (v2) | deck, four spacers, the + holder, the buck shelf, the junction shelf, the bridge holder, the inlet clamp and the cover in black PETG; the power panel, the BOOT plunger and four bumpers in orange PETG; the cover's inlays orange and the power panel's black | [`hardware/spooder-electronics-mount/`](../hardware/spooder-electronics-mount/README.md#parts-and-colours) |

## Mechanical hardware

Totals from the two detailed tables. Each one gives where every item goes and how sure the derivation is.

| Item | Robot | Mount | Total |
|---|---|---|---|
| 608 ball bearing (8 × 22 × 7), ZZ or 2RS | 18 | | 18 |
| M3 heat-set insert, for a Ø4.4 hole | 166, + 8 in Frame Top for the mount | | 174 |
| M3 × 4.6 × 4.0 heat-set insert, in a tapered cavity | | 10 | 10 |
| M3 screws, countersunk or socket head, 6–25 mm | 166 (by length below) | | 166 |
| M3 button head (ISO 7380), 6 mm | | 14 | 14 |
| M3 button head (ISO 7380), 10 mm | | 4 | 4 |
| M3 button head (ISO 7380), 16 mm, and nut | | 4 (only with the fan) | 4 |
| M3 × 10 self-tapping screw for plastics | | 4 | 4 |
| M3 × 8 self-tapping screw for plastics | | 1 | 1 |
| M2 × 5 machine screw | | 4 | 4 |
| M2.5 × 6 self-tapping screw for plastics | | 6 | 6 |
| M2.5 × 3 self-tapping screw for plastics | | 2 | 2 |
| M2.5 × 10 self-tapping screw for plastics | | 1 | 1 |
| M2 × 5 self-tapping screw for plastics | | 2 (planned IMU) | 2 |
| Rubber or heat-shrink pad, 1 mm | | 1 | 1 |
| Servo mounting screws, self-tapping, about ST2.2–2.6 × 8–10 | 72 | | 72 |
| Horn screws | 72 | | 72 |
| Horn centre screw, M3 × 10–12 | 18 | | 18 |
| Self-tapping M2 × 4–6 | 12 | | 12 |

The robot's M3 screws by length: 6 mm × 18, 8 mm × 6, 10 mm × 12, 12 mm × 72, 14 mm × 4, 22 mm × 36, 22–25 mm × 12, 25 mm × 6. The horn screws depend on the horn: M2 self-tapping for the stock plastic horn, M3 × 5–8 for a tapped aluminium 25T disc ([open question 1](../hardware/aecert-hexapod-v1/BOM.md#open-questions)). The servo screws usually come with the MG996R.

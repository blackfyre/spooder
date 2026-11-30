# Waveshare ESP32-S3-Touch-LCD-3.5: reference files

The bridge's board from v2 on (`waveshare-bridge`). v1.0.0's bridge, the LilyGO TTGO T-Display, keeps its files in [`../lilygo-t-display/`](../lilygo-t-display/README.md).

## Source and licence

- **Product documentation:** [docs.waveshare.com/ESP32-S3-Touch-LCD-3.5](https://docs.waveshare.com/ESP32-S3-Touch-LCD-3.5), with its [resources page](https://docs.waveshare.com/ESP32-S3-Touch-LCD-3.5/Resources-And-Documents) (schematics, datasheets, examples) and the older [wiki page](https://www.waveshare.com/wiki/ESP32-S3-Touch-LCD-3.5).
- **Schematics:** [V1](https://files.waveshare.com/wiki/ESP32-S3-Touch-LCD-3.5/ESP32-S3-Touch-LCD-3.5-Schematic.pdf) and [V2 (Rev 2.0)](https://files.waveshare.com/wiki/ESP32-S3-Touch-LCD-3.5/ESP32-S3-Touch-LCD-3.5_Rev2.0.pdf). The copies here are byte for byte the same files.
- **2D/3D files:** [ESP32-S3-Touch-LCD-3.5-2Dand3D.zip](https://files.waveshare.com/wiki/ESP32-S3-Touch-LCD-3.5/ESP32-S3-Touch-LCD-3.5-2Dand3D.zip) (SHA-256 `c5eeccf8ced97b3ea6cd2e1123cb89a7ab1fdd1a17001cb4c7f4e79f2c53e691`). The drawing, DWG and STEP files here are the same as the ones in the zip.
- **Example code:** [waveshareteam/ESP32-S3-Touch-LCD-3.5](https://github.com/waveshareteam/ESP32-S3-Touch-LCD-3.5). Its `hardware/` folder holds the same schematics and mechanical files.
- **Licence:** the files here were copied unchanged on 2026-11-30 from that repository's `hardware/` folder at commit `c7dc9f7` (2026-11-23). The repository is published under the Apache License 2.0 (`LICENSE`, copied from it), and Waveshare states no other licence for these files. The repository has no `NOTICE` file.

| Path | What it is |
|---|---|
| `schematic/ESP32-S3-Touch-LCD-3.5-V1-Schematic.pdf` | the V1 board's schematic (one page) |
| `schematic/ESP32-S3-Touch-LCD-3.5-V2-Schematic.pdf` | the V2 board's schematic (Rev 2.0, one page) |
| `mechanical/ESP32-S3-Touch-LCD-3.5.pdf` | the dimension drawing, in millimetres |
| `mechanical/ESP32-S3-Touch-LCD-3.5.dwg` | the same drawing as DWG |
| `mechanical/ESP32-S3-Touch-LCD-3_5.stp` | the board as a 3D model (Creo export, 2025-03-19) |

Not copied: the `-C` variant's drawing (SKU 30934, a different product) and the datasheets, which are linked from the resources page.

## The board

- **SoC:** ESP32-S3R8 (dual-core Xtensa LX7 at up to 240 MHz, 8 MB octal PSRAM in the package), with 16 MB of external flash (W25Q128JVSIQ in the listing, XM25QH128 in the schematic: both 16 MB).
- **Panel:** 3.5" IPS, 480×320, ST7796 controller on SPI. Spooder uses it in landscape. The touch panel's connector is on the board's I²C bus (the schematic does not name its controller), and Spooder does not use touch.
- **Power:** an AXP2101 power manager on the I²C bus (address 0x34). The panel and the SoC run on its DCDC1 (VCC3V3). There is a battery connector and a charger.
- **I/O expander:** a TCA9554 on the I²C bus (address 0x20). Its EXIO1 is the panel and touch reset, and EXIO3 is the TF card detect (V2).
- **Also on the board, unused by Spooder:** the touch connector, the ES8311 codec and amplifier, the QMI8658 IMU, the PCF85063 RTC, a camera connector (not fitted) and the TF slot. The TF slot belongs to `bridge-sd-log`.
- **Buttons:** PWR (the AXP2101's power key), RESET and BOOT (GPIO0).
- **USB:** USB-C, wired to the ESP32-S3's own USB-Serial-JTAG (GPIO19/20).
- **Size (drawing):** glass 92.44 × 61.00 mm with R6 corners, 11.50 mm overall from the glass top to the ends of the back standoffs, and 7.50 mm from the glass top to the board's back face.
- **Mounting:** four M2 holes, 72.00 × 48.50 mm apart, centred on the glass: 10.22 mm in from its short sides and 6.25 mm in from its long sides. In the STEP model, each hole has an M2 × 4 SMT standoff threaded from the back.
- **Revisions:** Waveshare states that V1 and V2 run the same programs. V2 adds the TF card detect, a 4-layer board, battery reverse-polarity protection with a warning LED and a pull-up on the PWR button's detect line. The label on the back gives the revision.

## J8 pinout

J8 is a 2×16, 2.54 mm female header. Spooder names its pins **by signal**. The V1 schematic (and Waveshare's pinout image) and the V2 (Rev 2.0) schematic number the same physical pins differently, with the two rows swapped:

| Signal | V1 pin | V2 pin | Spooder |
|---|---|---|---|
| **5 V (VBUS)** | 2 | 1 | **5 V in from the logic buck** |
| BAT (VBAT) | 1 | 2 | never connected: the battery input |
| **GND** | 3, 4, 29, 30 | 3, 4, 29, 30 | **ground to J6 logic GND** |
| VCC3V3 | 31, 32 | 31, 32 | |
| USB D− / D+ (GPIO19/20) | 6 / 8 | 5 / 7 | |
| GPIO21 | 5 | 6 | |
| GPIO38, 39, 40, 41, 42 | 7, 9, 11, 13, 15 | 8, 10, 12, 14, 16 | |
| ESP_SCLK, ESP_MOSI, ESP_MISO (GPIO11, 10, 9: the TF card's CLK, CMD, D0) | 10, 12, 14 | 9, 11, 13 | never wired: `bridge-sd-log`'s card |
| **GPIO17** | 16 | 15 | **robot link TX → J6 pin 13 (GPIO21 RX)** |
| **GPIO18** | 18 | 17 | **robot link RX ← J6 pin 14 (GPIO20 TX)** |
| GPIO45, 46, 47, 48 | 17, 19, 21, 23 | 18, 20, 22, 24 | |
| GPIO0 (BOOT) | 20 | 19 | |
| ESP_EN (reset) | 22 | 21 | |
| PWRON | 24 | 23 | |
| ESP_TXD, ESP_RXD (GPIO43/44, UART0) | 25, 27 | 26, 28 | never wired: the ROM boot log |
| ESP_SCL, ESP_SDA (GPIO7/8, the board's I²C bus) | 26, 28 | 25, 27 | never wired: `board_i2c` owns the bus |

- **Find the 5 V pin with a meter before wiring:** on the unpowered board, it has continuity with the USB-C VBUS pin. The other pin of its pair (pins 1 and 2, across the two rows) is BAT; the next pins along each row are GND.
- **J8's 5 V pin and USB-C VBUS are one net**, joined through ferrite bead L9. D3 is a bidirectional TVS to ground, not a series diode. A 5 V feed on J8 therefore back-feeds a computer on USB-C: disconnect it before USB-C goes to a computer.

## Pins Spooder uses

| Function | Pins |
|---|---|
| Robot link, UART1 at 115200 8N1 | TX GPIO17, RX GPIO18 (pull-up enabled), on J8 |
| Power in | J8's 5 V pin and GND |
| Panel, ST7796 on SPI2 | SCLK GPIO5, MOSI GPIO1, MISO GPIO2 (unused), DC GPIO3, CS tied low, reset through EXIO1, backlight PWM on GPIO6 |
| Board I²C | SCL GPIO7, SDA GPIO8, at 100 kHz: the AXP2101 and the TCA9554 |
| Setup and page button | BOOT, GPIO0 |
| Console | USB-Serial-JTAG on the USB-C port |

The firmware's own description is in [`firmware/bridge/CLAUDE.md`](../../firmware/bridge/CLAUDE.md). The wiring is in [`docs/wiring.md`](../../docs/wiring.md).

## Facts still to confirm on the board

These need the board in hand (task 8.1 of `waveshare-bridge`). Record each here when it is measured.

| Fact | Status |
|---|---|
| Revision on the back label (V1 or V2) | not yet checked |
| Which J8 pin is 5 V and which is BAT (continuity with the USB-C VBUS pin) | not yet checked |
| GPIO17, GPIO18 and GND are where the schematic for that revision puts them | not yet checked |
| J8's 5 V pin and USB-C VBUS are one net (continuity, unpowered) | not yet checked (the schematic says yes) |
| With 5 V on J8, no battery and nothing on USB-C: whether the board powers on by itself or needs PWR, and what PWR does | not yet checked |
| USB-C enumerates as the ESP32-S3's USB-Serial-JTAG (`303a:1001`) | not yet checked |
| The boot log reports 8 MB octal PSRAM and 16 MB flash | not yet checked |
| BOOT is GPIO0 | not yet checked (the schematic says yes) |
| The four M2 holes' positions against the drawing | not yet checked |
| The board's height with J8's plugs fitted | not yet checked |

## Why

The v1 electronics mount (`add-electronics-mount`, released in v1.0.0) no longer fits the robot's v2 electronics, and the user dislikes its look. The bridge moves to the larger Waveshare ESP32-S3-Touch-LCD-3.5 (`waveshare-bridge`), the battery gets a panel inlet and a servo power switch, and the pack voltage is sensed through a divider (`telemetry-v5`, `low-battery-shutdown`). The mount must be redrawn around these parts, styled as a rugged industrial device in black and orange, and still print in PETG without support.

## What Changes

- **A new mount, redesigned from scratch**, in place of v1 in `hardware/spooder-electronics-mount/`: new layout, deck, cover, bumpers and holders. v1 stays recoverable from the `v1.0.0` tag.
- **Built in MitCad, not build123d** (the user's decision for parametric CAD): a committed JSON command script that the pinned `mitcad-cli` 0.77.0 replays into the design, checked by `export-script --check`, MitCad expectations and measurements, and a small Python wrapper on the exported meshes for the geometric checks MitCad cannot express. MitCad renders replace the matplotlib previews. The AppImage is pinned by version and SHA-256, fetched by a script. The `spooder-printed-parts` skill is rewritten for MitCad.
- **What it holds:**
  - the Servo 2040;
  - the Waveshare ESP32-S3-Touch-LCD-3.5 bridge board (92.44 × 61 × 11.5 mm, four M2 holes), screwed down, its 3.5" screen in a recessed bezel in the lid, its BOOT button usable with the cover on, and its 2×16 header wired with Dupont jumpers to its 5 V (VBUS), GPIO17 TX, GPIO18 RX and GND pins (named by signal: the pinout image and the schematic number the pins differently), with the 5 V feed disconnected before its USB-C goes to a computer;
  - the 20 A servo converter (the BEC, set to 6 V);
  - an XL4005-M 5 V buck converter (solder pads, no USB), its trimmer set to 5.0 V and sealed;
  - two WAGO 221-420 splitters, one for battery + and one for battery − (a 221-420's ten clamps are one potential), each in its own keyed pocket with a wire tie-down, a wall between them, and the + block and its pocket marked orange;
  - the battery sense divider;
  - the inline fuse;
  - the Schottky diode on the Servo 2040's 5 V feed.

  The T-Display, its holder and the LM2596 are removed.
- **A power panel**, a separate printed part fixed to the deck and showing through an opening in the cover's wall, so that the cover still lifts off with nothing to unplug. It holds:
  - the Amass XT60E-M panel inlet, with its wires clamped behind it so that the solder joints carry no load;
  - the KCD4 rocker as the servo power switch, snapped into a 1 mm wall section, with 47 mm of clear depth behind it and a guard round the rocker.
- **The power chain:** inlet → fuse → + splitter → KCD4 → BEC → the Servo 2040's servo terminals. The buck taps the + splitter before the switch, returns its negatives to the Servo 2040's logic ground (v1's one ground path: the pack's negative reaches the board only through the servo converter), and feeds the Servo 2040's logic (J6 pin 17) and the bridge's VBus. With the servos switched off, the electronics stay up and keep logging.
- **The style:** a chamfered, octagonal shell; corner bumpers held by visible screws; visible button-head screws on the lid; engraved panel lines; flush stencil labels; a hazard stripe at the power panel. The inspiration images become printable rules for FDM in PETG (design: "Style rules").
- **The colours:** black and orange for the whole robot, replacing black with red accents. This change covers the mount's parts, the assembly guide and the docs; the robot's colours in the assembly belong to `mitcad-assembly`.
- **Measurements still pending become tasks:**
  - the XT60E-M's screw size and panel cut-out;
  - the Waveshare board's holes and button, USB-C and TF positions (taken from Waveshare's drawing, confirmed on the board) and the depth its header's jumpers need;
  - the buck's size, holes and dropout at 6 V in;
  - the WAGO 221-420's levers open and closed (its outline from WAGO's STEP model in `hardware/wago-221-420/`);
  - the BEC's size;
  - the clearance under the lid.
- **Documentation:**
  - the mount's README;
  - the power section of `docs/wiring.md`;
  - `docs/bom.md`;
  - the hardware-check skill's battery wiring;
  - the assembly guide's wiring figure;
  - `CHANGELOG.md`.

**Non-goals:**
- firmware changes: reading the divider belongs to `telemetry-v5`, and acting on it to `low-battery-shutdown`;
- the bridge's pins, firmware and screen layout (`waveshare-bridge`);
- reprinting the legs' accent parts in orange (the documents show orange; the robot's red parts stay until the user reprints them);
- sealing against water, and TPU parts.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `electronics-mount`: generated and checked parts (a committed script replayed by a pinned CAD program, which refuses another version, and measurements equal to the design's parameters); what the mount holds (the Waveshare 3.5" board, the XL4005-M buck, the WAGO 221-420, the divider, no T-Display or LM2596), the cable routes, access and service (the bridge's BOOT button, USB-C and TF slot), cooling and the sensor provisions (now the servo converter rather than the SZBK07 by name), protection (switch guard, screwed bumpers) and colours (black and orange) change. New requirements cover the power panel, the power chain with the servos switched off, the recessed bridge screen, the splitter's polarity, the heat-set insert holes and the markings; printability now counts a part's body as one solid with its inlays as further bodies. The capability is added by `add-electronics-mount`, which is merged but not archived. This delta builds on that change's text.

## Impact

- **Rewritten:** `hardware/spooder-electronics-mount/`: v1's build123d scripts and their locks are replaced by `mount.json` (the model script), `checks.json` (expectations), `measurements.json`, `check.py` (the wrapper, with its lock and tests), `layout.json` (written), `README.md`, and the generated `print/`, `step/` and `images/`. New: `tools/mitcad.sh` (fetch and checksum); `mise.toml`'s `cad` and `cad-preview` tasks run MitCad.
- **Changed:**
  - `hardware/spooder-assembly/` is not edited. If this change lands before `mitcad-assembly`, it retires the FreeCAD assembly build (the `cad-assembly` task and its gate entry in `CLAUDE.md`), whose `build.py` imports the removed `layout.py`; the assembly stays recoverable from `v1.0.0` and `mitcad-assembly` reintroduces it in MitCad;
  - `tools/assembly-page/` (`wiring.mjs`, `content.mjs`, `page.css`, and `extract.py` reading `layout.json` instead of importing `layout.py`) and `docs/assembly/index.html`;
  - `docs/wiring.md` (power), `docs/bom.md`, `.claude/skills/spooder-hardware-check/SKILL.md` (battery wiring), `.claude/skills/spooder-printed-parts/SKILL.md` (rewritten for MitCad, with v2's part names and orientations), `REVIEW.md` (printed-parts row), `CLAUDE.md` (the mount's description), `CHANGELOG.md`.
- **New reference folder:** the Waveshare board's dimension drawing (and STEP model, if Waveshare publishes one) under `hardware/`, with its source and licence, unless `waveshare-bridge` has already added it.
- **Dependencies:** MitCad 0.77.0 (AppImage, pinned by version and SHA-256, the pin shared with `mitcad-assembly`; published 2026-11-29, so the seven-day rule holds the pin until 2026-12-06 unless the user waives it) replaces build123d for the mount; the check wrapper keeps uv with numpy and trimesh, locked. build123d stays for the reference parts and the assembly page. Porting the reference parts to MitCad is an open question.
- **Hardware:**
  - the XT60E-M and the KCD4 (owned);
  - an XL4005-M buck (two ordered);
  - two WAGO 221-420 (one per polarity) and two 221-413 for small taps, if the layout uses them;
  - the divider's resistors and capacitor (`telemetry-v5`);
  - M3 heat-set inserts and button-head screws for the lid, the bumpers and the panel.
- **Sequencing:**
  - after `waveshare-bridge` (the board, its back-feed path, and its task 8.1, which finds the 5 V pin with a meter before any wire goes on);
  - after `low-battery-shutdown` and `telemetry-v5` (the divider's values; its input is decided: J6's A2, GPIO28, pin 8, with GND on pin 16, leaving all six sensor inputs to the end-stops);
  - `add-electronics-mount` must be archived before this change is archived;
  - before `mitcad-assembly` (one agreed order): it adds the v2 mount from `step/` (in the frame top's coordinates, each part with its inlay solids) and `layout.json` (schema in design.md) in its tasks group 5. This change retires the FreeCAD assembly build it leaves broken (task 9.1, conditional only in case the order is broken) and never edits the FreeCAD assembly.
- **Risk:** medium for the hardware, none for firmware. A misfit costs a reprint. The power chain changes the battery wiring, and a wrong chain could leave the boards unpowered or back-feed a USB host. The checks and the on-board tasks cover both.

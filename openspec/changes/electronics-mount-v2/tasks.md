## 0. Before apply

- [x] 0.1 Confirm with the user the open questions that affect the spec or the layout (unattended run: answers inferred from the user's recorded statements, see design.md "Before apply"):
  - the fuse stays between the inlet and the + splitter;
  - the 20 A BEC is the SZBK07.

  Record the answers in design.md. Verify that design.md's Open Questions no longer lists them as open.
- [x] 0.2 Check the sequencing: `waveshare-bridge`, `telemetry-v5` and `low-battery-shutdown` are merged, or their divider, board and VBus decisions are fixed in their artifacts. `add-electronics-mount` is archived before this change's archive. Verify with `openspec list` and the other changes' design files.

## 1. MitCad toolchain

- [ ] 1.0 Spike (before any part is modelled): read MitCad's command reference (`commands.md`, embedded in `mitcad-cli`) locally from the binary's strings, cross-check the symbols lost there against the v0.77.0 tag, and confirm what this design takes from it: `add_parameter`/`set_parameter` and the `parameter` expectation; `query` expectations with `result`, `none` and `some`; the `measure`, `interference`, `section`, `print_overhangs`, `print_thickness` and `build_volume` queries; `place_on_plate` with a `bed_face`; body visibility, components and named views; how the wrapper gets query answers (`run --json` or the headless MCP server); and whether booleans exist. Build a test design from a hand-written script (a plate with a teardrop hole, a 45° chamfer and an inlay), then `run --save`, `export-script --check`, `info --json`, `measure --json`, `export` (STL, 3MF of two bodies, STEP ap242), `compare-step` and `render`. Record in design.md ("Built in MitCad") what MitCad expresses directly, what falls to the wrapper, the check-mesh `--deviation`/`--angle`, whether exports are byte-repeatable, and the release date of 0.77.0 against the seven-day rule. Verify that the test design builds, replays with `--check` exiting 0, and exports files that re-read.
- [ ] 1.1 Add `tools/mitcad.sh`: fetch MitCad 0.77.0's AppImage from its release URL into `build/tools/` (or take `MITCAD`), check its SHA-256 (`086464a4…c9f5`), mark it executable, check that `cli --version` prints `mitcad-cli 0.77.0`, and print its path. Verify that it passes on the pinned file, and fails on a file with one byte changed and on a `MITCAD` pointing at another version.
- [ ] 1.2 Replace the mount's build123d scripts with the MitCad build: remove `build.py`, `model.py`, `layout.py`, `checks.py`, `export.py`, `preview.py`, `reference_check.py`, `measurements.py`, their tests and lock files (v1 stays at `v1.0.0`); add `mount.json` (an empty design with the frame top's reference and the parameter set), `checks.json`, `measurements.json` and `check.py` (uv, numpy and trimesh pinned inline, locked in `check.py.lock`). Rewrite `mise.toml`'s `cad` task (`tools/mitcad.sh`; `run mount.json --save build/spooder-electronics-mount/mount.mitcad`; `export-script --check` with no "Omitted"; `run checks.json --open …`; `check.py`; export to staging, re-read and `compare-step`; replace `print/` and `step/`; write `layout.json`) and `cad-preview` (`render` of the named views to `images/`). Verify that `mise run cad` passes on the empty design and writes nothing when one check is forced to fail.
- [ ] 1.3 Port v1's mesh-based check code into `check.py` (ray casts, face sampling, the overhang and bridge rule on triangles, the keep-clear test, bed fit in the print orientation, the deck-on-inserts check: a clear M3 hole through the deck at each of the frame top's eight measured insert positions), working on the staged meshes and the `held/`, `zone/` and `terminal/` bodies by name. Add `test/` scripts that `run` builds as bad designs (a body in a route, a 50° overhang, a body outside the keep-clear region, a part over the bed, a deck with one frame hole moved 1 mm) and tests that each makes `check.py` fail and its good twin pass. Verify with `uv run --locked --script check.py --test`.
- [ ] 1.4 Add the measurements check to `check.py`: each entry of `measurements.json` equals the parameter of that name in `mount.json`, each parameter that sizes a bought part has an entry, and the README's "Measure before printing" table lists each nominal entry. Verify that changing a parameter without its entry fails, naming both values.
- [ ] 1.5 Port the mount's other check-side tests from v1's catalogue that the general checks need (a part's body a single solid, its inlays not counted against it, failing naming the part on a body of two solids, distinct names, export counts per distinct part, the 3MF as one object of two parts), and wire them into `check.py --test`. Verify that `mise run cad` runs them.
- [ ] 1.6 Write `layout.json` from `check.py` to the schema in design.md (parts with name, files, colour, inlays with their colour and `solids` count, and 3 × 4 placements, identity first; held boxes; terminals; routes), in the frame top's coordinates. `solids` is counted from the exported design, and each STEP file must hold the part's solid first, then each inlay entry's solids in list order: 1 + the sum of `solids`. Verify `check.py --test` cases: a STEP file whose inlay solids come before the part's own solid fails, naming the part; applying each part's placements to its exported file reproduces every occurrence of that part in the built design (each copy's bounding box within 0.05 mm and volume within 0.1 %), and a test design with a transposed placement matrix or a missing bumper copy fails, naming the part; it writes the file for a small design with a multi-solid inlay entry and checks it against the schema; a colour other than black or orange fails the build; and a STEP file whose solid count differs from 1 + the sum of `solids` fails, naming the part. Also test the body names: a STEP file whose solid carries a name that is neither the part's nor an inlay entry's `body` fails, naming the part and the name, and every exported solid of the cover and the power panel carries its body's name.

## 2. Measurements and reference data

- [ ] 2.1 Fill `measurements.json` and the matching parameters in `mount.json` with v2's named measurements. Each has its value and source, is listed in the README's "Measure before printing" table, and is read by the design or by `check.py`, or marked reference-only.
  - **Add:**
    - the XT60E-M (flange 27.10 × 12.10, holes 20.50 apart, contact pitch 7.20, overall 16.70, tails 5.00; screw and cut-out nominal);
    - the KCD4 (cut-out 30.2 × 22.2, clip grip 1.0, clear depth 47);
    - the Waveshare ESP32-S3-Touch-LCD-3.5 from its dimension drawing (glass 92.44 × 61, R6, 1.10 thick, 11.50 overall; active area 73.44 × 48.96 centred; four M2 holes on 72.00 × 48.50 centred; PWR, RESET and BOOT on one long edge 11.00 from the hole then 8.50 apart; the TF slot, USB-C and J8 header positions), each sourced to the drawing and listed as to confirm;
    - the depth behind J8 for straight Dupont jumpers with their wires bent (nominal);
    - the WAGO 221-420 (nominal outline; each block's polarity as a constant the route check reads) and the 221-413 (nominal, if used);
    - the XL4005-M (nominal outline and holes);
    - the cavity for the ordered M3 × 4.6 × 4.0 heat-set inserts (spec: Heat-set insert holes, after Markforged's guide): a test print of tapered cavities 4.0 mm deep with mouth/bottom Ø3.9/3.8, Ø4.0/3.9 and Ø4.1/4.0, each with a Ø3.4 relief hole 1.0 mm deeper and 2.0 mm of wall, vertical and as a teardrop; install with the iron (the guide gives 343–399 °C; start at the low end for PETG and record the temperature used) and set the cavity to the one whose insert sits flush, straight and holds an M3 at hand torque (v1's `M3_INSERT` Ø4.4 × 5 holes for the frame's inserts stay);
    - `WIRE_12AWG_BEND_R`;
    - `BEZEL_DEPTH`.
  - **Keep:** the servo converter (SZBK07), the fans, the LSM6DSO, the Schottky sleeve, the servo plug and the fuse holder.
  - **Remove:** the LM2596 and the T-Display.

  Verify that the measurements check (task 1.4) passes.
- [ ] 2.2 Measure the XT60E-M (requires the user with calipers and the part): its screw size and thread, the panel cut-out its housing needs, and the flange's thickness. Record them in the table, with the method and date. Verify that the panel's cut-out and screw checks pass with the measured values.
- [ ] 2.3 Confirm the Waveshare ESP32-S3-Touch-LCD-3.5's drawing on the board (requires the board): the four M2 holes, the height above and below the PCB with the tallest back-side part, the PWR, RESET and BOOT positions and which way they press, the TF slot and USB-C positions, the J8 header's position, and the revision on the back label (V1 or V2). Take the 5 V (VBUS), GPIO17 TX, GPIO18 RX and GND pins from `waveshare-bridge` task 8.1, which finds the 5 V pin with a meter before any wire goes on (5 V on the BAT pin would feed the battery input). Name them by signal only, never by pin number, in the layout, the README and the docs. Use the reference folder that `waveshare-bridge` adds (the 2D/3D zip from Waveshare, with its drawing and STEP model), or add it with its source and licence if that change has not. Verify that each value has a constant and a source, and that `compare-step` against the board's STEP model, imported into the design's `reference` component, finds the held board box within 0.2 mm of it.
- [ ] 2.4 Measure the XL4005-M (requires the user and the module): its outline, mounting holes (or their absence), pad positions and height. Set it to 5.0 V, measure its output at 1.0 A (an electronic or resistive load) with 6.0 V in, and seal the trimmer. Record the values in the table and the output and dropout in design.md ("The buck: XL4005-M"). Verify the acceptance in design.md: at least 4.75 V out at 1.0 A with 6.0 V in; otherwise the lowest input that holds 4.75 V is recorded and is at most 7.00 V, and the hardware-check skill states it (task 10.2); if it is above 7.00 V, the module is not fitted and the task stops for the user to choose another buck. Verify that the table holds measured values and that the measurements check passes.
- [ ] 2.4a Measure the WAGO 221-420 (requires the user and both blocks): its outline with the levers closed and open, the clamps' entry positions, and the lever side the pocket's key can use. Run the continuity check on each block: every pair of its ten clamps conducts (one potential). Record the results. Verify that the pocket and splitter checks pass with the measured values.
- [ ] 2.5 Measure the servo converter (BEC) (requires the user): its outline, which ends its terminals are on, and its heatsinks' height. Verify that the table and the measurements check pass.
- [ ] 2.6 Measure the clearance under the lid (requires the board and the buck): the stack behind the bridge (its holder and standoffs, the tallest back-side part, the Dupont jumpers in J8 with their wires bent) and above it (the screen to the bezel). Record the result as the constants the cover's height is drawn from. Verify that the cover check's "screen below the cover's top" and the new bezel check pass.
- [ ] 2.7 Carry v1's still-open measurements into this table, with their v1 status: the fans, the servo plug, the Schottky sleeve, the LSM6DSO and the fuse holder. Verify that the table names each one.

## 3. Layout feasibility

- [ ] 3.1 Build the footprint study as the first v2 `mount.json` (held parts and zones as named bodies in the `reference` component). It places the held parts' boxes, the 3.5" board on its holder (never over the servo converter), the splitter's pocket, the switch's 47 mm clear space and the mated plug with its bend inside the keep-clear region, at nominal sizes, and chooses the panel's wall. Verify that the fit, overlap and new plug-in-keep-clear checks pass. Send the user a top and side render. If it does not fit, apply the fallbacks in design.md's order ("Feasibility first") and record the one taken.
- [ ] 3.2 Leave out of the port v1's part-specific checks: the T-Display's holder and its support check, the LM2596's standoffs, the XT60 cradle, and the slide-on bumpers' detents. Verify that `check.py --test` passes and that no test names a removed part.

## 4. New checks

- [ ] 4.1 Add the power panel's checks:
  - the 1.0 mm wall at the KCD4 cut-out's clip edges, and the full wall elsewhere;
  - the switch's 47 mm clear space;
  - the clamp crossing both inlet wires within 15 mm of the tails;
  - the guard rays.

  Verify each failing on a bad shape and passing on a good one in `check.py --test`, each bad case a `test/` script.
- [ ] 4.2 Add the 12 AWG bend-radius check along the heavy routes, and route checks that allow several inline parts, each only in its own route (the Schottky diode, and the divider in the sense lead's route to J6's A2 and GND pins), and route-end checks for that lead at J6 pins 8 and 16, for the six end-stop wires at the sensor header, and for the link wires (the bridge's GPIO17 TX at J6 pin 13, GPIO21; its GPIO18 RX at pin 14, GPIO20; its GND at pin 16). Verify each against a bad and a good case, among them the GPIO17 TX route ended at pin 14 failing, naming the route.
- [ ] 4.3 Add the bezel check (rays up from the active area leave the cover; the screen at least `BEZEL_DEPTH` below the lid's top), the BOOT plunger's travel check (it meets BOOT, clears it at rest, stays at least 3 mm from RESET and PWR), and the USB-C and TF access envelopes. Verify each against a bad and a good case.
- [ ] 4.3a Add the splitter checks: each block's pocket seats it only with its levers towards the access side, a wall at least as high as the blocks separates the two pockets, each route ends at the block of its own polarity, and the − block takes only the inlet's negative and the servo converter's input (the buck's negatives end at a J6 logic GND pin). Verify that a positive route moved to the − block fails naming the route, that the buck's negative route moved to the − block fails naming the route, and that a wall lower than the blocks fails.
- [ ] 4.3b Add the heat-set insert check (spec: Heat-set insert holes) for every M3 × 4.6 × 4.0 cavity: mouth and bottom diameters and depth equal the named measurements within 0.02 mm, a relief hole of the screw's clearance diameter at least 1.0 mm deeper, no chamfer at the mouth, at least 2.0 mm of material round and below the cavity (rays out from its wall and bottom), and a teardrop pointing up where the axis is horizontal as printed. Verify each failing on its own bad `test/` script, naming the cavity: a straight Ø4.00 bore (naming the Ø3.90 bottom it lacks), a cavity 1.6 mm from the outer face (naming the 2.0 mm minimum), no relief hole, a chamfered mouth, and a round horizontal cavity; and a good tapered cavity, vertical and as a teardrop, passing.
- [ ] 4.4 Add the markings check: each inlay's and engraving's narrowest section at least 0.8 mm, and engravings on bed faces at most 3 mm wide. Verify that it fails on a 0.6 mm stroke and on a 3.5 mm engraving.

## 5. Deck and holders

- [ ] 5.1 Lay out the deck by the power flow: the Servo 2040 on its standoffs; the servo converter's stops; the buck screwed down or clamped; the two keyed pockets for the + and − WAGO 221-420s, each on the side of the inlet's terminal of its polarity, with a wall between them, the `+` (orange) and `−` marks and a tie-down each, and pockets for the 221-413s if used; tie points for the fuse, the diode and the divider (on its sense lead near J6, which it reaches at pin 8, A2/GPIO28, and pin 16, GND); the IMU pad, the pass-through and the end-stop entry kept; posts with inserts for the lid's four screws; the power panel's seat; the eight clear M3 holes on the frame top's measured insert positions, kept from v1's measured positions. Verify that all checks pass, the deck-on-inserts check among them, and send a render.
- [ ] 5.2 Add the bridge's holder: four standoffs with M2 pilots on a frame bridging over the parts below, the board screwed down, the lid within `FIT` of the glass border outside the active area, and space behind J8 for the jumpers. Verify that the support check (bearing only round the four M2 holes; moved 1 mm the board meets the holder), the overhang check and the screwdriver paths for its M2 screws pass.
- [ ] 5.3 Add the cable routes for every run in the spec's "Cable routes", with their tie holes and slots. Verify that the route, route-end, sleeve, bend-radius and frame-clearance checks pass.

## 6. Power panel

- [ ] 6.1 Model the power panel as a separate part printed face down. It has the KCD4 cut-out with a 1 mm pocket from the back, the XT60E-M cut-out and flange screw holes, the clamp bar and its screws, the 45° guard cheeks, and screws to the deck. Its face fills the cover's wall opening with a sliding fit and sits recessed for the keep-clear region. Verify that the panel checks, the overhang check in its print orientation and the screwdriver paths pass.
- [ ] 6.2 Add the panel's black inlays (`+`, `−`, `2S LIPO`, `SERVO`, `ON`, `OFF`, the frames and the lightning triangle), and export the panel as a 3MF of two parts. Verify that the markings check passes, that the 3MF re-reads as one object of two parts with flush inlays, and that the panel's STEP file holds 1 + its inlay entry's `solids` solids.

## 7. Cover

- [ ] 7.1 Model the octagonal cover: 45° corner faces in plan, a 4 mm 45° top chamfer, wall grooves, raised armour plates with 45° edges, and the opening round the power panel with a 45° chamfered edge. Verify that the overhang check passes lid-down, and that the cover lifts straight off with nothing attached.
- [ ] 7.2 Add the recessed bezel over the bridge's screen and the BOOT plunger sliding through the wall over the board's button edge. Verify that the bezel and BOOT travel checks pass, and that the enclosure check exposes only the declared faces.
- [ ] 7.3 Add the lid's four corner screws, each in a 45° conical recess with its head on a 1.5 mm seat ring. Verify that the overhang check passes the seat ring as a bridge, and that the screwdriver paths pass.
- [ ] 7.4 Add the cooling: the inlet low on one side, the outlet high on the other, the servo converter between them, the fan holders, and no lid opening above the converter. Verify that the air channel, fan and cover checks pass.
- [ ] 7.5 Add the orange inlays (the name, the model line, the bezel's outline and the hazard band by the panel) and the engraved panel lines, and export the cover as a 3MF of two parts. Verify that the markings check passes, that the 3MF re-reads as one object of two parts, and that the cover's STEP file holds 1 + its inlay entry's `solids` solids.

## 8. Bumpers

- [ ] 8.1 Model the orange corner bumpers: hollow guards on dovetail rails stopping on 45° wedges, V-ridges across, and one M3 button head each through the face into a teardrop heat-set insert in the cover's corner. Verify that the bumper check passes:
  - they reach beyond the cover, the screws, the screen, the BOOT plunger, the rocker and the mated plug;
  - lifted 0.5 mm, a bumper meets its screw;
  - with the screw out, it lifts off with the cover in place;
  - its overhangs and screwdriver path pass.

## 9. Assembly and assembly guide

- [ ] 9.1 Retire the FreeCAD assembly build (this change lands before `mitcad-assembly`, the agreed order; the task is conditional only in case that order is broken): if `mitcad-assembly` has not landed when this change merges, retire the FreeCAD assembly build, whose `build.py` imports the removed `layout.py`: remove the `cad-assembly` task from `mise.toml` and its gate entry from `CLAUDE.md`, leave `hardware/spooder-assembly/` itself untouched, and state in `CHANGELOG.md` that the assembly build is retired until `mitcad-assembly` reintroduces it, and that the FreeCAD assembly is recoverable from `v1.0.0`. Leave the parametric reference parts' FreeCAD import check untouched. If `mitcad-assembly` has landed, do nothing here. Do not port `build.py` to `layout.json`. Verify that `mise tasks` lists no `cad-assembly` and that `CLAUDE.md`'s gates do not name it (first case), or that `mise run cad-assembly` passes with the v2 mount (second case).
- [ ] 9.2 Update the assembly guide (`tools/assembly-page/`):
  - the accent tint and the leg note in orange;
  - the wiring figure (`wiring.mjs`) redrawn for the v2 chain (inlet, fuse, + and − WAGO 221-420s, switch, servo converter, XL4005-M, diodes, divider) and the Waveshare 3.5" board, from the mount's measurements;
  - `extract.py` reading the mount's `layout.json` and `step/` instead of importing `layout.py`.

  Run `mise run assembly-page`. Verify that it passes, and that a second run leaves `docs/assembly/` unchanged.

## 10. Documentation

- [ ] 10.1 Rewrite the mount's README: parts and colours (black and orange), print orientation and settings, the hardware list, the assembly order, the cable routes, cooling, the checks and "Measure before printing". Verify that `check.py`'s parts-table and measurements checks pass.
- [ ] 10.2 Update the power section of `docs/wiring.md` and the hardware-check skill's "Battery wiring" for the v2 chain:
  - the switch as the servo power switch, and the XT60 no longer the only switch;
  - unplug the battery after use, because the logic stays on;
  - the divider as `telemetry-v5` specifies it, on J6 pin 8 (A2, GPIO28) with GND on pin 16, and the six sensor inputs as the end-stops';
  - J6's planned I²C sensors (an IMU and a distance sensor on GPIO26/27, pins 10/9) with their interrupt on GPIO19 (pin 12);
  - one ground path, as in v1: the buck's input and output negatives, the bridge's GND, the divider's ground and the fans' negatives on J6 logic GND, and the pack's negative reaching the board only through the − splitter, the servo converter and the screw terminals;
  - the buck's acceptance from task 2.4 (the lowest pack voltage at which its output holds 4.75 V, if above 6.0 V);
  - the Servo 2040's back-feed diode, and the bridge's 5 V feed disconnected at its plug before the bridge's USB-C goes to a computer;
  - the bridge's header connections by signal only (5 V (VBUS), GPIO17 TX, GPIO18 RX, GND), never by pin number.

  Update `docs/bom.md`'s power, bridge-board and printed-part rows. Verify that each Mermaid diagram matches its text and that the two documents agree.
- [ ] 10.3 Rewrite the `spooder-printed-parts` skill for MitCad (design.md, "Built in MitCad"): toolchain, the loop, the source-of-truth rule, the `held/`, `zone/` and `terminal/` naming, the check catalogue with where each check runs, MitCad's pitfalls in place of build123d's (moved to the reference parts' README), and v2's part names and print orientations (the power panel face down; no T-Display holder), and two fit rules stated as rules for every printed part: every hole running horizontally as printed is a teardrop pointing up, and every heat-set insert hole follows the "Heat-set insert holes" requirement (tapered cavity from the insert's core to its lead-in diameter over its length, a screw-clearance relief hole below, no mouth chamfer, 2.0 mm of material round and below, vertical preferred, insert from the far side on hard-pulled joints). Update `REVIEW.md`'s printed-parts row (MitCad scripts; removed parts), `CLAUDE.md`'s toolchain and mount descriptions (MitCad pinned by `tools/mitcad.sh`), `docs/development.md`, and `CHANGELOG.md` under Unreleased. Verify by grep that no document outside `openspec/changes/archive` and `hardware/spooder-assembly/` (frozen, `mitcad-assembly`'s) describes the T-Display holder, the LM2596, red accents or build123d for the mount as current.

## 11. Verification

- [ ] 11.1 Run `mise run cad`, `mise run cad-preview` and `mise run assembly-page` from a clean checkout, with MitCad fetched by `tools/mitcad.sh`. Verify that all checks and tests pass, that `export-script --check` exits 0 with nothing omitted, and that the images are regenerated. Get a Codex review of physical and assembly problems (diff against v1, the reference files, this change), and answer every finding. A real finding becomes a check, shown failing on the old geometry.
- [ ] 11.2 Test prints (requires the user at the printer). Record the results here:
  Record the tool used for each load (a luggage scale, a kitchen scale, a torque screwdriver, feeler gauges, calipers).
  - a power panel coupon: the KCD4 snaps in and does not move after 20 switchings; the XT60E-M screws in; with the inlet's wires clamped, a 20 N pull on each wire (a luggage scale) moves the wire at the solder tails by no more than 0.5 mm (calipers to a mark on the wire) and the joints show no strain;
  - a cover corner with a bumper: the insert holds an M3 screw tightened to 0.5 N·m without turning or pulling out; the bumper slides on and stops on its wedges; a 20 N press on its face (a kitchen scale) deflects it visibly and it returns within 0.5 mm of its rest position, uncracked;
  - the BOOT plunger in a wall section: it presses BOOT and returns, and does not touch RESET or PWR;
  - the bridge's holder with the board screwed on: a 5 N press on the screen's centre opens no gap at a standoff that admits a 0.2 mm feeler gauge, and the centre deflects by at most 0.5 mm.
- [ ] 11.3 Fit check on the robot (requires the user and both boards). Record the results here:
  - every part seats, and the cover lifts off with nothing to unplug;
  - with the cover off, USB-C plugs into both boards and a TF card goes in and out;
  - with the cover on, BOOT enters setup mode at the boot logo and changes pages after it;
  - battery in and switch off: both boards run and link, telemetry reports the pack voltage, and the servo terminals read 0 V;
  - before wiring, each WAGO 221-420's ten clamps are confirmed common (task 2.4a); after wiring, every positive wire is in the orange-marked + block, the − block holds only the inlet's negative and the servo converter's input, and the buck's negatives are on J6 logic GND;
  - battery out and the servo converter's input wires out of the − block: a meter shows no continuity between the − block and J6 GND;
  - with the cover fitted, the battery's XT60 plug is pushed into the inlet and pulled out ten times: the inlet does not move in the power panel, and its solder joints carry no load from the wires;
  - battery out, a computer on the Servo 2040's USB: no current into the buck's output (measured at its output);
  - the bridge's 5 V feed is disconnected at its plug with the cover off and no tools, a computer flashes the bridge over USB-C, and the feed is reconnected;
  - upside down, the robot rests on its bumpers with the screen, the BOOT plunger and the rocker clear, and a flat plate pressed on the panel does not switch the rocker;
  - after a 10-minute walk at full speed with the cover on at 20–25 °C, the servo converter's heatsink reads at most 70 °C (the exhaust fan fitted if it reads more without).

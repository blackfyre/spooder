---
name: spooder-printed-parts
description: Workflow and rules for Spooder's own 3D-printed parts, built in MitCad from committed command scripts and checked before export — the toolchain (MitCad pinned by tools/mitcad.sh, mount.json, finish.json, checks.json, check.py), the edit/export-script/check/render/review loop, the source-of-truth rule, the held/, zone/ and terminal/ body names, print orientation per part, supportless rules (45° limit, 3 mm bridges, teardrop holes, bevels instead of flat recesses on the bed face), fits and fasteners (FIT, tapered heat-set insert cavities, self-tapping pilots), placing reference parts, wiring zones and tie points, serviceability, the check catalogue with where each check runs and how to add a check, and MitCad's pitfalls. Use when creating or changing anything under hardware/spooder-electronics-mount/ or adding a new printed part, reviewing one, or answering whether a part will print or assemble.
---

# Spooder printed parts

Printed parts are built in MitCad from a committed command script, checked, and only then written out as print and CAD files. A part set lives in its own `hardware/<name>/` folder with its scripts, its check wrapper and a README covering the parts and colours, printing, hardware, assembly, cable routes and the measurements to take before printing. The electronics mount (`hardware/spooder-electronics-mount/`, v2 from the OpenSpec change `electronics-mount-v2`) is the part set; v1, built with build123d, is whole at the tag `v1.0.0`. The names in backticks below (`check_overhangs`, `insert_failures`, `FIT`, `BRIDGE` and so on) are the mount's, in `mount.json` and `check.py`; a new part set follows the same conventions.

The parametric reference parts (`hardware/parametric-reference-parts/`, `mise run cad-reference`) are not a printed part set: they reproduce upstream's parts as MitCad designs replayed from committed scripts, with mount frames and materials, no print files and no printability rules. Their script contract, checks and the way to add a part are in that folder's README, not here.

## Toolchain

- **MitCad 0.77.0**, an AppImage pinned by version and SHA-256 in `tools/mitcad.sh`, which fetches it into `build/tools/` (or checks `MITCAD=/path/to/AppImage`), checks `cli --version` and prints its path. Every mise task that runs MitCad calls it first. A newer MitCad is a reviewed pin change: version, URL and checksum together, after reading its changelog.
- **The scripts:**
  - `mount.json`: the design, a MitCad command script (parameters, features, components) that `mitcad cli run` replays on an empty design. It is kept in the form `mitcad cli export-script` writes, which ends with an expectation of each body's volume and face count (the regression baseline).
  - `finish.json`: what the script export leaves out, run after `mount.json`: the filament appearances (`petg-black`, `petg-orange`), each part's appearance and print bed face, the reference bodies' visibility and the named views.
  - `checks.json`: hand-written expectations run on the finished design. They live apart from `mount.json` because a re-export rewrites it.
  - `measurements.json`: every named measurement, equal to the design's parameter of its name (group `measurements`).
  - `check.py`: the check wrapper, a uv script with numpy and trimesh pinned inline and locked (`check.py.lock`, `uv lock --script check.py`); no CAD kernel.
- **Run it with** `mise run cad` (`check.py --test`, then `check.py`: build, check, write) and `mise run cad-preview` (`check.py --preview`, MitCad's path-traced renders of the named views to `images/`). `uv run --locked --quiet --script hardware/spooder-electronics-mount/check.py --check` builds and checks without writing.
- **Interactive work** uses the MitCad GUI, or MitCad's MCP server with the app running (`mitcad cli mcp --connect`), on a working copy, `build/spooder-electronics-mount/mount.mitcad`, built with `mitcad cli run mount.json --save build/spooder-electronics-mount/mount.mitcad`.
- **The build writes nothing when a check fails.** It builds into `build/spooder-electronics-mount/gate/`, exports into a staging folder, re-reads every file, and only then replaces `print/` and `step/` and writes `layout.json`.
- **Never name a script after a standard-library module.** An `inspect.py` next to the script shadows the real one.

## Source of truth

- **The committed scripts are the design;** no `.mitcad` file is committed. An edit made in MitCad reaches the repository only when `mitcad cli export-script <design> mount.json` writes it back.
- **The gate never touches the working copy.** It builds from `mount.json` into `gate/`, so running `mise run cad` before exporting cannot overwrite an unexported edit, and an unexported edit never reaches the files.
- **The round trip is a gate:** `export-script --check` replays the design's own script on a new design and compares features, parameters, bodies, volumes and face names. The build fails when it exits non-zero or lists anything as "Omitted".
- **No MitCad project** (`mitcad cli project init`) in the repository: git is the history.

## The loop

```mermaid
flowchart LR
    M["Measure or look up<br/>(measurements.json,<br/>a parameter each)"] --> E["Edit the working copy<br/>(GUI or MCP)"]
    E --> X["export-script<br/>to mount.json"]
    X --> C{"mise run cad"}
    C -- fail --> E
    C -- pass --> R["mise run cad-preview,<br/>look at the renders"]
    R --> V["Review<br/>(code-review, REVIEW.md)"]
    V -- finding --> K["Fix it and add the check<br/>that would have caught it;<br/>show it failing on a bad test design"]
    K --> E
    V -- none --> D["README, CHANGELOG"]
```

- **Every size is a named parameter.** A bought part's size is a measurement: an entry of `measurements.json` (value, unit, status `measured`, `nominal` or `reference`, source, and `read_by`, the feature or check that reads it) and a row of the README's "Measure before printing" table with the same value. `check.py` fails when the parameter, the entry and the row disagree, and when a parameter of the `measurements` group has no entry.
  - That includes every size the layout or the checks use that no reference file in the repository gives, however standard it looks (a board's height with its connectors, a module's 1.6 mm board): reviews flagged such assumed values twice in v1.
  - A layout that relies on a property of a measured value (terminals on the short ends, holes that pass the screw) checks it, so a measurement that breaks the layout fails the build.
- **Change a measurement** by changing the parameter in MitCad, exporting the script again and updating the entry and the row.
- **Look at the renders, not only the check output.** Send the user a render at milestones.
- **Review (the code-review skill; Codex is no longer available):** give it the diff against the previous version, the reference files and the goals, and ask for physical and assembly problems the checks cannot see; answer every finding.
- **A real finding becomes a check,** shown failing on the old geometry. Every check is first shown failing on a small bad design in `test/` (a script `check.py --test` builds) and passing on its good twin. A check that reports nothing at all is suspect until shown otherwise.

## Body names and roles

A body's role is its name; `check.py` reads nothing else:
- **`held/<name>`:** a bought part the mount holds (a board, a converter, a connector, a splitter block), drawn as boxes or simple solids from its drawing, datasheet or STEP model's bounding boxes, at its measured size. Never printed.
- **`zone/<kind>/<name>`:** reserved space no part may enter, unless the check names the exception: `zone/route/<run>` or `zone/route/<run>/<n>` (cable routes), `zone/air/<n>` and `zone/vent/inlet`, `-outlet` (the air channel and its grilles), `zone/access/<name>` (connector envelopes, reached with the cover off), `zone/insert/<name>` (a declared heat-set insert cavity), `zone/screw-insert/<name>` and `zone/screwdriver/<name>` (screwdriver paths; `zone/screwdriver-off/<name>` for a path taken with a holder off the deck), `zone/tie/<name>` (a tie hole or slot through the deck), and the part-specific spaces (`zone/kcd4-clear`, `zone/xt60-plug`, `zone/fan`).
- **`terminal/<part>/<pin>`:** a wire end or contact point, which routes end at and the button checks press.
- **`<part>-inlays`** or **`<part>-inlays-<x>`:** an inlay entry of the printed part `<part>`, in the same component.
- **Any other body is a printed part.** Its colour is its appearance (`petg-black` or `petg-orange`), its print orientation its print bed face, and its copies the occurrences of its component (the first one exported).
- Every body in the `reference` component carries one of the three role prefixes; such bodies are hidden in renders and left out of the print exports.

## Coordinates and placement

- **Model in the frame top's coordinates:** mm, +y forward, +z up, the ring's top at z 25.75, the floor at z 20, the underside at z 16, as in `hardware/aecert-hexapod-v1/stl/Frame Top.stl`. Parts are exported in their assembled position, so they load into an assembly at the identity; `layout.json` places each further copy.
- **Reference parts are not imported into `mount.json`:** an imported body is "Omitted" by the script export and makes `--check` fail. The frame top is present as named measurements (its levels, its eight insert positions, the keep-clear region) and two construction planes; a check that needs a reference mesh reads it from its file (`check_frame_clearance` reads the frame top's STL), and a vendor STEP model is read with `mitcad cli import --json`.
- **The frame top STL is the truth for what lies under the deck.** Its frozen STEP (`hardware/parametric-reference-parts/aecert-hexapod-v1/step/Frame Top.step`, written by the retired build123d model and no longer checked) was within 0.20 mm of it when last checked.
- **Leg keep-clear region:** r ≤ 78.8 mm above the frame top, plus the front and rear tabs (|x| ≤ 24, |y| ≤ 79). Nothing printed goes outside it, and it is not convex: test every edge, not only the vertices.

## Printing rules

**Orientation first.** Choose each part's print orientation before detailing it, set it as the part's print bed face in `finish.json`, and design every feature for it. The mount's parts:
- the deck, the + holder, the junction shelf and the bridge holder flat, as in the file;
- the buck shelf upside down, its shelf's top on the bed;
- the spacers on their ends;
- the power panel face down, its outer face on the bed (its cut-outs in the printer's most accurate plane, its labels first-layer inlays);
- the inlet clamp on its rear face;
- the cover lid down;
- the BOOT plunger on its head;
- the bumpers on their tops.

No part may need support.

- **The 45° rule:** no face may look down more steeply than 45° unless it can bridge: planar, at most 3 mm wide (`BRIDGE`) and hanging from material within 3 mm of every point of it. A narrow arm held at one end is a cantilever, not a bridge: give it a 45° underside. A meshed 45° cone has facets steeper than 45°: draw such walls at 50°.
- **Every hole that runs horizontally as printed is a teardrop pointing up as printed.** On a lid-down part, up is −z; on the power panel, printed face down, up is the panel's back. A hole that is vertical in the robot can be horizontal as printed. Holes vertical as printed stay round.
- **Every heat-set insert hole follows the spec's "Heat-set insert holes"** (below, "Fits and fasteners").
- **Faces on the bed get no flat recesses:** a recess there bridges over air. Bevel windows at 45° instead (the cover's bezel); engravings whose strokes are under 3 mm wide are fine.
- **Styling on a bed face is inlaid or engraved, never raised:** a raised detail keeps the face off the bed. Inlays are flush, 0.6 mm (three layers) deep, strokes at least 0.8 mm; engravings at most 3 mm wide. On the walls, raised armour plates print lid down with 45° edges all round.
- **Things that lean out lean at 45°:** gussets under arms, undersides of pegs and lips, rail ends as 45° wedges (also the bumpers' stop).
- **Every feature rises from the bed face, or from something below it as printed.** Otherwise extend it down, add a 45° slope under it, or drop it.
- **Split a part when one orientation cannot serve all its features** (the power panel, the shelves and the holders are separate from the deck).
- **Each part is one solid.** Joining two pieces needs real overlap, not a shared edge; leave 0.05 mm (`TOUCH`) between coplanar contacts.
- **Bed size:** 256 mm (`BED`), at some turn about the vertical.
- **Colours:** black and orange PETG only; the small inside parts are black, the parts the operator touches or must notice are orange.

## Fits and fasteners

| Use | Value |
|---|---|
| Clearance round a held part, per side (`FIT`) | 0.3 |
| Sliding fit, PETG on a PETG rail | 0.2, normal to each face |
| Walls (`WALL`) | 2.4 |
| M3 clearance | 3.4; ISO 7380 button-head recess 6.4 |
| M3 × 4.6 × 4.0 heat-set insert, Spooder's parts (`INSERT_M3_*`) | a tapered cavity Ø4.0 at the mouth to Ø3.9 at the bottom, 4.0 deep, a Ø3.4 relief hole at least 1.0 deeper, 2.0 mm of material round and below |
| The frame's own M3 inserts | Ø4.4 × 5 (upstream's size; the deck has a clear Ø3.4 hole over each) |
| M2.5 self-tapping into PETG | pilot 2.2, clearance 2.9 |
| M2 self-tapping into PETG | pilot 1.6 |

- **Heat-set insert holes:** a tapered cavity from the insert's core at the mouth to its lead-in diameter at the bottom over the insert's length; a relief hole of the screw's clearance diameter below it, at least 1.0 mm deeper (or running through); no chamfer at the mouth; at least 2.0 mm of material round the cavity and below the relief hole's end; vertical as printed where possible, a teardrop pointing up where not; on a joint that is pulled hard, the insert from the far side, so the screw pulls it into its seat. Each cavity is declared as `zone/insert/<name>`, and each screw position that takes an insert as `zone/screw-insert/<name>`, so an undeclared or misshapen hole fails. The diameters are set by a test print of three cavities (`electronics-mount-v2` task 2.1a).
- **Screws that are undone in service go into heat-set inserts** (the lid, the power panel, the bumpers). Self-tapping is for fit-once parts (boards, modules, shelves, the clamp). An exception needs its reason in the change's design.
- **Every screw needs a straight driver path,** a Ø4 cylinder from its head outwards along its axis, declared as a screwdriver zone where the check reads it.
- **A part that slides on and must stay on** is held by a screw into an insert (the bumpers: dovetail rails, 45° wedge stops, one M3 button head each).

## Assembly and service

- **Keep everything electrical on the deck,** so the cover lifts off after its screws with nothing to unplug (the power panel is a bulkhead on the deck; the optional fan's lead is the one exception).
- **A spring fixed at both ends pries its mounts.** Fix one end and let the other slide, with a check that moves the free end through its travel. A hollow shell (the bumpers: 3 walls, no infill) gives without pushing on its mounts.
- **Hold parts captive by geometry where possible:** the BOOT plunger's 45°-led shoulder snaps through its bore and keeps it in the cover; the splitters' pockets are keyed to their lever side.
- **Check access for every connector and adjuster:** each USB-C port keeps a bulky plug's envelope (13 × 9 × 40 mm) and its cable's 20 mm bend clear, the TF slot a card's withdrawal path and the bridge's 5 V inline connector its own envelope, all reached with the cover off; terminals keep the space their wires enter from.
- **Write the assembly order into the README,** and make sure nothing blocks a later step: a screw driven from below the deck must go in before the deck is on the frame, and nothing fitted before a screw may stand over its head.

## Wiring

- **Model wiring as routes:** axis-aligned boxes `zone/route/<run>` that no printed or held part enters, except an inline part wholly inside one box of its own route (the Schottky diode, the divider, the 221-413 junctions). Each route ends at the `terminal/` bodies it shares volume with; `ROUTES` in `check.py` lists every run with its ends, its polarity at a splitter, whether it is heavy (12 AWG, bent at `WIRE_12AWG_BEND_R` or more) and its inline parts.
- **Draw routes from the real terminal positions and wire-entry directions,** with each heavy run's terminals at its boxes' ends. At most two wires on a J6 pin.
- **Tie holes and slots through the deck** are declared (`zone/tie/<name>`) and need at least 1.5 mm of free space above the frame top's model under them (`TIE_GAP`); the servo lead entries likewise.
- **The electrical rules live in `spooder-hardware-check`** ("Battery wiring") and `docs/wiring.md`. The mount's layout follows them, and its README's "Cable routes" describe the physical runs.

## The checks and where they run

Each check runs once the bodies it reads are in the design, so a test design checks only what it draws; the mount itself must draw all of them (`complete`).

| Check | Where it runs |
|---|---|
| The design rebuilds; no feature failed or suppressed | `run` and `info --json`, read by `check_features` (a failed feature does not fail `run`) |
| The script replays to the same design, nothing omitted | `export-script --check` |
| Every body's volume and face count | the expectations at the end of `mount.json` |
| Hand-written expectations | `checks.json`, run on the finished design |
| One solid per part, black or orange, a bed face; roles from names | `check_parts` (solids counted from the STEP export, not the mesh) |
| The README's parts table and the measurements | `readme_parts_failures`, `measurement_failures`, `planned_failures` |
| Keep-clear region, frame floor, bed size, plug inside the region, cover budget | `check_fit`, `check_plug`, `check_cover_budget` |
| Clear M3 holes over the frame's eight inserts | `check_deck_inserts` |
| Overlaps of printed parts, held parts and zones | `check_overlaps`, on MitCad's `interference` query, with the allowed overlaps of `overlap_allowed` |
| Overhangs and the bridge rule in each part's print orientation | `check_overhangs`, on the check meshes and the bed face |
| Heat-set insert cavities | `insert_failures` |
| Power panel: clip wall, clear space, guard; the inlet clamp | `check_power_panel`, `check_clamp` |
| Routes, route ends, J6 pins, polarity, inline parts, bends; route space; sleeves | `check_routes`, `check_route_space`, `check_sleeves` |
| Splitter keys and the wall between the blocks | `check_splitters` |
| Bezel, BOOT plunger, access envelopes, bridge holder | `check_bezel`, `check_plunger`, `check_access`, `check_bridge_holder` |
| Enclosure, the cover's lift-off and closed lid | `check_enclosure`, `check_cover` |
| Bumpers' reach, stop, slide, retention and removal | `check_bumpers` |
| Air channel, grilles' open area, fan provision | `check_air` |
| Markings' strokes and engravings | `check_markings` |
| Sensor provisions, frame clearance, servo lead entries | `check_sensor_provisions`, `check_frame_clearance`, `check_servo_entry` |
| Export: each distinct part once, re-read; STEP solids named and ordered; placements; `layout.json`'s schema | `export_parts` (with `compare-step`), `layout_failures` |

**Adding a check:** write it in `check.py`, call it from `run_checks`, add a bad and a good design to `test/` and a test that the bad one fails naming the fault and the good one passes every check; then run `mise run cad`. Name every new number in `check.py` with its source.

## MitCad pitfalls

- **A failed feature does not fail `run`** (exit 0), and `export` writes the file anyway. Read each feature's status (`info --json`) and each export's report.
- **`export-script` leaves things out:** appearances, bodies' appearances and visibility and named views are listed as "Omitted"; print bed faces are dropped without being listed. They belong in `finish.json`, run after the design is built and checked for its round trip.
- **`export-script` rewrites `mount.json`,** turns plain numbers into named model parameters (`d1 = 40 mm`) and ends with its own expectations: hand-written expectations go in `checks.json`.
- **Imported bodies** (a STEP file through `import_file`) are "Omitted" and make `--check` exit non-zero: never import a reference into `mount.json`.
- **A body placed by a `move` feature** is written to STEP as an assembly node over a solid named `SOLID` (`COMPOUND` for several), losing its name: make part and inlay bodies in place, on construction planes.
- **Exports take every placement and every hidden body** unless `--occurrence` and `--bodies` name them: every export names both.
- **`compare-step` compares in the bodies' component coordinates,** so a part in a placed component is compared through a second export in component coordinates.
- **Queries take body uids** (`F2.b0`), not names, and their answers come from the headless MCP server (`mitcad cli mcp --workspace DIR --read-only`): `run --json` reports bodies and features, not queries.
- **Solids are counted by MitCad,** from the STEP export: two solids sharing an edge share mesh vertices, and a sealed void is a second mesh shell.
- **`print_thickness` measures an inlay's depth** as well as its strokes, and `build_volume` reports nothing without a print profile: the markings and bed checks run on the meshes in `check.py`.
- **A chamfer that meets a wall in an edge** can leave a face MitCad cannot mesh: stop it 0.05 mm short of the wall.
- **STEP files carry a timestamp** in their header: compare their geometry, not their bytes. STL and 3MF exports are byte-repeatable.

# Design

## Context

`hardware/spooder-assembly/assembly.py` places every part of the robot from the features it mates by, in a default pose. The electronics mount (`hardware/spooder-electronics-mount/`) lists its parts, the boards it holds and the cable routes. The anatomy kit draws isometric SVG figures with a depth-order solver; it is vendored in `tools/assembly-page/kit/` under its MIT licence.

## Goals / Non-Goals

**Goals:**
- A guide that a builder can follow step by step, in an order the solids allow.
- Geometry that cannot drift from the CAD: the page is generated from it.
- Collision checks on exact solids, not on the drawn outlines.
- A deterministic build: the same sources write the same page.

**Non-Goals:**
- Fasteners, torque values or a bill of materials in the figures (the hardware lists stay in the READMEs).
- Changing parts to suit the guide.

## Decisions

### Pipeline

```mermaid
flowchart LR
  CAD["hardware/spooder-assembly<br/>assembly.py, geometry.py"] --> X["extract.py<br/>geometry.json"]
  M["electronics mount<br/>parts, boards, routes"] --> X
  X --> P["build.mjs --plan<br/>plan.json"]
  S["specs.mjs, wiring.mjs"] --> P
  P --> V["solve.py<br/>moves.json, exit 1 on a crossing"]
  X --> V
  V --> B["build.mjs<br/>docs/assembly/index.html"]
  C["content.mjs, intro.html,<br/>page.css, live.js"] --> B
```

`mise run assembly-page` runs the renderer tests, then the four stages in order.

### Drawing parts as layered outlines

Each part is cut into layers along its print axis (Servo Mount and the foot halves along z), and each layer's section is drawn as outlines cut into grid cells, so that the kit's depth solver can order the cells. Holes over 2.5 mm are cut as their own prisms; smaller holes stay as circles. The whole robot uses a coarser cut (Fig 3), and the body a medium one, because the page is paint-bound. Loops and cells are sorted canonically, so the output is deterministic.

Alternative considered: drawing tessellated STL triangles. Rejected: far more SVG elements, and no stable depth order.

### Ways on, on exact solids

Approximate checks on the drawn outlines produced both false overlaps (bridged keyholes) and missed collisions (a 53 mm³ overlap of the Foot Shaft and the Tibia Support was hidden by a fit allowance). So `solve.py` works on the exact build123d solids:

- A part's straight move is accepted when its OpenCascade common volume with every part already home stays within 1 mm³ of their overlap at rest (press fits and modelled interferences are allowed; new contact is not).
- Candidate directions: the step's preferred direction, then the part's own frame axes, then the world axes.
- A step can be `fixed` (its move as given) or `together` (each unit, a block, moves as one).
- A part that leaves the same way as an earlier part whose path it meets goes `gap` further. Where a step's path still meets a later step's part, out, that later part goes further while its own way stays clear.

### Gated explode, replayed

The page moves each step on a critically damped spring. A step starts only when its neighbour is within 1 % of where it is going, and snaps home, so only one step is in flight. `solve.py` replays this as a sweep: one step in flight, the earlier steps home, the later steps out. The sweep checks every frame on the exact solids and exits 1 on any crossing.

### Build order the solids allow

Off the robot, a leg is two blocks: the coxa block, and the tibia built up from its horn plate. The connectors, the coxa link's other plate and the femur go on at the robot. Fig 3 shows this on the right front leg, with the other five fitted. In the body, the T-Display's holder goes on after the LM2596.

### Design and publishing

The page follows the Blackfyre design system: tokens on `:root`, light and dark themes, figure plates dark in both, red PETG parts tinted, the current step in orange. Fonts (Archivo, JetBrains Mono) are self-hosted under `docs/assembly/fonts/` with their OFL licences. GitHub Pages serves `docs/` from `main` (legacy build), so the committed page is the published one.

## Risks / Trade-offs

- **A committed, generated 6 MB page** → it must be regenerated after a change to the CAD or the builder. The build is deterministic, so a stale page shows up as a diff.
- **Straight-line moves only** → a part that needs a twist to go on cannot be shown. None does in the current order.
- **The wiring figure's battery size is assumed**, and the T-Display pins come from the KiCad footprint. Comparing the two showed that the electronics mount ended the T-Display's 5V lead on 3V3 and the link on the wrong row; the mount was corrected to the footprint's pins 1 to 4 (its own `CHANGELOG.md` entry), and the guide was rebuilt from it.

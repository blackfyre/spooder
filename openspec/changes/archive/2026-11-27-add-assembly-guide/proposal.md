# Proposal

This change is recorded after the fact: the guide was built and published in commits `4e3a95a` and `9423db0`, and this change states its intended behaviour.

## Why

Building Spooder means fitting about two hundred printed parts, eighteen servos and the electronics in an order that the parts allow. The order is not obvious from the STLs or from the FreeCAD assembly, and some orders are physically impossible: the coxa connectors' tongues lock between the coxa plates' ears, and the femur plates straddle the coxa block and the tibia. Builders need a guide that shows each step, is drawn from the same CAD sources as the robot, and cannot drift from them.

## What Changes

- **A generated assembly guide,** `docs/assembly/index.html`, served by GitHub Pages from `/docs` on `main` at <https://blackfyre.github.io/spooder/assembly/>, with four interactive figures:
  - the two blocks of one leg built off the robot (the coxa block and the tibia);
  - the body, built up from Frame Bottom to the electronics mount's cover;
  - the legs going on, shown on one leg with the other five fitted;
  - the electronics wiring on a bench.
- **Figures from the CAD sources:** every part is read from the files `hardware/spooder-assembly/assembly.py` loads and placed with its transforms, so the guide follows the assembly.
- **Collision-free ways on,** chosen and checked on the exact CAD solids by `tools/assembly-page/solve.py`. The build fails if a part has no clear straight way on, or if any frame of the page's explode would make two parts cross.
- **Stepped, exploded views:** each figure can step through its build and explode; the explode is gated so that steps never cross in flight.
- **The Blackfyre design system,** with self-hosted fonts (OFL), light and dark themes and reduced motion.
- **A mise task,** `mise run assembly-page`, that runs the renderer tests, extracts the geometry, plans, solves and writes the page. It is named in `CLAUDE.md` and `tools/CLAUDE.md`, linked from `Readme.md` and `docs/README.md`, and recorded in `CHANGELOG.md`.

**Non-goals:**
- changing any part or the FreeCAD assembly to ease assembly;
- a printable or PDF guide;
- the electronics mount's own wiring: the guide only shows it. (Building the guide exposed that the mount ended the T-Display's 5V and link wires on the wrong pins; that was fixed in the mount separately.)

## Capabilities

### New Capabilities

- `assembly-guide`: the interactive assembly guide: its figures and steps, the source of its geometry, the collision-free ways on and how they are checked, the gated explode, its design and publishing, and the build that generates it.

### Modified Capabilities

None.

## Impact

- **New:** `tools/assembly-page/` (extract, plan, solve, build, the vendored anatomy kit under MIT, tests), `docs/assembly/` (the page and its fonts).
- **Changed:** `mise.toml` (Node 24.15.0, the `assembly-page` task), `CLAUDE.md`, `tools/CLAUDE.md`, `Readme.md`, `docs/README.md`, `CHANGELOG.md`.
- **Unchanged:** firmware, desktop, the CAD sources and CI.
- **Dependencies:** build123d 0.13.0, pinned inline and locked as the CAD builds' dependencies are; Node pinned in `mise.toml`.
- **Risk:** low. Nothing runs on the robot; a wrong step misleads a builder, and the solver's checks guard against the physical part of that.

# assembly-guide Specification

## Purpose
The interactive assembly guide: a generated page that shows how to build Spooder step by step, drawn from the CAD sources, with every part's way on checked on the exact solids.

## Requirements

### Requirement: Figures drawn from the CAD sources
The guide SHALL be generated from the parts and placements of `hardware/spooder-assembly/` and from the electronics mount's parts, boards and routes, with no hand-placed part geometry. It SHALL hold four figures: the blocks of one leg built off the robot, the body built up from Frame Bottom, the legs going on the body, and the electronics wiring.

#### Scenario: A part changes
- **WHEN** a part or its placement changes in the CAD sources and `mise run assembly-page` is run
- **THEN** the page is regenerated with the changed part in its new place

### Requirement: Steps in an order the parts allow
Each figure SHALL present its build as named steps with notes, in an order in which every part can reach its place. Off the robot, a leg SHALL be built as two blocks, the coxa block and the tibia, and the rest of the leg SHALL be shown going on at the robot.

#### Scenario: Stepping through a figure
- **WHEN** the reader moves to a step
- **THEN** the parts of the earlier steps are in place, the step's own parts are shown going on and are highlighted, and the step's note is shown

### Requirement: Collision-free ways on, checked on exact solids
Every part SHALL have a straight way on along which its common volume with each part already in place stays within 1 mm³ of their overlap at rest, computed on the exact CAD solids. The build SHALL fail, naming the part, when a part has no such way on.

#### Scenario: A part would pass through another
- **WHEN** a part's only candidate ways on cross a part already in place
- **THEN** the solver reports the part and exits non-zero, and the page is not written

### Requirement: Explode without crossings
The page's explode SHALL move one step at a time, each step starting only when its neighbour has nearly arrived and snapping into place, so that steps never fly together. The build SHALL replay this explode on the exact solids, one step in flight with the earlier steps home and the later steps out, and SHALL fail on any frame in which two parts cross.

#### Scenario: Taking a figure apart
- **WHEN** the reader explodes a figure
- **THEN** the steps leave one after another, and no part passes through another in any frame

### Requirement: Deterministic build
`mise run assembly-page` SHALL run the renderer tests, extract the geometry, plan, solve and write `docs/assembly/index.html`. The same sources SHALL write the same page byte for byte. Its dependencies SHALL be pinned: build123d locked inline, Node in `mise.toml`.

#### Scenario: Rebuilding unchanged sources
- **WHEN** `mise run assembly-page` is run twice with no source change
- **THEN** `git status` shows no change to `docs/assembly/`

### Requirement: Blackfyre design, self-contained and accessible
The page SHALL follow the Blackfyre design system, in light and dark themes, with its fonts self-hosted beside it under their licences and no other external resource. Motion SHALL stop when the reader prefers reduced motion, and the figures SHALL be operable from the keyboard.

#### Scenario: Reduced motion
- **WHEN** the reader's system prefers reduced motion
- **THEN** parts move to their positions without animation

### Requirement: Published on GitHub Pages
The committed page SHALL be served by GitHub Pages from `docs/` on `main`, and `Readme.md` SHALL link to it by its Pages URL.

#### Scenario: A change reaches main
- **WHEN** a regenerated page is pushed to `main`
- **THEN** GitHub Pages serves it at `https://blackfyre.github.io/spooder/assembly/`

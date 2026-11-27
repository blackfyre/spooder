# Tasks

## 1. Geometry and plan

- [x] 1.1 Write `tools/assembly-page/extract.py` (uv script, build123d 0.13.0, locked): read every part that `hardware/spooder-assembly/assembly.py` loads, place it in the default pose, cut it into layers and grid cells with canonical ordering, and export it with the electronics mount's parts, boards and routes to `build/assembly-page/geometry.json`. Verify two runs write identical output.
- [x] 1.2 Write the figure specs (`specs.mjs`, `wiring.mjs`) and `build.mjs --plan`, which writes `plan.json`. Verify the plan lists every step and part of the four figures.

## 2. Ways on

- [x] 2.1 Write `solve.py`: straight moves on the exact solids within 1 mm³ of rest overlap, candidate directions, `fixed` and `together` steps, the gap and spread passes, and the replayed gated explode. It writes `moves.json` and exits 1 on any part without a clear way on or any crossing. Verify all four figures report zero of each.
- [x] 2.2 Order the builds the solids allow: the leg as two blocks off the robot, the rest of the leg on the robot shown on one leg with five fitted, and the T-Display's holder after the LM2596. Verify with 2.1.

## 3. Page

- [x] 3.1 Draw the four figures with the vendored anatomy kit (`kit/`, MIT), settle their depth order, and write `docs/assembly/index.html` with the steps, the gated explode, the per-step zoom, the notes (`content.mjs`) and the Blackfyre design system with self-hosted fonts. Verify `node --test tools/assembly-page/*.test.mjs` passes and the page renders in both themes.
- [x] 3.2 Add `mise run assembly-page` (Node 24.15.0 pinned). Verify it runs end to end and a second run leaves `git status` clean.

## 4. Publishing and documentation

- [x] 4.1 Configure GitHub Pages to serve `docs/` from `main`. Verify <https://blackfyre.github.io/spooder/assembly/> serves the page.
- [x] 4.2 Document the builder in `tools/CLAUDE.md` and the command, gate and layout in `CLAUDE.md`; link the guide from `docs/README.md` and, by its Pages URL, from `Readme.md`; add `CHANGELOG.md` entries. Verify `openspec validate add-assembly-guide` passes.

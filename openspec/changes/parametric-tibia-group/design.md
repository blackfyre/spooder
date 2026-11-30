# Design

## Context

The foundation (`hardware/parametric-reference-parts/`, archived change `2026-11-11-parametric-reference-parts`) discovers one part file per part, checks each against its STL (one valid closed solid; volume 0.5 %; surface deviation maximum 0.20 mm and 95th percentile 0.05 mm, both ways; bounding box 0.15 mm), exports STEP and imports it in FreeCAD and solidcraft. The frame, coxa, femur and feet groups are in (archived changes `2026-11-11-parametric-{coxa,femur,foot}-parts`), all under the global limits with no exception.

A first tibia attempt (change `parametric-tibia-parts`, worktree `.claude/worktrees/parametric-tibia-parts`, never committed) modelled Tibia Left and Tibia Right and stopped as blocked. Its findings, reused here:

| STL | Triangles | Volume (mm³) | Bounding box (mm) | Chord error (mm) |
|---|---|---|---|---|
| Tibia Left | 5738 | 26 164.5 | x 679.83 to 881.20, y 70.60 to 118.65, z −16.02 to −7.82 | 0.010 (r 4.00, n 44) |
| Tibia Right | 5808 | 26 135.0 | x 670.28 to 872.76, y 9.24 to 65.76, z −16.02 to −7.82 | 0.108 (r 65.07, n 55) |
| Tibia Support | 3658 | 15 242.6 | x 172.72 to 229.25, y 165.40 to 207.10, z 0 to 14.90 | 0.004 (r 4.00, n 74) |

Chord errors from `chord_error.measure`. Tibia Support's STL is closed with consistent winding but has two edges at z 5.0, near (202.4, 176.8) and (205.5, 188.7), each shared by four facets, where two regions touch along a line.

The block: `gates.solid_mesh` calls `solid.tessellate(TESSELLATION_TOL, TESSELLATION_ANGULAR)`, and build123d passes the tolerance to `BRepMesh_IncrementalMesh` as a relative deflection, so the 0.005 mm the folder README states does not bind. On the plates' long walls (r 196.6 to 290.3) only the angular step (about 0.05 rad) does, leaving the part's mesh up to r(1 − cos 0.025), 0.06 to 0.09 mm, inside the true arc. With that mesh the modelled plates gave 95th percentile 0.0511 (Left) and 0.0509 mm (Right), limit 0.05; meshed at an absolute 0.005 mm, the same solids gave 0.0077 and 0.0079 mm, maximum 0.034 and 0.035 mm.

## Goals / Non-Goals

**Goals:**
- The deviation gate measures the part's exact surface to the stated 0.005 mm, for any radius, with a unit test that holds it there.
- Every existing part still passes, with the source README's measured values updated where they move.
- The shared statements the parallel group changes left as follow-ups are true.
- Tibia Left, Tibia Right and Tibia Support as part files under the global limits, their STEP files passing both import checks.

**Non-Goals:**
- The plates and the LilyGO case shell.
- Changing a gate's limit, the exception rule, or any shared tooling beyond `gates.solid_mesh`, the named comment and tests.

## Decisions

### Absolute deflection in `gates.solid_mesh`

Before reading the triangulation, mesh the solid with `BRepMesh_IncrementalMesh(solid.wrapped, TESSELLATION_TOL, False, TESSELLATION_ANGULAR)` (the third argument `isRelative` false), then read the triangles per face (as build123d's `tessellate` does after its own meshing, or through it once the shape holds the finer triangulation). The chordal bound then holds for every face whatever its radius; the angular limit stays as a second bound. An equivalent call that meshes with an absolute deflection is acceptable; the unit test, not the call, is the gate.

The unit test builds a solid with a large-radius arc face (an arc wall of r 250 mm, the tibia walls' order), meshes it with `gates.solid_mesh`, and checks that every mesh vertex, edge midpoint and facet centroid on the arc face lies within `TESSELLATION_TOL` (plus floating-point slack) of the exact radius. On a cylindrical face every facet projects, along the axis, onto a chord whose midpoint is the facet's furthest point from the surface, and an edge joining the facet's two angular extremes passes through that midpoint; so the edge midpoints bound the whole facet's sag, and the vertices and centroids add only checks of the same bound. Under the relative deflection the edge midpoints and centroids stand about 0.05 mm inside, so the test fails on the old code.

A finer mesh changes only the part side of the deviation measurement; the committed STEP files are written from the solids, not the mesh, so they do not change. The frame group's `--check` already takes about ten minutes; the finer mesh adds triangles on curved faces only. Task 1.2 times `build.py --check` with `/usr/bin/time` (or the shell's `time`) on the base commit and after the change, on the same machine, and records both wall times in the folder README; up to twice the base time is accepted, and more stops the change as blocked, since the run time of `mise run cad-reference` is then a decision for the user.

### Shared statements

All in the step 1 commit, since they are the shared tooling's documentation and the brief names them:
- The folder README's mirrored-pair example stops naming the tibias. No current part is a true mirrored pair (Foot Right and Tibia Right are mirrored and moved), so the example uses generic names ("Part Left", "Part Right") and says that no part uses the mechanism yet, pointing to Foot Right as the pattern for a mirror that a plane cannot express.
- The worst chord error figure ("0.053 mm measured") becomes the worst over the STLs of every part declared once this change is complete, from `chord_error.measure`: Tibia Right's 0.108 mm (r 65.07) as last measured, re-measured at implementation. It stays under the 0.20 mm maximum, so the justification holds.
- "No part declares an exception yet" stays if, after the re-run, still no part declares one, and is rewritten otherwise.
- `chord_error.py`'s comment says the largest arc the measurement counts (r 65.07, Tibia Right) and that longer ones are treated as straight: the feet's (r 194.42, r 296.47) and the tibia plates' walls (r 196.6 to 290.3) lie beyond `MAX_RADIUS`, so their chord error is not in the measured figure, and the deviation gate (now meshing them exactly) is what checks them. `MAX_RADIUS` itself is unchanged.
- `test_source_readmes_list_their_parts` checks, for each exception, that its row gives the amount over the global limit (`limit − GLOBAL_LIMITS[gate]`, formatted as the README states it) as well as the limit. The folder README's "Per-part exceptions" states that format, so the test and the documentation agree.

### Tibia Left and Tibia Right: two part files over `_tibia.py`

The mirrored-pair mechanism takes a plane only; the two STLs are the same plate in mirror image placed by a glide reflection (reflection plus a rotation and translation in the plane), and differ in the foot-end hole (a countersunk screw hole in Tibia Left, an M3 insert hole in Tibia Right, into which the foot's M3 × 25 screw runs, `hardware/aecert-hexapod-v1/BOM.md`) and the Servo Mount holes (countersunk underneath in Tibia Right). So `_tibia.py` models the plate once in its own frame (origin midway between the Servo Mount holes, s along the tibia) with `place(plate, origin, angle, mirrored)`, and each side's file holds its measured origin, angle and its own holes. The first attempt's `_tibia.py`, `tibia_left.py` and `tibia_right.py` are reused as they stand where they pass; every constant keeps its measurement comment.

### Tibia Support

Modelled in `tibia_support.py` from its own measurements: the plate's middle section, 14.9 mm tall, with a cradle with nubs, pilot holes and a trapezoid tunnel, following `_tibia.py`'s plan geometry where it shares it. Where the STL's regions touch along the line at z 5.0, the solid must still be one valid closed `Solid`: if OpenCascade gives one with the contact as modelled, that is used; otherwise the regions are joined across the contact by a bridge as narrow as gives a valid solid, a named constant with its size in the comment and in the source README, which must still pass every global gate. Task 2.2 records in this design which of the two was needed. If a bridge was, `test_tibia.py` changes its constant and asserts that Tibia Support's solid changes (so the bridge is driven by the named dimension, not an inline literal), and task 2.4 checks that the README's tibia section names it with the same size.

No bridge was needed: with the contact as modelled (the cap from z 4.5 to 5.0 and the nubs from z 5.0, the cradle bounded by the shared cavity plan), OpenCascade gives one valid closed solid, and `build.py --check` passes it under the global limits (volume 0.002 %, maximum deviation 0.007 mm, 95th percentile 0.0028 mm). An earlier draft carried a 0.01 mm `CONTACT_BRIDGE` offset of the cradle into the cavity wall; it lay wholly inside the wall, so the solid was the same with it at 0, and it was removed. `test_tibia.py` therefore has no bridge test.

### Exceptions

None is expected: every tibia STL's chord error is under 0.15 mm, and with the absolute mesh the plates were at a 95th percentile of 0.008 mm. A part that cannot meet a gate declares an exception only as the folder README's rule allows (chord error over 0.15 mm, or a freeform feature), for that gate only, with the feature and the amount over the global limit in the source README; otherwise the change stops as blocked. No global limit changes.

### Tests

`test_tibia.py`, run by `build.py --test` like `test_femur.py` and `test_feet.py`: the three tibia parts are declared, naming a missing one; a shared plate constant in `_tibia.py` changed changes both sides' solids; Tibia Right's insert radius changed changes Tibia Right and leaves Tibia Left unchanged; and, if Tibia Support has a bridge, its bridge constant changed changes Tibia Support. Changes are measured as the symmetric boolean difference of the solids, and each constant is restored in-process.

## Risks / Trade-offs

- **An existing part's result moves past a limit with the finer mesh.** → The re-run in task 1.2 catches it; the part's own model is then corrected only if the measurement shows it wrong, and otherwise the change stops as blocked (an existing part's geometry is not this change's to rework widely).
- **Run time** of the gates rises with the finer mesh. → Measured in task 1.2 against the base commit; accepted up to twice the base time, and above that the change stops as blocked.
- **The line contact in Tibia Support** may not give a valid solid. → The bridge above, sized and documented.

## Assumptions

- The brief holds two steps, but step 2 cannot pass its gates without step 1, and step 1 alone has no part that needs it; they are one dependency chain and are delivered in one change as two task groups and two commits, as the brief orders. Within step 2 the three tibia parts are one group, as each earlier group was one change.
- `test_tibia.py` and the change's own README section count as the group's own files, as `test_femur.py` and `test_feet.py` did for their groups.
- The worst chord error in the folder README covers every declared part once the change is complete (Tibia Right's included), so step 1 states it from `chord_error.measure` on the tibia STLs, which needs no part file.
- The mirrored-pair example uses generic names rather than a real part, since no part is a true mirrored pair.
- The amount over the global limit is written in an exception's row as `<amount> mm over` (or `<amount> % over` for volume), with the amount rounded to 0.01; the row's exception cell holds one entry per exception, separated by `;`, each `<feature>, limit <limit> <unit>, <amount> <unit> over`, which the test parses and compares by value, so each amount is tied to its own exception and a number cannot pass by containing the expected one (two exceptions can have the same amount, such as `deviation_max` 0.25 and `bbox` 0.20); no part declares an exception today, so no existing row changes.
- Step 1's CHANGELOG line goes under Unreleased, Fixed; step 2's under Added.
- Task 1.2's base time is `build.py --check` run from the base commit's `hardware/parametric-reference-parts/` and STLs extracted with `git archive` (the tooling finds the STLs relative to its own folder), with nothing else running, then the change's run the same way in the worktree: 1140 s and 1204 s. The solid's triangulation is cleared before the absolute mesh (`BRepTools.Clean`), so a coarser one left by an earlier `tessellate` or export cannot be kept; the STEP files are written from the B-rep, so this does not change them. One committed STEP file was stale before this change: `Foot Right.step` held `NEXT_ASSEMBLY_USAGE_OCCURRENCE('1'`, where a full build in one process writes `'3'` (OpenCascade numbers those occurrences per process, and Coxa Bearing Connector and Coxa Horn Connector are written first; an export of every part with no meshing at all gives `'3'` too). Task 1.3's clean-tree check needs the build's output committed, so the regenerated file is in the step 1 commit.

- Commits are part of the OpenSpec tasks, as in the earlier group changes: the deliver-changes workflow authorises them on the delivery branch.
- The named, sourced dimensions of the main requirement "Parts built from named dimensions" are checked by review, as for every earlier group; no deterministic source check is added for them here.

## Follow-ups

- The plates (Leg Parts A, Leg Parts B, Foot Left Right), as arrangements of the single parts.
- Whether `chord_error.MAX_RADIUS` should count arcs beyond r 100, so the measured worst chord error includes the long walls; with the absolute mesh the deviation gate checks them directly, so it is not needed for correctness.
- The old change `parametric-tibia-parts` and its worktree can be removed once this one merges.

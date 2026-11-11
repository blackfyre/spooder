# Proposal

## Why

The tibia group is the last single-part group of Aecert's leg still to model in `hardware/parametric-reference-parts/`, but a first attempt (change `parametric-tibia-parts`, blocked and not merged) found that the gates cannot pass it: `gates.solid_mesh` tessellates the built solid through build123d's `Shape.tessellate`, whose deflection is relative, so the 0.005 mm chordal tolerance the folder README states does not bind. On the tibia plates' long walls (r 196.6 to 290.3) only the angular step does, and the part's mesh lies up to r(1 − cos 0.025), 0.06 to 0.09 mm, inside the true surface: the deviation gate then measures the gate's own mesh, not the part, and the plates fail the 95th percentile by 0.001 mm. The gate must measure what the README says before the tibias can be checked fairly.

## What Changes

- **The deviation gate meshes the part at an absolute chordal deflection** of 0.005 mm (`gates.solid_mesh`), as the folder README already states, with a unit test in `test_build.py` that fails on the relative deflection: a large-radius arc solid whose mesh must lie within the tolerance of the exact surface. Every existing part (frame, coxa, femur, feet) is re-run through the gates and must still pass; the source README's measured values change where the new mesh changes them.
- **Shared statements corrected** in the same commit, recorded as follow-ups by the parallel group changes: the folder README's mirrored-pair example (it names Tibia Left and Tibia Right, which are not a mirrored pair), its worst chord error figure, its "No part declares an exception yet" if no longer true, `chord_error.py`'s "largest arc is r 44.22" comment, and `test_build.py`'s exception documentation test, which checks a row for the exception's limit but not for the amount over the global limit.
- **The tibia group** in `aecert-hexapod-v1/parts/`: Tibia Left and Tibia Right, two part files over one shared plate in `parts/_tibia.py` (Tibia Right is the plate in mirror image placed by a glide reflection, with its own foot-end insert hole and countersunk Servo Mount holes, so not a mirrored pair), and Tibia Support, each from named, sourced dimensions in its STL's own coordinates, under the global limits; their STEP files; `test_tibia.py` for the group.
- **Documentation:** the tibia section of `aecert-hexapod-v1/README.md` (and its line removed from "Groups still to model"), and one `CHANGELOG.md` line for each of the two steps.

**Non-goals:**
- the plates (Leg Parts A, Leg Parts B, Foot Left Right) and the LilyGO case shell;
- any other change to the shared tooling (`build.py`, `discovery.py`, `export.py`, `import_check.py`, `freecad_import.py`), the gates' limits or the exception rule;
- the other groups' part files, and `hardware/aecert-hexapod-v1/`.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `parametric-reference-parts`: the gates mesh the built part within a stated absolute chordal tolerance, whatever a face's radius; and the tibia group joins the parts the Aecert source must include.

## Impact

- **Changed (step 1):** `hardware/parametric-reference-parts/gates.py`, `test_build.py`, `chord_error.py` (a comment), `README.md`, and the measured values in `aecert-hexapod-v1/README.md`'s tables; `CHANGELOG.md`.
- **New (step 2):** `aecert-hexapod-v1/parts/_tibia.py`, `tibia_left.py`, `tibia_right.py`, `tibia_support.py`; `step/Tibia Left.step`, `Tibia Right.step`, `Tibia Support.step`; `hardware/parametric-reference-parts/test_tibia.py`. **Changed:** the tibia section of `aecert-hexapod-v1/README.md`, `CHANGELOG.md`.
- **Unchanged:** firmware, desktop, CI, the reference STLs, the committed STEP files of the existing parts (the gate change alters measurement, not geometry).
- **Risk:** low. Nothing runs on the robot. The gate change alters only how a part is measured, not any geometry; a part whose result moves past a limit is caught by the re-run of every existing part.

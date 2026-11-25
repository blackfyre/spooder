# Spooder assembly

The whole robot as one FreeCAD document, built from the parts in `hardware/` and checked before it is saved. It contains the frame, the six legs with all 18 MG996R servos, and the electronics mount, with each leg posed from a spreadsheet.

```sh
mise run cad-assembly   # the unit tests, then build, check and write spooder.FCStd
uv run --locked --quiet --script hardware/spooder-assembly/build.py --check   # build and check; nothing written
```

The build needs FreeCAD's GUI and `xvfb-run`: it runs `FreeCAD` from `PATH`, or the flatpak `org.freecad.FreeCAD`, on a virtual display. `FreeCADCmd` is not enough, because only the GUI saves the parts' colours, and only a 3D view can set the document's saved view: isometric, with the whole robot in frame. The build also writes that view to `build/spooder-assembly/preview.png`. Checked with FreeCAD 1.1.4 (flathub) on 2026-11-16. The build takes about a minute. Open `spooder.FCStd` in FreeCAD.

`spooder.FCStd` is git-ignored: FreeCAD writes a new file on every save, so `mise run cad-assembly` regenerates it from the committed parts.

| File | What it is |
|---|---|
| `geometry.py` | Where every part sits. Each part's placement from its own file's coordinates, from the features it mates by, with the measured constants and their sources. Also the leg's joint chain and the default pose. Plain Python, so it runs under FreeCAD and in the tests. |
| `assembly.py` | Runs in FreeCAD's GUI on a virtual display. It loads the parts, gives each its material and colour, builds the document, runs the checks and saves the document when they pass. |
| `finish.py` | Each part's material and colour, read from a photograph of an assembled leg. Plain Python. |
| `materials/` | The two filaments as FreeCAD material cards: `PETG-Black.FCMat` and `PETG-Red.FCMat`. |
| `build.py` | Reads the electronics mount's copies from its layout, runs `assembly.py`, reports, and publishes `spooder.FCStd`. `--test` runs `test_geometry.py` and `test_finish.py`. |
| `test_geometry.py` | Tests that the mating features land on each other, that every placement is a rotation without reflection, and that the pose puts each foot where it should be. |
| `test_finish.py` | Tests that every part has a finish and that the material cards match `finish.py`. |

`build.py` reads the mount's layout with build123d, pinned inline and locked in `build.py.lock` (`uv lock --script build.py`), as the mount's own scripts are.

## The document

```mermaid
flowchart TD
    S[Spooder] --> B[Body: Frame Top, Frame Bottom]
    B --> E[Electronics Mount: deck, cover, bumpers, holders, spacers]
    S --> L[Leg 0 to Leg 5, at its pivot]
    L --> F[coxa servo, its Servo Mount, the frame's Bearing Axle Mount, Hubcap]
    L --> C[Leg n Coxa: turns by Pose.legn_coxa]
    C --> CL[connectors, side plates, femur servo, its mount and Bearing Axle Mount, Hubcap]
    C --> FE[Leg n Femur: turns by Pose.legn_femur]
    FE --> FL[Femur Horn Side, Femur Bearing Side, Femur Support]
    FE --> T[Leg n Tibia: turns by Pose.legn_tibia]
    T --> TL[tibia plates, Tibia Support, tibia servo, its mount and Bearing Axle Mount, Hubcap, the foot]
```

- Each part is loaded once, into the hidden `Library` group as `<part> (source)`. The parts in the tree are `App::Link`s to it.
- The **`Pose` spreadsheet** holds one row per leg: `legN_coxa`, `legN_femur` and `legN_tibia`, in degrees. Each group's placement is an expression that reads its cell, so editing a cell moves the leg.
  - **Coxa** turns about the coxa axis (+z). At 0 the leg points along its mount direction, out through its pivot.
  - **Femur** is the femur's elevation: 0 is level, positive is up.
  - **Tibia** is the tibia's angle from the femur's line: 0 is straight on, negative folds down.
  - These are geometric angles, not the firmware's servo angles.
- **Frames:**
  - The body frame is the frame STLs' frame and the firmware's (`core/movement/body_geometry.h`): x right, y forward, z up, the coxa pivots at z 0.
  - Legs 0–2 are on the left, front to rear, and legs 3–5 on the right, rear to front, as the servo outputs are.
- **Default pose:** every foot is 190 mm out from its pivot (`STANCE_DISTANCE`, as `core/movement/gait.h`) and 120 mm below it (`STANCE_Z`, a choice). It is solved with the parts' own link lengths:
  - femur 36.88°;
  - tibia −110.40°.

## Materials and colours

Every printed part is PETG, in Spooder's scheme: a black base with red accents. Which parts are red is read from a photograph of an assembled leg (2026-11-16):

| Colour | Parts |
|---|---|
| red (`PETG-Red`) | Servo Mount; Femur Support (red through the femur plate's middle hole, and between the plates in a second photograph); Tibia Support; Foot Left and Foot Right; Hubcap (the second photograph) |
| black (`PETG-Black`) | every other printed part of Aecert's |
| black, as the photograph's | MG996R (not printed: FreeCAD's default material) |

- **Electronics mount.** It follows the same scheme: its black parts (the deck and the cover) are black. The parts it prints in white or yellow (`hardware/spooder-electronics-mount/README.md`, "Parts and colours"), and the cover's inlays, show as the red accent. That README's printing colours are unchanged.
- **The cards.** Each card holds the density of solid PETG (1270 kg/m³, a typical datasheet value) and its colour. A printed part with infill weighs less, so FreeCAD's mass of a part is an upper bound.
- **Which colour shows.** Each part shows its card's colour, saved in the document.
- **Material name.** FreeCAD finds a material by its card, in its material libraries. Until the cards are in one, a part's material reads `Default` when you open the document, though its colour still shows. To make it read PETG, do either of these once:
  - copy `materials/*.FCMat` into FreeCAD's user material folder (for the flatpak, `~/.var/app/org.freecad.FreeCAD/data/FreeCAD/v1-1/Material/`);
  - or, in FreeCAD, set **Preferences → Materials → Use custom material directory** to `hardware/spooder-assembly/materials`.
- **During the build**, `assembly.py` makes `materials/` FreeCAD's custom material folder for that run only. It puts the preference back before the run ends.

## Sources

| Parts | From |
|---|---|
| Frame Top, Frame Bottom, Servo Mount, Bearing Axle Mount, Hubcap, the coxa and femur groups, Foot Left, Foot Right, Foot Shaft, Foot Tip | the parametric STEP files, `hardware/parametric-reference-parts/aecert-hexapod-v1/step/` |
| Tibia Left, Tibia Right, Tibia Support | the STLs, `hardware/aecert-hexapod-v1/stl/` (not yet modelled parametrically), sewn into solids |
| MG996R | `hardware/mg996r/MG996R.step` |
| The electronics mount | its STEP files, `hardware/spooder-electronics-mount/step/`, each copy placed as its layout places it |

Every placement is built from mating features measured on these files, with no alignment by eye. Each constant in `geometry.py` names its source.

## Assembly reading

The frame and coxa joints follow `hardware/aecert-hexapod-v1/BOM.md` ("How the parts go together") and `hardware/aecert-hexapod-v1/README.md`. The femur and the tibia add the following.

**Each servo** sits in its Servo Mount with its ears on the pads and its shaft on the joint's axis, 9.9 mm from the middle of the mount's 28.5 mm screw pair. The shaft points away from the cable notch. Its horn is on the pads' side, and a Bearing Axle Mount sits on the opposite plate, with its axle on the same axis.

**The femur:**
- **Horn plate.** Femur Horn Side carries both horns. Its recesses' floors lie 2.275 mm beyond the splines' tips, as the Coxa Horn Connector's does on the coxa servo.
- **Gap between the plates.** The Femur Support's 56.7 mm ends sit on the floors of the recesses around the plates' middle holes. These recesses are 3.05 mm deep on the horn side and 3.0 mm on the bearing side, so the plates' inner faces are 50.65 mm apart.
  - This agrees with the space the servos leave: on the axles, the 608 bearings sit 0.9 mm clear of the Bearing Axle Mounts' bases.
- **Support's angle.** The support lies diagonally in the recesses, along the web between the lightening slots.
- **Which bore is the hip.** The parts do not fix this. The plates' first bore (63.5 mm from the middle hole) is taken as the hip.
  - Reason: the coxa link's side plates reach 47.7 mm from the hip axis, at their upper outer corner. With the support 46.5 mm from the hip, its near edge (43.1 mm) would pass within that reach as the femur rises. At 63.5 mm it stays clear. This is computed from the dimensions, not checked in a swept pose.
  - It is a reading, not a measurement, though the photograph agrees: its middle hole lies further from the hip than from the knee. `HIP_BORE_FIRST` in `geometry.py` swaps it.

**The tibia:**
- **Faces.** The plates' countersinks are on their lower faces in the STLs, so the upper faces face the gap.
  - Tibia Right takes the horn side, as its countersunk screw pair shows.
  - Tibia Left takes the Bearing Axle Mount over its plain pair.
- **Knee.** The knee's axis is 9.9 mm from the pair, towards the fork's tips. The pads stand in the fork's slot.
- **Tibia Support.** It fits the plates' outline only one way up.
- **Foot.** Foot Left lies against Tibia Right, its post in the plate's post hole and its screw hole on the plate's insert. Foot Right lies against Tibia Left.
  - The post fixes the hand. This way round, the foot's block lies towards the knee, and the shaft runs out past the tibia's end.
  - The knee to the tip of the foot is 194.0 mm. `hardware/aecert-hexapod-v1/README.md` records 195 at rest.
- **Curve and horn side.** The plates' faces are set by their countersinks, so the side the horns are on alone decides which way the curved tibia bows. The parts do not fix that side; a photograph of an assembled Spooder leg (2026-11-16) does. With the leg pointing to the right and the femur raised, the horns face the camera, so they are on the leg's −y side (`HORN_SIDE`), and the tibia bows outward, away from the body, as this side gives. So Coxa Bearing Side's cable slot lies at the servo's shaft end, below its window.

## What the build checks

- **Parts.** Every source part is one valid, closed solid.
- **View.** The saved view is isometric with the whole robot in frame.
- **Finish.** Every printed part carries its PETG material and its colour, and every part has a colour.
- **Sources in their own coordinates.** No source part keeps a placement of its own. Some STEP files store a part's position as a placement (Coxa Horn Connector, Coxa Bearing Connector, Foot Right); the build moves it into the geometry. An `App::Link` puts its own placement in place of its target's, so such a part would show displaced in FreeCAD.
- **Tree.** The document's tree, driven by the `Pose` sheet, puts every part where `geometry.py` does, to 10⁻⁶ mm.
- **Interference.** In the default pose, no two of the 175 placed parts overlap by more than 1 mm³. Touching faces leave slivers smaller than this. The only overlaps allowed are between a servo and the parts of its own joint (`EXPECTED_OVERLAPS`, each bounded about 15 % over its value). The MG996R model is slightly larger than the space Aecert's parts leave it, so it overlaps:
  - its own Servo Mount's window by 152 mm³: the body is 40.5 mm long against a 40.3 mm window, and 0.6 mm off the window's centre;
  - the Bearing Axle Mount by 0.1 to 0.2 mm: the base is 28.4 mm below the ears, where 28.3 mm (coxa link) or 28.2 mm (tibia) is left;
  - the ends of the windows it passes through (Coxa Bearing Side's 40 mm window by 122 mm³, the body reaching 0.85 mm past it at the cable end), and Frame Top.
  - Clones vary by a few tenths of a millimetre (`hardware/mg996r/README.md`): measure a fitted servo before relying on these fits.
- **Unit tests** (`test_geometry.py`) check the mating features:
  - the connectors' insert holes lie on the side plates' ears;
  - the underside is at −24.2 mm, as the firmware has it;
  - the support's ends lie on the recesses' floors;
  - the bearing sits on the boss;
  - the tibia plates' holes line up to 0.1 mm;
  - Foot Right lies on Tibia Left;
  - the tibia is 195 ± 2 mm long;
  - the tibia bows away from the body;
  - every foot is on the stance.

## Not modelled

- Screws, heat-set inserts, 608 bearings, servo horns and cables.
- The electronics themselves (boards, battery, fans): only the printed mount is placed.
- Other poses are not checked for collisions: only the default pose is. Joint limits are not modelled, so a pose that drives a part through another is not refused.

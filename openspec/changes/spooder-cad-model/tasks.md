## 1. Foundation

- [x] 1.1 Create `hardware/spooder-cad/spooder.mitcad` with `document_new` in the live application. Add the parameter groups `robot`, `frame_interface`, `fasteners`, `MG996R` and `Pose` (design D5 of `top-down-cad-scaffold` for the first four, design D5 here for `Pose`), each value with a comment naming its source. Verify with the `parameters` query.
- [x] 1.2 Build the top scaffold component `scaffold` (design D1, `top-down-cad-scaffold` D4). Verify: the pivots at the firmware's `PIVOTS` within 0.01 mm, every sketch with dof 0.
- [x] 1.3 Build the leg scaffold component `leg-scaffold` in the leg frame. Verify: the femur axis-to-axis is `AXIS_TO_AXIS`, every sketch with dof 0.
- [x] 1.4 Add the library components: `MG996R` from `hardware/mg996r/MG996R.step`, and `electronics-mount` from `hardware/spooder-electronics-mount/step/` and `layout.json`. Verify both import without failed features.

## 2. Parts

- [x] 2.1 Frame group: Frame Top, Frame Bottom, Servo Mount, Bearing Axle Mount, Hubcap.
- [x] 2.2 Coxa group: Coxa Horn Connector, Coxa Bearing Connector, Coxa Horn Side, Coxa Bearing Side.
- [x] 2.3 Femur group: Femur Horn Side, Femur Bearing Side, Femur Support.
- [x] 2.4 Tibia group: Tibia Right, Tibia Left, Tibia Support.
- [x] 2.5 Feet group: Foot Left, Foot Right, Foot Shaft, Foot Tip.

Each part as design D4. Verify each part against its reference design (volume within 1 %, mount frame distances within 0.05 mm).

## 3. Assembly

- [x] 3.1 Build the assembly (design D5). Verify: every occurrence except Frame Top placed by a joint, 18 revolute joints each driven by its `Pose` parameter, the feet at the default pose.

## 4. Checks and record

- [x] 4.1 Run the checks of design D7 and record each result and the date in `hardware/spooder-cad/README.md`, with the graph (design D1), the parameters, and how to open and edit the model.
- [x] 4.2 Save the document, export `hardware/spooder-cad/spooder.json`, and verify with the 0.85.0 AppImage (design D6): `export-script --check` omits only the imported library bodies, the features that use them, and materials, appearances and visibility; a replay of the script alone matches every other placed body.
- [x] 4.3 Update `CLAUDE.md`'s layout entry and add a `CHANGELOG.md` entry under Unreleased. Verify `openspec validate spooder-cad-model --strict` passes.

## 5. Refinement

- [x] 5.1 Add to `leg-scaffold` the datums the parts lacked: a foot frame and the foot shaft axis at the tibia's foot, a coxa axis datum and the knee mid-plane. Rebuild the feet and the coxa connectors on them instead of fixed construction planes. Verify each part against its reference design again (design D4).
- [x] 5.2 Replace the fixed axis vectors (`frame_override`) of the mount frames and the foot joints with axes on scaffold or part geometry where the geometry exists. Record each one that stays, with the reason.
- [x] 5.3 Resolve the 0.09 mm difference between the tibia `foot` frames and `geometry.py`, so that the feet joints need no offset. Give the MG996R bodies a material.
- [x] 5.4 Run the checks of design D7 again and record them in the README.
  - Open finding: Tibia Right's `support`–`foot` frame distance differs from the reference by 0.0513 mm (limit 0.05), after its foot holes moved 0.092 mm onto the scaffold's `foot_screw` and `foot_post`. The user decides whether the reference or the scaffold position is right (README, Known limitations).

## 6. User check

- [ ] 6.1 The user opens `hardware/spooder-cad/spooder.mitcad` in MitCad. It shows the whole robot in black and orange. Changing `leg0_femur` moves leg 0's femur and tibia only.

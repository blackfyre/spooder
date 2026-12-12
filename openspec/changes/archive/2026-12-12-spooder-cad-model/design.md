## Context

- **The drafts.** `hardware/parametric-reference-parts/aecert-hexapod-v1/` holds the 19 Aecert parts as MitCad group scripts (`frame.json`, `coxa.json`, `femur.json`, `tibia.json`, `feet.json`), with named dimensions measured on the STLs and named mount frames (its README, "Mount frames"). `mise run cad-reference` builds them into `build/cad/parts/`.
- **The top-down plan.** `top-down-cad-scaffold` (design D2 to D5, on `main`) gives the graph, the scaffold contents and the parameter groups. Its spike on 0.85.0 confirmed parameters, `derive` with occurrence paths from the root (`"source": "O1/O2", "target": "O1/O3"`), sketches on derived faces, mount frames on derived faces, `remove_body`, and `export-script --check` round-trips of a one-document design.
- **The FreeCAD assembly** (`hardware/spooder-assembly/geometry.py`) holds every placement and the default pose. It is the reference for the agreement check.
- **The MitCad application** is 0.85.0, with its MCP server. Several agents can connect to it at once. Each command array runs as one undo step. The active component is a property of the document, shared by every connected agent.

## Decisions

### D1. The graph

```mermaid
flowchart TD
  P["Parameter sources<br/>robot, frame_interface, fasteners, MG996R, Pose"]
  L["Library parts<br/>MG996R, electronics mount (placeholder)"]
  S["Top scaffold<br/>body frame, frame_top, pivots, leg_N, hole pairs"]
  LS["Leg scaffold (leg frame)<br/>axes, foot tip, servo envelope, bore pairs"]
  BP["Body parts<br/>Frame Top, Frame Bottom, Servo Mount,<br/>Bearing Axle Mount, Hubcap"]
  LP["Leg parts<br/>coxa, femur, tibia and feet groups"]
  A["Assembly<br/>occurrences, joints, Pose"]
  L --> P
  P --> S
  S --> LS
  S --> BP
  LS --> LP
  BP --> A
  LP --> A
  L --> A
```

- The library parts' positioning dimensions enter the parameter sources. No part references a library part's geometry.
- The parameter sources drive the top scaffold. Every model may read a parameter, because parameters are design-wide.
- The top scaffold drives the leg scaffold and the body parts.
- The leg scaffold drives the leg parts.
- The assembly receives the parts and the library parts. Nothing references the assembly.
- There is no reference between the body and leg branches, and none between two parts. A value two parts share goes into a scaffold or a parameter.

### D2. One document, authored live by several agents

The document is created with `document_new` in `hardware/spooder-cad/` and is the source. Agents work in phases:

1. **Foundation (one agent):** the parameter sources, the top scaffold, the leg scaffold and the library parts.
2. **Parts (five agents at once):** the frame group (body parts), the coxa, femur, tibia and feet groups (leg parts). Each agent owns its own components.
3. **Assembly (one agent).**
4. **Checks and record (one agent).**

**Rules for agents sharing the document:**
- Pass the document handle on every call.
- Add features only to components you own. Read the scaffold, never change it. When the scaffold lacks something, report it instead of adding it.
- Give `component` explicitly wherever a command takes it. Where a command acts on the active component, activate your component in the same command array as that command.
- Never undo. Remove your own failed feature with a command instead, because an undo can take back another agent's step.
- Never save, except the agent of the phase that ends with a save.

**Alternative: one agent builds everything.** Rejected by the user, who wants several agents.
**Alternative: one document per agent, merged later.** Rejected, because ADR 0148 keeps one document until design freeze and `derive` works only inside one design.

### D3. Leg parts are modelled once, in the leg frame

The leg scaffold and the leg parts are modelled once, in the leg frame (the coxa pivot at the origin, x outward, z up), at the zero pose. The assembly places six legs and turns the joints. Body parts are modelled in the body frame, the firmware's frame.

### D4. How a part is rebuilt

Each part is a component that:
1. derives the scaffold bodies it needs (`derive`, occurrence paths from the root);
2. builds its own solid, with each shared dimension from the derived geometry or a parameter, and each other dimension from its reference script, keeping the script's names;
3. puts its mount frames, with the reference names, on its own or derived geometry;
4. removes the derived bodies at the end of its history;
5. sets its material, PETG Black or PETG Orange, as in the reference.

A part must match its reference design: its volume within 1 %, and the distances between its mount frames within 0.1 mm. The limit allows the tibia foot holes on the leg scaffold, which lie up to 0.094 mm from the reference tibia's holes. A larger difference is listed with its cause, not hidden.

### D5. The assembly places and moves only

The assembly arranges occurrences of the part components: the body parts once, and per leg the fixed parts, the coxa group, the femur group and the tibia group with its foot, plus the MG996R and the mount placeholder. Joints between mount frames place them: rigid inside groups and to Frame Top, revolute for coxa, femur and tibia, each driven by its `Pose` parameter (`legN_coxa`, `legN_femur`, `legN_tibia`, in degrees, defaults from `geometry.solve_leg`'s default pose, rounded to 0.01°). Frame Top is grounded. The only fixed transforms allowed are the mount placeholder's copies from `layout.json`.

### D6. Saved as the document and its exported script

At the end, the document is saved and its script exported to `hardware/spooder-cad/spooder.json`. `export-script --check`, run with the 0.85.0 AppImage, cannot round-trip the whole document: MitCad writes no imported body into a script, so it exits with 5. The check therefore accepts exit 5 when every omission is an imported library body (the MG996R and the electronics mount STEP bodies), a feature that uses one, or a material, appearance or visibility. A replay of the script alone with `cli run` must then build every other placed body as the document has it (volume within 1e-6 relative, bounding box within 0.001 mm). The script makes every change to the parametric parts visible in review. The library bodies change only through their STEP files, which are committed.

### D7. Checks, run once and recorded

Run through MCP queries, with results and the date in the README:
- **Parts:** each part against its reference design (D4).
- **Feet:** at the default pose, every foot tip within 0.1 mm of 190 mm out and 120 mm below its pivot.
- **Agreement:** every placed part's origin against `geometry.py` at the default pose, within 0.05 mm.
- **Interference:** overlaps over 1 mm³ at the default pose, each named an expected servo fit (`geometry.EXPECTED_OVERLAPS`) or reported to the user.
- **Pose:** `leg0_femur` changed by 20° moves only leg 0's femur and tibia groups.
- **Graph:** every `derive` in a part points at a scaffold, and none at another part or at the assembly.
- **Parametric:** changing `HOLE_SPACING`-like shared values (the leg mount hole pair spacing, by 1 mm) moves the frame plates' holes and the Bearing Axle Mount's holes together; then the value is restored.

### D8. Versions

The document is authored in MitCad 0.85.0 and needs 0.85.0 or later to open. The headless builds stay pinned to 0.77.0, and their pin is a separate decision.

## Risks / Trade-offs

- **Shared active component.** Two agents that activate components at the same time can put a feature in the wrong component. The rules in D2 reduce this, and the graph check in D7 finds a misplaced feature.
- **A binary source.** The exported script makes changes reviewable.
- **One-time checks drift.** The README dates each result.
- **Electronics mount as a placeholder.** It is not parametric until its rebuild, a later change.

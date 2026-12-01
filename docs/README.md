# Spooder documentation

- [Getting started](getting-started.md): the toolchains, trying it without hardware, flashing the boards, bench simulation, battery protection and wiring the link.
- [Bill of materials](bom.md): the electronics, the power train, the controllers, and the printed parts with their hardware.
- [Wiring](wiring.md): the power and signal diagrams, the bridge link, the J6 header and the servo outputs.
- [Assembly guide](assembly/index.html): an interactive page that builds one leg, the body, fits the legs and wires the electronics, step by step, drawn from the CAD sources (`mise run assembly-page`).
- [Controls](controls.md): the TrimUI handheld, the only controller, and the other ways to stop the robot.
- [The handheld controller](handheld.md): installing `Spooder.pak` on the TrimUI Smart Pro, joining the bridge, its two pages and leaving.
- [The bridge's SD log](bridge-sd-log.md): recording the robot link on a microSD card in the bridge, the card to use, the files, the screen and converting them.
- [Screenshots](screenshots.md): the desktop calibrator, the bridge screen and the handheld's drive screen.
- [Development](development.md): the verification gates, the repository layout and regenerating the screenshots.

The staged hardware bring-up (power, wiring, flashing, the bench checks) is the [`spooder-hardware-check`](../.claude/skills/spooder-hardware-check/SKILL.md) skill. Intended behaviour is specified in [`openspec/`](../openspec/), which is the source of truth when a page here and a specification disagree.

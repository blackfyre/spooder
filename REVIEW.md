# Reviewing Spooder changes

How a reviewer (a review agent such as the code-review skill, or a person) reviews a change here. The `deliver-changes` workflow hands this file to every review; The `CLAUDE.md` files and the OpenSpec change say what the change should do.

## What failure looks like

| Area | It fails when |
|---|---|
| `core/movement`, `core/robot` | a joint moves faster than the speed budget, a foot jumps, a target leaves the servo's travel, or the 5 ms grid or the 20 ms tick drifts with load |
| `core/protection`, `servo_output`, `power_monitor`, power limits | output stays on when it must be off: protection fails open, a fault clears motion on its own, or a limit is read wrong |
| `core/protocol`, the links | the two boards or the desktop disagree on a byte, a lost or repeated frame changes behaviour, or a gap replays a request |
| Bridge setup mode and portal | Bluetooth comes back into the build, setup mode and WiFi drive run together, the portal accepts what the robot would refuse, or input from the phone reaches the robot unchecked |
| Desktop calibrator | it shows a state the robot is not in, sends without control, or writes an export that does not round-trip |
| Handheld controller (`desktop/handheld/`) | its mapping drifts from `core/gamepad_mapping`, a datagram other than exactly one valid robot frame is taken, a robot frame changes what is sent, a leave exits before telemetry reports Sleep, or WiFi power saving stays off after the pak ends |
| Tests, golden files | they pass for the wrong reason, or a golden file was regenerated to match a bug |
| Docs, specs, skills | they lie: a path, symbol, value or behaviour that the code does not have |
| Printed parts (`hardware/spooder-electronics-mount/`: the MitCad scripts `mount.json`, `finish.json`, `checks.json` and the `check.py` wrapper; v1's build123d scripts, the T-Display holder, the LM2596's standoffs, the XT60 cradle and the fan holders are gone) | a part needs support or does not fit the bed, a check passes geometry it should fail (it samples past the bad case), a size the layout uses is assumed without being listed to measure, an edit reaches the design without `mount.json` being exported, or an exported file differs from the checked part |
| Tooling, mise tasks, the workflow | they change the wrong tree, lose uncommitted work, or resolve an unpinned dependency |

## Severity

Tag every finding with one:
- **Important**: a bug, a spec departure, a missing test for a scenario, a doc that lies, a break of a rule in a `CLAUDE.md` (the root one or the area's). Each must be answered: fixed, or closed with a reason.
- **Nit**: style or naming with no behaviour. At most three per review; never a reason for another round.
- **Pre-existing**: present before the change (check with `git blame` or the base commit). Reported for later, not fixed in the change and never blamed on it.

Drop findings that are only style preferences, diagnostics or clean-ups the change does not need.

## Evidence

- Give a file and line for every finding, and the input or state that goes wrong. No guesses from a name.
- When a bug has a class (every caller of a function, every leg, every frame type), name the class, so the fix covers each instance.
- On a later round, review only the diff since the previous one, and do not repeat a finding already answered.

## Summary

Start with the count: "N findings: I important, n nits, p pre-existing", or "Nothing to fix." when there is none. Then the findings, Important first.

## Paths to skip

- `external/` (pinned SDKs; their pins in `.gitmodules` and the submodule commits are reviewed);
- `hardware/`'s reference folders (`aecert-hexapod-v1/`, `waveshare-esp32-s3-touch-lcd-3.5/`, `lilygo-t-display/`, `pimoroni-servo2040/`, `mg996r/`: copied unchanged), and the generated `print/`, `step/`, `images/` and `layout.json` of `hardware/spooder-electronics-mount/` (its scripts and `check.py` are reviewed; `mount.json` as the design's diff, read with the change's design.md);
- `.archify/`, `docs/images/`, `desktop/assets/` renders;
- `test/golden/` contents, except to check that a regeneration is deliberate and matches the change;
- `firmware/bridge/main/fonts/` (generated).

## Bug classes seen before

Look for these first; each has happened here:
- a zero-length time step that bypasses a governor or a rate limit;
- a pose fitted into the servo travel that the code then compares with the unfitted target, so a mode never finishes (Sleep never folded);
- NaN from the walking maths on edge inputs (zero stride, zero rotation);
- blocking waits in the control path;
- a leg entering its cycle part-way through and jumping onto the path;
- a servo enabled without a pulse going to mid-travel;
- non-ASCII debug text on the USB port, which carries binary frames too;
- state carried across a session boundary (a link gap, a restarted sender, a handover to another sender): a counter baseline missed, replaying a request, or frames buffered during one session delivered in the next;
- a spec scenario or task with no measurable acceptance (no limit, conditions or units that can fail), a limit the measurement cannot fail under the stated conditions (a reading that clamps below it, such as the Servo 2040's current near 0 A with the output off), or a requirement no task verifies;
- a host-side rate or derivative taken from the arrival gap between two consecutive frames or from one counter step (telemetry-v5 hit it three times: frame rates, joint speeds, a restarted counter): USB and UDP deliver frames in bursts and counters restart, so divide by the sender's own period or take the rate over about a second, and read an impossible step as a restart, not a rate;
- a new mode or exception that contradicts a requirement of a main spec in `openspec/specs/` without a delta for that spec in the change (bench simulation first missed `power-protection`, `controller-link` and `pose-telemetry`): check every main spec whose requirements the change makes untrue;
- a telemetry field whose meaning changes, or a new flag that qualifies one, with a consumer left showing the old meaning (body-stopped-telemetry first missed the robot console and the fuzz corpus, then the setup portal and the calibrator's editor hint): check every consumer, the bridge screen and its setup screen (`core/status/status_screen`), the setup portal's JavaScript (`firmware/bridge/main/portal_page.h`, which no host test reaches), the desktop calibrator (`desktop/internal/session`, `desktop/internal/ui`), `spooder-monitor --frames` (`desktop/internal/console`), `spooder-wifi-probe` (`desktop/internal/wifiprobe`) and the handheld (`desktop/handheld/internal/app`), by grepping the field's name in C++, Go and the portal page;
- a silent fallback from an unknown mode into another one: a `default:` or an `else` that falls into WiFi drive (in v1, Bluetooth drive), a cast to a C enum value nothing handles, or a return after an exhaustive `switch` that gives another mode's answer (`explicit-state-firmware`, flagged in the plan review and again in the code and security reviews);
- a removed or replaced board or feature still described in a file that steers agents (waveshare-bridge left the removed Bluetooth parts in `core/CLAUDE.md` and `desktop/CLAUDE.md`, then the GPIO32 switch in `REVIEW.md` and `OPERATOR-TODOS.md`, then the T-Display in `openspec/config.yaml` and `firmware/bridge/CLAUDE.md`; mitcad-reference-parts left the build123d models and the STL gates in `CHANGELOG.md`, `tools/CLAUDE.md` and the comments of `hardware/spooder-assembly/geometry.py`): grep every `CLAUDE.md`, the skills, `REVIEW.md`, `OPERATOR-TODOS.md`, `openspec/config.yaml`'s context, the Unreleased changelog and the code comments that cite the removed files for the removed names;
- a bridge requirement that names both boot paths met in WiFi drive only (setup mode first printed the bring-up's failures on the console alone, then showed its start-up log without the build line): check `firmware/bridge/main/setup_mode.cpp` against `wifi_drive.cpp` for each such requirement;
- a test that drives a scenario but asserts only that nothing failed, not the outputs the spec names (the frames, readings or recovery it requires);
- a printed part's size taken as given (a board's height, a module's thickness) without a source in the repository or a place in "Measure before printing";
- an implicit state machine, in C++ or Go: flags, timestamps, counters or sentinels (`0` meaning "none", `-1` meaning "never") doubling as a mode's state, so an impossible combination can be represented and each writer must restore the invariants by hand; or a state written outside its transition function (another type setting a private field, a getter that resets it), so the transition's guards are bypassed. Ask for one `enum class` (Go: a named type with constants) and one transition function, as `spooder-firmware-shape` requires and `gamepad_mapping::ModeState` does;
- a script contract scan (`hardware/parametric-reference-parts/discovery.py`) that refuses a command in one place or spelling but not the others. Check each of three cases on its own. A refused command (an import, insert, link, paste, mesh conversion or base feature) must be caught nested in another command's arguments or a feature's definition, in any letter case and after a `<namespace>.` prefix. A fixed reference (coordinates written as numbers or text, in a list or an `x`/`y`/`z` object, an `origin` with a `normal`, any `origin` in a `frame_override`, a `fixed` definition) must be caught as a feature placement, a path and a frame, not only as a sketch plane, and an exemption (`placed`, expectations) must hold only where it is meant to: `placed` only in a sketch plane that names its face. A finish script must hold only `create_appearance`, `create_material` and `set_body_material`.

## Security

Review separately where input arrives from outside: the link decoders (UART and USB), the setup portal's HTTP and DNS servers and its WiFi access point, the desktop's serial port and file export, and the handheld's UDP socket and the shell commands it runs (`udhcpc`, `iw`). Look for unchecked lengths and indices, unbounded buffers, values passed on without the robot's guards, and paths written outside the checkout.

## Risk tiers

`tools/risk-tier.sh` sets a change's tier from the paths it touches, not from who wrote it:
- **high**: protection, the protocol and links (firmware and desktop), the control tick, servo output, power, the setup portal, dependency pins and lock files, build and delivery tooling. A person approves the exact commit before it merges. The approval carries over a rebase only when no conflict was resolved by hand and the change's patch id is unchanged; otherwise the rebased commit needs approving again.
- **medium**: other code, and the `CLAUDE.md` files and the skills (they steer later agents). It merges on green gates and resolved reviews.
- **low**: docs, specs and reference files only.

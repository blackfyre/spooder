# CLAUDE.md

Spooder is firmware for a hexapod robot, derived from [Aecert's Hexapod V1](https://github.com/Ryan-Mirch/Aecerts_Hexapod_V1). There are two firmwares:
- the robot, on a **Pimoroni Servo 2040** (RP2040), in C++ on the pico-sdk with pimoroni-pico;
- the bridge, on a **Waveshare ESP32-S3-Touch-LCD-3.5** (ESP32-S3R8, 480×320 panel), on ESP-IDF with the Arduino core as a component, with no Bluetooth. It starts WiFi drive at every power-up: an access point through which one handheld sends command frames over UDP, passed to the robot over a UART link, with the robot's frames relayed back; it shows robot status on its screen, and with a microSD card in its TF slot records its wired link in a session log (`firmware/bridge/main/sd_log`, `core/session_log`, spec `bridge-sd-log`). Its setup mode (BOOT button held during the boot logo) replaces WiFi drive with a WiFi access point and captive portal, through which a phone calibrates the robot. (v1.0.0's bridge was a LilyGO TTGO T-Display with Bluetooth drive, a drive mode switch and an e-stop button; all were removed after v1.0.0.)

A computer can speak the same link protocol on the robot's USB port, alongside the debug text, to calibrate, monitor, control and drive (from the keyboard) the robot without the bridge. Joint calibration can be changed live (in RAM) and exported as the compiled defaults. The desktop calibrator (`desktop/`, Go with a Gio UI) is that computer-side front-end.

In the bridge's WiFi drive, the handheld drives the robot: a TrimUI Smart Pro running NextUI with the tool pak `Spooder.pak` (`desktop/handheld/`, a nested Go module with gabagool and SDL2), sending command frames over UDP, showing the robot's relayed frames and the link's quality, and recording each run in a session log on its SD card (`splog`, converted to CSV by `spooder-log` on a computer). `spooder-wifi-probe` on a laptop stands in for it.

Bench simulation (`core/robot/bench_sim`, spec `bench-simulation`) drives the real robot board end to end on USB alone, with no servo supply: a press of the USER button in the first 3 s after start-up enters it, servo output stays forced off until restart and protection, telemetry and the pose run on a modelled supply and servos (`core/robot/bench_model`, shared with the virtual robot). Telemetry flags it (`TELEMETRY_SIMULATED`), and the calibrator and the bridge screen show `SIM`.

I²C sensors are planned (`add-body-sensing`, suspended). See `openspec/changes/`.

Each area has its own `CLAUDE.md` with its layout and rules: `core/`, `firmware/servo2040/`, `firmware/bridge/`, `desktop/`, `tools/`, `test/`.

## Toolchain

mise (`mise.toml`) provides Python, PlatformIO, CMake, Ninja, the Arm GNU toolchain and Go; MitCad 0.77.0, which builds the electronics mount, is an AppImage pinned by version and SHA-256 in `tools/mitcad.sh`, which fetches it into `build/tools/`. mise also sets `PICO_SDK_PATH`, `PIMORONI_PICO_PATH` and `PICO_BOARD=pimoroni_servo2040`. The SDKs are pinned git submodules in `external/`:
- pico-sdk 2.2.0 and pimoroni-pico v1.29.0-2 (robot);
- arduino-esp32 3.3.12 (the Arduino core, an ESP-IDF component) and LovyanGFX 1.2.32 (bridge).

```sh
mise install          # toolchains
mise run setup        # fetch the pinned submodules (only the sub-submodules the builds need)
```

## Commands

```sh
mise run build        # CMake build of firmware/servo2040 -> build/servo2040/spooder.uf2, then the flash/RAM budget check (--serial: USB serial keys)
mise run upload       # copy the .uf2 to a Servo 2040 in BOOTSEL mode (RPI-RP2 drive)
mise run monitor      # robot USB console: timestamped text; --frames decodes frames, --keys for a --serial build
mise run monitor-raw  # the raw console (pio device monitor, 115200): frames show as junk
mise run build-bridge    # PlatformIO build of firmware/bridge (Waveshare ESP32-S3-Touch-LCD-3.5)
mise run upload-bridge   # flash the bridge over USB-C (BRIDGE_PORT, or the one Espressif USB device)
mise run monitor-bridge  # the bridge's USB-Serial-JTAG console (same port choice)
mise run test         # host-side Unity tests of core/ (PlatformIO native env), sanitised (ASan, UBSan), after a source-list check; the bridge and robot build checks' tests; and the bridge screen's text-fit check (`test-bridge-screen`, which needs the LovyanGFX submodule)
mise run lint         # C++ formatting check and clang-tidy on core/; reformat with clang-format -i on the files it names
mise run desktop-build   # the desktop calibrator -> build/desktop/spooder-calibrator, the WiFi drive probe -> build/desktop/spooder-wifi-probe, and the session log converter -> build/desktop/spooder-log
mise run desktop-run     # build and start it (run from the checkout: it exports there)
mise run desktop-test    # gofmt, go vet, staticcheck and go test of desktop/
mise run fuzz           # fuzz the desktop's link decoder, text/frame split and session log reader (--time per target, default 60s)
mise run desktop-deps    # name the missing Linux packages for the Gio build
mise run desktop-install # the launcher and icon for this user (Linux); desktop-icons re-renders the icon
mise run virtual-robot   # the virtual robot -> build/virtual-robot/virtual-robot
mise run virtual-robot-run  # run it, USB terminal linked at build/virtual-robot/usb
mise run desktop-sim      # both: the virtual robot in this terminal, the calibrator on its port
mise run e2e             # build it, then the desktop and handheld end-to-end tests against it (--wifi-bridge: only the handheld's, through the virtual bridge)
mise run handheld-test      # gofmt, go vet, staticcheck and go test of desktop/handheld/ (needs the SDL2 development packages)
mise run handheld-build     # the handheld for desktop Linux -> build/handheld/amd64/spooder-handheld (--addr, no WiFi steps)
mise run handheld-package   # the TrimUI build (arm64, rootless Podman), then build/handheld/Spooder.pak.zip
mise run handheld-fork      # fetch gabagool v2.26.6 and apply the power-button hook patch (handheld-test, -build, -build-device, -package and e2e run it)
mise run handheld-deps      # name the missing Linux packages for the handheld's SDL2 build
mise run bridge-screenshots  # render the bridge screen's pages to docs/images/bridge-*.png
mise run cad             # build the electronics mount in MitCad (tools/mitcad.sh), check it, then write its print/ and step/ files and layout.json
mise run cad-preview     # render the electronics mount's named views (MitCad) to hardware/spooder-electronics-mount/images/
mise run cad-reference   # build the reference parts' MitCad designs from their scripts (tools/mitcad.sh) and check them
mise run assembly-page   # the interactive assembly guide, docs/assembly/index.html, drawn from the CAD sources (tools/assembly-page)
mise run vulncheck       # govulncheck of desktop/ against desktop/vulncheck-baseline.txt (shrink-only)
mise run sbom            # the release SBOMs (CycloneDX JSON, one per shipped component) -> build/sbom/, checked against the schema
mise run worktree-add <name>     # delivery worktree .claude/worktrees/<name> on deliver/<name>, from origin/main
mise run worktree-remove <name>  # remove it and its local branch
mise run worktree-init           # ready a worktree another tool made (Orca's setup command: mise trust -q && mise run worktree-init)
mise run clean
```

**Verification gates:** `mise run lint`, `mise run test`, `mise run build` (with and without `--serial`), `mise run build-bridge`, `mise run desktop-test`, `mise run desktop-build`, `mise run e2e`, `mise run handheld-test`, `mise run handheld-build`, `mise run handheld-package` and, when `hardware/spooder-electronics-mount/` changes, `mise run cad`, when `hardware/parametric-reference-parts/` changes, `mise run cad-reference`, and `mise run assembly-page` to regenerate the assembly guide. Compiler warnings in Spooder's own sources are errors in the robot build, the bridge build and the host tests (each area's `CLAUDE.md` says how); SDK warnings are not. Hardware behaviour can only be checked on the boards (the `spooder-hardware-check` skill).

**CI** (`.github/workflows/ci.yml`) runs the same gates, except `mise run cad`, `mise run cad-reference` and `mise run handheld-package` (the emulated arm64 build), on a clean Ubuntu runner on every push to `main` and `deliver/*` and every pull request, and nightly with `mise run vulncheck`. It is an independent check, not a merge gate: the delivery workflow's own gates decide merges. Actions are pinned to commit SHAs.

**Flash both boards together** when the link protocol changes (`protocol::VERSION`, now 5), and reinstall the handheld's pak and rebuild the desktop calibrator from the same commit. A mismatched pair fails safe: each side discards the other's frames, so the link looks lost and the robot sleeps.

## Layout

- `core/`: hardware-free C++ shared by both firmwares, the virtual robot and the host tests.
- `firmware/servo2040/`: the robot's pico-sdk CMake project.
- `firmware/bridge/`: the bridge's ESP-IDF PlatformIO project.
- `desktop/`: the desktop calibrator (Go module); `desktop/handheld/`, the handheld's pak (a nested Go module).
- `tools/`: the virtual robot, the bridge screenshot renderer, the assembly guide's builder, the delivery worktree and risk-tier scripts.
- `test/`: Unity host tests, and `test/golden/`, the fixtures other implementations test against.
- `cmake/build_identity.cmake`: the build identity (`git describe --always --dirty --abbrev=12`, or `unknown`), written as a generated source by the robot's, the virtual robot's and the bridge's builds, rewritten only when it changes.
- `hardware/`: Spooder's own printed parts, and reference files copied unchanged.
  - `spooder-electronics-mount/`: the printed mount for the electronics on the frame top (v2: the deck with its holders and shelves, the bridge holder, the power panel, the cover, the BOOT plunger and four bumpers, in black and orange PETG), a MitCad design replayed from its committed scripts (`mount.json`, `finish.json`, `checks.json`) and checked by `check.py` (`mise run cad`, `mise run cad-preview`), which writes `print/`, `step/` and `layout.json`; v1 (build123d) is at `v1.0.0`; its README gives the parts and colours, printing, the hardware list, the assembly order, the cable routes, cooling, the checks and the measurements to take before printing.
  - `parametric-reference-parts/`: MitCad designs of the reference printed parts (Aecert's frame, coxa, femur, feet and tibia groups), replayed from committed group scripts with finish scripts (materials, PETG black and orange) and check scripts, from named dimensions measured on the STLs, each part with named mount frames at the places it mates by (`mise run cad-reference`, which writes each part's design to `build/cad/parts/`). Nothing exported is committed. `aecert-hexapod-v1/step/` holds the retired build123d models' last exports, frozen while the assembly guide reads them. The folder's README gives the script contract, how to add a part, editing in MitCad and what the build checks, and each source's README its parts and their frames.
  - `spooder-cad/`: the whole robot as one top-down MitCad document, `spooder.mitcad` (MitCad 0.85.0 or later), with its exported script `spooder.json` for review: the parameter groups, the top and leg scaffolds, the MG996R and the electronics mount as library parts, Aecert's 19 parts rebuilt from the scaffolds, and six legs joined to Frame Top and posed by the `Pose` parameters. It is edited live in MitCad, then saved and its script exported (`cli export-script`); the script leaves out the imported STEP bodies. Its README gives the graph, the parameter groups, how to open and edit it, and the dated check results (change `spooder-cad-model`).
  - `spooder-assembly/`: the whole robot as one FreeCAD document (frame, legs with all 18 servos, the electronics mount), each part placed from the features it mates by, posed from a `Pose` spreadsheet and checked for interference, every printed part PETG in v1's black with red accents (frozen as v1 left it; its build is retired until `mitcad-assembly` reintroduces it in MitCad; the FreeCAD build is recoverable from `v1.0.0`); its README gives the document, the assembly reading for the femur and the tibia, and the checks.
  - The reference files, each folder's README giving its source and licence:
    - `aecert-hexapod-v1/`: upstream's printed parts (STLs and the whole-robot 3MF) at `ca5ed27`, the commit the movement code was ported from, with the measured link lengths against the firmware's and `BOM.md`, the hardware list derived from the parts;
    - `waveshare-esp32-s3-touch-lcd-3.5/`: the bridge board's schematics (V1 and V2), dimension drawing and STEP model (Apache-2.0), with its facts, J8's pinout and the pins Spooder uses;
    - `lilygo-t-display/`: v1.0.0's bridge board's STEP model, case shell, schematic and KiCad/Eagle libraries;
    - `pimoroni-servo2040/`: the robot board's schematic and mechanical drawing, with its key dimensions;
    - `mg996r/`: the servo's STEP model (MIT).
- `docs/`: the user documentation (getting started, controls, the handheld, screenshots, development) and its images, and `docs/assembly/`, the generated assembly guide (`mise run assembly-page`; served as is by GitHub Pages from `docs/`); `Readme.md` keeps the overview and links to it.
- `openspec/`: specifications (`specs/`) and changes (`changes/`). This is the source of truth for intended behaviour.

## Rules

- Debug text on the robot's USB port must stay printable ASCII (plus tab, CR, LF): the same port carries binary link frames.
- Diagrams in Markdown (readme, skills, OpenSpec) are Mermaid code blocks, never ASCII art; the interactive architecture diagrams under `.archify/` are the exception. File-tree listings stay as text.
- **Dependencies are pinned**: toolchains to exact versions in `mise.toml` (Python to its minor line), SDKs as git submodules at fixed tags, the bridge's PlatformIO platform by release URL, Go modules by the committed `desktop/go.sum` and `desktop/handheld/go.sum` (gabagool also by version and module hash in `desktop/handheld/scripts/fork-gabagool.sh`), the handheld's device build image by digest with its Debian packages by snapshot date and Go by SHA-256 (`desktop/handheld/build/Containerfile`), script dependencies inline (`make_fonts.py`). Never let a build resolve an unpinned version; change pins in a reviewed commit, after reading the upstream changelog, and prefer releases at least 7 days old unless the update is a security fix. Dependabot (`.github/dependabot.yml`) proposes monthly updates of the GitHub Actions and the Go modules, each release at least 7 days old, and security updates at once; the mise toolchains, the SDK submodules (tag pins), the PlatformIO platform, inline script dependencies and the handheld's module and device build (`desktop/handheld/`, whose gabagool is a patched local copy) stay by hand. `govulncheck` runs nightly against a shrink-only baseline (`mise run vulncheck`). `mise run sbom` writes the release SBOMs (CycloneDX JSON for the robot, the bridge, the calibrator and the handheld) to `build/sbom/`, every component derived from these pins, for upload with each release.
- Record notable changes in `CHANGELOG.md` under **Unreleased** (Keep a Changelog sections), in the same commit as the change.
- **Reviews** follow `REVIEW.md` (severity, evidence, the nit cap, skipped paths, known bug classes, the security lens, risk tiers). Every finding is answered: fixed, or closed as wrong, intentional or not mattering; pre-existing ones are reported, not fixed in the change. When the same problem is flagged twice, add the rule that prevents it to `REVIEW.md`, a `CLAUDE.md` or a skill.
- **Delivering changes:** the `deliver-changes` workflow (`.claude/workflows/README.md`).
- Project skills in `.claude/skills/`:
  - `spooder-firmware-shape`: layout, loop, J6 pins, the protection layer, the link and the bridge.
  - `spooder-leg-kinematics`: the movement reference.
  - `spooder-hardware-check`: flashing both boards, wiring, power, bring-up, WiFi drive with the handheld, setup mode with the portal calibration workflow, and bench calibration with the desktop calibrator.
  - `spooder-printed-parts`: printed parts as checked MitCad designs: the toolchain, the loop, the source-of-truth rule, body names, print orientation, supportless rules, fits and heat-set insert holes, wiring zones, the checks and where they run, and MitCad's pitfalls.
- A CodeGraph index lives in `.codegraph/` (git-ignored). Refresh it with `codegraph sync` after large changes.

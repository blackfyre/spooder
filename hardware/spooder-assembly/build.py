# /// script
# requires-python = "==3.12.*"
# dependencies = [
#     "build123d==0.13.0",
# ]
# [tool.uv]
# exclude-newer = "2026-10-01T00:00:00Z"
# ///
"""Build Spooder's FreeCAD assembly, check it, and only then publish it.

    uv run --locked --quiet --script hardware/spooder-assembly/build.py           # build, check, write spooder.FCStd
    uv run --locked --quiet --script hardware/spooder-assembly/build.py --check   # build and check; nothing written
    uv run --locked --quiet --script hardware/spooder-assembly/build.py --test    # the unit tests

`mise run cad-assembly` runs the tests and then the build. The steps:

1. The electronics mount's part set (`hardware/spooder-electronics-mount/layout.py`)
   gives each printed part's copies; they go to mount.json in the work folder,
   `build/spooder-assembly/` (git-ignored), with the paths of the mount's
   committed STEP files.
2. assembly.py runs in FreeCAD's GUI on a virtual display (xvfb-run; FreeCAD
   from PATH, or the flatpak org.freecad.FreeCAD: the GUI, as only it saves
   the colours, and its 3D view sets the saved isometric camera),
   builds the document, checks it, writes result.json and saves the document
   to the work folder when the checks pass.
3. Only then is spooder.FCStd moved here (not with --check).

Its dependency (build123d, to read the mount's layout) is pinned inline and
locked in build.py.lock (`uv lock --script build.py`), as the mount's own.
"""

from __future__ import annotations

import json
import os
import shutil
import subprocess
import sys
import unittest
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
MOUNT = HERE.parent / "spooder-electronics-mount"
WORK = ROOT / "build" / "spooder-assembly"
OUTPUT = HERE / "spooder.FCStd"
FREECAD_FLATPAK = "org.freecad.FreeCAD"
TIMEOUT = 3600


def location_matrix(loc) -> list[list[float]]:
    t = loc.wrapped.Transformation()
    return [[t.Value(r, c) for c in range(1, 5)] for r in range(1, 4)] + [[0.0, 0.0, 0.0, 1.0]]


def write_mount(work: Path) -> Path:
    """mount.json: each printed part of the electronics mount, its STEP file
    and the placement of each copy (the first where the STEP file has it)."""
    sys.path.insert(0, str(MOUNT))
    import layout  # noqa: PLC0415 - the mount's own module, found on its path

    identity = [[1.0, 0, 0, 0], [0, 1.0, 0, 0], [0, 0, 1.0, 0], [0, 0, 0, 1.0]]
    parts = []
    for p in layout.assembly().parts:
        step = MOUNT / "step" / f"{p.name}.step"
        if not step.is_file():
            raise FileNotFoundError(f"{step} is missing: run mise run cad")
        parts.append({"name": p.name, "step": str(step), "colour": p.colour,
                      "placements": [identity] + [location_matrix(loc) for loc in p.copies]})
    path = work / "mount.json"
    path.write_text(json.dumps({"parts": parts}, indent=1))
    return path


def freecad_command() -> list[str] | None:
    """FreeCAD's GUI: from PATH, or the flatpak's default command."""
    for name in ("FreeCAD", "freecad"):
        if shutil.which(name):
            return [name]
    if shutil.which("flatpak") and subprocess.run(["flatpak", "info", FREECAD_FLATPAK], capture_output=True).returncode == 0:
        return ["flatpak", "run", FREECAD_FLATPAK]
    return None


def run_freecad(work: Path) -> dict:
    command = freecad_command()
    if command is None:
        raise RuntimeError("FreeCAD not found: no FreeCAD on PATH and no flatpak org.freecad.FreeCAD")
    if not shutil.which("xvfb-run"):
        raise RuntimeError("xvfb-run not found: FreeCAD needs a display for its 3D view (the saved camera)")
    env = {"SPOODER_ASSEMBLY_SRC": str(HERE), "SPOODER_ASSEMBLY_WORK": str(work)}
    if command[0] == "flatpak":
        command = command[:2] + [f"--env={k}={v}" for k, v in env.items()] + command[2:]
    # A virtual display, so that the GUI has a 3D view to set the saved camera.
    command = ["xvfb-run", "-a", "-s", "-screen 0 1920x1080x24"] + command
    result_file = work / "result.json"
    result_file.unlink(missing_ok=True)
    proc = subprocess.run(command + [str(HERE / "assembly.py")], capture_output=True, text=True, timeout=TIMEOUT,
                          env={**os.environ, **env})
    if not result_file.is_file():
        raise RuntimeError(f"FreeCAD gave no result (exit {proc.returncode}): {proc.stderr[-2000:]}")
    return json.loads(result_file.read_text())


def part_name(label: str) -> str:
    """'Leg 3 Coxa MG996R' -> 'MG996R'; a body part's label as it is."""
    return label.split(" ", 3)[-1] if label.startswith("Leg ") else label


def report(result: dict) -> bool:
    print(f"FreeCAD {result.get('version', '?')}, {result.get('seconds', '?')} s")
    if "error" in result:
        print(result["error"])
        return False
    for r in result["parts"]:
        state = "PASS" if r["ok"] else "FAIL"
        print(f"{state} {r['part']}: {r['solids']} solid(s), valid {r['valid']}, closed {r['closed']}, "
              f"{r['volume']} mm³")
    for f in result["finishes"]:
        good = f["coloured"] and f["material"] == f["expected"]
        if f["printed"] and not good:
            print(f"FAIL {f['part']}: material {f['material']} (expected {f['expected']}), coloured {f['coloured']}")
        elif not f["printed"] and not f["coloured"]:
            print(f"FAIL {f['part']}: not coloured (the GUI did not start)")
    printed = [f for f in result["finishes"] if f["printed"]]
    for name in sorted({f["expected"] for f in printed}):
        parts = [f["part"] for f in printed if f["expected"] == name]
        print(f"{name}: {', '.join(parts)}")
    view = result["view"]
    print(f"view: isometric, preview {view['preview']}" if view["isometric"] else f"FAIL view: {view['reason']}")
    print(f"placed {result['placed']} parts; pose {result['pose']}")
    print(f"tree against the checked placements: {result['tree_deviation']:.2e} mm")
    for label in result["placed_sources"]:
        print(f"FAIL {label}: the source part keeps a placement, which its links would drop")
    inter = result["interference"]
    print(f"interference: {inter['pairs_tested']} pairs with overlapping bounds")
    kinds: dict[tuple[str, str, float], list[float]] = {}
    for e in inter["expected"]:
        key = (part_name(e["a"]), part_name(e["b"]), e["limit"])
        kinds.setdefault(key, []).append(e["volume"])
    for (a, b, limit), volumes in sorted(kinds.items()):
        print(f"  expected {a} / {b}: {len(volumes)}, up to {max(volumes)} mm³ (bound {limit})")
    for e in inter["overlaps"]:
        print(f"  FAIL {e['a']} / {e['b']}: {e['volume']} mm³" + (f" (bound {e['limit']})" if "limit" in e else ""))
    for e in inter["boolean_failures"]:
        print(f"  FAIL {e['a']} / {e['b']}: boolean failed: {e['error']}")
    print("PASS" if result["ok"] else "FAIL")
    return result["ok"]


def run_tests() -> int:
    sys.path.insert(0, str(HERE))
    suite = unittest.defaultTestLoader.discover(str(HERE), pattern="test_*.py")
    return 0 if unittest.TextTestRunner(verbosity=1).run(suite).wasSuccessful() else 1


def main(argv: list[str]) -> int:
    if "--test" in argv:
        return run_tests()
    WORK.mkdir(parents=True, exist_ok=True)
    staged = WORK / "spooder.FCStd"
    staged.unlink(missing_ok=True)
    write_mount(WORK)
    if not report(run_freecad(WORK)):
        return 1
    if "--check" not in argv:
        shutil.move(staged, OUTPUT)
        print(f"wrote {OUTPUT.relative_to(ROOT)}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))

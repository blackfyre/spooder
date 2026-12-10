# /// script
# requires-python = "==3.12.*"
# dependencies = []
# [tool.uv]
# exclude-newer = "2026-10-01T00:00:00Z"
# ///
"""Build the parametric reference parts' MitCad designs from their scripts and check them.

    uv run --locked --quiet --script build.py          # build and check
    uv run --locked --quiet --script build.py --test   # the unit tests (no MitCad)

`mise run cad-reference` runs the tests and the build. The build's steps
(design.md, "Build flow"):

1. `tools/mitcad.sh` gives the pinned MitCad, or the build stops, naming the
   version or checksum it found and the pin, before anything else runs.
2. It clears its own folders under `build/cad/` (`CLEARED_DIRS`), and in
   `build/cad/parts/` the source stamp and every design named after a
   reference STL; the servo's design and the assembly's files stay.
3. The script contract scan (discovery.py) of every group, finish and check
   script. Each script is read once; MitCad runs a copy of the bytes the scan
   read (`build/cad/scripts/`), and the stamp hashes the same bytes.
4. Per group: `run <group>.json --save build/cad/models/<group>.mitcad`;
   the round trip, `export-script <model design> build/cad/replay/<group>.json
   --check` (a scratch file, never the committed script), failing on a
   non-zero exit and on any "Omitted" or "Skipped" line; the finish script on
   a copy of the model design (`build/cad/finish/`), saving
   `build/cad/groups/<group>.mitcad`; the timeline checks on the group design
   (`info --json`: every part one component at the identity, no other
   component, no base feature, every sketch at dof 0, every feature computed);
   the check script on a copy (`build/cad/checks/`); and the per-part designs,
   `build/cad/parts/<name>.mitcad`, saved by `save_component_as_design` from
   another copy (`build/cad/save/`), each given the timeline checks with base
   features allowed only for hidden bodies (frozen references).
5. Only when every check has passed, the source stamp
   `build/cad/parts/sources.json`: the SHA-256 of each committed group and
   finish script, by its path from the repository root.

Every script run on a built design opens a copy, so the model and group
designs are written once, by their own `run --save`. Nothing is written
outside `build/`, and no committed file is written. Every failure is named
before the build exits non-zero.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
import shutil
import subprocess
import sys
import unittest
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(HERE))

from discovery import Group, Source, discover, find_sources, reference_folder, stl_names  # noqa: E402

# The build's own folders under build/cad/, cleared at the start of each run.
CLEARED_DIRS = ("scripts", "models", "groups", "finish", "checks", "save", "replay")
PARTS_DIR = "parts"
STAMP = "sources.json"
ROOT_COMPONENT = "C0"
# A part's component is at the identity when every entry of its world
# transform is within this of the identity's.
IDENTITY_TOLERANCE = 1e-9


class BuildError(Exception):
    """A step that cannot go on (MitCad refused, missing output)."""


@dataclass(frozen=True)
class Paths:
    """Every path the build writes or clears, all under `<repo>/build/`."""

    repo: Path

    @property
    def build(self) -> Path:
        return self.repo / "build"

    @property
    def cad(self) -> Path:
        return self.build / "cad"

    def script(self, group: str, kind: str = "script") -> Path:
        """The copy of a group's scanned script that MitCad runs: the group
        script, or its finish or check script."""
        folder = self.cad / "scripts"
        return (folder if kind == "script" else folder / kind) / f"{group}.json"

    def model(self, group: str) -> Path:
        return self.cad / "models" / f"{group}.mitcad"

    def replay(self, group: str) -> Path:
        return self.cad / "replay" / f"{group}.json"

    def finish_copy(self, group: str) -> Path:
        return self.cad / "finish" / f"{group}.mitcad"

    def group(self, group: str) -> Path:
        return self.cad / "groups" / f"{group}.mitcad"

    def check_copy(self, group: str) -> Path:
        return self.cad / "checks" / f"{group}.mitcad"

    def save_copy(self, group: str) -> Path:
        return self.cad / "save" / f"{group}.mitcad"

    def save_script(self, group: str) -> Path:
        return self.cad / "save" / f"{group}.json"

    def part(self, name: str) -> Path:
        return self.cad / PARTS_DIR / f"{name}.mitcad"

    @property
    def stamp(self) -> Path:
        return self.cad / PARTS_DIR / STAMP

    def group_paths(self, group: str) -> list[Path]:
        return [self.script(group), self.script(group, "finish"), self.script(group, "checks"),
                self.model(group), self.replay(group), self.finish_copy(group), self.group(group),
                self.check_copy(group), self.save_copy(group), self.save_script(group)]

    def clear_targets(self, part_names) -> list[Path]:
        """What the start of a run removes: the build's own folders, the
        source stamp and the per-part design of every reference STL name."""
        return ([self.cad / d for d in CLEARED_DIRS] + [self.stamp]
                + [self.part(n) for n in sorted(part_names)])


def inside_build(paths: Paths, path: Path) -> bool:
    return path.resolve().is_relative_to(paths.build.resolve()) and path.resolve() != paths.build.resolve()


def clear(paths: Paths, part_names) -> None:
    for target in paths.clear_targets(part_names):
        if not inside_build(paths, target):
            raise BuildError(f"refusing to clear {target}: outside {paths.build}")
        if target.is_symlink() or target.is_file():
            target.unlink()
        elif target.is_dir():
            shutil.rmtree(target)


# --------------------------------------------------------------------------- MitCad


class Mitcad:
    """The pinned mitcad-cli."""

    def __init__(self, exe: str):
        self.exe = exe

    def cli(self, *args) -> subprocess.CompletedProcess:
        return subprocess.run([self.exe, "cli", *map(str, args)], capture_output=True, text=True)

    def checked(self, *args) -> subprocess.CompletedProcess:
        out = self.cli(*args)
        if out.returncode != 0:
            text = (out.stdout + out.stderr).strip()
            raise BuildError(f"mitcad cli {' '.join(map(str, args))}: exit {out.returncode}"
                             + (f"\n    {text.splitlines()[-1]}" if text else ""))
        return out

    def run(self, script: Path, save: Path | None = None, open_: Path | None = None,
            json_report: bool = False) -> subprocess.CompletedProcess:
        args = ["run", script]
        if open_ is not None:
            args += ["--open", open_]
        if save is not None:
            save.parent.mkdir(parents=True, exist_ok=True)
            args += ["--save", save]
        if json_report:
            args += ["--json"]
        return self.cli(*args)

    def info(self, design: Path) -> dict:
        out = self.checked("info", design, "--json")
        try:
            return json.loads(out.stdout)
        except json.JSONDecodeError as e:
            raise BuildError(f"info --json of {design.name}: not JSON: {e}") from e

    def export_script_check(self, design: Path, out: Path) -> subprocess.CompletedProcess:
        out.parent.mkdir(parents=True, exist_ok=True)
        return self.cli("export-script", design, out, "--check")


def locate(repo_root: Path) -> Mitcad:
    """The pinned MitCad through `tools/mitcad.sh`, which checks the
    AppImage's SHA-256 and `cli --version` against the pin."""
    script = repo_root / "tools" / "mitcad.sh"
    try:
        out = subprocess.run([str(script)], capture_output=True, text=True)
    except OSError as e:
        raise BuildError(f"tools/mitcad.sh: {e}") from e
    if out.returncode != 0 or not out.stdout.strip():
        raise BuildError(out.stderr.strip() or f"tools/mitcad.sh failed (exit {out.returncode})")
    return Mitcad(out.stdout.strip().splitlines()[-1])


# --------------------------------------------------------------------------- the checks on recorded output


def run_failure(what: str, out: subprocess.CompletedProcess) -> str:
    text = (out.stdout + out.stderr).strip()
    lines = [ln for ln in text.splitlines() if ln.strip()]
    failing = [ln for ln in lines if "fail" in ln.casefold() or "expected" in ln.casefold()]
    detail = "; ".join(failing[:3]) if failing else (lines[-1] if lines else "no output")
    return f"{what}: exit {out.returncode}: {detail}"


ROUND_TRIP_REPORT = ("Exported", "Omitted", "Skipped")


def round_trip_failures(group: str, out: subprocess.CompletedProcess) -> list[str]:
    """The round trip's failures: every "Omitted" or "Skipped" line, whatever
    the exit, and on a non-zero exit the first difference (the first line
    that is not part of the export's own report)."""
    lines = (out.stdout + out.stderr).splitlines()
    failures = [f"{group}: export-script: {ln.strip()}" for ln in lines
                if ln.lstrip().startswith(("Omitted", "Skipped"))]
    if out.returncode != 0:
        diff = next((ln.strip() for ln in lines if ln.strip() and not ln.lstrip().startswith(ROUND_TRIP_REPORT)),
                    next((ln.strip() for ln in reversed(lines) if ln.strip()), "no output"))
        failures.append(f"{group}: export-script --check: exit {out.returncode}: {diff}")
    return failures


def features(info: dict) -> list[dict]:
    timeline = info.get("timeline")
    feats = timeline.get("features") if isinstance(timeline, dict) else timeline
    return [f for f in feats or [] if isinstance(f, dict)]


def describe(feature: dict) -> str:
    uid, name = feature.get("uid", "?"), feature.get("name")
    return f"{uid} ({name})" if name else str(uid)


def timeline_failures(design: str, info: dict, allow_base: bool = False) -> list[str]:
    """No base feature, every sketch at dof 0 and every feature computed.
    With `allow_base` (a per-part design), a base feature may hold frozen
    references, but none of its bodies may be visible: a visible base body
    would be the part itself without its history."""
    failures = []
    feats = features(info)
    if allow_base:
        bases = {str(f.get("uid")) for f in feats if str(f.get("type", "")).strip().casefold() == "base"}
        listed = {str(b.get("uid", "")).split(".")[0] for b in info.get("bodies") or [] if isinstance(b, dict)}
        for uid in sorted(bases - listed):
            failures.append(f"{design}: base feature {uid} lists no body, so its bodies cannot be checked hidden")
        for body in info.get("bodies") or []:
            if (isinstance(body, dict) and str(body.get("uid", "")).split(".")[0] in bases
                    and body.get("visible", True) is not False):
                failures.append(f"{design}: body {body.get('name')!r} ({body.get('uid')}) of a base feature is "
                                "visible; only hidden frozen references may be base bodies")
    if not feats:
        failures.append(f"{design}: info --json lists no timeline features")
    for f in feats:
        kind = str(f.get("type", "")).strip().casefold()
        if kind == "base" and not allow_base:
            failures.append(f"{design}: step {describe(f)} is a base feature; a group design holds none")
        if kind == "sketch":
            dof = f.get("dof")
            if dof != 0 or isinstance(dof, bool):
                failures.append(f"{design}: sketch {describe(f)} has {dof} degree(s) of freedom; every sketch "
                                "is fully constrained (dof 0)")
        if f.get("error") or f.get("status", "ok") != "ok":
            failures.append(f"{design}: step {describe(f)} did not compute: {f.get('status')}: {f.get('error')}")
    return failures


def occurrences(info: dict) -> list[dict]:
    comps = info.get("components") or {}
    out, stack = [], list(comps.get("occurrences") or [])
    while stack:
        occ = stack.pop(0)
        if isinstance(occ, dict):
            out.append(occ)
            stack += occ.get("children") or []
    return out


def off_identity(world) -> float:
    """The largest difference between a 4x4 (or 3x4) transform and the
    identity; infinity when it is not one."""
    try:
        rows = [[float(v) for v in row] for row in world]
    except (TypeError, ValueError):
        return math.inf
    if len(rows) not in (3, 4) or any(len(r) != 4 for r in rows):
        return math.inf
    worst = 0.0
    for i, row in enumerate(rows):
        for j, v in enumerate(row):
            if not math.isfinite(v):
                return math.inf
            worst = max(worst, abs(v - (1.0 if i == j else 0.0)))
    return worst


def component_failures(design: str, info: dict, parts: list[str]) -> list[str]:
    """Every part's component present and at the identity, and no other
    component than the parts."""
    comps = [c for c in (info.get("components") or {}).get("components") or [] if isinstance(c, dict)]
    named = [c for c in comps if c.get("uid") != ROOT_COMPONENT]
    by_name = {c.get("name"): c for c in named}
    failures = []
    for name in sorted({str(c.get("name")) for c in named if [d.get("name") for d in named].count(c.get("name")) > 1}):
        failures.append(f"{design}: {sum(1 for c in named if str(c.get('name')) == name)} components are named "
                        f"{name!r}; a part is one component")
    for name in sorted(set(by_name) - set(parts)):
        failures.append(f"{design}: component {name!r} is not a part (named after no reference STL)")
    occs = occurrences(info)
    for part in parts:
        comp = by_name.get(part)
        if comp is None:
            failures.append(f"{design}: part {part!r} has no component")
            continue
        placed = [o for o in occs if o.get("component") == comp.get("uid")]
        if not placed:
            failures.append(f"{design}: part {part!r} is not placed (no occurrence)")
        for o in placed:
            off = off_identity(o.get("world"))
            if off > IDENTITY_TOLERANCE:
                failures.append(f"{design}: part {part!r} is placed off the identity by {off:.6g} "
                                f"(occurrence {o.get('name', o.get('uid'))}); a part stays in its STL's "
                                "coordinates")
    return failures


def save_script(paths: Paths, group: Group) -> list[dict]:
    """The generated script that writes each part of a group as a design of
    its own."""
    steps = []
    for part in group.parts:
        steps += [{"cmd": "activate_component", "component": part},
                  {"cmd": "save_component_as_design", "component": part, "path": str(paths.part(part))},
                  {"cmd": "activate_component", "component": ROOT_COMPONENT}]
    return steps


def stamp(sources: list[Source], repo_root: Path) -> dict:
    """The source stamp: the SHA-256 of each committed group and finish
    script, of the bytes the scan read and MitCad ran."""
    scripts = {}
    for source in sources:
        for g in source.groups:
            for kind, p in (("script", g.script), ("finish", g.finish)):
                path = p.resolve()
                key = path.relative_to(repo_root.resolve()) if path.is_relative_to(repo_root.resolve()) else path
                scripts[str(key)] = hashlib.sha256(g.texts[kind]).hexdigest()
    return {"scripts": dict(sorted(scripts.items()))}


# --------------------------------------------------------------------------- the flow


def copy(src: Path, dst: Path) -> Path:
    dst.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(src, dst)
    return dst


def build_group(mitcad: Mitcad, paths: Paths, group: Group) -> tuple[list[str], dict | None]:
    """One group's build and checks: its failures, and the check script's
    `run --json` answers (None when it did not report)."""
    g = group.name
    failures: list[str] = []
    print(f"{group.source}/{g}: {len(group.parts)} part(s): {', '.join(group.parts)}")
    # MitCad runs the bytes the contract scan read, never a later edit.
    scripts = {}
    for kind in ("script", "finish", "checks"):
        scripts[kind] = paths.script(g, kind)
        scripts[kind].parent.mkdir(parents=True, exist_ok=True)
        scripts[kind].write_bytes(group.texts[kind])

    out = mitcad.run(scripts["script"], save=paths.model(g))
    if out.returncode != 0 or not paths.model(g).is_file():
        return [run_failure(f"{g}: run {group.script.name}", out)], None

    failures += round_trip_failures(g, mitcad.export_script_check(paths.model(g), paths.replay(g)))

    out = mitcad.run(scripts["finish"], open_=copy(paths.model(g), paths.finish_copy(g)), save=paths.group(g))
    if out.returncode != 0 or not paths.group(g).is_file():
        return failures + [run_failure(f"{g}: run finish/{group.finish.name}", out)], None

    design = f"groups/{g}.mitcad"
    try:
        info = mitcad.info(paths.group(g))
    except BuildError as e:
        return failures + [f"{g}: {e}"], None
    failures += timeline_failures(design, info)
    failures += component_failures(design, info, group.parts)

    answers = None
    out = mitcad.run(scripts["checks"], open_=copy(paths.group(g), paths.check_copy(g)), json_report=True)
    if out.returncode != 0:
        failures.append(run_failure(f"{g}: run checks/{group.checks.name}", out))
    else:
        try:
            answers = json.loads(out.stdout)
        except json.JSONDecodeError:
            answers = None

    script = paths.save_script(g)
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text(json.dumps(save_script(paths, group), indent=1) + "\n")
    paths.stamp.parent.mkdir(parents=True, exist_ok=True)
    out = mitcad.run(script, open_=copy(paths.group(g), paths.save_copy(g)))
    if out.returncode != 0:
        failures.append(run_failure(f"{g}: the per-part designs", out))
    else:
        for part in group.parts:
            if not paths.part(part).is_file():
                failures.append(f"{g}: {part}: no per-part design {paths.part(part).relative_to(paths.repo)}")
                continue
            # A per-part design may hold frozen references as base features
            # (design.md, "Per-part designs for the assembly").
            try:
                failures += timeline_failures(f"parts/{part}.mitcad", mitcad.info(paths.part(part)), allow_base=True)
            except BuildError as e:
                failures.append(f"{g}: {part}: {e}")
    return failures, answers


def report_failures(what: str, failures: list[str]) -> int:
    print(f"\n{len(failures)} {what} failed:")
    for f in failures:
        print("  " + f)
    return 1


def run_tests() -> int:
    suite = unittest.defaultTestLoader.discover(str(HERE), pattern="test_*.py", top_level_dir=str(HERE))
    result = unittest.TextTestRunner(verbosity=2).run(suite)
    return 0 if result.wasSuccessful() else 1


def reference_parts(root: Path, repo_root: Path) -> set[str]:
    """Every reference STL's name, over the sources' reference folders."""
    names: set[str] = set()
    for d in find_sources(root, repo_root):
        ref = reference_folder(d, repo_root)
        if ref.is_dir():
            names |= stl_names(ref)
    return names


def main(argv: list[str] | None = None, root: Path = HERE, repo_root: Path = REPO, locate=locate) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--test", action="store_true", help="run the unit tests (no MitCad)")
    args = parser.parse_args(argv)
    if args.test:
        return run_tests()

    try:
        mitcad = locate(repo_root)
    except BuildError as e:
        print(f"MitCad: {e}")
        return report_failures("MitCad pin check(s)", [str(e)])
    print(f"MitCad: {mitcad.exe}")

    paths = Paths(repo_root)
    try:
        clear(paths, reference_parts(root, repo_root))
    except (BuildError, OSError) as e:
        return report_failures("clearing step(s)", [str(e)])

    sources, failures = discover(root, repo_root)
    groups = [g for s in sources for g in s.groups]
    count = sum(len(g.parts) for g in groups)
    print(f"{len(sources)} source(s), {len(groups)} group(s), {count} part(s)")
    if failures:
        return report_failures("script contract check(s)", failures)
    if not groups:
        print("No group scripts.")

    failures = []
    for group in groups:
        try:
            errs, _answers = build_group(mitcad, paths, group)
        except (BuildError, OSError) as e:
            errs = [f"{group.name}: {e}"]
        failures += errs
    if failures:
        return report_failures("check(s)", failures)

    paths.stamp.parent.mkdir(parents=True, exist_ok=True)
    paths.stamp.write_text(json.dumps(stamp(sources, repo_root), indent=1) + "\n")
    print(f"All checks pass; wrote {paths.stamp.relative_to(repo_root)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

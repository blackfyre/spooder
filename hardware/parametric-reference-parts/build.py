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
   features allowed only for hidden bodies (frozen references); then the
   frame and material checks (part_checks.py) through MitCad's headless MCP
   server (`mitcad cli mcp --workspace build/cad --read-only`), on a copy of
   the group design with the root component active (`build/cad/frames/`, so
   `mount_frames` lists every part's frames) and on each per-part design:
   each part's frames against the source README's frame table and its
   `geometry.py` expressions, and each part's material; and on the group
   design, the source README's comparisons (comparisons.py: the coxa
   comparison), measured from the compared parts' faces.
5. The frames `geometry.py` requires that no table or no built part has.
6. Only when every check has passed, the source stamp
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
import queue
import shutil
import subprocess
import sys
import threading
import time
import unittest
from dataclasses import dataclass
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO = HERE.parent.parent
sys.path.insert(0, str(HERE))

import comparisons  # noqa: E402
import part_checks  # noqa: E402
from discovery import Group, Source, discover, find_sources, reference_folder, stl_names  # noqa: E402

# The build's own folders under build/cad/, cleared at the start of each run.
CLEARED_DIRS = ("scripts", "models", "groups", "finish", "checks", "save", "replay", "frames")
PARTS_DIR = "parts"
STAMP = "sources.json"
ROOT_COMPONENT = "C0"
# A part's component is at the identity when every entry of its world
# transform is within this of the identity's.
IDENTITY_TOLERANCE = 1e-9
# The placement module the frames are compared with while it exists
# (mitcad-assembly retires it, and the comparison).
GEOMETRY = REPO / "hardware" / "spooder-assembly" / "geometry.py"
# Each source's README holds its frame tables.
SOURCE_README = "README.md"
# How long the headless MCP server may take to answer one request (s).
MCP_TIMEOUT = 600.0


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

    def frames_copy(self, group: str) -> Path:
        """The copy of the group design, with the root active, that the frame
        and material checks read."""
        return self.cad / "frames" / f"{group}.mitcad"

    def frames_script(self, group: str) -> Path:
        return self.cad / "frames" / f"{group}.json"

    def part(self, name: str) -> Path:
        return self.cad / PARTS_DIR / f"{name}.mitcad"

    @property
    def stamp(self) -> Path:
        return self.cad / PARTS_DIR / STAMP

    def group_paths(self, group: str) -> list[Path]:
        return [self.script(group), self.script(group, "finish"), self.script(group, "checks"),
                self.model(group), self.replay(group), self.finish_copy(group), self.group(group),
                self.check_copy(group), self.save_copy(group), self.save_script(group), self.frames_copy(group),
                self.frames_script(group)]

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

    def mcp(self, workspace: Path) -> McpServer:
        return McpServer(self.exe, workspace)


class McpError(BuildError):
    """The headless MCP server refused a request or stopped."""


class McpServer:
    """MitCad's headless MCP server (`mitcad cli mcp --workspace DIR
    --read-only`), spoken to over stdio, one JSON-RPC message per line."""

    def __init__(self, exe: str, workspace: Path, timeout: float = MCP_TIMEOUT):
        self.workspace, self.timeout, self.n = workspace, timeout, 0
        try:
            self.proc = subprocess.Popen([exe, "cli", "mcp", "--workspace", str(workspace), "--read-only"],
                                         stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                         text=True)
        except OSError as e:
            raise McpError(f"mitcad cli mcp: {e}") from e
        self.lines: queue.Queue = queue.Queue()
        threading.Thread(target=self._read, daemon=True).start()
        try:
            self.call("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                     "clientInfo": {"name": "spooder-reference-parts", "version": "1"}})
            self._send({"jsonrpc": "2.0", "method": "notifications/initialized"})
        except BaseException:
            self.proc.kill()  # the caller holds no server to close; it did not answer, so do not wait
            self.proc.wait()
            raise

    def _read(self) -> None:
        for line in self.proc.stdout:
            self.lines.put(line)
        self.lines.put(None)

    def _send(self, message: dict) -> None:
        try:
            self.proc.stdin.write(json.dumps(message) + "\n")
            self.proc.stdin.flush()
        except OSError as e:
            raise McpError(f"mitcad cli mcp: {e}") from e

    def call(self, method: str, params: dict):
        self.n += 1
        self._send({"jsonrpc": "2.0", "id": self.n, "method": method, "params": params})
        # One deadline for the request: other messages (notifications, stale
        # answers) do not extend it.
        deadline = time.monotonic() + self.timeout
        while True:
            left = deadline - time.monotonic()
            try:
                if left <= 0:
                    raise queue.Empty  # a queue that stays full never raises Empty itself
                line = self.lines.get(timeout=left)
            except queue.Empty:
                raise McpError(f"mitcad cli mcp: no answer to {method} in {self.timeout:g} s") from None
            if line is None:
                raise McpError(f"mitcad cli mcp stopped (exit {self.proc.poll()}) before answering {method}")
            try:
                message = json.loads(line)
            except json.JSONDecodeError:
                continue
            if not isinstance(message, dict):
                continue
            if type(message.get("id")) is int and message["id"] == self.n:  # not a JSON true
                if "error" in message:
                    raise McpError(f"mitcad cli mcp: {method}: {message['error']}")
                return message.get("result")

    def tool(self, name: str, arguments: dict):
        answer = self.call("tools/call", {"name": name, "arguments": arguments}) or {}
        if not isinstance(answer, dict):
            raise McpError(f"mitcad cli mcp: {name}: the answer is not an object: {answer!r:.200}")
        out = answer.get("structuredContent")
        if out is None:
            content = answer.get("content")
            text = "".join(c["text"] for c in (content if isinstance(content, list) else [])
                           if isinstance(c, dict) and isinstance(c.get("text"), str))
            try:
                out = json.loads(text)
            except json.JSONDecodeError:
                out = text
        if answer.get("isError"):
            raise McpError(f"mitcad cli mcp: {name}: {out}")
        return out

    def open(self, design: Path) -> "McpDocument":
        opened = self.tool("document_open", {"path": str(design.resolve().relative_to(self.workspace.resolve()))})
        handle = opened.get("document") if isinstance(opened, dict) else None
        if not handle:
            raise McpError(f"mitcad cli mcp: document_open {design.name} gave no document handle")
        return McpDocument(self, handle)

    def close(self) -> None:
        try:
            self.proc.stdin.close()
            self.proc.wait(timeout=30)
        except (OSError, subprocess.TimeoutExpired):
            self.proc.kill()
            self.proc.wait()


class McpDocument:
    def __init__(self, server: McpServer, handle: str):
        self.server, self.handle = server, handle

    def query(self, q: dict):
        return part_checks.result(self.server.tool("model_query", {"document": self.handle, "query": q}))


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


def build_group(mitcad: Mitcad, paths: Paths, group: Group, ctx: FrameContext | None = None
                ) -> tuple[list[str], dict | None]:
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
    written = []
    if out.returncode != 0:
        failures.append(run_failure(f"{g}: the per-part designs", out))
    else:
        for part in group.parts:
            if not paths.part(part).is_file():
                failures.append(f"{g}: {part}: no per-part design {paths.part(part).relative_to(paths.repo)}")
                continue
            written.append(part)
            # A per-part design may hold frozen references as base features
            # (design.md, "Per-part designs for the assembly").
            try:
                failures += timeline_failures(f"parts/{part}.mitcad", mitcad.info(paths.part(part)), allow_base=True)
            except BuildError as e:
                failures.append(f"{g}: {part}: {e}")

    # The frames and materials, on a copy of the group design with the root
    # active (`mount_frames` lists the active component's frames and those of
    # the components placed in it), and on each per-part design.
    script = paths.frames_script(g)
    script.parent.mkdir(parents=True, exist_ok=True)
    script.write_text(json.dumps(ROOT_SCRIPT) + "\n")
    frames = copy(paths.group(g), paths.frames_copy(g))
    out = mitcad.run(script, open_=frames, save=frames)
    if out.returncode != 0:
        failures.append(run_failure(f"{g}: the root-active copy for the frame checks", out))
    else:
        failures += frame_and_material_failures(mitcad, paths, group, info, ctx or FrameContext({}, {}, set()),
                                                written)
    return failures, answers


@dataclass
class FrameContext:
    """What the frame checks compare with: the source READMEs' frame tables
    (by (part, frame)), each row's frame from its geometry.py expression,
    and the frames geometry.py requires (both empty once it is gone)."""

    rows: dict
    expected: dict
    required: set


# The script that makes the root component active in a copy of a group
# design, so that `mount_frames` lists every part's frames.
ROOT_SCRIPT = [{"cmd": "activate_component", "component": ROOT_COMPONENT}]


def part_maps(info: dict, parts: list[str]) -> tuple[dict[str, str], dict[str, str]]:
    """Occurrence uid -> part and component uid -> part, from `info --json`."""
    comps = {c.get("uid"): c.get("name") for c in (info.get("components") or {}).get("components") or []
             if isinstance(c, dict) and c.get("name") in parts}
    occs = {o.get("uid"): comps[o.get("component")] for o in occurrences(info) if o.get("component") in comps}
    return occs, comps


def design_failures(design: str, doc, parts: list[str], ctx: FrameContext, occs: dict | None = None,
                    comps: dict | None = None, single_part: str | None = None) -> list[str]:
    """The frame and material checks of one design, asked of `doc` (an open
    MCP document, or recorded answers with the same `query`)."""
    found, failures = part_checks.frames_by_part(design, doc.query({"query": "mount_frames"}), occs or {},
                                                 single_part)
    bodies = part_checks.bodies_by_part(doc.query({"query": "bodies"}), comps or {}, single_part)
    materials, appearances = doc.query({"query": "materials"}), doc.query({"query": "appearances"})
    features: dict[str, object] = {}

    def feature(uid: str):
        if uid not in features:
            try:
                features[uid] = doc.query({"query": "feature", "uid": uid})
            except BuildError:
                features[uid] = None
        return features[uid]

    for part in parts:
        def edges(radius: float, part: str = part):
            own = bodies.get(part, [])
            body = next((b for b in own if b.get("name") == part), own[0] if own else None)
            if body is None:
                return None
            return doc.query({"query": "edges", "body": body.get("uid"), "geometry": True, "curve": "circle",
                              "radius": radius})

        failures += part_checks.part_frame_failures(design, part, found.get(part, {}), ctx.rows, ctx.expected,
                                                    ctx.required, feature, edges)
        failures += part_checks.material_failures(design, part, bodies.get(part, []), materials, appearances)
    return failures


def frame_and_material_failures(mitcad: Mitcad, paths: Paths, group: Group, info: dict, ctx: FrameContext,
                                part_designs: list[str]) -> list[str]:
    """The frame and material checks of a group's design (its root-active
    copy) and of each per-part design written, through one headless MCP
    server."""
    g, server, failures = group.name, None, []
    try:
        server = mitcad.mcp(paths.cad)
        occs, comps = part_maps(info, group.parts)
        doc = server.open(paths.frames_copy(g))
        failures += design_failures(f"groups/{g}.mitcad", doc, group.parts, ctx, occs, comps)
        failures += comparison_failures(paths, group, doc, comps)
        for part in part_designs:
            failures += design_failures(f"parts/{part}.mitcad", server.open(paths.part(part)), [part], ctx,
                                        single_part=part)
    except BuildError as e:
        failures.append(f"{g}: the frame and material checks: {e}")
    finally:
        if server is not None:
            server.close()
    return failures


def comparison_failures(paths: Paths, group: Group, doc, comps: dict[str, str]) -> list[str]:
    """The source README's comparisons of the group's parts (comparisons.py),
    measured on the built group design `doc` (an open MCP document, or
    recorded answers with the same `query`): the coxa comparison and the
    frame comparison."""
    coxa = [p for p in group.parts if p in comparisons.COXA_PARTS]
    frame = [p for p in group.parts if p in comparisons.FRAME_PARTS]
    if not coxa and not frame:
        return []
    source = group.script.parent
    readme = source / SOURCE_README
    record = paths.repo / "hardware" / source.name / SOURCE_README
    label, record_label = f"{source.name}/{SOURCE_README}", str(record.relative_to(paths.repo))
    design = f"groups/{group.name}.mitcad"
    failures, measured = [], {}
    try:
        bodies = part_checks.bodies_by_part(doc.query({"query": "bodies"}), comps)
    except BuildError as e:
        return [f"{design}: the {'coxa' if coxa else 'frame'} comparison: {e}"]
    for part in coxa + frame:
        which, measure = (("coxa", comparisons.coxa_values) if part in coxa
                          else ("frame", comparisons.frame_values))
        body = next((b for b in bodies.get(part, []) if b.get("name") == part), None)
        if body is None:
            failures.append(f"{design}: {part}: no body named {part!r} to measure")
            continue
        # A refused query or a malformed answer is named, not raised: the
        # build goes on to its other checks.
        try:
            measured[part] = measure(part, doc.query({"query": "faces", "body": body.get("uid"), "geometry": True}))
        except (BuildError, comparisons.Unmeasurable, KeyError, TypeError, ValueError) as e:
            failures.append(f"{design}: {part}: the {which} comparison cannot be measured: {type(e).__name__}: {e}")
    try:
        texts = readme.read_text(), record.read_text()
    except OSError as e:
        return failures + [f"{group.name}: the {'coxa' if coxa else 'frame'} comparison: {e}"]
    if coxa:
        failures += comparisons.coxa_failures(*texts, measured, label, record_label)
    if frame:
        failures += comparisons.frame_failures(texts[1], measured, frame, record_label)
    return failures


def frame_context(sources: list[Source], names: set[str], geometry) -> tuple[FrameContext, list[str]]:
    """The frame tables of every source's README, their expressions and the
    frames geometry.py requires; and what is wrong with them."""
    rows, failures = {}, []
    for source in sources:
        readme = source.path / SOURCE_README
        label = f"{source.name}/{SOURCE_README}"
        if not readme.is_file():
            if source.groups:
                failures.append(f"{label}: missing; it holds the source's frame tables")
            continue
        found, errs = part_checks.parse_frame_table(readme.read_text(), label)
        failures += errs
        for key, row in found.items():
            if key in rows:
                failures.append(f"{label}:{row.line}: {row.part}: frame {row.frame!r} is also in {rows[key].file}")
            elif row.part not in names:
                failures.append(f"{label}:{row.line}: the frame table names {row.part!r}, which is no reference STL")
            else:
                rows[key] = row
    expected, required = {}, set()
    if geometry is not None:
        expected, errs = part_checks.expected_frames(rows, geometry)
        failures += errs
        required, errs = part_checks.required_frames(geometry, names)
        failures += errs
    return FrameContext(rows, expected, required), failures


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


def main(argv: list[str] | None = None, root: Path = HERE, repo_root: Path = REPO, locate=locate,
         geometry_path: Path = GEOMETRY) -> int:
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

    names = reference_parts(root, repo_root)
    geometry = part_checks.load_geometry(geometry_path)
    print(f"Frames compared with {geometry_path.relative_to(repo_root) if geometry_path.is_relative_to(repo_root) else geometry_path}"
          if geometry is not None else "geometry.py is gone: frames are not compared with it")
    ctx, failures = frame_context(sources, names, geometry)
    for group in groups:
        try:
            errs, _answers = build_group(mitcad, paths, group, ctx)
        except (BuildError, OSError) as e:
            errs = [f"{group.name}: {e}"]
        failures += errs
    failures += part_checks.completeness_failures(ctx.required, ctx.rows, {p for g in groups for p in g.parts})
    if failures:
        return report_failures("check(s)", failures)

    paths.stamp.parent.mkdir(parents=True, exist_ok=True)
    paths.stamp.write_text(json.dumps(stamp(sources, repo_root), indent=1) + "\n")
    print(f"All checks pass; wrote {paths.stamp.relative_to(repo_root)}")
    return 0


if __name__ == "__main__":
    sys.exit(main())

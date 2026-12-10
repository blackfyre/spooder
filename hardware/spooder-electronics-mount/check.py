# /// script
# requires-python = "==3.12.*"
# dependencies = [
#     "numpy==2.1.3",
#     "trimesh==4.5.3",
# ]
# [tool.uv]
# exclude-newer = "2026-10-01T00:00:00Z"
# ///
"""Build the electronics mount in MitCad, check it, and only then write its files.

    uv run --locked --quiet --script hardware/spooder-electronics-mount/check.py           # build, check, write
    uv run --locked --quiet --script hardware/spooder-electronics-mount/check.py --check   # build and check only
    uv run --locked --quiet --script hardware/spooder-electronics-mount/check.py --test    # the tests
    uv run --locked --quiet --script hardware/spooder-electronics-mount/check.py --preview # render the named views to images/

`mise run cad` runs the tests, then the build. The steps of the build:

1. `tools/mitcad.sh` gives the pinned MitCad, or stops naming the version
   (or checksum) it found and the one it needs.
2. `mitcad cli run mount.json` builds the design from the committed script
   alone (an edit made in MitCad and not exported never reaches the files).
3. `export-script --check` replays the design's own script on a new design
   and compares them; it fails on a difference, or when the export lists
   anything as "Omitted" (a replay that would not rebuild the design).
4. `run finish.json` adds what MitCad's script export leaves out
   (appearances, print bed faces, visibility, named views).
5. `run checks.json` runs the hand-written expectations.
6. This script reads the design (`info --json`, the headless MCP server's
   queries, check meshes exported to a staging folder) and runs every check.
7. Only when all pass it exports each distinct part once into a staging
   folder, re-reads every file (STL and 3MF meshes, `compare-step` of each
   STEP file against the design), checks the layout description it builds
   from them, and then replaces `print/` and `step/` and writes
   `layout.json`. When anything fails it names every failure and writes
   nothing.

Body names carry the roles (design.md, "Built in MitCad"): `held/...`,
`zone/...` and `terminal/...` bodies stand for held parts, reserved space and
wire ends, and are never printed; `<part>-inlays` (or `<part>-inlays-<x>`) is
an inlay entry of the printed part `<part>`; every other body is a printed
part. A printed part's colour is its appearance (`petg-black` or
`petg-orange`), its print orientation its print bed face, and its copies the
occurrences of its component.

The rules' numbers are named below, each with its source.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
import xml.etree.ElementTree as ET
import zipfile
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent.parent
BUILD = ROOT / "build" / "spooder-electronics-mount"
# Where the gate builds. Interactive work opens the working copy
# BUILD/mount.mitcad, which the gate never writes or removes, so a gate run
# cannot overwrite an edit not yet exported to mount.json. Source:
# design.md, "Source of truth".
GATE = BUILD / "gate"

# The check meshes' triangulation: fine enough that a curved face is its
# triangles within 0.01 mm. Source: design.md, "Built in MitCad" (tuned in
# task 1.0: a Ø154 disc meshes in about 200 segments).
CHECK_DEVIATION = 0.01
CHECK_ANGLE = 5.0
# The printer's bed: a Bambu P1P, 256 x 256 x 256 mm. Source: the spec's
# "Printability".
BED = 256.0
# Steepest downward face allowed without support, from the horizontal.
# Source: the spec's "Printability".
OVERHANG_DEG = 45.0
COS_OVERHANG = math.cos(math.radians(OVERHANG_DEG))
# A downward planar face at most this wide, hanging from material within
# this reach, bridges. Source: the spec's "Printability"; the
# spooder-printed-parts skill's `BRIDGE`.
BRIDGE = 3.0
# A downward face hangs from material at a point on its edge when another
# face of the part passes within ANCHOR_REACH of the point ANCHOR_PROBE below
# it: a wall or a 45-degree face going down does, one rising from the edge
# does not. Source: v1's checks.py (chosen).
ANCHOR_PROBE = 0.3
ANCHOR_REACH = 0.25
ANCHOR_STEP = 0.25
# Two meshes' faces closer than this lie on each other (an inlay on its
# pocket's floor). Source: chosen, above the check meshes' deviation.
ON_FACE = 0.02
# Points on the bed lie within this of its plane. Source: chosen.
ON_BED = 0.01
# Boolean noise: overlaps up to this volume (mm³) are contact, not collision.
# Source: v1's checks.py (chosen).
VOLUME_TOL = 0.01
# How many of the edges that leave the keep-clear region the failure message
# looks at for its deepest point (memory stays bounded on a part far out).
# Source: chosen.
KEEP_CLEAR_REPORT_EDGES = 5000
# M3 clearance hole, and the material round it for an ISO 7380 M3 button
# head (Ø5.7) to bear on. Source: the spooder-printed-parts skill, "Fits and
# fasteners"; v1's checks.py.
M3_CLEARANCE_D = 3.4
SCREW_SEAT_R = 3.0
# The appearances a printed body may have, and the colour each stands for.
# Source: the spec's "Colours" (black and orange only).
COLOURS = {"petg-black": "black", "petg-orange": "orange"}
# A STEP file and the design agree within these. Source: chosen; MitCad's
# own re-read differs by about 1e-13 (task 1.0).
STEP_MAX_DEVIATION = 0.01
STEP_MAX_RELATIVE = 1e-6
# Placing an exported part at a placement reproduces the design's copy when
# its bounding box is within PLACE_BOX and its volume within PLACE_VOLUME.
# Source: tasks.md, task 1.6.
PLACE_BOX = 0.05
PLACE_VOLUME = 0.001
# A check mesh (CHECK_DEVIATION) loses at most this share of its part's
# exact volume to its chords: the bumper, 1.2 to 4.6 mm thick behind an arc
# at r 78.7, loses about 0.12 %. Source: chosen, four times that.
PLACE_MESH_VOLUME = 0.005
# The parameter group that holds the named measurements. Source: design.md,
# "Named measurements".
MEASUREMENTS_GROUP = "measurements"
MEASUREMENT_STATUSES = ("measured", "nominal", "reference")
# What reads a measurement (its entry's `read_by`): the design's features,
# check.py, nothing ("reference-only"), or the task that will read it once
# its part or check exists ("planned: task N.N, ..."). Source: tasks.md,
# task 2.1; design.md, "Measurements and reference data (task group 2)".
READ_BY_FORMS = ("mount.json: ", "check.py: ", "reference-only", "planned: task ")
TASK_ID = r"\d+\.\d+[a-z]?"
PLANNED_RE = re.compile(rf"^planned: task {TASK_ID}\b")
# The change's task list, whose ticked tasks a planned reader may not name
# (tasks.md, task 2.1). Once the change is archived, no planned reader may
# remain.
TASKS_MD = ROOT / "openspec" / "changes" / "electronics-mount-v2" / "tasks.md"
# Each WAGO 221-420 is one potential (all ten clamps common), so each block
# carries one polarity, declared here by its held body's name for the route
# checks (task 4.3a). Source: design.md, "Power chain details".
SPLITTER_PREFIX = "held/wago-221-420"
SPLITTER_POLARITY = {"held/wago-221-420-plus": "+", "held/wago-221-420-minus": "-"}

ROLE_PREFIXES = ("held/", "zone/", "terminal/")
# The names MitCad gives a STEP solid of a body placed by a `move` feature
# (task 1.0, "STEP names").
UNNAMED_STEP_SOLIDS = ("SOLID", "COMPOUND")
# A print file's mesh (MitCad's default, coarser triangulation) re-reads
# within this fraction of its body's volume. Source: chosen; loosen it,
# naming the part, if a part with many small holes needs more.
PRINT_VOLUME_TOL = 0.01
INLAY_RE = re.compile(r"^(?P<part>.+)-inlays(?:-.+)?$")
REFERENCE_COMPONENT = "reference"
# The inlet and the reserved space of the battery's mated plug with its
# lead's first bend (design.md, "Power panel": recessed by XT60_PLUG_LENGTH
# plus WIRE_12AWG_BEND_R; spec: "Keep-clear" of the power panel).
INLET = "held/xt60e-inlet"
PLUG_ZONE = "zone/xt60-plug"
# The mated plug is in line with the inlet's housing: the plug zone's centre
# may lie this far off the inlet's centre across the plug's axis (chosen).
PLUG_COAXIAL_TOL = 0.5
# Slack when a check mesh's vertices meet a limit from the design's
# parameters: STL vertices are float32, about 4e-6 off near 60 mm (chosen
# well above that, well below any fit).
MESH_TOL = 1e-4


class CheckError(Exception):
    """A step that cannot go on (MitCad refused, a file is missing)."""


def fmt(p) -> str:
    return "(" + ", ".join(f"{c:.1f}" for c in p) + ")"


# --------------------------------------------------------------------------- MitCad


class Mitcad:
    """The pinned mitcad-cli, and a headless MCP server for its queries."""

    def __init__(self, appimage: str):
        self.exe = appimage

    @staticmethod
    def locate() -> Mitcad:
        out = subprocess.run([str(ROOT / "tools" / "mitcad.sh")], capture_output=True, text=True)
        if out.returncode != 0:
            raise CheckError(out.stderr.strip() or "tools/mitcad.sh failed")
        return Mitcad(out.stdout.strip().splitlines()[-1])

    def cli(self, *args, check: bool = True) -> subprocess.CompletedProcess:
        out = subprocess.run([self.exe, "cli", *map(str, args)], capture_output=True, text=True)
        if check and out.returncode != 0:
            raise CheckError(f"mitcad cli {' '.join(map(str, args))}: exit {out.returncode}\n"
                             f"{(out.stdout + out.stderr).strip()}")
        return out

    def run(self, script: Path, save: Path, open_: Path | None = None) -> None:
        args = ["run", script] + (["--open", open_] if open_ else []) + ["--save", save]
        self.cli(*args)

    def info(self, design: Path) -> dict:
        return json.loads(self.cli("info", design, "--json").stdout)

    def export(self, design: Path, out: Path, bodies: list[str], occurrence: str | None = None,
               schema: str | None = None, fine: bool = False, coordinates: str | None = None) -> dict:
        args = ["export", design, out, "--bodies", ",".join(bodies)]
        if occurrence:
            args += ["--occurrence", occurrence]
        if coordinates:
            args += ["--coordinates", coordinates]
        if schema:
            args += ["--schema", schema]
        if fine:
            args += ["--deviation", CHECK_DEVIATION, "--angle", CHECK_ANGLE]
        text = self.cli(*args).stdout
        found = re.search(r"^Exported: (\{.*\})$", text, re.M)
        if not found:
            raise CheckError(f"export of {', '.join(bodies)} to {out.name}: no report\n{text}")
        report = json.loads(found.group(1))
        # An export writes even when a feature failed: the report says so.
        if report.get("error") or report.get("failed_features"):
            raise CheckError(f"export of {', '.join(bodies)} to {out.name}: {report.get('error')}")
        return report

    def compare_step(self, design: Path, step: Path, bodies: list[str], limits: bool = True) -> dict:
        """compare-step of a STEP file against bodies of the design, in the
        bodies' component coordinates."""
        args = ["compare-step", design, step, "--json"]
        if limits:
            args += ["--max-deviation", STEP_MAX_DEVIATION, "--max-relative", STEP_MAX_RELATIVE]
        for b in bodies:
            args += ["--body", b]
        out = self.cli(*args, check=False)
        if out.returncode not in (0, 1):
            raise CheckError(f"compare-step {step.name}: exit {out.returncode}\n{out.stderr.strip()}")
        return json.loads(out.stdout)

    def import_report(self, step: Path) -> dict:
        """A STEP file read into a new design: its bodies as placed."""
        return json.loads(self.cli("import", step, "--json").stdout)

    def export_script_check(self, design: Path, work: Path) -> list[str]:
        """The script export's round trip: failures, empty when it replays."""
        out = self.cli("export-script", design, work / "replay.json", "--check", check=False)
        text = (out.stdout + out.stderr).strip()
        failures = [f"export-script: {line}" for line in text.splitlines() if line.startswith(("Omitted", "Skipped"))]
        if out.returncode != 0:
            failures.append(f"export-script --check: exit {out.returncode}: {text.splitlines()[-1] if text else ''}")
        return failures

    def session(self, workspace: Path) -> McpSession:
        return McpSession(self.exe, workspace)


class McpSession:
    """`mitcad cli mcp --workspace DIR --read-only`: the queries `run` does
    not report (parameters, bodies, instances, interference, measure)."""

    def __init__(self, exe: str, workspace: Path):
        self.proc = subprocess.Popen([exe, "cli", "mcp", "--workspace", str(workspace), "--read-only"],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                     text=True)
        self.next_id = 0
        self.document = None
        self._call("initialize", {"protocolVersion": "2025-06-18", "capabilities": {},
                                  "clientInfo": {"name": "spooder-check", "version": "1"}})
        self._send({"jsonrpc": "2.0", "method": "notifications/initialized"})

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if self.proc.poll() is None:
            self.proc.stdin.close()
            try:
                self.proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
        self.proc.stdout.close()

    def _send(self, msg: dict):
        self.proc.stdin.write(json.dumps(msg) + "\n")
        self.proc.stdin.flush()

    def _call(self, method: str, params: dict) -> dict:
        self.next_id += 1
        self._send({"jsonrpc": "2.0", "id": self.next_id, "method": method, "params": params})
        while True:
            line = self.proc.stdout.readline()
            if not line:
                raise CheckError(f"MitCad's MCP server ended during {method}")
            msg = json.loads(line)
            if msg.get("id") == self.next_id:
                if "error" in msg:
                    raise CheckError(f"MCP {method}: {msg['error'].get('message')}")
                return msg["result"]

    def tool(self, name: str, args: dict):
        result = self._call("tools/call", {"name": name, "arguments": args})
        content = result.get("structuredContent", result)
        if result.get("isError") or (isinstance(content, dict) and "error" in content):
            raise CheckError(f"MCP {name} {json.dumps(args)}: {content.get('error', content)}")
        return content

    def open(self, path: Path):
        self.document = self.tool("document_open", {"path": str(path)})["document"]

    def query(self, q: dict):
        return self.tool("model_query", {"document": self.document, "query": q})["result"]


# --------------------------------------------------------------------------- the design as read


@dataclass
class Copy:
    """One placement of a body: its occurrence path (uids and names) and transform."""
    path: str
    occurrence: str
    transform: np.ndarray
    bbox: np.ndarray
    volume: float


@dataclass
class Inlay:
    name: str
    uid: str
    appearance: str | None
    mesh: trimesh.Trimesh | None = None


@dataclass
class Part:
    name: str
    uid: str
    appearance: str | None
    bed_face: dict | None
    copies: list[Copy]
    inlays: list[Inlay] = field(default_factory=list)
    mesh: trimesh.Trimesh | None = None
    down: np.ndarray | None = None
    # The body's solids as its STEP export names them, counted by MitCad:
    # two solids touching along an edge share mesh vertices, and a sealed
    # void is a second mesh shell, so a mesh cannot count them.
    step_solids: list[str] = field(default_factory=list)

    @property
    def first(self) -> Copy:
        return self.copies[0]


@dataclass
class Design:
    path: Path
    features: list[dict]
    parameters: dict[str, dict]
    parts: list[Part]
    held: dict[str, trimesh.Trimesh]
    zones: list[str]
    terminals: list[str]
    pairs: list[dict]
    problems: list[str]
    # A check mesh of each zone/ body (its first placement).
    zone_meshes: dict[str, trimesh.Trimesh] = field(default_factory=dict)
    # A check mesh of each terminal/ body (its first placement).
    terminal_meshes: dict[str, trimesh.Trimesh] = field(default_factory=dict)


def load_stl(path: Path) -> trimesh.Trimesh:
    mesh = trimesh.load(path, file_type="stl", force="mesh")
    if not isinstance(mesh, trimesh.Trimesh):
        raise CheckError(f"{path.name}: not a mesh")
    return mesh


def read_design(mitcad: Mitcad, path: Path, work: Path) -> Design:
    """Everything the checks read from a built design: its features, its
    parameters, its bodies sorted by role, their placements, a fine mesh of
    each printed part's first copy and of each held part, and the
    interference pairs."""
    work.mkdir(parents=True, exist_ok=True)
    info = mitcad.info(path)
    problems = []
    with mitcad.session(path.parent) as mcp:
        mcp.open(path)
        params = {p["name"]: p for p in mcp.query({"query": "parameters"}) if p.get("kind") == "user"}
        bodies = mcp.query({"query": "bodies"})
        instances = mcp.query({"query": "instances", "hidden": True, "properties": True})
        pairs = mcp.query({"query": "interference", "min_volume": VOLUME_TOL})["pairs"] if bodies else []
        components = {c["uid"]: c for c in mcp.query({"query": "components"})["components"]} if bodies else {}

        copies: dict[str, list[Copy]] = {}
        for inst in instances:
            copies.setdefault(inst["body"], []).append(Copy(
                path="/".join(inst["path"]), occurrence=inst["occurrence"],
                transform=np.array(inst["transform"], dtype=float),
                bbox=np.array([inst["bbox"]["min"], inst["bbox"]["max"]], dtype=float),
                volume=float(inst["volume"])))

        parts: dict[str, Part] = {}
        inlays: list[tuple[str, Inlay]] = []
        held: dict[str, trimesh.Trimesh] = {}
        zones, terminals = [], []
        zone_meshes: dict[str, trimesh.Trimesh] = {}
        terminal_meshes: dict[str, trimesh.Trimesh] = {}
        printed_names: list[str] = []
        part_components: dict[str, str | None] = {}
        inlay_components: dict[str, str | None] = {}
        for b in bodies:
            name, uid = b["name"], b["uid"]
            if uid not in copies:
                problems.append(f"{name}: placed nowhere in the design (its component has no occurrence)")
                continue
            comp = b.get("component")
            comp_name = components.get(comp, {}).get("name") if comp else None
            if name.startswith(ROLE_PREFIXES):
                if name.startswith("held/"):
                    c = copies[uid][0]
                    out = work / f"held-{uid}.stl"
                    mitcad.export(path, out, [uid], occurrence=c.occurrence or None, fine=True)
                    held[name] = load_stl(out)
                elif name.startswith("zone/"):
                    zones.append(name)
                    c = copies[uid][0]
                    out = work / f"zone-{uid}.stl"
                    mitcad.export(path, out, [uid], occurrence=c.occurrence or None, fine=True)
                    zone_meshes[name] = load_stl(out)
                else:
                    terminals.append(name)
                    c = copies[uid][0]
                    out = work / f"terminal-{uid}.stl"
                    mitcad.export(path, out, [uid], occurrence=c.occurrence or None, fine=True)
                    terminal_meshes[name] = load_stl(out)
                continue
            if comp_name == REFERENCE_COMPONENT:
                problems.append(f"{name}: a body in the '{REFERENCE_COMPONENT}' component must be named "
                                f"held/..., zone/... or terminal/...")
                continue
            m = INLAY_RE.match(name)
            if m:
                inlays.append((m.group("part"), Inlay(name, uid, b.get("appearance"))))
                inlay_components[name] = comp
                continue
            printed_names.append(name)
            parts.setdefault(name, Part(name, uid, b.get("appearance"), b.get("print_bed_face"), copies[uid]))
            part_components.setdefault(name, comp)
        # MitCad refuses a second body of a name (task 1.0), so this holds by
        # construction; kept for a design read some other way.
        for dup in sorted({n for n in printed_names if printed_names.count(n) > 1}):
            problems.append(f"{dup}: two printed bodies share the name")
        for owner, inlay in sorted(inlays, key=lambda t: t[1].name):
            if owner not in parts:
                problems.append(f"{inlay.name}: an inlay of '{owner}', which is no printed part")
                continue
            if inlay_components[inlay.name] != part_components[owner]:
                # The part's files are exported at its first copy with its
                # inlays: they must be placed by the same occurrences.
                problems.append(f"{inlay.name}: not in the component of its part '{owner}'")
                continue
            parts[owner].inlays.append(inlay)

        for part in parts.values():
            occ = part.first.occurrence or None
            out = work / f"part-{part.uid}.stl"
            mitcad.export(path, out, [part.uid], occurrence=occ, fine=True)
            part.mesh = load_stl(out)
            part.step_solids = step_solids_of(mitcad, path, part.uid, occ, work)
            for inlay in part.inlays:
                out = work / f"inlay-{inlay.uid}.stl"
                # At the part's first copy, as export_parts writes it.
                mitcad.export(path, out, [inlay.uid], occurrence=occ, fine=True)
                inlay.mesh = load_stl(out)
            face = (part.bed_face or {}).get("face")
            if face and not (part.bed_face or {}).get("error"):
                sel = {"body": part.uid, "face": face}
                if part.first.path:
                    sel["occurrence"] = part.first.path
                plane = mcp.query({"query": "measure", "a": sel})["a"].get("plane")
                if plane:
                    part.down = np.array(plane["normal"], dtype=float)
    return Design(path, info["timeline"]["features"], params, list(parts.values()), held, zones, terminals,
                  pairs, problems, zone_meshes, terminal_meshes)


# --------------------------------------------------------------------------- geometry


def ray_hits(origins: np.ndarray, direction, tris: np.ndarray) -> np.ndarray:
    """For each origin, whether a ray along `direction` meets any triangle
    (Möller–Trumbore, ahead of the origin). From v1's checks.py."""
    hit = np.zeros(len(origins), dtype=bool)
    if len(tris) == 0 or len(origins) == 0:
        return hit
    d = np.asarray(direction, dtype=float)
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    p = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, p)
    ok = np.abs(det) > 1e-12
    v0, e1, e2, p, det = v0[ok], e1[ok], e2[ok], p[ok], det[ok]
    inv = 1.0 / det
    for i in range(0, len(origins), 64):
        o = origins[i:i + 64, None, :]
        s = o - v0[None]
        u = np.einsum("nij,ij->ni", s, p) * inv
        q = np.cross(s, e1[None])
        v = np.einsum("j,nij->ni", d, q) * inv
        t = np.einsum("ij,nij->ni", e2, q) * inv
        inside = (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-6)
        hit[i:i + 64] = inside.any(axis=1)
    return hit


def point_triangle_distances(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """For each point, its distance to the nearest triangle (Ericson's
    closest point on a triangle, vectorised)."""
    out = np.full(len(points), np.inf)
    if len(tris) == 0 or len(points) == 0:
        return out
    a, b, c = tris[:, 0], tris[:, 1], tris[:, 2]
    ab, ac = b - a, c - a
    for i in range(0, len(points), 32):
        p = points[i:i + 32, None, :]
        ap = p - a
        d1, d2 = (ab * ap).sum(-1), (ac * ap).sum(-1)
        bp = p - b
        d3, d4 = (ab * bp).sum(-1), (ac * bp).sum(-1)
        cp = p - c
        d5, d6 = (ab * cp).sum(-1), (ac * cp).sum(-1)
        vc = d1 * d4 - d3 * d2
        vb = d5 * d2 - d1 * d6
        va = d3 * d6 - d5 * d4
        denom = va + vb + vc
        denom = np.where(np.abs(denom) < 1e-18, 1e-18, denom)
        v = vb / denom
        w = vc / denom
        q = a + ab * v[..., None] + ac * w[..., None]  # interior
        # Edge and vertex regions, later cases overriding earlier ones.
        with np.errstate(divide="ignore", invalid="ignore"):
            t_ab = np.clip(d1 / (d1 - d3), 0, 1)
            t_ac = np.clip(d2 / (d2 - d6), 0, 1)
            t_bc = np.clip((d4 - d3) / ((d4 - d3) + (d5 - d6)), 0, 1)
        on_ab = (vc <= 0) & (d1 >= 0) & (d3 <= 0)
        on_ac = (vb <= 0) & (d2 >= 0) & (d6 <= 0)
        on_bc = (va <= 0) & ((d4 - d3) >= 0) & ((d5 - d6) >= 0)
        q = np.where(on_ab[..., None], a + ab * np.nan_to_num(t_ab)[..., None], q)
        q = np.where(on_ac[..., None], a + ac * np.nan_to_num(t_ac)[..., None], q)
        q = np.where(on_bc[..., None], b + (c - b) * np.nan_to_num(t_bc)[..., None], q)
        q = np.where(((d1 <= 0) & (d2 <= 0))[..., None], a, q)
        q = np.where(((d3 >= 0) & (d4 <= d3))[..., None], b, q)
        q = np.where(((d6 >= 0) & (d5 <= d6))[..., None], c, q)
        out[i:i + 32] = np.sqrt(((p - q) ** 2).sum(-1)).min(axis=1)
    return out


def segment_distances(points: np.ndarray, segs: np.ndarray) -> np.ndarray:
    """For each point, its distance to the nearest segment ((n, 2, 3))."""
    a, b = segs[:, 0], segs[:, 1]
    ab = b - a
    ll = np.maximum((ab * ab).sum(-1), 1e-18)
    out = np.empty(len(points))
    for i in range(0, len(points), 256):
        p = points[i:i + 256, None, :]
        t = np.clip(((p - a) * ab).sum(-1) / ll, 0, 1)
        q = a + ab * t[..., None]
        out[i:i + 256] = np.sqrt(((p - q) ** 2).sum(-1)).min(axis=1)
    return out


def hull_2d(points: np.ndarray) -> np.ndarray:
    """The convex hull of 2D points, counter-clockwise (monotone chain). From
    v1's checks.py."""
    pts = np.unique(np.round(points, 6), axis=0)
    if len(pts) < 3:
        return pts

    def half(seq):
        out: list = []
        for p in seq:
            while len(out) >= 2 and (out[-1] - out[-2])[0] * (p - out[-2])[1] - (out[-1] - out[-2])[1] * (p - out[-2])[0] <= 0:
                out.pop()
            out.append(p)
        return out[:-1]

    return np.array(half(pts) + half(pts[::-1]))


def bed_fit(points: np.ndarray, up) -> tuple[float, float, float] | None:
    """The part's size as printed, (width, depth, height), turned about the
    vertical to a footprint that fits the bed, or None if no turn fits. From
    v1's checks.py: the turns that lay each hull edge along x, and every
    0.05° between."""
    u = np.asarray(up, dtype=float) / np.linalg.norm(up)
    e1 = np.cross(u, (1, 0, 0) if abs(u[0]) < 0.9 else (0, 1, 0))
    e1 /= np.linalg.norm(e1)
    e2 = np.cross(u, e1)
    height = np.ptp(points @ u)
    if height > BED + 1e-6:
        return None
    hull = hull_2d(np.stack([points @ e1, points @ e2], axis=1))
    edges = np.diff(np.vstack([hull, hull[:1]]), axis=0)
    angles = np.concatenate([np.arctan2(edges[:, 1], edges[:, 0]) % (math.pi / 2),
                             np.radians(np.arange(0, 90, 0.05))])
    for a in angles:
        rot = hull @ np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])
        w, d = np.ptp(rot[:, 0]), np.ptp(rot[:, 1])
        if w <= BED + 1e-6 and d <= BED + 1e-6:
            return w, d, height
    return None


def triangle_regions(tris: np.ndarray, picked: np.ndarray) -> list[np.ndarray]:
    """The picked triangles grouped into regions joined along shared edges."""
    idx = np.flatnonzero(picked)
    if len(idx) == 0:
        return []
    keys = np.round(tris[idx], 5)
    edge_owner: dict = {}
    parent = list(range(len(idx)))

    def find(i):
        while parent[i] != i:
            parent[i] = parent[parent[i]]
            i = parent[i]
        return i

    for k, t in enumerate(keys):
        for a, b in ((0, 1), (1, 2), (2, 0)):
            e = tuple(sorted((tuple(t[a]), tuple(t[b]))))
            if e in edge_owner:
                ra, rb = find(k), find(edge_owner[e])
                if ra != rb:
                    parent[ra] = rb
            else:
                edge_owner[e] = k
    groups: dict = {}
    for k in range(len(idx)):
        groups.setdefault(find(k), []).append(idx[k])
    return [np.array(g) for g in groups.values()]


def boundary_segments(tris: np.ndarray) -> np.ndarray:
    """The edges a region's triangles use once: its outline."""
    count: dict = {}
    seg: dict = {}
    for t in tris:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            ka, kb = tuple(np.round(t[a], 5)), tuple(np.round(t[b], 5))
            e = tuple(sorted((ka, kb)))
            count[e] = count.get(e, 0) + 1
            seg[e] = (t[a], t[b])
    return np.array([seg[e] for e, n in count.items() if n == 1]).reshape(-1, 2, 3)


def region_samples(tris: np.ndarray) -> np.ndarray:
    """Points over a region: its vertices, triangle centres and edge middles."""
    return np.concatenate([tris.reshape(-1, 3), tris.mean(axis=1),
                           ((tris + np.roll(tris, -1, axis=1)) / 2).reshape(-1, 3)])


# --------------------------------------------------------------------------- checks


def check_features(design: Design) -> list[str]:
    """Every feature computes: none failed or suppressed. (`run` exits 0
    when a feature fails, so this is checked here.)"""
    failures = []
    for f in design.features:
        if f.get("suppressed"):
            failures.append(f"{f['name']} ({f['uid']}): suppressed")
        elif f.get("status") != "ok":
            failures.append(f"{f['name']} ({f['uid']}): {f.get('status')}: {f.get('error')}")
    return failures


def check_parts(design: Design) -> list[str]:
    """The roles read from the bodies; each printed part one solid (its
    inlays apart), black or orange, with a print bed face; each inlay black
    or orange."""
    failures = list(design.problems)
    for part in design.parts:
        other = sorted({n for n in map(step_name, part.step_solids) if n != part.name})
        if other:
            # A body placed by a move exports as one unnamed solid or
            # compound whatever it holds (task 1.0), so it cannot be counted.
            why = ": placed by a move feature (make it in place)" if other[0] in UNNAMED_STEP_SOLIDS else ""
            failures.append(f"{part.name}: its STEP solid is named {other[0]!r}, not after the body{why}")
        elif len(part.step_solids) != 1:
            failures.append(f"{part.name}: {len(part.step_solids)} solids, not one")
        if part.appearance not in COLOURS:
            failures.append(f"{part.name}: appearance {part.appearance!r}; a printed part is petg-black or petg-orange")
        for inlay in part.inlays:
            if inlay.appearance not in COLOURS:
                failures.append(f"{inlay.name}: appearance {inlay.appearance!r}; an inlay is petg-black or petg-orange")
        bed = part.bed_face or {}
        if not bed.get("face"):
            failures.append(f"{part.name}: no print bed face")
        elif bed.get("error") or part.down is None:
            failures.append(f"{part.name}: print bed face {bed.get('face')}: {bed.get('error') or 'not planar'}")
    return failures


def keep_clear_intervals(a: np.ndarray, b: np.ndarray, p: dict):
    """For each 2D segment a-b, whether it lies wholly in the keep-clear
    region: the disc of KEEP_CLEAR_R joined to the tabs |x| <= TAB_X,
    |y| <= TAB_Y. Exact: the parts of the segment in the disc and in the tab
    rectangle are each one interval of its parameter (both are convex), and
    the segment is in the region when the two intervals cover [0, 1].
    Returns that, and the two intervals clipped to [0, 1] (empty when lo >
    hi)."""
    eps = 1e-6
    r, tx, ty = p["KEEP_CLEAR_R"] + eps, p["KEEP_CLEAR_TAB_X"] + eps, p["KEEP_CLEAR_TAB_Y"] + eps
    d = b - a
    # The disc: |a + t d|^2 <= r^2.
    qa = (d * d).sum(1)
    qb = 2 * (a * d).sum(1)
    qc = (a * a).sum(1) - r * r
    disc = qb * qb - 4 * qa * qc
    with np.errstate(divide="ignore", invalid="ignore"):
        root = np.sqrt(np.maximum(disc, 0))
        d_lo = np.where(qa > 1e-18, (-qb - root) / (2 * qa), np.where(qc <= 0, -np.inf, np.inf))
        d_hi = np.where(qa > 1e-18, (-qb + root) / (2 * qa), np.where(qc <= 0, np.inf, -np.inf))
    d_lo = np.where((qa > 1e-18) & (disc < 0), np.inf, d_lo)
    d_hi = np.where((qa > 1e-18) & (disc < 0), -np.inf, d_hi)
    # The tab rectangle: slab clipping on x and y.
    r_lo, r_hi = np.full(len(a), -np.inf), np.full(len(a), np.inf)
    for k, half in ((0, tx), (1, ty)):
        dk, ak = d[:, k], a[:, k]
        moving = np.abs(dk) > 1e-18
        with np.errstate(divide="ignore", invalid="ignore"):
            t1 = np.where(moving, (-half - ak) / dk, -np.inf)
            t2 = np.where(moving, (half - ak) / dk, np.inf)
        lo, hi = np.minimum(t1, t2), np.maximum(t1, t2)
        outside = ~moving & (np.abs(ak) > half)
        lo = np.where(outside, np.inf, lo)
        hi = np.where(outside, -np.inf, hi)
        r_lo, r_hi = np.maximum(r_lo, lo), np.minimum(r_hi, hi)
    d_lo, d_hi = np.maximum(d_lo, 0), np.minimum(d_hi, 1)
    r_lo, r_hi = np.maximum(r_lo, 0), np.minimum(r_hi, 1)
    d_ok, r_ok = d_lo <= d_hi, r_lo <= r_hi
    whole_d = d_ok & (d_lo <= eps) & (d_hi >= 1 - eps)
    whole_r = r_ok & (r_lo <= eps) & (r_hi >= 1 - eps)
    joined = (d_ok & r_ok & (np.maximum(d_lo, r_lo) <= np.minimum(d_hi, r_hi) + eps)
              & (np.minimum(d_lo, r_lo) <= eps) & (np.maximum(d_hi, r_hi) >= 1 - eps))
    return whole_d | whole_r | joined, (d_lo, d_hi), (r_lo, r_hi)


def keep_clear_failures(label: str, points: np.ndarray, edges: np.ndarray, p: dict) -> list[str]:
    """A mesh (its vertices and edges) from the frame floor up within the
    keep-clear radius or the front and rear tabs; none below the floor. The
    region is not convex, so its edges are tested, not only its vertices: an
    edge between two vertices inside it can leave it. A triangle whose edges
    lie in the region lies in it (the region has no holes)."""
    failures = []
    r, tx, ty, floor = p["KEEP_CLEAR_R"], p["KEEP_CLEAR_TAB_X"], p["KEEP_CLEAR_TAB_Y"], p["FRAME_FLOOR_Z"]
    a, b = points[edges[:, 0], :2], points[edges[:, 1], :2]
    covered, (d_lo, d_hi), (r_lo, r_hi) = keep_clear_intervals(a, b, p)
    out = np.flatnonzero(~covered)
    if len(out):
        # For the message, the point deepest outside the region (the lesser
        # of its distances past the disc and past the tabs) among a bounded
        # set: on at most KEEP_CLEAR_REPORT_EDGES of the edges that leave it,
        # each edge's ends, the middles between its intervals' ends (one of
        # which lies in each gap the intervals leave) and a few samples.
        if len(out) > KEEP_CLEAR_REPORT_EDGES:
            # The edges whose farther end lies farthest out first.
            far = np.maximum(np.hypot(*a[out].T), np.hypot(*b[out].T))
            out = out[np.argsort(-far)[:KEEP_CLEAR_REPORT_EDGES]]
        ends = np.stack([d_lo[out], d_hi[out], r_lo[out], r_hi[out]], axis=1)
        ends = np.sort(np.clip(np.nan_to_num(ends, posinf=1, neginf=0), 0, 1), axis=1)
        knots = np.concatenate([np.zeros((len(out), 1)), ends, np.ones((len(out), 1))], axis=1)
        t = np.concatenate([knots, (knots[:, 1:] + knots[:, :-1]) / 2,
                            np.broadcast_to(np.linspace(0, 1, 17), (len(out), 17))], axis=1)
        pts = (a[out][:, None, :] + (b[out] - a[out])[:, None, :] * t[:, :, None]).reshape(-1, 2)
        depth = np.minimum(np.hypot(pts[:, 0], pts[:, 1]) - r,
                           np.maximum(np.abs(pts[:, 0]) - tx, np.abs(pts[:, 1]) - ty))
        worst = pts[np.argmax(depth)]
        failures.append(f"{label}: reaches r {np.hypot(*worst):.2f} at ({worst[0]:.1f}, {worst[1]:.1f}), "
                        f"{max(depth.max(), 0):.2f} mm outside the legs' keep-clear region (r {r}, tabs |x| <= {tx}, "
                        f"|y| <= {ty})")
    low = points[:, 2].min()
    if low < floor - 1e-6:
        failures.append(f"{label}: reaches z {low:.2f}, below the frame floor at z {floor}")
    return failures


def points_and_edges(meshes: list[trimesh.Trimesh]) -> tuple[np.ndarray, np.ndarray]:
    """The meshes' vertices together, and their edges as index pairs into them."""
    points, edges, base = [], [], 0
    for m in meshes:
        points.append(np.asarray(m.vertices))
        edges.append(np.asarray(m.edges_unique) + base)
        base += len(m.vertices)
    return np.concatenate(points), np.concatenate(edges)


def check_fit(design: Design) -> list[str]:
    """The keep-clear region and the frame floor for every printed copy and
    held part; each part with its inlays fits the bed as printed."""
    if not design.parts and not design.held:
        return []
    p = {k: v["value"] for k, v in design.parameters.items()}
    failures = []
    for part in design.parts:
        local, edges = points_and_edges([part.mesh] + [i.mesh for i in part.inlays])
        base = np.linalg.inv(part.first.transform)
        for i, c in enumerate(part.copies):
            placed = (c.transform @ base @ np.c_[local, np.ones(len(local))].T).T[:, :3]
            label = part.name if i == 0 else f"{part.name} copy {i + 1}"
            failures += keep_clear_failures(label, placed, edges, p)
        if part.down is not None and bed_fit(local, -part.down) is None:
            failures.append(f"{part.name}: does not fit the {BED:.0f} mm bed as printed")
    for name, mesh in design.held.items():
        failures += keep_clear_failures(name, *points_and_edges([mesh]), p)
    return failures


def check_cover_budget(design: Design) -> list[str]:
    """Every held part and every route box lies inside the cover's planned
    inside: |x| and |y| at most INNER_X, |x| + |y| at most INNER_DIAG (the
    octagon inside the cover's walls; design.md, "Feasibility first: a
    footprint budget"), and, when the design names it, its top at most
    LID_UNDER_Z - FIT (the lid's underside, with the same clearance as
    INNER_X and INNER_DIAG). Run when the design names the plan (the
    footprint study and later)."""
    p = {k: v["value"] for k, v in design.parameters.items()}
    if "INNER_X" not in p or "INNER_DIAG" not in p:
        return []
    failures = []
    routes = {n: m for n, m in design.zone_meshes.items() if n.startswith(ROUTE_PREFIX)}
    for name, mesh in sorted({**design.held, **routes}.items()):
        v = np.asarray(mesh.vertices)
        xy = np.abs(v[:, :2])
        side = float(xy.max())
        diag = float(xy.sum(axis=1).max())
        if side > p["INNER_X"] + MESH_TOL or diag > p["INNER_DIAG"] + MESH_TOL:
            failures.append(f"{name}: reaches |x| or |y| {side:.2f} and |x| + |y| {diag:.2f}, outside the cover's "
                            f"inside (INNER_X {p['INNER_X']:.2f}, INNER_DIAG {p['INNER_DIAG']:.2f})")
        top = float(v[:, 2].max())
        if "LID_UNDER_Z" in p and top > p["LID_UNDER_Z"] - p.get("FIT", 0.0) + MESH_TOL:
            failures.append(f"{name}: its top at z {top:.2f} is above the lid's underside less FIT "
                            f"({p['LID_UNDER_Z'] - p.get('FIT', 0.0):.2f})")
    return failures


def check_plug(design: Design) -> list[str]:
    """The battery's mated plug and its lead's first bend inside the legs'
    keep-clear region: with the inlet held, its plug zone must exist, lie in
    line with the inlet (its centre within PLUG_COAXIAL_TOL of the inlet's
    across the plug's axis), start at the inlet's mating face, reach at least
    XT60_PLUG_LENGTH + WIRE_12AWG_BEND_R + WIRE_12AWG_OD beyond it (the bend's
    outer side, the lead turning up or down), and lie in the region (every
    edge tested, as for the parts). The plug's axis is the horizontal axis,
    x or y, along which the zone's centre lies farthest from the inlet's: the
    panel stands on a wall square to x or y."""
    if INLET not in design.held:
        return []
    zone = design.zone_meshes.get(PLUG_ZONE)
    if zone is None:
        return [f"{INLET}: no {PLUG_ZONE} body reserves the mated plug and its bend"]
    p = {k: v["value"] for k, v in design.parameters.items()}
    for k in ("XT60_PLUG_LENGTH", "WIRE_12AWG_BEND_R", "WIRE_12AWG_OD"):
        if k not in p:
            return [f"{PLUG_ZONE}: the design has no parameter {k}"]
    need = p["XT60_PLUG_LENGTH"] + p["WIRE_12AWG_BEND_R"] + p["WIRE_12AWG_OD"]
    inlet = np.asarray(design.held[INLET].vertices)
    zv = np.asarray(zone.vertices)
    c_inlet = (inlet.min(axis=0) + inlet.max(axis=0)) / 2
    c_zone = (zv.min(axis=0) + zv.max(axis=0)) / 2
    off = c_zone - c_inlet
    k = int(np.argmax(np.abs(off[:2])))
    if abs(off[k]) < 1e-9:
        return [f"{PLUG_ZONE}: centred on the inlet; it must lie outside its mating face"]
    axis = np.zeros(3)
    axis[k] = np.sign(off[k])
    failures = []
    for j in (1 - k, 2):
        if abs(off[j]) > PLUG_COAXIAL_TOL:
            failures.append(f"{PLUG_ZONE}: its centre lies {abs(off[j]):.2f} mm off the inlet's in {'xyz'[j]}; the "
                            f"mated plug is in line with the inlet (within {PLUG_COAXIAL_TOL})")
    face = float((inlet @ axis).max())
    start, end = float((zv @ axis).min()), float((zv @ axis).max())
    if start > face + MESH_TOL:
        failures.append(f"{PLUG_ZONE}: starts {start - face:.2f} mm beyond the inlet's mating face; it must start there")
    if end - face < need - MESH_TOL:
        failures.append(f"{PLUG_ZONE}: reaches {end - face:.2f} mm beyond the inlet's mating face, less than "
                        f"XT60_PLUG_LENGTH + WIRE_12AWG_BEND_R + WIRE_12AWG_OD ({need:.2f})")
    failures += keep_clear_failures(PLUG_ZONE, *points_and_edges([zone]), p)
    return failures


def role(name: str, design: Design) -> str:
    if name.startswith("zone/"):
        return "zone"
    if name.startswith("held/"):
        return "held"
    if name.startswith("terminal/"):
        return "terminal"
    return "printed"


def check_overlaps(design: Design) -> list[str]:
    """No two printed copies, inlays or held parts share volume, and none
    enters a reserved zone (a route, an air channel, a clear space), except
    where `overlap_allowed` says the zone is that body's own."""
    failures = []
    for pair in design.pairs:
        a, b = pair["names"]
        ra, rb = role(a, design), role(b, design)
        if "terminal" in (ra, rb) or (ra == rb == "zone"):
            continue
        where = pair.get("occurrence_names") or ["", ""]
        la = f"{a} ({where[0]})" if where[0] else a
        lb = f"{b} ({where[1]})" if where[1] else b
        if rb == "zone" or ra == "zone":
            if overlap_allowed(a if rb == "zone" else b, b if rb == "zone" else a):
                continue
            body, zone = (la, b) if rb == "zone" else (lb, a)
            failures.append(f"{body} enters {zone} ({pair['volume']:.2f} mm³)")
        else:
            failures.append(f"{la} and {lb} overlap ({pair['volume']:.2f} mm³)")
    return failures


def overhang_failures(name: str, meshes: list[trimesh.Trimesh], down) -> list[str]:
    """Downward faces steeper than OVERHANG_DEG with the part printed on its
    bed face. A planar region passes on the bed, where it lies on another of
    the part's bodies (an inlay on its pocket's floor), or when it is at
    most BRIDGE wide and no point of it lies more than BRIDGE from where it
    hangs from material (a bridge or a short ledge; not an arm held at one
    end). A curved one never passes (a round horizontal hole needs a
    teardrop). v1's rule, on the check meshes' triangles."""
    d = np.asarray(down, dtype=float) / np.linalg.norm(down)
    all_tris = [m.triangles for m in meshes]
    bed = max(float((m.vertices @ d).max()) for m in meshes)
    failures = []
    for k, mesh in enumerate(meshes):
        tris = all_tris[k]
        normals = mesh.face_normals
        steep = normals @ d > COS_OVERHANG + 1e-3
        on_bed = (np.abs(tris @ d - bed) < ON_BED).all(axis=1)
        steep &= ~on_bed
        others = [t for j, t in enumerate(all_tris) if j != k]
        if steep.any() and others:
            centres = tris[steep].mean(axis=1)
            lies_on = point_triangle_distances(centres, np.concatenate(others)) < ON_FACE
            steep[np.flatnonzero(steep)[lies_on]] = False
        for region in triangle_regions(tris, steep):
            rt = tris[region]
            p0 = rt.mean(axis=(0, 1))
            rn = normals[region]
            planar = (rn @ rn[0] > 1 - 1e-6).all() and np.abs((rt.reshape(-1, 3) - rt[0, 0]) @ rn[0]).max() < 1e-4
            if not planar:
                failures.append(f"{name}: a curved face looks down more steeply than {OVERHANG_DEG:.0f}° near "
                                f"{fmt(p0)} (a horizontal hole needs a teardrop)")
                continue
            outline = boundary_segments(rt)
            samples = region_samples(rt)
            width = 2 * float(segment_distances(samples, outline).max()) if len(outline) else 0.0
            if width > BRIDGE + 1e-3:
                failures.append(f"{name}: a downward face {width:.1f} mm wide near {fmt(p0)} needs support")
                continue
            anchors = []
            rest = np.concatenate([np.delete(tris, region, axis=0)] + others)
            for a, b in outline:
                n = max(2, int(np.linalg.norm(b - a) / ANCHOR_STEP) + 1)
                pts = a + np.outer(np.linspace(0, 1, n), b - a)
                held = point_triangle_distances(pts + d * ANCHOR_PROBE, rest) < ANCHOR_REACH
                anchors.append(pts[held])
            anchors = np.concatenate(anchors) if anchors else np.zeros((0, 3))
            reach = (float(np.sqrt(((samples[:, None] - anchors[None]) ** 2).sum(-1)).min(axis=1).max())
                     if len(anchors) else math.inf)
            if reach > BRIDGE + 1e-3:
                failures.append(f"{name}: a downward face near {fmt(p0)} reaches {reach:.1f} mm from what it "
                                f"hangs from (at most {BRIDGE}): a cantilever, not a bridge")
    return failures


def check_overhangs(design: Design) -> list[str]:
    """No face needs support in its part's print orientation."""
    failures = []
    for part in design.parts:
        if part.down is not None:
            failures += overhang_failures(part.name, [part.mesh] + [i.mesh for i in part.inlays], part.down)
    return failures


def insert_positions(p: dict) -> list[tuple[float, float]]:
    """The frame top's eight insert positions, mirrored about both axes."""
    out = []
    for kind in ("RING", "FLOOR"):
        x, y = p[f"FRAME_{kind}_INSERT_X"], p[f"FRAME_{kind}_INSERT_Y"]
        out += [(x, y), (-x, y), (x, -y), (-x, -y)]
    return out


def deck_insert_failures(name: str, mesh: trimesh.Trimesh, positions) -> list[str]:
    """A clear M3 hole through the deck at each insert position (vertical
    rays inside the hole's radius meet nothing), with material round it for
    the screw head (rays through the seat ring meet the deck)."""
    failures = []
    tris = mesh.triangles
    z0 = mesh.bounds[0][2] - 1
    r = M3_CLEARANCE_D / 2
    ring = np.linspace(0, 2 * math.pi, 16, endpoint=False)
    for x, y in positions:
        pts = [(x, y)] + [(x + rr * math.cos(a), y + rr * math.sin(a)) for rr in (r / 2, r - 0.05) for a in ring]
        origins = np.array([(px, py, z0) for px, py in pts])
        blocked = ray_hits(origins, (0, 0, 1), tris)
        if blocked.any():
            failures.append(f"{name}: no clear M3 hole at insert ({x:.2f}, {y:.2f}) "
                            f"({int(blocked.sum())} of {len(pts)} rays inside Ø{M3_CLEARANCE_D} blocked)")
            continue
        seat_r = (r + 0.05 + SCREW_SEAT_R) / 2
        seat = np.array([(x + seat_r * math.cos(a), y + seat_r * math.sin(a), z0) for a in ring])
        if ray_hits(seat, (0, 0, 1), tris).sum() < len(ring) / 2:
            failures.append(f"{name}: too little material round the hole at insert ({x:.2f}, {y:.2f}) for the screw head")
    return failures


def check_deck_inserts(design: Design) -> list[str]:
    """The deck fastens to the frame top's eight inserts."""
    if not design.parts:
        return []
    decks = [p for p in design.parts if p.name == "deck"]
    if not decks:
        return ["no part named 'deck': nothing fastens to the frame's inserts"]
    p = {k: v["value"] for k, v in design.parameters.items()}
    return deck_insert_failures("deck", decks[0].mesh, insert_positions(p))


# The deck's four floor screws are driven once the deck is on the frame,
# after the part of its power end that is screwed from under it is built off
# the robot (README, "Assembly order", steps 5 and 6): these parts are on the
# deck by then, so each floor screw's head and screwdriver must clear them.
# The power panel, the fuse and the inlet clamp go on after the deck is
# screwed down, because the inlet stands over the rear-left floor screw.
# Source: the README's assembly order; task 11.1's review (the inlet clamp,
# then screwed from under the deck, over the rear-left floor screw).
BEFORE_DECK_PARTS = ("buck-shelf",)
BEFORE_DECK_HELD = ("held/servo-converter", "held/buck", "held/schottky")
# The floor screws are M3 x 10 (README, "Hardware"): taken out, the head
# rises this far above its seat before the thread leaves the insert.
FLOOR_SCREW_LENGTH = 10.0


def tris_in_column(tris: np.ndarray, x: float, y: float, r: float, z0: float, z1: float) -> int:
    """How many triangles enter the vertical cylinder of radius r about
    (x, y) between z0 and z1, exactly: each triangle is clipped to the slab
    z0..z1 and its plan compared with the axis (inside it, or nearer than r
    to one of its edges)."""
    count = 0
    for tri in tris_near(tris, np.array([[x - r, y - r, z0], [x + r, y + r, z1]]), pad=0.0):
        poly = [tuple(v) for v in tri]
        for bound, keep in ((z0, lambda z: z >= z0), (z1, lambda z: z <= z1)):
            out = []
            for i, p in enumerate(poly):
                q = poly[(i + 1) % len(poly)]
                if keep(p[2]):
                    out.append(p)
                if keep(p[2]) != keep(q[2]):
                    t = (bound - p[2]) / (q[2] - p[2])
                    out.append(tuple(p[k] + t * (q[k] - p[k]) for k in range(3)))
            poly = out
            if not poly:
                break
        if not poly:
            continue
        pts = np.array([(p[0] - x, p[1] - y) for p in poly])
        n = len(pts)
        edges = [(pts[i], pts[(i + 1) % n]) for i in range(n)]
        near = min(float(np.linalg.norm(a if (d := b - a) @ d < 1e-18 else a + np.clip(-(a @ d) / (d @ d), 0, 1) * d))
                   for a, b in edges)
        cross = [a[0] * b[1] - a[1] * b[0] for a, b in edges]
        area = sum(cross)
        inside = abs(area) > 1e-12 and all(c * area >= -1e-12 for c in cross)
        if inside or near <= r:
            count += 1
    return count


def inside_closed(tris: np.ndarray, point) -> bool:
    """Whether a point lies inside the closed mesh `tris` makes: a ray up
    from it crosses its faces an odd number of times (Möller–Trumbore, every
    crossing counted, not only the first). Hits at the same distance are one
    crossing, so a ray through an edge or a vertex that faces share is not
    counted twice. One mesh at a time: the parity of several overlapping
    meshes is not their union (`floor_screw_failures` asks each)."""
    if len(tris) == 0:
        return False
    o, d = np.asarray(point, dtype=float), np.array([0.0, 0.0, 1.0])
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    p = np.cross(d, e2)
    det = np.einsum("ij,ij->i", e1, p)
    ok = np.abs(det) > 1e-12
    inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
    t0 = o - v0
    u = np.einsum("ij,ij->i", t0, p) * inv
    q = np.cross(t0, e1)
    v = (q @ d) * inv
    t = np.einsum("ij,ij->i", e2, q) * inv
    eps = 1e-9
    hit = ok & (u >= -eps) & (v >= -eps) & (u + v <= 1 + eps) & (t > 0)
    return bool(len(np.unique(np.round(t[hit], 6))) % 2)


def floor_screw_failures(deck: trimesh.Trimesh, blockers: np.ndarray, positions,
                         solids: list[np.ndarray] | None = None) -> list[str]:
    """At each floor insert, the screw's head (a BUTTON_HEAD_D cylinder from
    its seat in the deck, FLOOR_SCREW_LENGTH + BUTTON_HEAD_K tall) and its
    screwdriver (a SCREW_PATH_D cylinder from the seat up, without end) meet
    none of `blockers`, tested exactly (`tris_in_column`), not by sampled
    rays, and inside none of `solids` (the blockers' closed meshes, each on
    its own; by default `blockers` as one). The seat is where rays down
    between the hole's and the head's radii first meet the deck."""
    failures = []
    solids = [blockers] if solids is None else solids
    deck_tris = deck.triangles
    top = float(max(deck.bounds[1][2], blockers[:, :, 2].max() if len(blockers) else 0.0)) + 1.0
    ring = np.linspace(0, 2 * math.pi, 24, endpoint=False)
    r_seat = (M3_CLEARANCE_D / 2 + BUTTON_HEAD_D / 2) / 2
    for x, y in positions:
        down = np.array([(x + r_seat * math.cos(a), y + r_seat * math.sin(a), top) for a in ring])
        t = ray_first(down, (0, 0, -1), deck_tris)
        if not np.isfinite(t).all():
            failures.append(f"deck: no seat for the floor screw at ({x:.2f}, {y:.2f})")
            continue
        seat = top - float(t.max())
        head = FLOOR_SCREW_LENGTH + BUTTON_HEAD_K
        for r, reach, what in ((SCREW_PATH_D / 2, top - seat, "screwdriver"), (BUTTON_HEAD_D / 2, head, "head")):
            n = tris_in_column(blockers, x, y, r, seat + 0.01, seat + reach)
            # A part enclosing the whole column has no face in it.
            n += sum(inside_closed(m, (x, y, seat + 0.01)) for m in solids)
            if n:
                failures.append(f"deck: the floor screw at ({x:.2f}, {y:.2f}): its {what} meets a part fitted "
                                f"before the deck is screwed down ({n} triangles)")
    return failures


def check_floor_screws(design: Design) -> list[str]:
    """The floor screws against what is on the deck when they are driven."""
    deck = part_named(design, "deck")
    if deck is None:
        return []
    tris = [m for p in design.parts if p.name in BEFORE_DECK_PARTS for m in placed_meshes(p)]
    tris += [design.held[n].triangles for n in BEFORE_DECK_HELD if n in design.held]
    if not tris:
        return []
    p = params_of(design)
    floor = [(p["FRAME_FLOOR_INSERT_X"] * sx, p["FRAME_FLOOR_INSERT_Y"] * sy) for sx in (1, -1) for sy in (1, -1)]
    return floor_screw_failures(deck.mesh, np.concatenate(tris), floor, solids=tris)


# --------------------------------------------------------------------------- task group 4: the new checks
#
# The names below are the conventions these checks read (design.md, "The new
# checks (task group 4)"). A check runs when the bodies it reads are in the
# design, so the footprint study, which has none of them yet, passes.


# A direction no mesh edge of an axis-aligned design lies along, for the
# inside tests by counting crossings (chosen).
SKEW = np.array([0.3141, 0.5, 0.8072]) / np.linalg.norm([0.3141, 0.5, 0.8072])


def ray_ts(origins: np.ndarray, dirs, tris: np.ndarray) -> list[np.ndarray]:
    """For each origin, the parameters t > 0 along its direction (one for
    all, or one per origin; t in units of that vector) at which it crosses a
    triangle, sorted, near-equal ones (a shared edge) merged."""
    origins = np.asarray(origins, dtype=float).reshape(-1, 3)
    dirs = np.broadcast_to(np.asarray(dirs, dtype=float), origins.shape)
    out = [np.zeros(0) for _ in range(len(origins))]
    if len(tris) == 0 or len(origins) == 0:
        return out
    v0, e1, e2 = tris[:, 0], tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0]
    step = max(1, min(64, 2_000_000 // max(1, len(tris))))
    for i in range(0, len(origins), step):
        o, d = origins[i:i + step, None, :], dirs[i:i + step, None, :]
        p = np.cross(d, e2[None])
        det = np.einsum("nij,ij->ni", p, e1)
        ok = np.abs(det) > 1e-12
        inv = np.where(ok, 1.0 / np.where(ok, det, 1.0), 0.0)
        s = o - v0[None]
        u = np.einsum("nij,nij->ni", s, p) * inv
        q = np.cross(s, e1[None])
        v = np.einsum("nij,nij->ni", np.broadcast_to(d, q.shape), q) * inv
        t = np.einsum("ij,nij->ni", e2, q) * inv
        hit = ok & (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9) & (t > 1e-9)
        for k in range(hit.shape[0]):
            ts = np.sort(t[k][hit[k]])
            if len(ts) > 1:
                ts = ts[np.concatenate([[True], np.diff(ts) > 1e-7])]
            out[i + k] = ts
    return out


def ray_first(origins: np.ndarray, dirs, tris: np.ndarray) -> np.ndarray:
    """For each origin, the first t at which it meets a triangle (inf: none)."""
    return np.array([ts[0] if len(ts) else math.inf for ts in ray_ts(origins, dirs, tris)])


def inside_mesh(points: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """For each point, whether it lies inside the closed mesh (an odd number
    of crossings along SKEW)."""
    return np.array([len(ts) % 2 == 1 for ts in ray_ts(points, SKEW, tris)], dtype=bool)


def segments_cross(a: np.ndarray, b: np.ndarray, tris: np.ndarray) -> np.ndarray:
    """For each segment a-b, whether it crosses a triangle strictly between its ends."""
    return np.array([bool(((ts > 1e-6) & (ts < 1 - 1e-6)).any()) for ts in ray_ts(a, b - a, tris)], dtype=bool)


def tris_near(tris: np.ndarray, box: np.ndarray, pad: float = 1e-3) -> np.ndarray:
    """The triangles whose bounding boxes meet the box (two corners), grown by pad."""
    if len(tris) == 0:
        return tris
    lo, hi = tris.min(axis=1), tris.max(axis=1)
    keep = ((hi >= box[0] - pad) & (lo <= box[1] + pad)).all(axis=1)
    return tris[keep]


def meshes_overlap(ta: np.ndarray, tb: np.ndarray) -> bool:
    """Whether two closed meshes (their triangles) share volume: an edge of
    one crosses a face of the other, or one lies inside the other."""
    if len(ta) == 0 or len(tb) == 0:
        return False
    box = np.array([np.maximum(ta.min(axis=(0, 1)), tb.min(axis=(0, 1))),
                    np.minimum(ta.max(axis=(0, 1)), tb.max(axis=(0, 1)))])
    if (box[0] > box[1]).any():
        return False
    na, nb = tris_near(ta, box), tris_near(tb, box)

    def edges_cross(t, other):
        if len(t) == 0 or len(other) == 0:
            return False
        a = np.concatenate([t[:, 0], t[:, 1], t[:, 2]])
        b = np.concatenate([t[:, 1], t[:, 2], t[:, 0]])
        return bool(segments_cross(a, b, other).any())

    if edges_cross(na, tb) or edges_cross(nb, ta):
        return True
    return bool(inside_mesh(ta[:1, 0], tb)[0] or inside_mesh(tb[:1, 0], ta)[0])


def params_of(design: Design) -> dict:
    return {k: v["value"] for k, v in design.parameters.items()}


def part_named(design: Design, name: str) -> Part | None:
    return next((p for p in design.parts if p.name == name), None)


def placed_meshes(part: Part) -> list[np.ndarray]:
    """The triangles of each copy of a part, where its copies stand."""
    base = np.linalg.inv(part.first.transform)
    tris = part.mesh.triangles
    flat = np.c_[tris.reshape(-1, 3), np.ones(tris.shape[0] * 3)]
    return [((c.transform @ base @ flat.T).T[:, :3]).reshape(-1, 3, 3) for c in part.copies]


def part_tris(part: Part) -> np.ndarray:
    """The part's first copy with its inlays: the material its faces show."""
    return np.concatenate([part.mesh.triangles] + [i.mesh.triangles for i in part.inlays])


def bounds_overlap(a: np.ndarray, b: np.ndarray, tol: float = 1e-3) -> bool:
    """Two boxes (two corners each) share volume (more than a touch)."""
    return bool((np.minimum(a[1], b[1]) - np.maximum(a[0], b[0]) > tol).all())


def bounds_touch(a: np.ndarray, b: np.ndarray, tol: float = MESH_TOL) -> bool:
    return bool((np.minimum(a[1], b[1]) - np.maximum(a[0], b[0]) >= -tol).all())


def axis_frame(n: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """Two unit vectors square to n and to each other."""
    n = n / np.linalg.norm(n)
    e1 = np.cross(n, (1, 0, 0) if abs(n[0]) < 0.9 else (0, 1, 0))
    e1 /= np.linalg.norm(e1)
    return e1, np.cross(n, e1)


# ----------------------------------------------------------------- the power panel (task 4.1)

# The power panel and the bodies its checks read. Source: design.md, "Power
# panel" and "The new checks (task group 4)".
PANEL = "power-panel"
CLAMP = "inlet-clamp"
SWITCH = "held/kcd4-switch"
CUTOUT_ZONE = "zone/kcd4-cutout"
CLEAR_ZONE = "zone/kcd4-clear"
# The clip wall is KCD4_CLIP_GRIP within this. Source: design.md, "Checks:
# what changes" (1.0 ± 0.05 mm).
CLIP_WALL_TOL = 0.05
# The clip wall is measured this far outside the cut-out's edges, between 10
# and 90 % of each edge's length (clear of its corners). Source: chosen,
# inside any pocket round the cut-out.
CLIP_BAND = 0.5
# The back pocket may thin the wall (to the clip wall, no thinner) only this
# far round the cut-out; beyond it the panel keeps WALL. Source: chosen, the
# KCD4's clips and their lead-in.
POCKET_REACH = 5.0
# The panel's wall is sampled on a grid this fine across its face. Source: chosen.
PANEL_GRID = 1.0
# The clamp crosses each inlet wire within this of the inlet's tails.
# Source: design.md, "Power panel".
CLAMP_FROM_TAILS = 15.0
# The clamp presses on the wire through a pad at most this thick: its gap
# to the wire's route. Source: chosen (rubber or heat-shrink).
CLAMP_PAD = 2.0
# A held part that carries an inlet wire on from the end of its route, in
# line with it: the clamp may grip it there instead of the wire. The inline
# fuse holder's lead is soldered to the + tail, so within CLAMP_FROM_TAILS of
# the tails the + conductor is the holder's body. Source: design.md, "Power
# panel (task group 6): built".
CLAMP_CARRIERS = {"inlet-pos-to-fuse": "held/fuse"}
# A flat plate pressed on the panel, tilted up to GUARD_TILT from square to
# it in GUARD_STEP steps all round, meets the guard or a bumper at least
# GUARD_MARGIN before the rocker. Source: chosen (spec: "Knock on the power
# panel").
GUARD_TILT = 60.0
GUARD_STEP = 15.0
GUARD_MARGIN = 0.5
# A straight edge (a ruler's edge, EDGE_W wide) pressed on the panel along
# EDGE_TILTS from square to it, turned every EDGE_STEP about the press
# direction and moved across the rocker in EDGE_W / 2 steps, also meets the
# guard or a bumper GUARD_MARGIN before the rocker. Source: chosen (spec:
# "a flat surface or a straight edge pressed against the panel cannot
# switch it").
EDGE_W = 1.0
EDGE_TILTS = (0.0, 30.0)
EDGE_STEP = 15.0


def box_edges(b: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    """The 12 edges of a box (two corners) as segment ends."""
    c = np.array([[b[i][0], b[j][1], b[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    pairs = [(a, b_) for a in range(8) for b_ in range(a + 1, 8) if bin(a ^ b_).count("1") == 1]
    return c[[q[0] for q in pairs]], c[[q[1] for q in pairs]]


def slab_minima(a: np.ndarray, b: np.ndarray, d: np.ndarray, w: np.ndarray, offsets: np.ndarray,
                half: float) -> np.ndarray:
    """For segments a-b (a mesh's edges) and slabs |p.w - o| <= half, the
    least p.d over the segments' parts inside each slab (inf: none). Exact
    for the surface the edges bound when the least lies on an edge or at a
    slab's face (a linear function's least over a polygon cut by the slab)."""
    wa, wb, da, db = a @ w, b @ w, a @ d, b @ d
    out = np.full(len(offsets), np.inf)
    for i, o in enumerate(offsets):
        lo, hi = o - half, o + half
        vals = [np.where((wa >= lo) & (wa <= hi), da, np.inf), np.where((wb >= lo) & (wb <= hi), db, np.inf)]
        with np.errstate(divide="ignore", invalid="ignore"):
            for c in (lo, hi):
                t = (c - wa) / (wb - wa)
                ok = (t >= 0) & (t <= 1) & np.isfinite(t)
                vals.append(np.where(ok, da + t * (db - da), np.inf))
        out[i] = min(float(v.min()) for v in vals) if len(wa) else np.inf
    return out


def material_runs(origins: np.ndarray, d, meshes: list[np.ndarray]) -> list[list[tuple[float, float]]]:
    """For each origin, the runs of material (entry, exit) along d through
    the closed meshes, each mesh's crossings paired on their own (an inlay's
    face and its pocket's floor are coplanar, so crossings of several meshes
    together cannot be paired), then runs that touch merged (a part and its
    inlay). A ray with an odd count through a mesh (along an edge) takes
    nothing from that mesh."""
    per = [ray_ts(origins, d, t) for t in meshes]
    out = []
    for i in range(len(origins)):
        spans = sorted((a, b) for ts in per for a, b in zip(ts[i][0::2], ts[i][1::2]) if len(ts[i]) % 2 == 0)
        runs: list[list[float]] = []
        for a, b in spans:
            if runs and a - runs[-1][1] < 1e-4:
                runs[-1][1] = max(runs[-1][1], b)
            else:
                runs.append([a, b])
        out.append([(a, b) for a, b in runs])
    return out


def check_power_panel(design: Design) -> list[str]:
    """The panel's walls (KCD4_CLIP_GRIP ± CLIP_WALL_TOL at the cut-out's
    edges, at least that within POCKET_REACH of it, WALL elsewhere), the
    switch's clear space (from the panel's inner face at the cut-out,
    KCD4_CLEAR_DEPTH deep, over the cut-out) and the guard (flat plates
    meet the panel or a bumper first). The inward axis is the horizontal
    axis from the cut-out to the clear space: the panel stands square to x
    or y."""
    panel = part_named(design, PANEL)
    if panel is None:
        return []
    p = params_of(design)
    for k in ("KCD4_CLIP_GRIP", "KCD4_CLEAR_DEPTH", "WALL"):
        if k not in p:
            return [f"{PANEL}: the design has no parameter {k}"]
    cut, clear = design.zone_meshes.get(CUTOUT_ZONE), design.zone_meshes.get(CLEAR_ZONE)
    if cut is None:
        return [f"{PANEL}: no {CUTOUT_ZONE} body declares the KCD4's cut-out"]
    if clear is None:
        return [f"{PANEL}: no {CLEAR_ZONE} body reserves the switch's clear space"]
    cb, kb = np.asarray(cut.bounds), np.asarray(clear.bounds)
    off = kb.mean(axis=0) - cb.mean(axis=0)
    k = int(np.argmax(np.abs(off[:2])))
    sgn = 1.0 if off[k] > 0 else -1.0
    n = np.zeros(3)
    n[k] = sgn
    j1, j2 = [i for i in range(3) if i != k]
    meshes = [panel.mesh.triangles] + [i.mesh.triangles for i in panel.inlays]
    verts = np.concatenate([m.reshape(-1, 3) for m in meshes])
    start = (verts[:, k].min() - 5) if sgn > 0 else (verts[:, k].max() + 5)
    failures = []

    # The panel's outer face at the cut-out, along the rays: the cut-out's
    # zone spans the panel from that face.
    face_t = abs((cb[1][k] if sgn < 0 else cb[0][k]) - start)

    def pick(runs):
        # The wall: the run holding the outer face at the cut-out (a visor
        # may stand off the face in front of it, a rib behind it), else the
        # first run that starts behind it.
        for run in runs:
            if run[0] - 1e-3 <= face_t <= run[1] + 1e-3:
                return run
        return next((run for run in runs if run[0] >= face_t), None)

    def runs_at(pts2d: np.ndarray) -> list[tuple[float, float] | None]:
        origins = np.zeros((len(pts2d), 3))
        origins[:, k], origins[:, j1], origins[:, j2] = start, pts2d[:, 0], pts2d[:, 1]
        return [pick(runs) for runs in material_runs(origins, n, meshes)]

    def where(q) -> str:
        return f"({'xyz'[j1]} {q[0]:.1f}, {'xyz'[j2]} {q[1]:.1f})"

    grip = p["KCD4_CLIP_GRIP"]
    lo1, hi1, lo2, hi2 = cb[0][j1], cb[1][j1], cb[0][j2], cb[1][j2]
    f = np.linspace(0.1, 0.9, 7)
    band = np.concatenate([
        np.c_[np.full(7, lo1 - CLIP_BAND), lo2 + f * (hi2 - lo2)],
        np.c_[np.full(7, hi1 + CLIP_BAND), lo2 + f * (hi2 - lo2)],
        np.c_[lo1 + f * (hi1 - lo1), np.full(7, lo2 - CLIP_BAND)],
        np.c_[lo1 + f * (hi1 - lo1), np.full(7, hi2 + CLIP_BAND)]])
    clip = runs_at(band)
    exits, entries = [], []
    worst = None
    for q, run in zip(band, clip):
        if run is None:
            failures.append(f"{PANEL}: no wall at the KCD4 cut-out's edge near {where(q)}")
            continue
        t = run[1] - run[0]
        entries.append(run[0])
        exits.append(run[1])
        if abs(t - grip) > CLIP_WALL_TOL + 1e-6 and (worst is None or abs(t - grip) > abs(worst[0] - grip)):
            worst = (t, q)
    if worst:
        failures.append(f"{PANEL}: the wall at the KCD4 cut-out's clip edge is {worst[0]:.2f} mm near {where(worst[1])}, "
                        f"not KCD4_CLIP_GRIP {grip:g} ± {CLIP_WALL_TOL}")

    # The rest of the panel: the full wall, the pocket's wall near the cut-out.
    g1 = np.arange(verts[:, j1].min() + PANEL_GRID / 2, verts[:, j1].max(), PANEL_GRID)
    g2 = np.arange(verts[:, j2].min() + PANEL_GRID / 2, verts[:, j2].max(), PANEL_GRID)
    grid = np.array([(a, b) for a in g1 for b in g2])
    dist = np.hypot(np.maximum(np.maximum(lo1 - grid[:, 0], grid[:, 0] - hi1), 0),
                    np.maximum(np.maximum(lo2 - grid[:, 1], grid[:, 1] - hi2), 0))
    grid, dist = grid[dist > 0], dist[dist > 0]
    thin_near, thin_far = None, None
    for q, d, run in zip(grid, dist, runs_at(grid)):
        if run is None:
            continue
        t = run[1] - run[0]
        if d <= POCKET_REACH:
            if t < grip - CLIP_WALL_TOL - 1e-6 and (thin_near is None or t < thin_near[0]):
                thin_near = (t, q)
        elif t < p["WALL"] - 1e-3 and (thin_far is None or t < thin_far[0]):
            thin_far = (t, q, d)
    if thin_near:
        failures.append(f"{PANEL}: its wall is {thin_near[0]:.2f} mm near {where(thin_near[1])}, thinner than the "
                        f"clip wall (KCD4_CLIP_GRIP {grip:g})")
    if thin_far:
        failures.append(f"{PANEL}: its wall is {thin_far[0]:.2f} mm near {where(thin_far[1])}, {thin_far[2]:.1f} mm "
                        f"from the cut-out: thinner than WALL ({p['WALL']:g}) outside the clip pocket "
                        f"({POCKET_REACH:g} mm round the cut-out)")
    if not exits:
        return failures

    # The panel's faces at the cut-out, along n (each coordinate times sgn
    # grows inwards).
    inner = (start + sgn * float(np.mean(exits))) * sgn
    outer = (start + sgn * float(np.mean(entries))) * sgn
    kv = np.asarray(clear.vertices)
    c0, c1 = float((kv[:, k] * sgn).min()), float((kv[:, k] * sgn).max())
    if c0 > inner + 1e-3:
        failures.append(f"{CLEAR_ZONE}: starts {c0 - inner:.2f} mm behind the panel's inner face at the cut-out; it "
                        f"must start there")
    if c1 - inner < p["KCD4_CLEAR_DEPTH"] - 1e-3:
        failures.append(f"{CLEAR_ZONE}: {c1 - inner:.2f} mm deep behind the panel's inner face at the cut-out, less "
                        f"than KCD4_CLEAR_DEPTH ({p['KCD4_CLEAR_DEPTH']:g})")
    for j in (j1, j2):
        if kb[0][j] > cb[0][j] + 1e-3 or kb[1][j] < cb[1][j] - 1e-3:
            failures.append(f"{CLEAR_ZONE}: does not cover the cut-out in {'xyz'[j]}")

    # The guard: the rocker is what stands outwards of the panel's face.
    switch = design.held.get(SWITCH)
    if switch is None:
        failures.append(f"{PANEL}: no {SWITCH} body holds the switch")
        return failures
    # The rocker: the switch's box, cut at the panel's outer face.
    rb = np.array(switch.bounds, dtype=float)
    face = outer * sgn
    if sgn > 0:
        rb[1][k] = min(rb[1][k], face)
    else:
        rb[0][k] = max(rb[0][k], face)
    if rb[1][k] - rb[0][k] > 1e-3:
        rocker = np.array([[rb[i][0], rb[j][1], rb[m][2]] for i in (0, 1) for j in (0, 1) for m in (0, 1)])
        guard_tris = meshes + [t for b in design.parts if b.name.startswith("bumper") for t in placed_meshes(b)]
        gv = np.concatenate([t.reshape(-1, 3) for t in guard_tris])
        ga = np.concatenate([np.concatenate([t[:, 0], t[:, 1], t[:, 2]]) for t in guard_tris])
        gb = np.concatenate([np.concatenate([t[:, 1], t[:, 2], t[:, 0]]) for t in guard_tris])
        ra, rbe = box_edges(rb)
        e1, e2 = axis_frame(n)
        worst = None
        for tilt in np.arange(0, GUARD_TILT + 1e-9, GUARD_STEP):
            for az in (np.arange(0, 360, 30) if tilt else [0.0]):
                t, a = math.radians(tilt), math.radians(az)
                d = math.cos(t) * n + math.sin(t) * (math.cos(a) * e1 + math.sin(a) * e2)
                lead = float((rocker @ d).min() - (gv @ d).min())
                if lead < GUARD_MARGIN and (worst is None or lead < worst[0]):
                    worst = (lead, tilt, az)
        if worst:
            failures.append(f"{SWITCH}: a flat plate pressed on the panel at {worst[1]:.0f}° (azimuth {worst[2]:.0f}°) "
                            f"meets the guard or a bumper only {worst[0]:.2f} mm before the rocker (at least "
                            f"{GUARD_MARGIN})")
        worst = None
        for tilt in EDGE_TILTS:
            for az in (np.arange(0, 360, 45) if tilt else [0.0]):
                t, a = math.radians(tilt), math.radians(az)
                d = math.cos(t) * n + math.sin(t) * (math.cos(a) * e1 + math.sin(a) * e2)
                f1, f2 = axis_frame(d)
                for phi in np.arange(0, 180, EDGE_STEP):
                    along = math.cos(math.radians(phi)) * f1 + math.sin(math.radians(phi)) * f2
                    w = np.cross(d, along)
                    rw = rocker @ w
                    offs = np.arange(rw.min() - EDGE_W / 2, rw.max() + EDGE_W / 2 + 1e-9, EDGE_W / 2)
                    lead = slab_minima(ra, rbe, d, w, offs, EDGE_W / 2) - slab_minima(ga, gb, d, w, offs, EDGE_W / 2)
                    lead = lead[np.isfinite(lead) | (lead == -np.inf)]
                    if len(lead) and lead.min() < GUARD_MARGIN and (worst is None or lead.min() < worst[0]):
                        worst = (float(lead.min()), tilt, az, phi)
        if worst:
            failures.append(f"{SWITCH}: a straight edge pressed on the panel at {worst[1]:.0f}° (azimuth "
                            f"{worst[2]:.0f}°, turned {worst[3]:.0f}°) meets the guard or a bumper only "
                            f"{worst[0]:.2f} mm before the rocker (at least {GUARD_MARGIN})" if math.isfinite(worst[0])
                            else f"{SWITCH}: a straight edge pressed on the panel at {worst[1]:.0f}° (azimuth "
                            f"{worst[2]:.0f}°, turned {worst[3]:.0f}°) meets the rocker and no guard")
    return failures


def check_clamp(design: Design) -> list[str]:
    """With the power panel drawn: the clamp is one bar across both inlet
    wires within CLAMP_FROM_TAILS of the tails. Each wire leaves its tail
    (terminal/inlet/+ and -) along the long axis of its route's box that
    holds the tail, and the two boxes run side by side. Within
    CLAMP_FROM_TAILS beyond both tails' ends (0.5 mm steps) there must be a
    place where rays out of the boxes' face, at nine points across both
    boxes and the gap between them along the axis they lie apart on, all
    meet the clamp within CLAMP_PAD: the clamp's own material spans both
    wires there, not only its bounding box. A held part of CLAMP_CARRIERS
    that starts where its route's box ends, across from it, takes the wire
    on, and the clamp may cross it instead."""
    if part_named(design, PANEL) is None:
        return []
    clamp = part_named(design, CLAMP)
    if clamp is None:
        return [f"{PANEL}: no {CLAMP} holds the inlet's wires"]
    ctris = clamp.mesh.triangles
    routes, _ = route_boxes(design)
    terms = terminal_boxes(design)
    failures, wires = [], []
    for r, tail in (("inlet-pos-to-fuse", "inlet/+"), ("inlet-neg-to-minus", "inlet/-")):
        tb = terms.get(tail)
        box = next((b[2] for b in routes.get(r, []) if tb is not None and bounds_overlap(b[2], tb)), None)
        if box is None:
            failures.append(f"{CLAMP}: no route {ROUTE_PREFIX}{r} leaves terminal/{tail} for it to cross")
            continue
        # The wire leaves along the axis on which the box runs on past the
        # tail on one side only (the tail at its end).
        tc = tb.mean(axis=0)
        room = np.abs(np.maximum(tb[0] - box[0], 0) - np.maximum(box[1] - tb[1], 0))
        a = int(np.argmax(room))
        sgn = 1.0 if box.mean(axis=0)[a] >= tc[a] else -1.0
        end = tb[1][a] if sgn > 0 else tb[0][a]
        lo, hi = (end, end + CLAMP_FROM_TAILS) if sgn > 0 else (end - CLAMP_FROM_TAILS, end)
        # A carrier that starts where the route's box ends, across from it,
        # takes the wire on: the clamp crosses the carrier there.
        carrier = design.held.get(CLAMP_CARRIERS.get(r, ""))
        if carrier is not None:
            cb = np.asarray(carrier.bounds, dtype=float)
            far, start = (box[1][a], cb[0][a]) if sgn > 0 else (box[0][a], cb[1][a])
            if abs(start - far) <= ROUTE_FACE_TOL and all(
                    cb[0][i] <= box[1][i] + ROUTE_FACE_TOL and cb[1][i] >= box[0][i] - ROUTE_FACE_TOL
                    for i in range(3) if i != a):
                box = cb
        wires.append((a, max(lo, box[0][a]), min(hi, box[1][a]), box))
    if failures:
        return failures
    (a1, lo1, hi1, b1), (a2, lo2, hi2, b2) = wires
    if a1 != a2:
        return [f"{CLAMP}: the inlet's two routes do not leave the tails side by side, so no bar crosses both"]
    a, lo, hi = a1, max(lo1, lo2), min(hi1, hi2)
    both = np.array([np.minimum(b1[0], b2[0]), np.maximum(b1[1], b2[1])])
    mid = both.mean(axis=0)
    # The bar spans the axis the two wires lie apart along, and presses on
    # them from either side along the third.
    across = [i for i in range(3) if i != a]
    sep = np.abs(b1.mean(axis=0) - b2.mean(axis=0))
    j = max(across, key=lambda i: sep[i])
    k2 = next(i for i in across if i != j)
    for sk in (1.0, -1.0):
        d = np.zeros(3)
        d[k2] = sk
        for sa in np.arange(lo, hi + 1e-9, 0.5):
            o = np.repeat(mid[None], 9, axis=0)
            o[:, a] = sa
            o[:, j] = both[0][j] + np.linspace(0.03, 0.97, 9) * (both[1][j] - both[0][j])
            # Each ray over a wire starts on that wire's box's face and meets
            # the clamp within CLAMP_PAD; between them, from the farther face,
            # it meets the clamp (the bar is one piece across both).
            f1, f2 = (b1[1][k2], b2[1][k2]) if sk > 0 else (b1[0][k2], b2[0][k2])
            in1 = (o[:, j] >= b1[0][j]) & (o[:, j] <= b1[1][j])
            in2 = (o[:, j] >= b2[0][j]) & (o[:, j] <= b2[1][j])
            o[:, k2] = np.where(in1, f1, np.where(in2, f2, min(f1, f2) if sk > 0 else max(f1, f2)))
            t = ray_first(o - d * 1e-3, d, ctris)
            t[inside_mesh(o, ctris)] = 0.0
            reach = np.where(in1 | in2, CLAMP_PAD, abs(f1 - f2) + CLAMP_PAD) + 2e-3
            if (t <= reach).all():
                return []
    return [f"{CLAMP}: does not cross both {ROUTE_PREFIX}inlet-pos-to-fuse and {ROUTE_PREFIX}inlet-neg-to-minus within "
            f"{CLAMP_FROM_TAILS:g} mm of the inlet's tails"]


def overlap_allowed(body: str, zone: str) -> bool:
    """A body that may share volume with a zone: an insert cavity's zone
    (the insert check reads it), a screw's path taken with the bridge's
    holder off the deck (every body but the holder and the board on it), the switch in its cut-out and its clear
    space, an inline part in a box of its own route (check_routes bounds
    it), a servo lead slot's retainer, the cover and the bumpers (fitted
    after the wiring) in that slot's space (check_servo_slots), the cover
    with its inlays and bumpers in an access envelope (reached with the
    cover off), and the cover in its grilles' regions of its walls."""
    if zone.startswith(INSERT_PREFIX):
        return True
    if zone.startswith(OFF_DECK_PREFIX):
        return body not in (HOLDER, WS35)
    if zone in (CUTOUT_ZONE, CLEAR_ZONE):
        return body == SWITCH
    if zone.startswith(ROUTE_PREFIX):
        return INLINE_PARTS.get(body) == route_name(zone)
    if zone.startswith(SERVO_SLOT_PREFIX):
        m = INLAY_RE.match(body)
        return (body == SERVO_RETAINER_PREFIX + zone[len(SERVO_SLOT_PREFIX):] or body == COVER
                or (m is not None and m.group("part") == COVER) or body.startswith(BUMPER))
    if zone in (VENT_IN, VENT_OUT):
        m = INLAY_RE.match(body)
        return body == COVER or (m is not None and m.group("part") == COVER)
    if zone.startswith(ACCESS_PREFIX):
        m = INLAY_RE.match(body)
        return body == COVER or (m is not None and m.group("part") == COVER) or body.startswith("bumper")
    return False


# ----------------------------------------------------------------- routes (tasks 4.2, 4.3a)

ROUTE_PREFIX = "zone/route/"
# The splitter blocks as route ends: a terminal named after a block (or
# block/<clamp>) is that block's clamp. Source: SPLITTER_POLARITY.
PLUS = "wago-221-420-plus"
MINUS = "wago-221-420-minus"


@dataclass(frozen=True)
class Route:
    """A run of the spec's "Cable routes": the terminals it ends at, its
    polarity at a splitter (+, -, or None), whether it is a heavy run, and
    the inline parts it carries. A heavy run's wire is `gauge` AWG (its
    bends read WIRE_<gauge>AWG_BEND_R and WIRE_<gauge>AWG_OD), with
    `conductors` wires side by side in each bend's plane and `across` wires
    deep across it."""
    ends: tuple[str, ...]
    polarity: str | None = None
    heavy: bool = False
    inline: tuple[str, ...] = ()
    gauge: int = 12
    conductors: int = 1
    across: int = 1


# Every run of the spec's "Cable routes" (and "Power chain with the servos
# switched off"), by the name of its zone/route/<name> bodies, with its
# terminals by the names of their terminal/<name> bodies. Source: the spec
# delta's "Cable routes"; design.md, "Power chain details" (the J6 pins:
# the buck's IN- on 1, OUT- on 3, the link's and the divider's ground on 16,
# the I²C sensors' on 5).
ROUTES = {
    "inlet-pos-to-fuse": Route(("inlet/+", "fuse/in"), "+", heavy=True),
    "fuse-to-plus": Route(("fuse/out", PLUS), "+", heavy=True),
    "inlet-neg-to-minus": Route(("inlet/-", MINUS), "-", heavy=True),
    "plus-to-switch": Route((PLUS, "switch/in"), "+", heavy=True),
    # The servo converter's own flying leads, fitted and ferruled by its
    # maker, read as 16 AWG until task 2.5 measures them (design.md, "Group
    # 11 stop settled").
    "switch-to-converter": Route(("switch/out", "servo-converter/in+"), "+", heavy=True, gauge=16),
    "minus-to-converter": Route((MINUS, "servo-converter/in-"), "-", heavy=True, gauge=16),
    # Its two twisted output pairs, one over the other, each pair's + and -
    # side by side in a bend's plane and each pair two wires deep across it
    # (design.md, "Layout rerun (task 3.3): built").
    # The two pairs join per polarity in a WAGO 221-413 each before EXT
    # (design.md, "The servo converter is now the JDHMBD 20A SBEC"), drawn
    # inside the run's junction box. Read as 16 AWG with the converter's
    # other leads (design.md, "Group 11 stop settled").
    "converter-to-ext": Route(("servo-converter/out", "s2040/ext"), heavy=True,
                              inline=("held/wago-221-413-minus", "held/wago-221-413-plus"), gauge=16, conductors=2,
                              across=4),
    "plus-to-buck": Route((PLUS, "buck/in+"), "+"),
    "buck-in-neg": Route(("buck/in-", "j6/1"), "-"),
    "buck-out-neg": Route(("buck/out-", "j6/3"), "-"),
    "buck-out-to-j6": Route(("buck/out+", "j6/17"), "+", inline=("held/schottky",)),
    "bridge-5v": Route(("buck/out+", "bridge-5v-disconnect", "ws35/5v"), "+"),
    "link-tx": Route(("ws35/gpio17-tx", "j6/13")),
    "link-rx": Route(("ws35/gpio18-rx", "j6/14")),
    "link-gnd": Route(("ws35/gnd", "j6/16"), "-"),
    "sense": Route((PLUS, "j6/8", "j6/16"), inline=("held/divider",)),
    "end-stops": Route(("end-stop-entry", "s2040/sensors")),
    "i2c": Route(("imu", "i2c-pass-through", "j6/5", "j6/9", "j6/10", "j6/12", "j6/15")),
    # The 18 servo leads, nine through each of the frame top's side openings
    # (spec, "Servo lead entry").
    "servo-leads-left": Route(("servo-lead-entry-left", "s2040/servos")),
    "servo-leads-right": Route(("servo-lead-entry-right", "s2040/servos")),
}
# The - splitter takes only these routes (one ground path). Source: spec,
# "Power chain with the servos switched off".
MINUS_ROUTES = ("inlet-neg-to-minus", "minus-to-converter")
# Each J6 pin takes at most this many routes (soldered wires). Source:
# design.md, "Power chain details".
J6_MAX_ROUTES = 2
INLINE_PARTS = {part: name for name, r in ROUTES.items() for part in r.inline}


def end_key(terminal: str) -> str:
    for block in (PLUS, MINUS):
        if terminal == block or terminal.startswith(block + "/"):
            return block
    return terminal


def route_name(zone: str) -> str:
    return zone[len(ROUTE_PREFIX):].split("/")[0]


def route_boxes(design: Design) -> tuple[dict[str, list[tuple[int, str, np.ndarray]]], list[str]]:
    """The route boxes by route, in their number order (zone/route/<name>
    or zone/route/<name>/<n>), each an axis-aligned box."""
    routes: dict[str, list] = {}
    failures = []
    for name, mesh in sorted(design.zone_meshes.items()):
        if not name.startswith(ROUTE_PREFIX):
            continue
        rest = name[len(ROUTE_PREFIX):].split("/")
        if len(rest) > 2 or not rest[0] or (len(rest) == 2 and not rest[1].isdigit()):
            failures.append(f"{name}: a route box is named {ROUTE_PREFIX}<route> or {ROUTE_PREFIX}<route>/<n>")
            continue
        box = np.asarray(mesh.bounds)
        size = float(np.prod(box[1] - box[0]))
        if abs(abs(mesh.volume) - size) > 1e-3 * size:
            failures.append(f"{name}: a route box must be an axis-aligned box")
            continue
        routes.setdefault(rest[0], []).append((int(rest[1]) if len(rest) == 2 else 0, name, box))
    for boxes in routes.values():
        boxes.sort(key=lambda b: b[0])
    return routes, failures


def terminal_boxes(design: Design) -> dict[str, np.ndarray]:
    return {n.removeprefix("terminal/"): np.asarray(m.bounds) for n, m in design.terminal_meshes.items()}


def bend_failures(route: str, a_name: str, A: np.ndarray, b_name: str, B: np.ndarray, r: float, od: float,
                  gauge: int = 12, conductors: int = 1, across: int = 1) -> list[str]:
    """Where two touching boxes of a heavy route run along different axes
    (a turn), the wire turns inside them with an inner radius of at least r:
    the quarter annulus of inner radius r and width od times the
    conductors side by side, square to the outer corner the two boxes make,
    lies in their union (in the plane of the two axes), and each box is at
    least od times `across` thick across that plane, where the turning
    wires lie, over a depth the two boxes share."""
    a, b = int(np.argmax(A[1] - A[0])), int(np.argmax(B[1] - B[0]))
    if a == b:
        return []
    c = 3 - a - b
    deep = od * across
    thin = [(n, float(X[1][c] - X[0][c])) for n, X in ((a_name, A), (b_name, B)) if X[1][c] - X[0][c] < deep - MESH_TOL]
    wires = f"{across} wires' diameters" if across > 1 else "the wire's diameter"
    if thin:
        return [f"{ROUTE_PREFIX}{route}: {n} is {t:.2f} mm thick across its turn, less than {wires} "
                f"WIRE_{gauge}AWG_OD ({deep:g})" for n, t in thin]
    shared = float(min(A[1][c], B[1][c]) - max(A[0][c], B[0][c]))
    if shared < deep - MESH_TOL:
        return [f"{ROUTE_PREFIX}{route}: {a_name} and {b_name} share {max(shared, 0.0):.2f} mm across their turn, less "
                f"than {wires} WIRE_{gauge}AWG_OD ({deep:g})"]
    ca, cb = A.mean(axis=0), B.mean(axis=0)
    sx = 1.0 if ca[a] > cb[a] else -1.0   # A runs from the corner towards sx along a
    sy = 1.0 if cb[b] > ca[b] else -1.0   # B runs from the corner towards sy along b
    oa = B[0][a] if sx > 0 else B[1][a]   # the outer corner: B's far face along a,
    ob = A[0][b] if sy > 0 else A[1][b]   # A's far face along b
    s = r + od * conductors
    th, rho = np.meshgrid(np.linspace(0, math.pi / 2, 46), np.linspace(r, s, 6))
    pa = oa + sx * s - sx * rho * np.cos(th)
    pb = ob + sy * s - sy * rho * np.sin(th)

    def inside(box):
        return ((pa >= box[0][a] - MESH_TOL) & (pa <= box[1][a] + MESH_TOL)
                & (pb >= box[0][b] - MESH_TOL) & (pb <= box[1][b] + MESH_TOL))

    if (inside(A) | inside(B)).all():
        return []
    pair = f" for {conductors} conductors side by side" if conductors > 1 else ""
    return [f"{ROUTE_PREFIX}{route}: turns from {a_name} to {b_name} without room for a {gauge} AWG bend of inner "
            f"radius WIRE_{gauge}AWG_BEND_R ({r:g}) and the wire's diameter WIRE_{gauge}AWG_OD ({od:g}){pair}"]


def run_axis(box: np.ndarray, ends: list[np.ndarray]) -> int:
    """The axis a heavy wire runs along in `box`: for a route of one box,
    the axis along which the terminals it ends at stand apart, the widest
    gap between their boxes (a short stub between two terminals runs
    across its own thinnest side, whatever the terminals' offset across
    it: the old fuse-to-plus/1 is 1 mm along y between terminals 2.45 mm
    apart in z); otherwise its longest axis, as `bend_failures` reads it."""
    if len(ends) >= 2:
        gap = [max(max(a[0][i] - b[1][i], b[0][i] - a[1][i]) for a in ends for b in ends if a is not b)
               for i in range(3)]
        return int(np.argmax(gap))
    return int(np.argmax(box[1] - box[0]))


def section_failures(route: str, name: str, box: np.ndarray, axis: int, od: float, gauge: int = 12,
                     conductors: int = 1, across: int = 1) -> list[str]:
    """Square to its run, a heavy route's box is at least as large as the
    wires it carries: its two sides across the run at least od times
    `conductors` and od times `across` (the smaller side against the smaller
    of the two). Straight boxes carry no turn, so `bend_failures` never
    reads them."""
    sides = sorted(float(box[1][i] - box[0][i]) for i in range(3) if i != axis)
    need = sorted((od * conductors, od * across))
    if sides[0] >= need[0] - MESH_TOL and sides[1] >= need[1] - MESH_TOL:
        return []
    wires = f"{conductors} × {across} wires of" if conductors * across > 1 else "a wire of"
    return [f"{ROUTE_PREFIX}{route}: {name} is {sides[0]:.2f} × {sides[1]:.2f} mm across its run along "
            f"{'xyz'[axis]}, too small for {wires} WIRE_{gauge}AWG_OD ({od:g}): it needs {need[0]:g} × {need[1]:g}"]


def check_route_sections(design: Design) -> list[str]:
    """Each box of a heavy route is at least as large as its wires square
    to its run (`section_failures`, `run_axis`). Task 11.1's review found
    `minus-to-converter` 4 x 1 mm across its 21.1 mm rise for a 14 AWG
    wire; the - splitter now stands level with the converter's input
    (design.md, "Verification (task group 11, second run)"). It reads only
    the boxes' sections: a route of one box between terminals offset
    across its run has no turn for `bend_failures` either, so a route that
    turns draws its turns as boxes."""
    routes, _ = route_boxes(design)
    terms = terminal_boxes(design)
    p = params_of(design)
    failures = []
    for r, boxes in sorted(routes.items()):
        spec = ROUTES.get(r)
        if spec is None or not spec.heavy:
            continue
        kod = f"WIRE_{spec.gauge}AWG_OD"
        if kod not in p:
            failures.append(f"{ROUTE_PREFIX}{r}: the design has no {kod} for its section")
            continue
        ends = [tb for t, tb in sorted(terms.items()) if any(bounds_overlap(b[2], tb) for b in boxes)] \
            if len(boxes) == 1 else []
        for _, bname, box in boxes:
            failures += section_failures(r, bname, box, run_axis(box, ends), p[kod], spec.gauge, spec.conductors,
                                         spec.across)
    return failures


def offset_failures(route: str, name: str, box: np.ndarray, axis: int, ports: list[tuple[str, float, np.ndarray]],
                    r: float, od: float, gauge: int = 12) -> list[str]:
    """Inside one straight box a heavy wire may still step across its run
    between two of its ports (where it enters from a box running the same
    way, or a terminal it ends at): an S-bend of two arcs of centreline
    radius R = r + od/2 that steps d across needs sqrt(d (4R - d)) along the
    run (2R once d reaches 2R). Each port is (label, its place along the
    run, the box (two corners) the wire's centre may lie in across it); d
    is the least distance between two ports' boxes across the run.
    `bend_failures` reads only turns between boxes running different ways,
    so it never sees this step (task 11.1's review, second run)."""
    R = r + od / 2
    cross = [i for i in range(3) if i != axis]
    failures = []
    for i in range(len(ports)):
        for j in range(i + 1, len(ports)):
            (la, pa, A), (lb, pb, B) = ports[i], ports[j]
            d = math.hypot(*[max(0.0, A[0][k] - B[1][k], B[0][k] - A[1][k]) for k in cross])
            if d <= MESH_TOL:
                continue
            need = math.sqrt(d * (4 * R - d)) if d < 2 * R else 2 * R
            run = abs(pa - pb)
            if run < need - MESH_TOL:
                failures.append(f"{ROUTE_PREFIX}{route}: in {name} the wire steps {d:.2f} mm across its run between "
                                f"{la} and {lb} in {run:.2f} mm, less than the {need:.2f} mm a {gauge} AWG S-bend of "
                                f"inner radius WIRE_{gauge}AWG_BEND_R ({r:g}) needs")
    return failures


def wire_region(box: np.ndarray, ax: int, od: float, conductors: int = 1, across: int = 1) -> np.ndarray:
    """Where the centre of a heavy route's wires (one wire, or `conductors`
    by `across` side by side) may lie across the run in `box`: the box's
    section inset by half the bundle on each side, the bundle's larger side
    against the box's larger side (as `section_failures` reads it). Along
    the run the box's own extent. A side too small for the bundle collapses
    to its middle."""
    cross = [i for i in range(3) if i != ax]
    need = sorted((od * conductors, od * across))
    order = sorted(cross, key=lambda i: box[1][i] - box[0][i])
    lo, hi = box[0].astype(float).copy(), box[1].astype(float).copy()
    for i, n in zip(order, need):
        lo[i], hi[i] = box[0][i] + n / 2, box[1][i] - n / 2
        if lo[i] > hi[i]:
            lo[i] = hi[i] = (box[0][i] + box[1][i]) / 2
    return np.array([lo, hi])


def check_route_offsets(design: Design) -> list[str]:
    """Each heavy route's steps across its run where it runs straight
    (`offset_failures`). Inside each box, its ports: a terminal it reaches
    (anywhere in the terminal's section inside the box, at its centre along
    the run: a terminal is the opening the wire enters) and a touching box
    of the same route running the same way end to end (the wires' centre in
    both boxes' `wire_region`s, at their shared face). Between two boxes
    running the same way that overlap along the run, the wires pass from
    one's region to the other's within the overlap (task 11.1's review,
    second run, round 2)."""
    routes, _ = route_boxes(design)
    terms = terminal_boxes(design)
    p = params_of(design)
    failures = []
    for r, boxes in sorted(routes.items()):
        spec = ROUTES.get(r)
        if spec is None or not spec.heavy:
            continue
        kr, kod = f"WIRE_{spec.gauge}AWG_BEND_R", f"WIRE_{spec.gauge}AWG_OD"
        if kr not in p or kod not in p:
            continue   # check_routes and check_route_sections name the missing parameter
        od, n, k = p[kod], spec.conductors, spec.across

        def axis_of(box):
            if len(boxes) == 1:
                return run_axis(box, [tb for tb in terms.values() if bounds_overlap(box, tb)])
            return int(np.argmax(box[1] - box[0]))

        for i, (_, bname, box) in enumerate(boxes):
            ax = axis_of(box)
            region = wire_region(box, ax, od, n, k)
            ports = []
            for t, tb in sorted(terms.items()):
                if bounds_overlap(box, tb):
                    sec = np.array([np.maximum(box[0], tb[0]), np.minimum(box[1], tb[1])])
                    ports.append((f"terminal/{t}", float(tb.mean(axis=0)[ax]), sec))
            for j, (_, oname, other) in enumerate(boxes):
                if j == i or not bounds_touch(box, other) or axis_of(other) != ax:
                    continue   # apart, or a turn: bend_failures reads it
                lo, hi = np.maximum(box[0], other[0]), np.minimum(box[1], other[1])
                theirs = wire_region(other, ax, od, n, k)
                if hi[ax] - lo[ax] > MESH_TOL:
                    # Overlapping along the run: from one region to the other
                    # within the overlap (each pair once).
                    if j > i:
                        failures += offset_failures(r, f"{bname} and {oname}", box, ax, [
                            (bname, float(lo[ax]), region), (oname, float(hi[ax]), theirs)], p[kr], od, spec.gauge)
                    continue
                sec = np.array([np.maximum(region[0], theirs[0]), np.minimum(region[1], theirs[1])])
                bad = sec[0] > sec[1]
                if bad.any() and j > i:
                    # No common place at the face: a step with no run at all.
                    failures += offset_failures(r, f"{bname} and {oname}", box, ax, [
                        (bname, float(lo[ax]), region), (oname, float(lo[ax]), theirs)], p[kr], od, spec.gauge)
                    sec[0][bad] = sec[1][bad] = (region[0][bad] + region[1][bad]) / 2
                sec[:, ax] = lo[ax]
                ports.append((oname, float(lo[ax]), sec))
            failures += offset_failures(r, bname, box, ax, ports, p[kr], od, spec.gauge)
    return failures


def check_routes(design: Design, complete: bool = False) -> list[str]:
    """Each route ends at the terminals ROUTES names (a route ends at a
    terminal whose box shares volume with one of its boxes), and its boxes
    are connected; no J6 pin takes more than J6_MAX_ROUTES routes; no route
    of the wrong polarity ends at a splitter, and the - splitter takes only
    MINUS_ROUTES; each inline part lies wholly inside one box of its own
    route (check_overlaps fails it in any other); each turn of a heavy route
    has room for its wire's bend. With `complete` (the mount), once any
    route is drawn every route must be."""
    routes, failures = route_boxes(design)
    terms = terminal_boxes(design)
    pins: dict[str, list[str]] = {}
    p = params_of(design)
    for r, boxes in sorted(routes.items()):
        label = f"{ROUTE_PREFIX}{r}"
        spec = ROUTES.get(r)
        if spec is None:
            failures.append(f"{label}: no such run in the route table (ROUTES)")
            continue
        # Connected: every box reaches the first through touching boxes.
        reached, todo = {0}, [0]
        while todo:
            i = todo.pop()
            for j in range(len(boxes)):
                if j not in reached and bounds_touch(boxes[i][2], boxes[j][2]):
                    reached.add(j)
                    todo.append(j)
        if len(reached) < len(boxes):
            loose = sorted(boxes[j][1] for j in range(len(boxes)) if j not in reached)
            failures.append(f"{label}: its boxes are not connected ({', '.join(loose)} apart)")
        touched_raw = sorted(t for t, tb in terms.items() if any(bounds_overlap(b[2], tb) for b in boxes))
        touched = {end_key(t) for t in touched_raw}
        for t in touched_raw:
            if t.startswith("j6/"):
                pins.setdefault(t, []).append(r)
        extra = sorted(touched - set(spec.ends))
        missing = sorted(set(spec.ends) - touched)
        if extra:
            failures.append(f"{label}: ends at {', '.join('terminal/' + t for t in extra)}, which is not its terminal "
                            f"(its ends: {', '.join(spec.ends)})")
        if missing:
            failures.append(f"{label}: does not reach {', '.join('terminal/' + t for t in missing)}")
        if spec.polarity == "-" and PLUS in touched:
            failures.append(f"{label}: a negative route ends at the + splitter")
        if spec.polarity == "+" and MINUS in touched:
            failures.append(f"{label}: a positive route ends at the − splitter")
        if MINUS in touched and r not in MINUS_ROUTES:
            failures.append(f"{label}: ends at the − splitter, which takes only the inlet's negative and the servo "
                            f"converter's input")
        if spec.heavy:
            # A heavy wire leaves its terminal along its box's run: the
            # terminal lies in the box's end, within the box's width of its
            # end face, not on its side, where the wire would turn inside it.
            for t in touched_raw:
                for _, bname, box in boxes:
                    if not bounds_overlap(box, terms[t]):
                        continue
                    ax = int(np.argmax(box[1] - box[0]))
                    w = max(box[1][i] - box[0][i] for i in range(3) if i != ax)
                    tb = terms[t]
                    if tb[0][ax] > box[0][ax] + w + 1e-3 and tb[1][ax] < box[1][ax] - w - 1e-3:
                        failures.append(f"{label}: terminal/{t} lies on the side of {bname}, not at its end: the "
                                        f"12 AWG wire would turn inside it")
        if spec.heavy and len(boxes) > 1:
            kr, kod = f"WIRE_{spec.gauge}AWG_BEND_R", f"WIRE_{spec.gauge}AWG_OD"
            if kr not in p or kod not in p:
                failures.append(f"{label}: the design has no {kr} or {kod} for its bends")
            else:
                for i in range(len(boxes)):
                    for j in range(i + 1, len(boxes)):
                        if bounds_touch(boxes[i][2], boxes[j][2]):
                            failures += bend_failures(r, boxes[i][1], boxes[i][2], boxes[j][1], boxes[j][2],
                                                      p[kr], p[kod], spec.gauge, spec.conductors, spec.across)
    for pin, rs in sorted(pins.items()):
        if len(rs) > J6_MAX_ROUTES:
            failures.append(f"terminal/{pin}: {len(rs)} routes end at it ({', '.join(rs)}); a J6 pin takes at most "
                            f"{J6_MAX_ROUTES} wires")
    for part, r in sorted(INLINE_PARTS.items()):
        mesh = design.held.get(part)
        if mesh is None:
            continue
        v = np.asarray(mesh.vertices)
        if not any(((v >= b[2][0] - MESH_TOL) & (v <= b[2][1] + MESH_TOL)).all() for b in routes.get(r, [])):
            failures.append(f"{part}: not wholly inside one box of its route {ROUTE_PREFIX}{r}")
    if complete and routes:
        for r in sorted(set(ROUTES) - set(routes)):
            failures.append(f"{ROUTE_PREFIX}{r}: the run is not drawn (every run of the route table has a route)")
    return failures


# The reserved zones a route may pass through, by zone, with the runs that
# may: the switch's clear space by its own wires (their first bend lies in
# it), the servo plugs' space by the servo leads, the jumpers' space behind
# J8 by the bridge's wires, the 5 V disconnect's envelope by its own lead.
# Every other zone (an air channel, the plug's space, an access envelope, a
# lead store) is entered by no route. Source: spec, "Cable routes", "Power
# panel" (Depth) and "Access and service"; design.md, "Wiring constraints
# from the user" (nothing routed in a USB-C port's clearance).
ROUTE_ZONES = {
    CLEAR_ZONE: ("plus-to-switch", "switch-to-converter"),
    "zone/servo-plugs": ("servo-leads-left", "servo-leads-right"),
    "zone/ws35-jumpers": ("link-tx", "link-rx", "link-gnd", "bridge-5v"),
    "zone/access/bridge-5v-disconnect": ("bridge-5v",),
}


def check_route_space(design: Design) -> list[str]:
    """Each run's reserved route is its own: no box of one run shares volume
    with a box of another, and no route enters a reserved zone other than
    those ROUTE_ZONES opens to it, a screw's path taken with the bridge's
    holder off the deck apart (check_overlaps covers printed and held
    parts)."""
    failures = []
    for pair in design.pairs:
        a, b = pair["names"]
        if not (a.startswith(ROUTE_PREFIX) or b.startswith(ROUTE_PREFIX)):
            continue
        if role(a, design) != "zone" or role(b, design) != "zone":
            continue
        if a.startswith(ROUTE_PREFIX) and b.startswith(ROUTE_PREFIX):
            if route_name(a) != route_name(b):
                failures.append(f"{a} and {b}: two runs share space ({pair['volume']:.2f} mm³)")
            continue
        route, zone = (a, b) if a.startswith(ROUTE_PREFIX) else (b, a)
        if zone.startswith(OFF_DECK_PREFIX):
            continue   # a screw's path taken with the bridge's holder off the deck
        if route_name(route) not in ROUTE_ZONES.get(zone, ()):
            failures.append(f"{route} enters {zone} ({pair['volume']:.2f} mm³)")
    return failures


# ----------------------------------------------------------------- the splitters (task 4.3a)

# The block turned round in its pocket is shrunk by this before it is tried
# against the printed parts, so a touch is not a collision. Source: chosen.
KEY_SLACK = 0.1
# A point counts as inside a route box within this. Source: chosen.
ROUTE_FACE_TOL = 1e-3


def in_box(q: np.ndarray, box: np.ndarray, tol: float = ROUTE_FACE_TOL) -> bool:
    return bool(((q >= box[0] - tol) & (q <= box[1] + tol)).all())


def through_route(p: np.ndarray, shift: np.ndarray, block: np.ndarray, routes: list[np.ndarray]) -> bool:
    """Whether the line from p (inside the block) along shift leaves the
    block's box (two corners) through a reserved route: a route box holds
    the point where the line crosses the block's face, and not p itself
    (a route inside the block is no opening in its pocket's wall). There
    the spec's "Cable routes" forbids a wall (the block's own wires, or a
    run passing the pocket)."""
    d = shift / np.linalg.norm(shift)
    # Where the line leaves the block's box (horizontal: x and y only).
    exits = [((block[1][k] if d[k] > 0 else block[0][k]) - p[k]) / d[k] for k in (0, 1) if abs(d[k]) > 1e-12]
    e = p + d * min(exits)
    return any(in_box(e, r) and not in_box(p, r, -ROUTE_FACE_TOL) for r in routes)


def check_splitters(design: Design) -> list[str]:
    """Once printed parts hold them: each WAGO 221-420's pocket seats it
    only with its levers towards the access side (the block turned half
    round about the vertical through its centre meets a printed part), and
    between every two blocks, at every height up to the taller block's top,
    a printed wall stands: straight lines from points inside one block to
    the same points moved to the other each cross a printed part, or leave
    the block through a reserved route at its face (`through_route`), where
    no wall may stand."""
    blocks = {n: m for n, m in sorted(design.held.items()) if n.startswith(SPLITTER_PREFIX)}
    if not blocks or not design.parts:
        return []
    printed = np.concatenate([t for part in design.parts for t in placed_meshes(part)])
    failures = []
    for name, mesh in blocks.items():
        b = np.asarray(mesh.bounds)
        c = b.mean(axis=0)
        ext = b[1] - b[0]
        scale = np.maximum(ext - 2 * KEY_SLACK, 1e-3) / ext
        turned = mesh.triangles - c
        turned = np.stack([-turned[..., 0], -turned[..., 1], turned[..., 2]], axis=-1) * scale + c
        # Each copy is a closed mesh of its own, as the inside test needs.
        if not any(meshes_overlap(turned, t) for part in design.parts for t in placed_meshes(part)):
            failures.append(f"{name}: its pocket also seats it turned round (no key against its lever side)")
    routes = [np.asarray(m.bounds) for n, m in design.zone_meshes.items() if n.startswith(ROUTE_PREFIX)]
    names = list(blocks)
    for i in range(len(names)):
        for j in range(i + 1, len(names)):
            a, b = np.asarray(blocks[names[i]].bounds), np.asarray(blocks[names[j]].bounds)
            bottom, top = min(a[0][2], b[0][2]), max(a[1][2], b[1][2])
            zs = np.linspace(bottom + 0.05, top - 0.05, 8)
            f = np.linspace(0.15, 0.85, 4)
            missed, sampled = [], 0
            # Horizontal lines from inside each block towards the other, at
            # heights up to the taller block's top.
            for src, box, other in ((names[i], a, b), (names[j], b, a)):
                pts = np.array([(box[0][0] + u * (box[1][0] - box[0][0]), box[0][1] + v * (box[1][1] - box[0][1]), z)
                                for u in f for v in f for z in zs])
                pts = pts[inside_mesh(pts, blocks[src].triangles)]
                sampled += len(pts)
                shift = other.mean(axis=0) - box.mean(axis=0)
                shift[2] = 0.0
                crossed = segments_cross(pts, pts + shift, printed)
                crossed |= np.array([through_route(q, shift, box, routes) for q in pts], dtype=bool)
                missed += list(pts[~crossed][:, 2])
            if not sampled:
                failures.append(f"{names[i]} and {names[j]}: no point inside the blocks to test the wall between them")
            elif missed:
                failures.append(f"{names[i]} and {names[j]}: no wall at least as high as the blocks between them (a "
                                f"line at z {max(missed):.2f} meets nothing; the blocks' top is at z {top:.2f})")
    return failures


# ----------------------------------------------------------------- the bridge board (task 4.3)

COVER = "cover"
WS35 = "held/ws35-board"
PLUNGER = "boot-plunger"
BOOT, RESET, PWR = "terminal/ws35/boot", "terminal/ws35/reset", "terminal/ws35/pwr"
# Rays straight up from the active area, on a grid this many points along
# and across. Source: chosen.
BEZEL_RAYS = (25, 17)
# The plunger clears BOOT at rest by at least BOOT_REST_GAP, and reaches it
# with at least BOOT_PRESS of travel left before its stop (a tactile
# switch's travel, about 0.25 mm). Source: chosen.
BOOT_REST_GAP = 0.2
BOOT_PRESS = 0.3
# Along the board's edge the plunger's end (its last PLUNGER_TIP towards
# BOOT) stays BUTTON_CLEAR from RESET and PWR. Source: design.md, "The
# bridge board, its screen and its buttons" (3 mm); PLUNGER_TIP chosen.
BUTTON_CLEAR = 3.0
PLUNGER_TIP = 5.0


def check_bezel(design: Design) -> list[str]:
    """Rays straight up from every point of the screen's active area (the
    held board's top face, WS35_ACTIVE_LENGTH along its longer side by
    WS35_ACTIVE_WIDTH, centred) leave the cover; the screen lies at least
    BEZEL_DEPTH below the lid's top."""
    cover, board = part_named(design, COVER), design.held.get(WS35)
    if cover is None or board is None:
        return []
    p = params_of(design)
    for k in ("WS35_ACTIVE_LENGTH", "WS35_ACTIVE_WIDTH", "BEZEL_DEPTH"):
        if k not in p:
            return [f"{COVER}: the design has no parameter {k}"]
    b = np.asarray(board.bounds)
    c, ext = b.mean(axis=0), b[1] - b[0]
    long = 0 if ext[0] >= ext[1] else 1
    half = np.zeros(2)
    half[long], half[1 - long] = p["WS35_ACTIVE_LENGTH"] / 2 - 0.01, p["WS35_ACTIVE_WIDTH"] / 2 - 0.01
    gx = np.linspace(-half[0], half[0], BEZEL_RAYS[0] if long == 0 else BEZEL_RAYS[1])
    gy = np.linspace(-half[1], half[1], BEZEL_RAYS[1] if long == 0 else BEZEL_RAYS[0])
    top = float(b[1][2])
    origins = np.array([(c[0] + x, c[1] + y, top + 1e-3) for x in gx for y in gy])
    tris = part_tris(cover)
    blocked = ray_hits(origins, (0, 0, 1), tris)
    failures = []
    if blocked.any():
        failures.append(f"{COVER}: hides the screen's active area: {int(blocked.sum())} of {len(origins)} rays straight "
                        f"up from it meet the cover (one at {fmt(origins[np.argmax(blocked)])})")
    depth = float(tris[..., 2].max()) - top
    if depth < p["BEZEL_DEPTH"] - 1e-3:
        failures.append(f"{WS35}: its screen is {depth:.2f} mm below the lid's top, less than BEZEL_DEPTH "
                        f"({p['BEZEL_DEPTH']:g})")
    return failures


def check_plunger(design: Design) -> list[str]:
    """The BOOT plunger slides horizontally towards BOOT (the horizontal
    axis along which BOOT's centre lies farthest from the plunger's): it
    clears BOOT at rest, meets it with BOOT_PRESS of travel left before it
    meets the cover (its stop), and its end stays BUTTON_CLEAR from RESET
    and PWR along the board's edge. Required once the cover and BOOT are in
    the design."""
    plunger = part_named(design, PLUNGER)
    cover = part_named(design, COVER)
    tm = design.terminal_meshes
    if plunger is None:
        if cover is not None and BOOT in tm:
            return [f"{COVER}: no {PLUNGER} works {BOOT} with the cover on"]
        return []
    missing = [n for n in (BOOT, RESET, PWR) if n not in tm]
    if missing:
        return [f"{PLUNGER}: the design has no {', '.join(missing)}"]
    if cover is None:
        return [f"{PLUNGER}: no {COVER} to slide through"]
    pv = plunger.mesh.triangles.reshape(-1, 3)
    boot = np.asarray(tm[BOOT].bounds)
    off = boot.mean(axis=0) - (pv.min(axis=0) + pv.max(axis=0)) / 2
    k = int(np.argmax(np.abs(off[:2])))
    e = 1 - k
    d = np.zeros(3)
    d[k] = 1.0 if off[k] > 0 else -1.0
    failures = []
    # The gap to BOOT: rays back from BOOT's near face to the plunger.
    near = boot[0][k] if d[k] > 0 else boot[1][k]
    f = np.linspace(0.1, 0.9, 5)
    origins = np.array([[near if i == k else (boot[0][i] + u * (boot[1][i] - boot[0][i]) if i == e
                                             else boot[0][i] + w * (boot[1][i] - boot[0][i])) for i in range(3)]
                        for u in f for w in f])
    # From just inside BOOT, so a plunger resting on it reads 0.
    gap = float(ray_first(origins + d * 1e-2, -d, plunger.mesh.triangles).min()) - 1e-2
    if not math.isfinite(gap):
        return [f"{PLUNGER}: its end does not lie over {BOOT}"]
    ct = part_tris(cover)
    box = np.array([pv.min(axis=0), pv.max(axis=0)])
    box[0][k], box[1][k] = -1e9, 1e9
    stop = min(float(ray_first(pv, d, tris_near(ct, box)).min()),
               float(ray_first(tris_near(ct, box).reshape(-1, 3), -d, plunger.mesh.triangles).min()
                     if len(tris_near(ct, box)) else math.inf))
    if gap < BOOT_REST_GAP - 1e-6:
        failures.append(f"{PLUNGER}: {gap:.2f} mm from {BOOT} at rest, less than {BOOT_REST_GAP}: it does not clear it")
    if not math.isfinite(stop):
        failures.append(f"{PLUNGER}: nothing of the cover stops it")
    elif gap + BOOT_PRESS > stop + 1e-6:
        failures.append(f"{PLUNGER}: meets its stop after {stop:.2f} mm of travel, before it presses {BOOT} "
                        f"({gap:.2f} mm away, and {BOOT_PRESS} of the button's travel)")
    tip = pv[pv @ d >= (pv @ d).max() - PLUNGER_TIP]
    p0, p1 = tip[:, e].min(), tip[:, e].max()
    for name in (RESET, PWR):
        bb = np.asarray(tm[name].bounds)
        sep = max(bb[0][e] - p1, p0 - bb[1][e])
        if sep < BUTTON_CLEAR - 1e-6:
            failures.append(f"{PLUNGER}: its end is {sep:.2f} mm from {name} along the board's edge, less than "
                            f"{BUTTON_CLEAR}")
    return failures


# The access envelopes with the cover off: each zone, the held part whose
# port it serves and the plug it must take. Source: design.md, "The bridge
# board, its screen and its buttons" and "Power chain details".
ACCESS_PREFIX = "zone/access/"
ACCESS = {
    "zone/access/s2040-usbc": ("held/servo-2040", "usb-c"),
    "zone/access/ws35-usbc": (WS35, "usb-c"),
    "zone/access/ws35-tf": (WS35, "tf"),
}
DISCONNECT = "terminal/bridge-5v-disconnect"
DISCONNECT_ZONE = "zone/access/bridge-5v-disconnect"
# A microSD card, 15 x 11 x 1.0 mm (SD Association's physical layer
# specification), drawn out along its length.
TF_CARD = (15.0, 11.0, 1.0)
# An envelope starts at its port's part: at most this from its box. Source: chosen.
ACCESS_TOUCH = 0.5


# The cable's bend beyond a USB-C plug: zone/access/<port>-cable, from the
# plug's far end, at least USB_CABLE_BEND_R further along the axis and above
# the plug. Source: design.md, "Wiring constraints from the user".
CABLE_BEND = "USB_CABLE_BEND_R"


def cable_failures(design: Design, zone: str, zb: np.ndarray, ob: np.ndarray, k: int, bend: float) -> list[str]:
    """The cable zone of a USB-C envelope zb (leaving its part's box ob
    along axis k): it starts at the plug's far end, spans the plug's section
    there (across and from its bottom), reaches USB_CABLE_BEND_R beyond it
    and rises USB_CABLE_BEND_R above the plug's top."""
    name = zone + "-cable"
    c = design.zone_meshes.get(name)
    if c is None:
        return [f"{zone}: no {name} keeps room for the cable to bend away beyond the plug"]
    cb = np.asarray(c.bounds)
    out = 1 if zb.mean(axis=0)[k] > ob.mean(axis=0)[k] else 0   # the side the plug leaves by
    far = zb[out][k]
    start, reach = (cb[0][k], cb[1][k] - far) if out else (cb[1][k], far - cb[0][k])
    failures = []
    j = next(i for i in (0, 1) if i != k)   # the plug's horizontal cross axis
    if (cb[0][j] > zb[0][j] + 1e-3 or cb[1][j] < zb[1][j] - 1e-3 or cb[0][2] > zb[0][2] + 1e-3
            or cb[1][2] < zb[0][2] or cb[0][j] > zb[1][j] or cb[1][j] < zb[0][j]):
        failures.append(f"{name}: does not span the plug's section where it leaves the plug")
    if abs(start - far) > ACCESS_TOUCH:
        failures.append(f"{name}: starts {abs(start - far):.2f} mm from the plug's far end; it must start there")
    if reach < bend - 1e-3:
        failures.append(f"{name}: reaches {reach:.1f} mm beyond the plug, less than {CABLE_BEND} ({bend:g})")
    if cb[1][2] - zb[1][2] < bend - 1e-3:
        failures.append(f"{name}: rises {cb[1][2] - zb[1][2]:.1f} mm above the plug, less than {CABLE_BEND} ({bend:g})")
    return failures


def check_access(design: Design) -> list[str]:
    """Once printed parts are drawn (in the footprint study, which names
    USB_CABLE_BEND_R, the USB-C ports' only): each port's access envelope is
    declared, starts at its part and takes its plug (USB_C_PLUG_* or a TF
    card) along the axis it leaves the part by; the bridge's 5 V disconnect
    connector lies in its envelope, which lies outside the board's
    footprint and reaches up past the board's top; with USB_CABLE_BEND_R,
    each USB-C envelope's cable zone keeps room for the cable's bend
    (cable_failures). check_overlaps fails any part that enters an envelope,
    the cover and its bumpers apart (they come off)."""
    p = params_of(design)
    study = not design.parts and CABLE_BEND in p
    if not design.parts and not study:
        return []
    failures = []
    for zone, (owner, kind) in ACCESS.items():
        if owner not in design.held or (study and kind != "usb-c"):
            continue
        z = design.zone_meshes.get(zone)
        what = "USB-C port" if kind == "usb-c" else "TF slot"
        if z is None:
            failures.append(f"{owner}: no {zone} envelope keeps its {what} reachable")
            continue
        if kind == "usb-c":
            keys = ("USB_C_PLUG_LENGTH", "USB_C_PLUG_WIDTH", "USB_C_PLUG_THICKNESS")
            if any(key not in p for key in keys):
                failures.append(f"{zone}: the design has no {', '.join(keys)}")
                continue
            need = (p[keys[0]], p[keys[1]], p[keys[2]])
        else:
            need = TF_CARD
        zb, ob = np.asarray(z.bounds), np.asarray(design.held[owner].bounds)
        sep = np.maximum(zb[0] - ob[1], ob[0] - zb[1])
        k = int(np.argmax(sep))
        ext = zb[1] - zb[0]
        cross = sorted(ext[i] for i in range(3) if i != k)
        if sep[k] > ACCESS_TOUCH or sep[k] < -ACCESS_TOUCH:
            failures.append(f"{zone}: starts {sep[k]:.2f} mm from {owner}; it must start at its {what} (within "
                            f"{ACCESS_TOUCH})")
        if ext[k] < need[0] - 1e-3 or cross[0] < min(need[1:]) - 1e-3 or cross[1] < max(need[1:]) - 1e-3:
            failures.append(f"{zone}: {ext[k]:.1f} mm long by {cross[1]:.1f} x {cross[0]:.1f}, smaller than the "
                            f"{'USB-C plug' if kind == 'usb-c' else 'TF card'} ({need[0]:g} by {need[1]:g} x {need[2]:g})")
        mid = zb.mean(axis=0)
        if any(not ob[0][i] - 1e-3 <= mid[i] <= ob[1][i] + 1e-3 for i in range(3) if i != k):
            failures.append(f"{zone}: its middle lies off {owner}'s face it leaves by")
        if kind == "usb-c" and CABLE_BEND in p:
            failures += cable_failures(design, zone, zb, ob, k, p[CABLE_BEND])
    if DISCONNECT in design.terminal_meshes:
        tb = np.asarray(design.terminal_meshes[DISCONNECT].bounds)
        z = design.zone_meshes.get(DISCONNECT_ZONE)
        if z is None:
            failures.append(f"{DISCONNECT}: no {DISCONNECT_ZONE} envelope keeps it reachable")
        else:
            zb = np.asarray(z.bounds)
            if (zb[0] > tb[0] + 1e-3).any() or (zb[1] < tb[1] - 1e-3).any():
                failures.append(f"{DISCONNECT_ZONE}: does not hold {DISCONNECT}")
            board = design.held.get(WS35)
            if board is not None:
                fb = np.asarray(board.bounds)
                for name, bb in ((DISCONNECT, tb), (DISCONNECT_ZONE, zb)):
                    if bounds_overlap(bb[:, :2], fb[:, :2]):
                        failures.append(f"{name}: under {WS35}'s footprint; the disconnect is reached without "
                                        f"reaching under the board")
                if zb[1][2] < fb[1][2] - 1e-3:
                    failures.append(f"{DISCONNECT_ZONE}: ends at z {zb[1][2]:.2f}, below the board's top "
                                    f"({fb[1][2]:.2f}): it is not reached from above with the cover off")
    return failures


# ----------------------------------------------------------------- heat-set insert cavities (task 4.3b)

INSERT_PREFIX = "zone/insert/"
SCREW_INSERT_PREFIX = "zone/screw-insert/"
# The cavity's diameters and depth equal the named measurements within
# this. Source: tasks.md, task 4.3b (0.02 mm).
INSERT_TOL = 0.02
# Diameters are read this far inside the cavity's ends and extrapolated to
# them (the taper is straight). Source: chosen.
INSERT_PROBE = 0.05
# A horizontal cavity's teardrop roof fills the sector within this of its
# up direction; its diameters are read outside it. Source: chosen, beyond a
# 45° teardrop's tangent points.
TEARDROP_SECTOR = 50.0
INSERT_AZIMUTHS = 72


def cap_axis(mesh: trimesh.Trimesh) -> np.ndarray:
    """A cylinder's axis: the normal of its largest planar area (its caps).
    Each normal is turned so that its first non-zero component is positive,
    so the two caps count together and an axis off the coordinate axes
    keeps its direction (abs() would fold (-1, 1, 0) onto (1, 1, 0))."""
    n = np.asarray(mesh.face_normals, dtype=float)
    lead = np.argmax(np.abs(n) > 1e-6, axis=1)
    n = n * np.sign(n[np.arange(len(n)), lead])[:, None]
    normals = np.round(n, 4) + 0.0
    keys, inv = np.unique(normals, axis=0, return_inverse=True)
    area = np.bincount(inv.ravel(), weights=mesh.area_faces)
    a = keys[int(np.argmax(area))].astype(float)
    return a / np.linalg.norm(a)


def insert_failures(design: Design) -> list[str]:
    """Each declared cavity (zone/insert/<name>, a cylinder on its axis
    from its mouth over its depth) in the printed part round it: mouth and
    bottom diameters INSERT_M3_MOUTH_D and _BOTTOM_D and depth
    INSERT_M3_DEPTH within INSERT_TOL, no chamfer at the mouth, a relief
    hole of INSERT_M3_RELIEF_D at least INSERT_M3_RELIEF_EXTRA deeper,
    INSERT_M3_WALL of material round the cavity and below the relief's end
    (unless it runs through), and a teardrop pointing up where the axis is
    not vertical as printed. Each screw position that takes such an insert
    (zone/screw-insert/<name>) has its cavity zone/insert/<name>, on its axis."""
    inserts = {n: m for n, m in design.zone_meshes.items() if n.startswith(INSERT_PREFIX)}
    screws = {n: m for n, m in design.zone_meshes.items() if n.startswith(SCREW_INSERT_PREFIX)}
    failures = []
    for name, mesh in sorted(screws.items()):
        cavity = INSERT_PREFIX + name[len(SCREW_INSERT_PREFIX):]
        if cavity not in inserts:
            failures.append(f"{name}: a screw position that takes an M3 x 4.6 x 4.0 insert, but no {cavity} cavity is "
                            f"declared for it")
            continue
        a, b = cap_axis(mesh), cap_axis(inserts[cavity])
        ca, cb = np.asarray(mesh.bounds).mean(axis=0), np.asarray(inserts[cavity].bounds).mean(axis=0)
        off = (cb - ca) - ((cb - ca) @ a) * a
        if abs(a @ b) < 0.999 or np.linalg.norm(off) > 0.1:
            failures.append(f"{name}: not on the axis of its cavity {cavity}")
    if not inserts:
        return failures
    p = params_of(design)
    keys = ("INSERT_M3_MOUTH_D", "INSERT_M3_BOTTOM_D", "INSERT_M3_DEPTH", "INSERT_M3_RELIEF_D",
            "INSERT_M3_RELIEF_EXTRA", "INSERT_M3_WALL")
    if any(k not in p for k in keys):
        return failures + [f"{INSERT_PREFIX}: the design has no {', '.join(k for k in keys if k not in p)}"]
    mouth_d, bottom_d, depth_n = p["INSERT_M3_MOUTH_D"], p["INSERT_M3_BOTTOM_D"], p["INSERT_M3_DEPTH"]
    relief_d, extra, wall = p["INSERT_M3_RELIEF_D"], p["INSERT_M3_RELIEF_EXTRA"], p["INSERT_M3_WALL"]
    # Each printed copy, with its print direction where it stands (the first
    # copy's bed face turned as the copy is).
    owners = []
    for part in design.parts:
        if part.down is None:
            continue
        r0 = np.linalg.inv(part.first.transform[:3, :3])
        for c_, t in zip(part.copies, placed_meshes(part)):
            owners.append((part, t, c_.transform[:3, :3] @ r0 @ part.down))
    for name, mesh in sorted(inserts.items()):
        zb = np.asarray(mesh.bounds)
        c = zb.mean(axis=0)
        axis = cap_axis(mesh)
        half = float(np.ptp(np.asarray(mesh.vertices) @ axis)) / 2
        e1, e2 = axis_frame(axis)
        # The owner: the copy whose material surrounds the cavity's middle.
        ring = np.array([c + v * (mouth_d / 2 + 0.5) for v in (e1, -e1, e2, -e2)])
        best = max(((int(inside_mesh(ring, t).sum()), k) for k, (_, t, _) in enumerate(owners)), default=(0, -1))
        if best[0] < 2:
            failures.append(f"{name}: lies in no printed part (none surrounds its middle)")
            continue
        part, tris, down = owners[best[1]]
        probe_r = (relief_d / 2 + bottom_d / 2) / 2
        ends = []
        for s in (1.0, -1.0):
            end = c + s * axis * half
            # Four probes round the axis (one may fall in a teardrop's roof).
            pts = np.array([end + s * axis * 0.5 + v * probe_r for v in (e1, -e1, e2, -e2)])
            ends.append((end, -s * axis, int(inside_mesh(pts, tris).sum()) >= 2))
        mouths = [(end, a) for end, a, solid in ends if not solid]
        if len(mouths) != 1:
            failures.append(f"{name}: cannot tell its mouth (air beyond {'both' if len(mouths) == 2 else 'neither'} "
                            f"of its ends)")
            continue
        m, a = mouths[0]
        e1, e2 = axis_frame(a)
        up = -down / np.linalg.norm(down)
        vertical = abs(a @ up) > 1 - 1e-3
        az = np.linspace(0, 2 * math.pi, INSERT_AZIMUTHS, endpoint=False)
        dirs = np.outer(np.cos(az), e1) + np.outer(np.sin(az), e2)
        if vertical:
            side = np.ones(len(az), dtype=bool)
        else:
            u = up - (up @ a) * a
            u /= np.linalg.norm(u)
            side = dirs @ u < math.cos(math.radians(TEARDROP_SECTOR))
        end_t = ray_first(m[None], a, tris)[0]

        def radii(s: float) -> np.ndarray:
            return ray_first(np.repeat((m + a * s)[None], len(az), axis=0), dirs, tris)

        def dia(s: float) -> float:
            return 2 * float(np.mean(radii(s)[side]))

        label = f"{name} (in {part.name})"
        # The cavity's depth: where the radius steps down to the relief's.
        step_r = (bottom_d / 2 + relief_d / 2) / 2
        lim = min(end_t, depth_n + extra + 2.0) if math.isfinite(end_t) else depth_n + extra + 2.0

        def wide(s: float) -> bool:
            return float(np.mean(radii(s)[side])) > step_r

        s_lo, s_hi = INSERT_PROBE, None
        for s in np.arange(INSERT_PROBE, lim, 0.1):
            if wide(s):
                s_lo = s
            else:
                s_hi = s
                break
        if s_hi is None:
            depth = lim
        else:
            for _ in range(20):
                mid = (s_lo + s_hi) / 2
                s_lo, s_hi = (mid, s_hi) if wide(mid) else (s_lo, mid)
            depth = (s_lo + s_hi) / 2
        d1, d2 = dia(INSERT_PROBE), dia(max(INSERT_PROBE, depth - INSERT_PROBE))
        span = max(depth - 2 * INSERT_PROBE, 1e-6)
        dm = d1 - (d2 - d1) / span * INSERT_PROBE
        db = d2 + (d2 - d1) / span * INSERT_PROBE
        if abs(depth - depth_n) > INSERT_TOL:
            failures.append(f"{label}: {depth:.2f} mm deep, not INSERT_M3_DEPTH {depth_n:g} ± {INSERT_TOL}")
        if abs(dm - mouth_d) > INSERT_TOL:
            failures.append(f"{label}: mouth Ø{dm:.2f}, not Ø{mouth_d:.2f} (INSERT_M3_MOUTH_D ± {INSERT_TOL})")
        if abs(db - bottom_d) > INSERT_TOL:
            failures.append(f"{label}: bottom Ø{db:.2f}, not Ø{bottom_d:.2f} (INSERT_M3_BOTTOM_D ± {INSERT_TOL}): "
                            f"a cavity tapers from its mouth to its bottom")
        d_in = dia(0.5)
        if d1 - d_in > INSERT_TOL + (mouth_d - bottom_d) / depth_n * 0.5:
            failures.append(f"{label}: a chamfer at its mouth (Ø{d1:.2f} at the face, Ø{d_in:.2f} 0.5 mm in); the "
                            f"insert must sit flush")
        through = not math.isfinite(end_t)
        relief = math.inf if through else end_t - depth

        def bore(s: float) -> float:
            # the median, so one ray grazing a facet's edge cannot open it
            return float(np.median(radii(s)[side]))

        # Where it leaves the part: the bore widens past the relief (into a
        # recess, or into a hollow of the part such as a cover's inside,
        # beyond which the axis meets the part again) or opens into air. A
        # widening after which the bore narrows to the relief again (within
        # INSERT_M3_RELIEF_EXTRA + 2 mm, before the axis meets the part) is a
        # slot across a blind relief, not a way out. Either way the relief runs INSERT_M3_RELIEF_EXTRA at its
        # diameter first (spec: "Heat-set insert holes"), so the screw's tip
        # has that much free and the insert a floor under it.
        bore_max = relief_d / 2 + 4 * INSERT_TOL
        opens = math.inf
        for s in np.arange(depth + 0.05, depth + extra + 2.0 if through else min(end_t, depth + extra + 2.0), 0.05):
            if not bore(s) <= bore_max:
                opens = s - depth
                if through or not any(bore(q) <= bore_max
                                      for q in np.arange(s + 0.05, min(end_t, s + extra + 2.0) - 0.05, 0.05)):
                    relief, through = s - depth, True
                break
        if opens < extra - INSERT_TOL and relief >= extra - INSERT_TOL:
            # a slot across it before it has run its length
            failures.append(f"{label}: its relief hole opens {opens:.2f} mm below the cavity, before it has run "
                            f"INSERT_M3_RELIEF_EXTRA ({extra:g}) at Ø{relief_d:g}")
        elif relief < extra - INSERT_TOL:
            failures.append(f"{label}: its relief hole goes {max(relief, 0):.2f} mm below the cavity, less than "
                            f"INSERT_M3_RELIEF_EXTRA ({extra:g}) at Ø{relief_d:g}" if relief > 1e-3 else
                            f"{label}: no relief hole below the cavity (Ø{relief_d:g}, at least {extra:g} deeper)")
        else:
            # Its diameter over the INSERT_M3_RELIEF_EXTRA it must reach.
            reach = min(extra, relief)
            for s in depth + np.linspace(min(0.2, reach / 4), reach - min(0.2, reach / 4), 4):
                dr = dia(s)
                if abs(dr - relief_d) > INSERT_TOL:
                    failures.append(f"{label}: relief hole Ø{dr:.2f} at {s - depth:.2f} mm below the cavity, not "
                                    f"Ø{relief_d:g} (INSERT_M3_RELIEF_D) over INSERT_M3_RELIEF_EXTRA ({extra:g})")
                    break
        # Material round it: rays out from the wall, and on from the relief's end.
        thin = math.inf
        where = None
        wall_s = list(np.linspace(INSERT_PROBE, depth - INSERT_PROBE, 9))
        if relief > 1e-3:
            reach = min(relief, extra + 1.0)
            wall_s += list(depth + np.linspace(min(0.2, reach / 4), reach - min(0.2, reach / 4), 4))
        # These rays run half a step off the azimuths above: a ray exactly
        # along the side of a teardrop's roof grazes the roof's own corner
        # (on a tapered cavity the roof, drawn to the mouth's radius, stands
        # a few hundredths proud of the narrower wall there).
        dirs_m = np.outer(np.cos(az + math.pi / INSERT_AZIMUTHS), e1) + \
            np.outer(np.sin(az + math.pi / INSERT_AZIMUTHS), e2)
        for s in wall_s:
            r = ray_first(np.repeat((m + a * s)[None], len(az), axis=0), dirs_m, tris)
            ok = np.isfinite(r)
            origins = m + a * s + dirs_m[ok] * (r[ok, None] + 1e-4)
            t = ray_first(origins, dirs_m[ok], tris)
            if len(t) and t.min() < thin:
                thin, where = float(t.min()), origins[int(np.argmin(t))]
        if not through:
            t = ray_first((m + a * (end_t + 1e-4))[None], a, tris)[0]
            if t < thin:
                thin, where = t, m + a * end_t
        if thin < wall - 1e-3:
            failures.append(f"{label}: {thin:.2f} mm of material round it near {fmt(where)}, less than the "
                            f"{wall:g} mm minimum (INSERT_M3_WALL)")
        if not vertical:
            r_mid = float(np.mean(radii(depth / 2)[side]))
            r_up = float(ray_first((m + a * depth / 2)[None], u, tris)[0])
            if r_up < r_mid * math.sqrt(2) - 0.05:
                failures.append(f"{label}: horizontal as printed but round: it must be a teardrop pointing up")
    return failures


# ----------------------------------------------------------------- markings (task 4.4)

# Every stroke of a marking at least STROKE_MIN wide; an engraving on a bed
# face at most ENGRAVING_MAX_WIDTH wide. Source: spec, "Markings".
STROKE_MIN = 0.8
ENGRAVING_MAX_WIDTH = 3.0
# An engraving: a planar floor sunk at most this below the faces round it.
# Source: chosen (design.md: 0.6 mm grooves and inlays).
ENGRAVING_MAX_DEPTH = 1.2
# The stroke test opens each marking by a disc of STROKE_MIN on a raster of
# MARK_RASTER, with exact distances to its outline (narrow_failure): its
# tolerance is one raster step. Source: chosen.
MARK_RASTER = 0.025


def plane_basis(n: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
    return axis_frame(np.asarray(n, dtype=float))


def points_in_triangles(pts: np.ndarray, tri2: np.ndarray) -> np.ndarray:
    """For 2D points, whether each lies in any of the 2D triangles."""
    inside = np.zeros(len(pts), dtype=bool)
    for t in tri2:
        a, b, c = t
        v0, v1 = c - a, b - a
        d00, d01, d11 = v0 @ v0, v0 @ v1, v1 @ v1
        den = d00 * d11 - d01 * d01
        if abs(den) < 1e-18:
            continue
        w = pts - a
        d02, d12 = w @ v0, w @ v1
        u = (d11 * d02 - d01 * d12) / den
        v = (d00 * d12 - d01 * d02) / den
        inside |= (u >= -1e-9) & (v >= -1e-9) & (u + v <= 1 + 1e-9)
    return inside


def narrow_failure(label: str, tri2: np.ndarray, to3d) -> str | None:
    """A marking region (its 2D triangles) narrower than STROKE_MIN: the
    failure, or None. The region is opened by a disc of radius r =
    STROKE_MIN / 2 on a MARK_RASTER raster: a pixel is kept when it lies
    within r + MARK_RASTER / 2 of a centre whose exact distance to the
    outline is at least r - MARK_RASTER / 2. Every stroke narrower than
    STROKE_MIN - MARK_RASTER therefore fails and every stroke of STROKE_MIN
    passes (between them the raster decides). A pixel the opening drops is
    excused only inside the kite it trims at a convex corner that holds the
    disc (its centre, r/sin(θ/2) along the corner's bisector, a centre as
    above): the corner, the two points r'/tan(θ/2) along its edges and the
    point r'/sin(θ/2) along its bisector (r' = r + MARK_RASTER, θ the
    corner's angle)."""
    r = STROKE_MIN / 2
    outline = boundary_segments(np.c_[tri2.reshape(-1, 2), np.zeros(len(tri2) * 3)].reshape(-1, 3, 3))
    if not len(outline):
        return None
    lo, hi = tri2.reshape(-1, 2).min(axis=0), tri2.reshape(-1, 2).max(axis=0)
    pad = r + 3 * MARK_RASTER
    xs = np.arange(lo[0] - pad, hi[0] + pad, MARK_RASTER) + MARK_RASTER / 2
    ys = np.arange(lo[1] - pad, hi[1] + pad, MARK_RASTER) + MARK_RASTER / 2
    gx, gy = np.meshgrid(xs, ys, indexing="ij")
    pts = np.c_[gx.ravel(), gy.ravel()]
    img = points_in_triangles(pts, tri2)
    dist = np.zeros(len(pts))
    dist[img] = segment_distances(np.c_[pts[img], np.zeros(int(img.sum()))], outline)
    centres = (img & (dist >= r - MARK_RASTER / 2)).reshape(gx.shape)
    rd = (r + MARK_RASTER / 2) / MARK_RASTER
    n = int(math.ceil(rd))
    offs = [(a, b) for a in range(-n, n + 1) for b in range(-n, n + 1) if a * a + b * b <= rd * rd]
    opened = np.zeros_like(centres)
    for a, b in offs:
        sx = slice(max(a, 0), centres.shape[0] + min(a, 0))
        dx = slice(max(-a, 0), centres.shape[0] + min(-a, 0))
        sy = slice(max(b, 0), centres.shape[1] + min(b, 0))
        dy = slice(max(-b, 0), centres.shape[1] + min(-b, 0))
        opened[dx, dy] |= centres[sx, sy]
    removed = img & ~opened.ravel()
    if not removed.any():
        return None
    rp = pts[removed]
    excused = np.zeros(len(rp), dtype=bool)
    ends: dict = {}
    for sgm in outline:
        for q, o in ((sgm[0], sgm[1]), (sgm[1], sgm[0])):
            ends.setdefault(tuple(np.round(q[:2], 5)), []).append(o[:2] - q[:2])
    rk = r + MARK_RASTER
    for q, vs in ends.items():
        if len(vs) != 2:
            continue
        u, v = vs[0] / np.linalg.norm(vs[0]), vs[1] / np.linalg.norm(vs[1])
        theta = math.acos(float(np.clip(u @ v, -1, 1)))
        bis = u + v
        if theta > math.pi - 1e-6 or np.linalg.norm(bis) < 1e-9:
            continue
        bis /= np.linalg.norm(bis)
        q = np.array(q)
        # Convex: just inside the corner, between its two edges, is the region.
        if not points_in_triangles((q + bis * 0.01)[None], tri2)[0]:
            continue
        # Only where a disc of STROKE_MIN fits into the corner: a feature too
        # small to hold one is narrow, however many corners it has.
        c0 = q + bis * r / math.sin(theta / 2)
        if not (points_in_triangles(c0[None], tri2)[0]
                and segment_distances(np.r_[c0, 0.0][None], outline)[0] >= r - MARK_RASTER / 2 - 1e-9):
            continue
        t1, t2 = q + u * rk / math.tan(theta / 2), q + v * rk / math.tan(theta / 2)
        c = q + bis * rk / math.sin(theta / 2)
        excused |= points_in_triangles(rp, np.array([[q, t1, c], [q, c, t2]]))
    rp = rp[~excused]
    if not len(rp):
        return None
    w = 2 * segment_distances(np.c_[rp, np.zeros(len(rp))], outline)
    worst = rp[int(np.argmax(w))]
    return (f"{label}: a stroke about {w.max():.1f} mm wide near {fmt(to3d(worst))}, narrower than {STROKE_MIN} mm")


def planar_regions(tris: np.ndarray, picked: np.ndarray, n: np.ndarray) -> list[np.ndarray]:
    """The picked triangles in connected regions of one plane (square to n)."""
    out = []
    levels = np.round(tris[picked].mean(axis=1) @ n, 4)
    idx = np.flatnonzero(picked)
    for lv in np.unique(levels):
        sel = np.zeros(len(tris), dtype=bool)
        sel[idx[levels == lv]] = True
        out += triangle_regions(tris, sel)
    return out


def check_markings(design: Design) -> list[str]:
    """Every inlay's strokes (its faces towards the bed) and every
    engraving's (a planar floor sunk at most ENGRAVING_MAX_DEPTH below all
    the faces round it, on a face square to the print direction) at least
    STROKE_MIN wide; an engraving in a bed face at most ENGRAVING_MAX_WIDTH
    wide."""
    failures = []
    for part in design.parts:
        if part.down is None:
            continue
        down = part.down / np.linalg.norm(part.down)
        for inlay in part.inlays:
            tris = inlay.mesh.triangles
            facing = inlay.mesh.face_normals @ down > 1 - 1e-6
            for region in planar_regions(tris, facing, down):
                failures += _region_strokes(inlay.name, tris[region], down)
        tris = part.mesh.triangles
        normals = part.mesh.face_normals
        inlay_tris = np.concatenate([i.mesh.triangles for i in part.inlays]) if part.inlays else np.zeros((0, 3, 3))
        bed = float((tris.reshape(-1, 3) @ down).max())
        for n in (down, -down):
            picked = normals @ n > 1 - 1e-6
            for region in planar_regions(tris, picked, n):
                rt = tris[region]
                if len(inlay_tris) and (point_triangle_distances(rt.mean(axis=1), inlay_tris) < ON_FACE).all():
                    continue  # an inlay's pocket floor
                level = float(rt[0, 0] @ n)
                outline = boundary_segments(rt)
                if not len(outline):
                    continue
                e1, e2 = plane_basis(n)
                mids = outline.mean(axis=1)
                along = outline[:, 1] - outline[:, 0]
                side = np.cross(n, along)
                side /= np.maximum(np.linalg.norm(side, axis=1, keepdims=True), 1e-12)
                tri2 = np.stack([rt @ e1, rt @ e2], axis=-1)
                # Just outside each outline edge (whichever side is off the region).
                cand = np.concatenate([mids + side * 0.1, mids - side * 0.1])
                off = ~points_in_triangles(np.c_[cand @ e1, cand @ e2], tri2)
                first = np.where(off[:len(mids)], 0, len(mids)) + np.arange(len(mids))
                keep = off[first]
                if not keep.any():
                    continue
                out_pts = cand[first[keep]]
                t = ray_first(out_pts + n * 1000.0, -n, tris)
                rise = (out_pts @ n + 1000.0 - t) - level
                if not (np.isfinite(t).all() and (rise > 1e-3).all() and (rise <= ENGRAVING_MAX_DEPTH + 1e-3).all()):
                    continue
                failures += _region_strokes(part.name, rt, n, engraving=True)
                # In a bed face: the faces round it lie on the bed.
                if n @ down > 0 and np.allclose(out_pts @ n + 1000.0 - t, bed, atol=1e-3):
                    samples = region_samples(rt)
                    width = 2 * float(segment_distances(samples, outline).max())
                    if width > ENGRAVING_MAX_WIDTH + 1e-3:
                        failures.append(f"{part.name}: an engraving {width:.1f} mm wide on its bed face near "
                                        f"{fmt(rt.mean(axis=(0, 1)))}, wider than {ENGRAVING_MAX_WIDTH} mm")
    return failures


def _region_strokes(label: str, rt: np.ndarray, n: np.ndarray, engraving: bool = False) -> list[str]:
    e1, e2 = plane_basis(n)
    o = rt[0, 0]
    tri2 = np.stack([(rt - o) @ e1, (rt - o) @ e2], axis=-1)
    found = narrow_failure(f"{label}{' (an engraving)' if engraving else ''}", tri2,
                           lambda q: o + q[0] * e1 + q[1] * e2)
    return [found] if found else []


# The table's columns after the name: Value, Status, Source, Read by,
# Measured. Source: the README's "Measure before printing".
README_MEASURED = 4


def readme_table(readme: str) -> dict[str, tuple[str, str | None]]:
    """The README's "Measure before printing" table: each row's name (first
    column), its value (second column, backticks stripped) and its Measured
    column's record (None for "not yet", empty or no such column)."""
    found = re.search(r"^## Measure before printing\n(.*?)(?=^## |\Z)", readme, re.M | re.S)
    if not found:
        return {}
    rows = {}
    for line in found.group(1).splitlines():
        row = re.match(r"^\|\s*`([A-Z0-9_]+)`\s*\|(.*)\|\s*$", line)
        if not row:
            continue
        cells = [c.strip() for c in row.group(2).split("|")]
        measured = None
        if len(cells) > README_MEASURED and cells[README_MEASURED] not in ("", "not yet"):
            measured = cells[README_MEASURED]
        rows[row.group(1)] = (cells[0].strip("`").strip(), measured)
    return rows


UNIT_TO_MODEL = {"mm": 1.0, "deg": math.pi / 180, "": 1.0}


def measurement_failures(parameters: dict[str, dict], measurements: dict[str, dict], readme: str) -> list[str]:
    """Each measurement equals the design's parameter of its name; each
    parameter in the measurements group has an entry; each entry has a
    source, a status and a reader (`read_by`); each nominal or measured one
    is in the README's table, and each value in that table equals the
    design's parameter."""
    failures = []
    listed = readme_table(readme)
    for name, entry in sorted(measurements.items()):
        unit = entry.get("unit", "")
        if unit not in UNIT_TO_MODEL:
            failures.append(f"{name}: unit {unit!r} is none of {sorted(UNIT_TO_MODEL)}")
            continue
        if not str(entry.get("source", "")).strip():
            failures.append(f"{name}: no source")
        if entry.get("status") not in MEASUREMENT_STATUSES:
            failures.append(f"{name}: status {entry.get('status')!r} is none of {', '.join(MEASUREMENT_STATUSES)}")
        if entry.get("status") in ("nominal", "measured") and name not in listed:
            failures.append(f"{name}: {entry['status']}, but not in the README's \"Measure before printing\" table")
        read_by = str(entry.get("read_by", ""))
        if (not read_by.startswith(READ_BY_FORMS) or read_by.rstrip() in ("mount.json:", "check.py:")
                or (read_by.startswith("planned:") and not PLANNED_RE.match(read_by))):
            failures.append(f"{name}: read_by {entry.get('read_by')!r} names no reader: it starts with one of "
                            f"{', '.join(repr(f) for f in READ_BY_FORMS)}")
        param = parameters.get(name)
        if param is None:
            failures.append(f"{name}: in measurements.json ({entry.get('value')} {unit}) but no parameter of the "
                            f"design has the name")
            continue
        want = float(entry["value"]) * UNIT_TO_MODEL[unit]
        if not math.isclose(param["value"], want, rel_tol=1e-9, abs_tol=1e-9):
            have = param["value"] / UNIT_TO_MODEL[unit]
            failures.append(f"{name}: the design's parameter is {have:g} {unit}, measurements.json says "
                            f"{entry['value']:g} {unit}")
        if name in listed:
            have = param["value"] / UNIT_TO_MODEL[unit]
            value, measured = listed[name]
            try:
                same = math.isclose(float(value), have, rel_tol=1e-9, abs_tol=1e-9)
            except ValueError:
                same = False
            if not same:
                failures.append(f"{name}: the design's parameter is {have:g} {unit}, the README's table's "
                                f"value is {value!r}")
            # The Measured column is the record of the reading, its method and
            # date. A reading that confirms a reference or drawing value
            # within its task's tolerance is recorded there while the value
            # stays (tasks 2.3, 2.4a), so it is not compared; but a value
            # whose status is measured must have its record.
            if entry.get("status") == "measured" and measured is None:
                failures.append(f"{name}: status measured, but the README's table records no measurement "
                                f"(value, method and date)")
    for name, param in sorted(parameters.items()):
        if param.get("group") == MEASUREMENTS_GROUP and name not in measurements:
            failures.append(f"{name}: a parameter of the '{MEASUREMENTS_GROUP}' group ({param.get('text')}) "
                            f"with no entry in measurements.json")
    return failures


# What the README's "Print orientation" cell says of a part printed as it
# lies in its file (its bed face looking down, -z), and only of such a part.
# Source: v1's parts-table test (test_build.py's ORIENTATION_WORDS), cut down
# to the one phrase a bed face decides.
AS_IN_FILE = "as in the file"
README_PART_COLUMNS = 5


def readme_parts_failures(parts: list[Part], readme: str) -> list[str]:
    """Where the README's "Parts and colours" table (file, part, copies,
    colour, print orientation) disagrees with the built parts: each distinct
    part's print file listed once, with its copies, its colour first in the
    colour cell exactly "<colour>" or "<colour>, <inlay colour> inlays", and
    its print orientation ending in "as in the file" exactly when the part
    prints as it lies in its file (and not naming it otherwise); and no row
    naming a file no part prints from."""
    found_section = re.search(r"^## Parts and colours\n(.*?)(?=^## |\Z)", readme, re.M | re.S)
    body = found_section.group(1) if found_section else ""
    rows = [[c.strip() for c in line.strip().strip("|").split("|")]
            for line in body.splitlines() if line.startswith("| `")]
    names = [r[0].strip("`") for r in rows]
    failures = [f"README: {n} is listed twice in \"Parts and colours\"" for n in sorted({n for n in names
                                                                                      if names.count(n) > 1})]
    listed = dict(zip(names, rows))
    for part in sorted(parts, key=lambda p: p.name):
        name = f"print/{part.name}.{'3mf' if part.inlays else 'stl'}"
        row = listed.pop(name, None)
        if row is None:
            failures.append(f"README: {name} is not in \"Parts and colours\"")
            continue
        if len(row) != README_PART_COLUMNS:
            failures.append(f"README: {name} has {len(row)} columns, not {README_PART_COLUMNS}")
            continue
        if row[2] != str(len(part.copies)):
            failures.append(f"README: {name} copies {row[2]!r}, the design places {len(part.copies)}")
        colour = COLOURS.get(part.appearance, str(part.appearance))
        inlay_colours = sorted({COLOURS.get(i.appearance, str(i.appearance)) for i in part.inlays})
        want = ", ".join([colour] + [f"{c} inlays" for c in inlay_colours])
        if row[3] != want:
            failures.append(f"README: {name} colour {row[3]!r}, the part is {want!r}")
        if part.down is not None:
            flat = bool(np.allclose(np.asarray(part.down, dtype=float), (0.0, 0.0, -1.0), atol=1e-6))
            # "as in the file" as the cell's last clause; anywhere else (a
            # turned part, or "not as in the file") it is wrong.
            says_flat = row[4] == AS_IN_FILE or row[4].endswith(f", {AS_IN_FILE}")
            if flat != says_flat or (not flat and AS_IN_FILE in row[4]):
                failures.append(f"README: {name} orientation {row[4]!r}, but the part prints "
                                f"{'as it lies in its file' if flat else 'turned from its file'} "
                                f"(bed face down {np.round(part.down, 3).tolist()})")
    failures += [f"README: {n} in \"Parts and colours\" is no part's print file" for n in sorted(listed)]
    return failures


def planned_failures(measurements: dict[str, dict], tasks: str | None) -> list[str]:
    """A planned reader names only tasks still open in the change's task list
    (`tasks` its text); with no task list (the change archived), none may
    remain."""
    done = set(re.findall(rf"^- \[x\] ({TASK_ID}) ", tasks or "", re.M))
    failures = []
    for name, entry in sorted(measurements.items()):
        read_by = str(entry.get("read_by", ""))
        if not read_by.startswith("planned:"):
            continue
        if tasks is None:
            failures.append(f"{name}: read_by {read_by!r}, but the change is archived: name its reader")
            continue
        # The readers are the tasks named before the first comma.
        landed = [t for t in re.findall(rf"task ({TASK_ID})\b", read_by.split(",")[0]) if t in done]
        if landed:
            failures.append(f"{name}: read_by {read_by!r}, but task {', '.join(landed)} is done: name its reader")
    return failures


def splitter_failures(held_names) -> list[str]:
    """Each WAGO 221-420 held body has a declared polarity."""
    return [f"{name}: a WAGO 221-420 with no polarity in SPLITTER_POLARITY "
            f"(one of {', '.join(sorted(SPLITTER_POLARITY))})"
            for name in sorted(held_names) if name.startswith(SPLITTER_PREFIX) and name not in SPLITTER_POLARITY]


# The IMU pad: the breakout's centre within this of the body's centre (the
# frame top's z axis), and at least this between its outline and the servo
# converter's. Source: spec delta, "Sensor provisions".
IMU = "held/imu"
CONVERTER = "held/servo-converter"
IMU_MAX_R = 60.0
IMU_CONVERTER_GAP = 10.0
# A boss under the breakout meets it within this. Source: chosen.
IMU_REST = 0.1


def check_sensor_provisions(design: Design, complete: bool = False) -> list[str]:
    """The IMU pad: the breakout (held/imu) centred within IMU_MAX_R of the
    body's centre, its plan outline IMU_CONVERTER_GAP from the servo
    converter's, and resting on printed material in each end quarter of its
    length
    (the pad's two bosses: rays down from its underside meet a printed
    part within IMU_REST). check_overlaps keeps it off every held
    part. With `complete` (the mount, once it has printed parts) the IMU must
    be there."""
    if IMU not in design.held:
        return [f"no {IMU}: the IMU pad has nothing to hold"] if complete and design.parts else []
    b = np.asarray(design.held[IMU].bounds)
    c = b.mean(axis=0)
    failures = []
    r = float(np.hypot(c[0], c[1]))
    if r > IMU_MAX_R + MESH_TOL:
        failures.append(f"{IMU}: centred {r:.1f} mm from the body's centre, more than {IMU_MAX_R:g}")
    if CONVERTER in design.held:
        o = np.asarray(design.held[CONVERTER].bounds)
        gap = float(np.linalg.norm(np.maximum(np.maximum(o[0][:2] - b[1][:2], b[0][:2] - o[1][:2]), 0)))
        if gap < IMU_CONVERTER_GAP - MESH_TOL:
            failures.append(f"{IMU}: its outline is {gap:.1f} mm from {CONVERTER}'s, less than {IMU_CONVERTER_GAP:g}")
    if design.parts:
        printed = np.concatenate([t for part in design.parts for t in placed_meshes(part)])
        k = int(np.argmax(b[1][:2] - b[0][:2]))   # along its length
        u = np.linspace(b[0][0] + 0.2, b[1][0] - 0.2, 25)
        v = np.linspace(b[0][1] + 0.2, b[1][1] - 0.2, 19)
        pts = np.array([(x, y, b[0][2] + 0.01) for x in u for y in v])
        rest = ray_first(pts, (0, 0, -1), tris_near(printed, np.array([b[0] - 1, b[1]]))) <= IMU_REST + 0.01
        quarter = (b[1][k] - b[0][k]) / 4
        ends = [(pts[rest][:, k] < b[0][k] + quarter).any(), (pts[rest][:, k] > b[1][k] - quarter).any()]
        if not all(ends):
            failures.append(f"{IMU}: does not rest on printed bosses at both ends of its length (the pad's two "
                            f"bosses)")
    return failures


# ----------------------------------------------------------------- ties, sleeves and the frame (task 5.3)

# The frame top's model the deck stands on, in the mount's coordinates
# (z 16 to 25.75, centred; the parametric Frame Top in
# hardware/parametric-reference-parts/aecert-hexapod-v1/frame.json is
# modelled from it). Source: v1's FRAME_STL.
FRAME_TOP_STL = ROOT / "hardware" / "aecert-hexapod-v1" / "stl" / "Frame Top.stl"
# A cable-tie hole or wire slot through the deck: zone/tie/<name>, a box
# over the hole's footprint through the deck's thickness. Source: design.md,
# "Ties, sleeves and the frame (task 5.3)".
TIE_PREFIX = "zone/tie/"
# The other openings through the deck that must open onto free space over the
# frame: the I²C pass-through, the end-stop entry and the servo lead entries
# (by their terminals). Source: spec, "Sensor provisions" (Pass-through over
# open frame), "Servo lead entry".
FRAME_OPENING_TERMINALS = ("terminal/i2c-pass-through", "terminal/end-stop-entry")
SERVO_ENTRY_PREFIX = "terminal/servo-lead-entry-"
# Free space under each tie hole and slot, measured down to the frame top's
# model. Source: spec, "Cable routes" (Ties over open frame); v1's TIE_GAP.
TIE_GAP = 1.5
# Each inline part's heat-shrink sleeve, by its held body: the measurements of
# the sleeve (diameter, length) and of what it carries (diameter, length; None
# where the part has no single body). Source: spec, "Cable routes" (each route
# wide enough to carry its part in heat-shrink); measurements.json.
SLEEVES = {
    "held/schottky": ("SCHOTTKY_SLEEVE_D", "SCHOTTKY_SLEEVE_LENGTH", "SCHOTTKY_BODY_D", "SCHOTTKY_BODY_LENGTH"),
    "held/divider": ("DIVIDER_SLEEVE_D", "DIVIDER_SLEEVE_LENGTH", None, None),
}

_frame_tris: np.ndarray | None = None


def frame_top_tris() -> np.ndarray:
    """The frame top's model's triangles, read once."""
    global _frame_tris
    if _frame_tris is None:
        if not FRAME_TOP_STL.exists():
            raise CheckError(f"{FRAME_TOP_STL.relative_to(ROOT)}: the frame top's model is missing")
        _frame_tris = load_stl(FRAME_TOP_STL).triangles
    return _frame_tris


def tris_meeting_box(tris: np.ndarray, box: np.ndarray) -> np.ndarray:
    """For each triangle, whether it meets the box (two corners), touching
    included: the separating axis test on the box's three axes, the
    triangle's normal and the nine cross products of their edges, so a
    triangle crossing the box with none of its corners inside is found."""
    if len(tris) == 0:
        return np.zeros(0, dtype=bool)
    c, h = box.mean(axis=0), (box[1] - box[0]) / 2
    v = tris - c
    ok = np.ones(len(v), dtype=bool)
    for i in range(3):
        ok &= (v[:, :, i].min(axis=1) <= h[i]) & (v[:, :, i].max(axis=1) >= -h[i])
    edges = [v[:, 1] - v[:, 0], v[:, 2] - v[:, 1], v[:, 0] - v[:, 2]]
    n = np.cross(edges[0], edges[1])
    ok &= np.abs(np.einsum("ij,ij->i", n, v[:, 0])) <= np.abs(n) @ h + 1e-12
    for e in edges:
        for j in range(3):
            a = np.cross(np.eye(3)[j][None], e)
            proj = np.einsum("nkj,nj->nk", v, a)
            r = np.abs(a) @ h + 1e-12
            ok &= (proj.min(axis=1) <= r) & (proj.max(axis=1) >= -r)
    return ok


# An opening's column is taken this far inside its footprint's edges, so a
# wall standing flush with the opening's side is not taken for one across
# it. Source: chosen, above the meshes' float32 error (MESH_TOL).
OPENING_INSET = 0.01


def column(box: np.ndarray, z0: float, z1: float) -> np.ndarray:
    """The opening's footprint, inset by OPENING_INSET, from z0 to z1."""
    return np.array([[box[0][0] + OPENING_INSET, box[0][1] + OPENING_INSET, z0],
                     [box[1][0] - OPENING_INSET, box[1][1] - OPENING_INSET, z1]])


def frame_openings(design: Design) -> list[tuple[str, np.ndarray]]:
    found = [(n, np.asarray(m.bounds)) for n, m in sorted(design.zone_meshes.items()) if n.startswith(TIE_PREFIX)]
    found += [(n, np.asarray(m.bounds)) for n, m in sorted(design.terminal_meshes.items())
              if n in FRAME_OPENING_TERMINALS or n.startswith(SERVO_ENTRY_PREFIX)]
    return found


def check_frame_clearance(design: Design, frame: np.ndarray | None = None) -> list[str]:
    """Each tie hole and slot (zone/tie/...), the pass-through, the end-stop
    entry and the servo lead entries run clear through the deck (no deck
    triangle meets the opening's column from below the deck's underside to
    the opening's top) and open onto at least TIE_GAP of free space under
    the deck's underside: no triangle of the frame top's model meets the
    column from TIE_GAP below the underside up to the opening's top."""
    openings = frame_openings(design)
    if not openings:
        return []
    deck = part_named(design, DECK)
    if deck is None:
        return [f"{name}: no part '{DECK}' for it to pass through" for name, _ in openings]
    frame = frame_top_tris() if frame is None else frame
    deck_tris = np.concatenate(placed_meshes(deck))
    under = float(deck_tris[:, :, 2].min())
    failures = []
    for name, box in openings:
        top = max(float(box[1][2]), under) + 0.01
        if tris_meeting_box(deck_tris, column(box, under - 1.0, top)).any():
            failures.append(f"{name}: does not run clear through the {DECK}")
        if box[0][2] > under + 0.05:
            failures.append(f"{name}: starts at z {box[0][2]:.2f}, above the {DECK}'s underside (z {under:.2f})")
        # Strictly within TIE_GAP (to 1e-6, below the frame model's float32
        # resolution): a face exactly TIE_GAP under the deck passes.
        hit = tris_meeting_box(frame, column(box, under - TIE_GAP + 1e-6, top))
        if hit.any():
            rise = min(float(frame[hit][:, :, 2].max()), top)
            failures.append(f"{name}: the frame top rises to z {rise:.2f} under it, {under - rise:.2f} mm under the "
                            f"{DECK}'s underside (z {under:.2f}), less than {TIE_GAP:g}")
    return failures


def check_sleeves(design: Design, complete: bool = False) -> list[str]:
    """Each inline part carried in heat-shrink (SLEEVES) is drawn at least its
    sleeve's size (the sleeve's diameter across, its length along), the part
    it carries fits the sleeve, and the route box that holds it (check_routes:
    wholly inside one box of its own route) is therefore that wide along the
    sleeve's whole length. The sleeve is tied down at both its ends (spec,
    "What the mount holds"), so it never travels along the rest of its
    route, which carries the bare lead. A design without a sleeve's
    measurements (a test design) is not checked for that part; the mount
    (`complete`) must have them."""
    p = params_of(design)
    failures = []
    for part, (sd, sl, bd, bl) in SLEEVES.items():
        mesh = design.held.get(part)
        if mesh is None:
            continue
        if sd not in p or sl not in p:
            if complete:
                failures.append(f"{part}: the design has no {sd} or {sl} for its sleeve")
            continue
        size = np.sort(np.asarray(mesh.bounds[1] - mesh.bounds[0]))
        want = np.array([p[sd], p[sd], p[sl]])
        if (size < want - MESH_TOL).any():
            failures.append(f"{part}: drawn {' x '.join(f'{v:.2f}' for v in size)}, smaller than its sleeve "
                            f"({sd} {p[sd]:g} across, {sl} {p[sl]:g} along)")
        if bd is not None and bd in p and p[bd] > p[sd] + MESH_TOL:
            failures.append(f"{part}: {bd} ({p[bd]:g}) does not fit its sleeve's {sd} ({p[sd]:g})")
        if bl is not None and bl in p and p[bl] > p[sl] + MESH_TOL:
            failures.append(f"{part}: {bl} ({p[bl]:g}) does not fit its sleeve's {sl} ({p[sl]:g})")
        r = INLINE_PARTS.get(part)
        if r is not None and not any(n.startswith(f"{ROUTE_PREFIX}{r}") for n in design.zone_meshes):
            failures.append(f"{part}: its route {ROUTE_PREFIX}{r} is not reserved")
    return failures


# ----------------------------------------------------------------- servo lead entry (task 5.4)

# The two side openings and the routes from them to the servo header:
# terminal/servo-lead-entry-<side> (a box through the deck over the frame
# top's side opening) and zone/route/servo-leads-<side>/<n>. Source: spec,
# "Servo lead entry".
SERVO_SIDES = ("left", "right")
# Leads through each opening (18 servos, half per side) and the bundle's
# room: each opening and route section at least this many times the leads'
# sections. Source: spec, "Servo lead entry".
SERVO_LEADS_PER_SIDE = 9
SERVO_BUNDLE_ROOM = 1.5


def plug_turn_length(a: float, b: float, w: float) -> float:
    """The longest rectangle of width w that turns a right-angled corner from
    a corridor a wide into one b wide: the least, over its angle, of
    a/sin + b/cos - w/(sin cos) (0 when even its width does not pass)."""
    if w >= min(a, b):
        return 0.0
    th = np.linspace(1e-3, math.pi / 2 - 1e-3, 2000)
    return float(max(0.0, np.min(a / np.sin(th) + b / np.cos(th) - w / (np.sin(th) * np.cos(th)))))


def servo_turn_failures(label: str, an: str, A: np.ndarray, bn: str, B: np.ndarray, p: dict) -> list[str]:
    """Where two touching boxes of a servo lead route run along different
    axes, a plug (SERVO_PLUG_LENGTH long, SERVO_PLUG_WIDTH by
    SERVO_PLUG_THICKNESS) turns from one into the other: one box spans the
    other's width at the corner (the corner's outer walls meet), and in the
    turn's plane, laid flat or on edge as the boxes' depth across the plane
    allows, it is no longer than the corner passes (plug_turn_length)."""
    a, b = int(np.argmax(A[1] - A[0])), int(np.argmax(B[1] - B[0]))
    if a == b:
        return []
    c = 3 - a - b
    spans = (A[0][a] <= B[0][a] + MESH_TOL and A[1][a] >= B[1][a] - MESH_TOL) or \
            (B[0][b] <= A[0][b] + MESH_TOL and B[1][b] >= A[1][b] - MESH_TOL)
    if not spans:
        return [f"{label}: turns from {an} to {bn} without the corner's outer walls meeting: neither box spans the "
                f"other's width"]
    wa, wb = float(A[1][b] - A[0][b]), float(B[1][a] - B[0][a])
    depth = float(min(A[1][c], B[1][c]) - max(A[0][c], B[0][c]))   # the depth the two share
    pw, pt, pl = p["SERVO_PLUG_WIDTH"], p["SERVO_PLUG_THICKNESS"], p["SERVO_PLUG_LENGTH"]
    best = max([plug_turn_length(wa, wb, w) for w, d in ((pt, pw), (pw, pt)) if depth >= d - MESH_TOL] or [0.0])
    if best < pl - MESH_TOL:
        return [f"{label}: a servo plug (SERVO_PLUG_LENGTH {pl:g}) cannot turn from {an} to {bn} (it passes "
                f"{best:.1f} mm)"]
    return []


# The rims' rounding or chamfer (spec, "Servo lead entry": at least 1 mm).
# A 1 mm 45° chamfer clears more than a 1 mm radius, so a rim passes when the
# deck leaves clear what a 1 mm radius clears: at each offset h out from the
# opening's side (RIM_OFFSETS, each a band RIM_BAND wide), the deck is air
# from the face down to rim_depth at the band's outer edge, less RIM_TOL for
# the meshes' facets. An exact 1 mm radius passes; a 45° chamfer passes from
# about 0.93 mm (the band nearest the side is 0.0005 to 0.0025 mm out, where
# a 1 mm radius clears 0.94 mm); a square edge, a step or a smaller chamfer
# fails. Source: the spec; the bands and the tolerance chosen.
RIM_EDGE = 1.0
RIM_OFFSETS = (0.0005, 0.005, 0.02, 0.05, 0.1, 0.2, 0.35, 0.5, 0.7)
RIM_BAND = 0.002
RIM_TOL = 0.01
# The deck's face beside an opening is looked for this far out from it
# (the nearest that finds deck), so a slot beside the rim does not hide it.
RIM_FACE_AT = (2.0, 2.5, 3.0, 4.0, 6.0)
# Each side is probed in pieces this long (each with its own face height),
# none nearer its corners than RIM_CORNER, where two rims' chamfers meet.
# Source: chosen.
RIM_STEP = 1.0
RIM_CORNER = 1.5


def rim_depth(h: float, r: float = RIM_EDGE) -> float:
    """How far below the deck's face a radius r leaves air at h out from the
    opening's side (0 at h = r)."""
    return r - math.sqrt(max(0.0, r * r - (r - h) ** 2)) if h < r else 0.0


def rim_failures(name: str, box: np.ndarray, deck: np.ndarray, under: float, only: str | None = None) -> list[str]:
    """The deck's top and bottom edges round an opening are chamfered or
    rounded by at least RIM_EDGE: along each side, in pieces RIM_STEP long,
    the deck's face is found beside the opening (rays down from above, or up
    from below, RIM_FACE_AT out; where none finds deck, no deck triangle may
    lie within 2 mm of the side, or the piece fails), and for each band of
    RIM_OFFSETS a thin box along the piece, from 0.001 mm under the face to
    rim_depth at the band's outer edge less RIM_TOL, meets no deck triangle
    and is air (a ray from its middle to the face meets no deck). With
    `only` ("-x", "+x", "-y" or "+y"), that side alone is probed."""
    failures = []
    lo, hi = box[0], box[1]
    near = tris_near(deck, np.array([lo - 8.0, hi + 8.0]))
    if len(near) == 0:
        return failures
    sides = (("-x", 0, -1.0), ("+x", 0, 1.0), ("-y", 1, -1.0), ("+y", 1, 1.0))
    for label, ax, sign in sides:
        if only is not None and label != only:
            continue
        other = 1 - ax
        a, b = lo[other] + RIM_CORNER, hi[other] - RIM_CORNER
        if b <= a:
            continue
        edge = hi[ax] if sign > 0 else lo[ax]
        cuts = np.linspace(a, b, max(2, int(math.ceil((b - a) / RIM_STEP)) + 1))
        for face, d in (("top", -1.0), ("bottom", 1.0)):
            square = 0
            for t0, t1 in zip(cuts, cuts[1:]):
                zf = None
                for out in RIM_FACE_AT:
                    q = np.zeros(3)
                    q[other] = (t0 + t1) / 2
                    q[ax] = edge + sign * out
                    q[2] = under + 200.0 if d < 0 else under - 200.0
                    first = ray_first(q[None], (0.0, 0.0, d), near)[0]
                    if np.isfinite(first):
                        zf = q[2] + d * first
                        break
                if zf is None:
                    beside = np.zeros((2, 3))
                    beside[:, other] = (t0, t1)
                    beside[:, ax] = sorted((edge + sign * 0.0005, edge + sign * 2.0))
                    beside[:, 2] = (under - 1.0, under + 200.0)
                    square += bool(tris_meeting_box(near, beside).any())
                    continue
                bad = False
                for h in RIM_OFFSETS:
                    depth = rim_depth(h + RIM_BAND) - RIM_TOL
                    if depth <= 0.002:
                        continue
                    probe = np.zeros((2, 3))
                    probe[:, other] = (t0, t1)
                    probe[:, ax] = sorted((edge + sign * h, edge + sign * (h + RIM_BAND)))
                    probe[:, 2] = sorted((zf + d * 0.001, zf + d * depth))
                    c = probe.mean(axis=0)
                    if (tris_meeting_box(near, probe).any()
                            or ray_first(c[None], (0.0, 0.0, -d), near)[0] <= abs(c[2] - zf) + 0.002):
                        bad = True
                        break
                square += bad
            if square:
                failures.append(f"{name}: its {face} rim on its {label} side is not chamfered or rounded by "
                                f"{RIM_EDGE:g} mm ({square} of {len(cuts) - 1} pieces)")
    return failures


def check_servo_entry(design: Design, frame: np.ndarray | None = None, complete: bool = False) -> list[str]:
    """The servo leads' two openings and their routes (spec, "Servo lead
    entry"). Each opening (terminal/servo-lead-entry-<side>) lies on its
    side of the body over a side opening of the frame top's model (no
    triangle of the frame meets its column below the deck), runs clear
    through every printed part from the deck's underside up (none meets its
    column), and passes a
    servo plug's section (SERVO_PLUG_WIDTH by SERVO_PLUG_THICKNESS), its
    deck rims chamfered or rounded (rim_failures); each
    opening and each box of its route (zone/route/servo-leads-<side>) has a
    section of at least SERVO_BUNDLE_ROOM times its SERVO_LEADS_PER_SIDE
    leads' (SERVO_LEAD_WIDTH by SERVO_LEAD_THICKNESS) and passes the plug's
    section, and the plug turns at each of its corners
    (servo_turn_failures). check_routes ends each route at its opening and
    at the servo header, and check_overlaps keeps every printed and held
    part out of the routes. With `complete` (the mount, once it has printed
    parts) both openings and routes must be there; the route table names
    the two routes (servo-leads-left, servo-leads-right)."""
    routes, _ = route_boxes(design)
    entries = {s: design.terminal_meshes.get(f"{SERVO_ENTRY_PREFIX}{s}") for s in SERVO_SIDES}
    present = any(m is not None for m in entries.values()) or any(f"servo-leads-{s}" in routes for s in SERVO_SIDES)
    if not present:
        return ["no servo lead entry: the deck opens over neither of the frame top's side openings "
                "(terminal/servo-lead-entry-left, -right)"] if complete and design.parts else []
    p = params_of(design)
    need = ("SERVO_PLUG_WIDTH", "SERVO_PLUG_THICKNESS", "SERVO_PLUG_LENGTH", "SERVO_LEAD_WIDTH", "SERVO_LEAD_THICKNESS")
    missing = [k for k in need if k not in p]
    if missing:
        return [f"servo lead entry: the design has no {', '.join(missing)}"]
    plug = np.array(sorted((p["SERVO_PLUG_THICKNESS"], p["SERVO_PLUG_WIDTH"])))
    bundle = SERVO_BUNDLE_ROOM * SERVO_LEADS_PER_SIDE * p["SERVO_LEAD_WIDTH"] * p["SERVO_LEAD_THICKNESS"]
    printed = [t for part in design.parts for t in placed_meshes(part)]
    printed = np.concatenate(printed) if printed else np.zeros((0, 3, 3))
    deck = part_named(design, DECK)
    under = float(np.concatenate(placed_meshes(deck))[:, :, 2].min()) if deck is not None else None
    failures = []

    def section(label: str, box: np.ndarray, run: int):
        cross = np.array(sorted(float(box[1][i] - box[0][i]) for i in range(3) if i != run))
        if (cross < plug - MESH_TOL).any():
            failures.append(f"{label}: {cross[0]:.2f} x {cross[1]:.2f} mm across, narrower than a servo plug's "
                            f"section (SERVO_PLUG_WIDTH {plug[1]:g} by SERVO_PLUG_THICKNESS {plug[0]:g})")
        if cross[0] * cross[1] < bundle - MESH_TOL:
            failures.append(f"{label}: {cross[0] * cross[1]:.1f} mm² across, less than {SERVO_BUNDLE_ROOM:g} times its "
                            f"{SERVO_LEADS_PER_SIDE} leads' sections ({bundle:.1f})")

    for side in SERVO_SIDES:
        name = f"{SERVO_ENTRY_PREFIX}{side}"
        mesh = entries[side]
        if mesh is None:
            failures.append(f"{name}: missing, so the deck does not open over the frame top's {side} side opening")
        else:
            box = np.asarray(mesh.bounds)
            cx = float(box.mean(axis=0)[0])
            if (cx < 0) != (side == "left"):
                failures.append(f"{name}: centred at x {cx:.1f}, not on the body's {side} side")
            section(name, box, 2)
            if under is not None:
                frame_t = frame_top_tris() if frame is None else frame
                hit = tris_meeting_box(frame_t, column(box, float(frame_t[:, :, 2].min()) - 1.0, under))
                if hit.any():
                    near = frame_t[hit][0].mean(axis=0)
                    failures.append(f"{name}: not wholly over a side opening of the frame top (the frame lies under "
                                    f"it near {fmt(near[:2])})")
                if box[0][2] > under + 0.05:
                    failures.append(f"{name}: starts at z {box[0][2]:.2f}, above the {DECK}'s underside (z {under:.2f})")
                failures += rim_failures(name, box, np.concatenate(placed_meshes(deck)), under)
            lo = under - 1.0 if under is not None else box[0][2]
            hit = tris_meeting_box(printed, column(box, lo, float(box[1][2]) + 0.01))
            if hit.any():
                near = printed[hit][0].mean(axis=0)
                failures.append(f"{name}: closed: a printed part stands across it (near {fmt(near)})")
        r = f"servo-leads-{side}"
        boxes = routes.get(r, [])
        if not boxes:
            failures.append(f"{ROUTE_PREFIX}{r}: missing, so no route takes the {side} leads to the servo header")
        for _, bname, box in boxes:
            section(bname, box, int(np.argmax(box[1] - box[0])))
        for i in range(len(boxes)):
            for j in range(i + 1, len(boxes)):
                if bounds_touch(boxes[i][2], boxes[j][2]):
                    failures += servo_turn_failures(f"{ROUTE_PREFIX}{r}", boxes[i][1], boxes[i][2], boxes[j][1],
                                                    boxes[j][2], p)
    return failures


# ----------------------------------------------------------------- servo lead lay-in slots (task 5.5)

# Each opening continues as a lay-in slot to the deck's outer edge
# (zone/servo-slot-<side>: the slot's plan from the opening to the edge,
# from the deck's underside up through the space the leads are laid in
# through), closed after wiring by a printed retainer (servo-retainer-<side>).
# Source: spec, "Servo lead entry" (leads laid in, not threaded); design.md,
# "Servo lead entry: lay-in slots (user, 2026-12-02)".
SERVO_SLOT_PREFIX = "zone/servo-slot-"
SERVO_RETAINER_PREFIX = "servo-retainer-"
# The leads stand up out of the frame with their plugs on while the deck goes
# on, so a slot's space reaches at least a plug's length (SERVO_PLUG_LENGTH)
# above the deck's top. Source: chosen, from the spec's "laid in sideways"
# with "their factory plugs fitted".
#
# The retainer closes its slot when every ray along the slot, from the
# opening's side out to the deck's edge, on a grid of this many points
# across the slot's width and the deck's thickness, meets it. Source: chosen.
SLOT_GRID = 7


def slot_axis(slot: np.ndarray, opening: np.ndarray) -> tuple[int, float] | None:
    """The horizontal axis a slot runs along away from its opening and the
    direction (+1, -1): the one along which the slot reaches furthest beyond
    the opening's box (None when it reaches beyond it along neither)."""
    best = None
    for ax in (0, 1):
        for sign, reach in ((1.0, slot[1][ax] - opening[1][ax]), (-1.0, opening[0][ax] - slot[0][ax])):
            if reach > MESH_TOL and (best is None or reach > best[2]):
                best = (ax, sign, reach)
    return None if best is None else (best[0], best[1])


def check_servo_slots(design: Design, complete: bool = False) -> list[str]:
    """The servo leads' lay-in slots and their retainers (spec, "Servo lead
    entry": scenario "Leads laid in, not threaded"). For each opening
    (terminal/servo-lead-entry-<side>) its slot zone/servo-slot-<side>
    touches the opening and runs away from it along x or y (slot_axis) to
    the deck's outer edge: no deck lies in the slot through the deck's
    thickness, and none beyond its outer end along its axis (rays outward
    from its end meet no deck); it is at least SERVO_PLUG_THICKNESS wide
    across its axis; its space reaches from the deck's underside to
    SERVO_PLUG_LENGTH above the deck's top; its deck rims are chamfered or
    rounded (rim_failures); and no held part and no printed part but its
    retainer, the cover (with its inlays) and the bumpers, which go on after
    the wiring, stands in it. Its retainer (servo-retainer-<side>) closes
    it (every ray along the slot from the opening's side, on a SLOT_GRID
    grid across its width and the deck's thickness, meets the retainer
    before the deck's edge) without entering the leads' space (the
    opening's column from the deck's underside to the slot's top). With
    `complete` (the mount) every opening must have its slot and retainer;
    otherwise the check runs only once the design declares a slot."""
    slots = {s: design.zone_meshes.get(f"{SERVO_SLOT_PREFIX}{s}") for s in SERVO_SIDES}
    if not complete and all(m is None for m in slots.values()):
        return []
    deck = part_named(design, DECK)
    entries = {s: design.terminal_meshes.get(f"{SERVO_ENTRY_PREFIX}{s}") for s in SERVO_SIDES}
    if deck is None or all(m is None for m in entries.values()):
        return []
    p = params_of(design)
    need = ("SERVO_PLUG_THICKNESS", "SERVO_PLUG_LENGTH")
    missing = [k for k in need if k not in p]
    if missing:
        return [f"servo lead slots: the design has no {', '.join(missing)}"]
    deck_t = np.concatenate(placed_meshes(deck))
    under = float(deck_t[:, :, 2].min())
    failures = []
    for side in SERVO_SIDES:
        entry, slot_m = entries[side], slots[side]
        if entry is None:
            continue
        name, sname = f"{SERVO_ENTRY_PREFIX}{side}", f"{SERVO_SLOT_PREFIX}{side}"
        if slot_m is None:
            failures.append(f"{name}: no lay-in slot ({sname}) runs from it to the deck's outer edge, so its leads "
                            f"must be threaded")
            continue
        ob, sb = np.asarray(entry.bounds), np.asarray(slot_m.bounds)
        if not bounds_touch(ob[:, :2], sb[:, :2]):
            failures.append(f"{sname}: does not reach its opening {name}")
            continue
        found = slot_axis(sb, ob)
        if found is None:
            failures.append(f"{sname}: runs away from {name} along neither x nor y")
            continue
        ax, sign = found
        across = 1 - ax
        # The deck plate's top beside the slot: the lowest face that rays
        # down RIM_FACE_AT out from its sides meet (the opening's box, which
        # spans the plate, where none does).
        probes = []
        for k in np.linspace(0.2, 0.8, 4):
            for edge, out in ((sb[0][across], -1.0), (sb[1][across], 1.0)):
                for off in RIM_FACE_AT:
                    q = np.zeros(3)
                    q[ax] = sb[0][ax] + k * (sb[1][ax] - sb[0][ax])
                    q[across] = edge + out * off
                    q[2] = under + 200.0
                    probes.append(q)
        hits = ray_first(np.array(probes), (0.0, 0.0, -1.0), deck_t)
        hits = hits[np.isfinite(hits)]
        top = float(under + 200.0 - hits.max()) if len(hits) else float(ob[1][2])
        width = float(sb[1][across] - sb[0][across])
        if width < p["SERVO_PLUG_THICKNESS"] - MESH_TOL:
            failures.append(f"{sname}: {width:.2f} mm wide, narrower than a servo plug's housing is thick "
                            f"(SERVO_PLUG_THICKNESS {p['SERVO_PLUG_THICKNESS']:g})")
        if sb[0][2] > under + MESH_TOL or sb[1][2] < top + p["SERVO_PLUG_LENGTH"] - MESH_TOL:
            failures.append(f"{sname}: its space runs from z {sb[0][2]:.2f} to {sb[1][2]:.2f}, not from the "
                            f"{DECK}'s underside (z {under:.2f}) to SERVO_PLUG_LENGTH above its top "
                            f"(z {top + p['SERVO_PLUG_LENGTH']:.2f})")
        # No deck in the slot's space: neither the plate through its
        # thickness nor anything of the deck standing above it.
        hit = tris_meeting_box(deck_t, column(sb, under - 1.0, top + 0.01))
        if hit.any():
            near = deck_t[hit][0].mean(axis=0)
            failures.append(f"{sname}: closed: the {DECK} crosses it (near {fmt(near)})")
        hit = tris_meeting_box(deck_t, column(sb, top + 0.01, sb[1][2]))
        if hit.any():
            near = deck_t[hit][0].mean(axis=0)
            failures.append(f"{sname}: the {DECK} stands across it above the plate (near {fmt(near)})")
        # Nothing of the deck beyond its outer end, across the slot's width
        # and the plate's thickness: it opens at the edge.
        end = sb[1][ax] if sign > 0 else sb[0][ax]
        past = column(sb, under - 0.01, top + 0.01)
        if sign > 0:
            past[0][ax], past[1][ax] = end, float(deck_t[:, :, ax].max()) + 1.0
        else:
            past[0][ax], past[1][ax] = float(deck_t[:, :, ax].min()) - 1.0, end
        hit = tris_meeting_box(deck_t, past)
        if hit.any():
            near = deck_t[hit][0].mean(axis=0)
            failures.append(f"{sname}: stops short of the {DECK}'s outer edge (deck lies beyond its end, near "
                            f"{fmt(near)})")
        g = np.linspace(0.1, 0.9, SLOT_GRID)
        pts = []
        for u in g:
            for v in g:
                q = np.zeros(3)
                q[ax] = end
                q[across] = sb[0][across] + u * width
                q[2] = under + v * (top - under)
                pts.append(q)
        d = np.zeros(3)
        d[ax] = sign
        failures += rim_failures(sname, np.array([[sb[0][0], sb[0][1], under], [sb[1][0], sb[1][1], top]]),
                                 deck_t, under)
        # Nothing else stands in the slot's space.
        retainer = f"{SERVO_RETAINER_PREFIX}{side}"
        space = column(sb, sb[0][2], sb[1][2])
        for part in design.parts:
            if part.name in (DECK, retainer, COVER) or part.name.startswith(BUMPER):
                continue
            tris = np.concatenate(placed_meshes(part))
            hit = tris_meeting_box(tris, space)
            if hit.any():
                failures.append(f"{sname}: {part.name} stands across it (near {fmt(tris[hit][0].mean(axis=0))})")
        for hname, mesh in sorted(design.held.items()):
            hit = tris_meeting_box(mesh.triangles, space)
            if hit.any():
                failures.append(f"{sname}: {hname} stands across it (near {fmt(mesh.triangles[hit][0].mean(axis=0))})")
        # Its retainer closes it without entering the leads' space.
        rpart = part_named(design, retainer)
        if rpart is None:
            failures.append(f"{sname}: no {retainer} closes it")
            continue
        rt = np.concatenate(placed_meshes(rpart))
        start = ob[1][ax] if sign > 0 else ob[0][ax]
        o = np.array(pts)
        o[:, ax] = start
        t = ray_first(o, d, rt)
        if not (t <= abs(end - start) + MESH_TOL).all():
            failures.append(f"{retainer}: does not close {sname} ({int((~(t <= abs(end - start) + MESH_TOL)).sum())} "
                            f"of {len(o)} rays along it pass)")
        leads = column(ob, under - 1.0, sb[1][2])
        hit = tris_meeting_box(rt, leads)
        if hit.any():
            failures.append(f"{retainer}: enters the leads' space over {name} (near {fmt(rt[hit][0].mean(axis=0))})")
            continue
        # The bundle bears on the retainer's face towards the opening: its
        # top and bottom edges there are chamfered or rounded like the rims.
        inside = rt[tris_meeting_box(rt, column(sb, sb[0][2], sb[1][2]))]
        face = float(inside[:, :, ax].max()) if sign < 0 else float(inside[:, :, ax].min())
        lead_box = np.array([[ob[0][0], ob[0][1], under], [ob[1][0], ob[1][1], top]])
        lead_box[0 if sign < 0 else 1][ax] = face
        lead_box[:, across] = sb[:, across]
        failures += rim_failures(retainer, lead_box, rt, float(rt[:, :, 2].min()),
                                 only=f"{'-' if sign < 0 else '+'}{'xy'[ax]}")
    return failures


# ----------------------------------------------------------------- the bridge's holder (task 5.2)

HOLDER = "bridge-holder"
# The board bears on the holder only within this of each M2 hole's axis,
# beyond the standoff's radius (the cup round its end). Source: spec, "What
# the mount holds" (screwed through its four M2 holes); task 5.2 (bearing
# only round the holes); the margin chosen, the cup's wall (0.7) and FIT.
HOLDER_BEAR_MARGIN = 1.2
# The board, moved this far along x or y, meets the holder. Source: task 5.2.
HOLDER_SHIFT = 1.0
# The standoff's end bears on the holder within this. Source: chosen.
HOLDER_TOUCH = 0.05
# The board moved sideways is first lifted this far off its bearing.
# Source: chosen.
HOLDER_LIFT = 0.01
# Samples on the board's downward faces about this far apart. Source: chosen.
HOLDER_STEP = 1.0
# The M2 screws' paths, taken with the holder off the deck: zones that may
# share volume with every part but the holder (overlap_allowed). Source:
# task 5.2 (the M2 screws' from the holder's underside with the holder off
# the deck).
OFF_DECK_PREFIX = "zone/screwdriver-off/"
M2_PATH_PREFIX = OFF_DECK_PREFIX + "bridge-m2-"
# The holder's own screws into the deck, from above with the cover off.
HOLDER_SCREW_PREFIX = "zone/screwdriver/bridge-holder-"
# A screw's path is at least this across (spec, "Access and service": a
# 4 mm cylinder) and this long beyond the part it starts on; the holder has
# at least HOLDER_MIN_SCREWS of its own (one alone would let it turn).
# Source: the spec; the length and the count chosen.
SCREW_PATH_D = 4.0
# A path's mean section fills at least this share of its circle (a faceted
# mesh of a cylinder falls a little short). Source: chosen.
SCREW_PATH_FILL = 0.98
SCREW_PATH_REACH = 10.0
HOLDER_MIN_SCREWS = 2


def holder_holes(board: trimesh.Trimesh, p: dict) -> list[np.ndarray]:
    """The board's four M2 holes' axes in plan: WS35_HOLE_SPACING_LONG by
    WS35_HOLE_SPACING_SHORT, centred on the board's outline (its long side
    the longer of its box's two)."""
    b = np.asarray(board.bounds)
    c, ext = b.mean(axis=0), b[1] - b[0]
    long = 0 if ext[0] >= ext[1] else 1
    out = []
    for sl in (-1.0, 1.0):
        for ss in (-1.0, 1.0):
            q = c[:2].copy()
            q[long] += sl * p["WS35_HOLE_SPACING_LONG"] / 2
            q[1 - long] += ss * p["WS35_HOLE_SPACING_SHORT"] / 2
            out.append(q)
    return out


def check_bridge_holder(design: Design, complete: bool = False) -> list[str]:
    """The bridge's holder (spec, "What the mount holds"; task 5.2): each of
    the board's standoffs bears on it at its end (rays down from the end
    within the standoff meet the holder within HOLDER_TOUCH); nowhere else
    does the board bear on it (rays down from the board's downward faces
    farther than WS35_STANDOFF_D / 2 + HOLDER_BEAR_MARGIN from every hole
    meet nothing of it nearer than FIT); moved HOLDER_SHIFT along +x, -x, +y
    or -y the board meets it (it is located); each hole has its M2 screw's
    path (zone/screwdriver-off/bridge-m2-..., on its axis, SCREW_PATH_D
    across, from a seat in the holder SCREW_PATH_REACH below it), and the
    holder at least HOLDER_MIN_SCREWS paths of its own into the deck
    (zone/screwdriver/bridge-holder-..., from the holder up), which
    check_overlaps keeps every part out of (the M2 paths: the holder and the
    board). Required on the mount once the
    board and printed parts are there."""
    board, holder = design.held.get(WS35), part_named(design, HOLDER)
    if board is None or not design.parts:
        return []
    if holder is None:
        return [f"{WS35}: no {HOLDER} holds it"] if complete else []
    p = params_of(design)
    keys = ("WS35_HOLE_SPACING_LONG", "WS35_HOLE_SPACING_SHORT", "WS35_STANDOFF_D", "FIT")
    if any(k not in p for k in keys):
        return [f"{HOLDER}: the design has no {', '.join(k for k in keys if k not in p)}"]
    holes = holder_holes(board, p)
    r = p["WS35_STANDOFF_D"] / 2
    ht = np.concatenate(placed_meshes(holder))
    bt = np.asarray(board.triangles)
    low = float(bt[:, :, 2].min())
    failures = []
    az = np.linspace(0, 2 * math.pi, 8, endpoint=False)
    ring = np.c_[np.cos(az), np.sin(az)] * (0.8 * r)
    for k, h in enumerate(holes):
        # The standoff's end: rays up from below the board meet it there.
        pts = h + ring
        starts = np.c_[pts, np.full(len(pts), low - 1.0)]
        up = ray_first(starts, (0.0, 0.0, 1.0), bt)
        if not np.isfinite(up).all():
            failures.append(f"{WS35}: no standoff at its hole near {fmt(h)}")
            continue
        ends = starts + np.c_[np.zeros((len(pts), 2)), up]
        down = ray_first(ends + np.array([0.0, 0.0, 1e-3]), (0.0, 0.0, -1.0), ht)
        if (down > HOLDER_TOUCH + 1e-3).any():
            failures.append(f"{HOLDER}: the board's standoff at {fmt(h)} does not bear on it (its end "
                            f"{np.nanmin(np.where(np.isfinite(down), down, np.nan)) if np.isfinite(down).any() else math.inf:.2f} mm "
                            f"above it at the nearest)")
    pts, nrm = surface_samples(board, HOLDER_STEP, board.face_normals[:, 2] < -0.5)
    if len(pts):
        far = np.min(np.stack([np.linalg.norm(pts[:, :2] - h, axis=1) for h in holes]), axis=0) > r + HOLDER_BEAR_MARGIN
        q = pts[far]
        if len(q):
            gap = ray_first(q + np.array([0.0, 0.0, 1e-3]), (0.0, 0.0, -1.0), ht)
            bad = gap < p["FIT"] - 1e-3
            if bad.any():
                failures.append(f"{HOLDER}: the board bears on it away from its holes: {int(bad.sum())} points less "
                                f"than FIT ({p['FIT']:g}) above it (one at {fmt(q[np.argmax(bad)])})")
    for axis, label in ((0, "x"), (1, "y")):
        for sign in (1.0, -1.0):
            # Lifted HOLDER_LIFT off its bearing, so that faces lying on
            # each other do not count as meeting.
            shift = np.array([0.0, 0.0, HOLDER_LIFT])
            shift[axis] = sign * HOLDER_SHIFT
            if not meshes_overlap(bt + shift, ht):
                failures.append(f"{HOLDER}: does not locate {WS35}: moved {HOLDER_SHIFT:g} mm along "
                                f"{'+' if sign > 0 else '-'}{label} the board meets nothing of it")
    hb = np.asarray(holder.copies[0].bbox)

    def path_failures(name: str, b: np.ndarray, down: bool) -> list[str]:
        across = min(b[1][0] - b[0][0], b[1][1] - b[0][1])
        # A solid vertical cylinder: every vertex within its bounds' half
        # width of its axis and its mean section (volume over height) at
        # least SCREW_PATH_FILL of that circle's, so a path of bars, of
        # pieces or of a sliver beside it does not pass for its bounds.
        mesh = design.zone_meshes[name]
        rad = across / 2
        v = np.asarray(mesh.vertices)
        reach = float(np.max(np.linalg.norm(v[:, :2] - b.mean(axis=0)[:2], axis=1)))
        section = abs(float(mesh.volume)) / max(float(b[1][2] - b[0][2]), 1e-9)
        out = []
        if (across < SCREW_PATH_D - 1e-3 or reach > rad + 0.01
                or section < SCREW_PATH_FILL * math.pi * rad ** 2):
            out.append(f"{name}: not a solid cylinder at least {SCREW_PATH_D:g} across ({across:.2f} mm across, "
                       f"{section:.1f} mm² in section, reaching {reach:.2f} from its axis)")
        if down:
            # From the screw's seat in the holder down past its underside.
            if not hb[0][2] < b[1][2] <= hb[1][2] + 1e-3 or b[0][2] > hb[0][2] - SCREW_PATH_REACH + 1e-3:
                out.append(f"{name}: does not run from a seat in {HOLDER} at least {SCREW_PATH_REACH:g} mm below it")
        else:
            # From the screw's head on the holder up.
            if not hb[0][2] <= b[0][2] <= hb[1][2] + 1e-3 or b[1][2] < hb[1][2] + SCREW_PATH_REACH - 1e-3:
                out.append(f"{name}: does not run from {HOLDER} at least {SCREW_PATH_REACH:g} mm up")
        return out

    m2 = {n: np.asarray(m.bounds) for n, m in design.zone_meshes.items() if n.startswith(M2_PATH_PREFIX)}
    for h in holes:
        mine = [(n, b) for n, b in m2.items() if np.linalg.norm(b.mean(axis=0)[:2] - h) < 0.1]
        if not mine:
            failures.append(f"{HOLDER}: no M2 screw's path ({M2_PATH_PREFIX}...) on the hole at {fmt(h)}")
        for n, b in mine:
            failures += path_failures(n, b, True)
    own = {n: np.asarray(m.bounds) for n, m in design.zone_meshes.items() if n.startswith(HOLDER_SCREW_PREFIX)}
    if len(own) < HOLDER_MIN_SCREWS:
        failures.append(f"{HOLDER}: {len(own)} screw paths into the deck ({HOLDER_SCREW_PREFIX}...), fewer than "
                        f"{HOLDER_MIN_SCREWS}")
    seen: list[np.ndarray] = []
    for n, b in sorted(own.items()):
        failures += path_failures(n, b, False)
        c = b.mean(axis=0)[:2]
        # Over a hole through the holder, with the holder round it.
        through = ray_first(np.array([[c[0], c[1], hb[1][2] + 1.0]]), (0.0, 0.0, -1.0), ht)[0]
        az8 = np.linspace(0, 2 * math.pi, 8, endpoint=False)
        rim = np.c_[c + np.c_[np.cos(az8), np.sin(az8)] * (SCREW_PATH_D / 2 + 0.8), np.full(8, b[0][2] - 0.5)]
        if through < hb[1][2] + 1.0 - hb[0][2] - 1e-3 or not inside_mesh(rim, ht).all():
            failures.append(f"{n}: not over a screw hole through {HOLDER}")
        if any(np.linalg.norm(c - s) < SCREW_PATH_D for s in seen):
            failures.append(f"{n}: on the same screw as another of {HOLDER}'s paths")
        seen.append(c)
    return failures


# ----------------------------------------------------------------- the cover (task group 7)

DECK = "deck"
# Rays from the held parts' faces along these directions (not down, into
# the deck) meet a printed part or another held part. Source: v1's
# RAY_DIRECTIONS.
RAY_DIRECTIONS = ((1.0, 0.0, 0.0), (-1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, -1.0, 0.0), (0.0, 0.0, 1.0))
# The faces meant to show through the cover (spec, "What the mount holds"):
# each held part's direction, and whether only its active area shows (the
# screen) or the whole face (the inlet's mating face, the rocker). The BOOT
# button shows through its plunger, which is a printed part. Source: the
# spec; the panel faces -y on the rear wall (design.md, "Layout rerun").
EXPOSED = {WS35: ((0.0, 0.0, 1.0), "active"), INLET: ((0.0, -1.0, 0.0), None), SWITCH: ((0.0, -1.0, 0.0), None)}
# Round an exposed face's outline, the panel's cut-outs stand FIT off it:
# rays from behind that slit are not counted as escaping. Source: FIT (0.3)
# and a margin.
EXPOSED_FIT = 0.35
# Samples on the held parts' faces about this far apart. Source: v1 (3 mm).
ENCLOSE_STEP = 3.0
# Samples on the up-facing faces of the cover and what rides with it, and
# the grid over the converter's top that must meet the lid. Source: chosen
# (v1: 1 mm for the grid).
LIFT_STEP = 2.0
CLOSED_STEP = 1.0
# The lid has no opening over these (spec, "Cooling": the converter's
# heatsinks are live).
CLOSED_OVER = ("held/servo-converter",)
# The air channel: connected axis-aligned boxes zone/air/1, /2, ..., from
# the space behind the inlet's grille (zone/vent/inlet, the wall's region
# the slots pass) to the outlet's (zone/vent/outlet), and the fan's
# provision zone/fan behind one of them.
AIR_PREFIX = "zone/air/"
VENT_IN, VENT_OUT = "zone/vent/inlet", "zone/vent/outlet"
FAN_ZONE = "zone/fan"
# A box of the channel passes within this of the converter. Source: v1's
# AIR_PAST.
AIR_PAST = 1.0
# The grilles' open area is measured on a grid this fine. Source: chosen
# (an eighth of a 2 mm slot).
VENT_STEP = 0.25
# A fan's screw is a ray at its hole's centre and eight at this radius round
# it, which must pass the wall. Source: an M3 screw's shank, Ø3.0.
FAN_SCREW_R = 1.5
# Every opening through a grille's region is at most this across (its
# inscribed width as opening_width reads it on the VENT_STEP grid: never
# short, and up to 1 + sqrt(2) steps wide), so the region counts as closed
# in the enclosure check. Source: chosen, the fan's Ø3.4 screw holes and
# three grid steps (the slots are 2.0).
VENT_OPENING_MAX = 3.4 + 3 * VENT_STEP
# A grille's rays run this far past the wall's inside, so a thicker wall, a
# plate or a bumper in front of it shuts it. Source: chosen.
VENT_REACH = 20.0


def surface_samples(mesh: trimesh.Trimesh, step: float, pick=None) -> tuple[np.ndarray, np.ndarray]:
    """Points on the mesh's triangles (those `pick` keeps) on a grid about
    `step` apart, each with its triangle's normal."""
    tris, normals = mesh.triangles, mesh.face_normals
    if pick is not None:
        tris, normals = tris[pick], normals[pick]
    pts, nrm = [], []
    for tri, n in zip(tris, normals):
        e1, e2 = tri[1] - tri[0], tri[2] - tri[0]
        k = max(1, int(math.ceil(max(np.linalg.norm(e1), np.linalg.norm(e2), np.linalg.norm(tri[2] - tri[1])) / step)))
        a, b = np.meshgrid(np.arange(k), np.arange(k), indexing="ij")
        keep = a + b < k
        a, b = (a[keep] + 1 / 3) / k, (b[keep] + 1 / 3) / k
        pts.append(tri[0] + np.outer(a, e1) + np.outer(b, e2))
        nrm.append(np.broadcast_to(n, (len(a), 3)))
    if not pts:
        return np.zeros((0, 3)), np.zeros((0, 3))
    return np.concatenate(pts), np.concatenate(nrm)


def ray_hits_axis(origins: np.ndarray, d, tris: np.ndarray, batch: int = 256) -> np.ndarray:
    """ray_hits for a ray along an axis, the triangles cut down to those
    that can lie ahead of each batch of origins."""
    d = np.asarray(d, dtype=float)
    hit = np.zeros(len(origins), dtype=bool)
    if len(tris) == 0 or len(origins) == 0:
        return hit
    k = int(np.argmax(np.abs(d)))
    s = np.sign(d[k])
    order = np.lexsort((origins[:, (k + 2) % 3], origins[:, (k + 1) % 3]))
    lo_t, hi_t = tris.min(axis=1), tris.max(axis=1)
    for i in range(0, len(order), batch):
        idx = order[i:i + batch]
        o = origins[idx]
        lo, hi = o.min(axis=0), o.max(axis=0)
        keep = np.ones(len(tris), dtype=bool)
        for a in range(3):
            if a == k:
                keep &= (hi_t[:, a] >= lo[a] - 1e-6) if s > 0 else (lo_t[:, a] <= hi[a] + 1e-6)
            else:
                keep &= (hi_t[:, a] >= lo[a] - 1e-6) & (lo_t[:, a] <= hi[a] + 1e-6)
        if keep.any():
            hit[idx] = ray_hits(o, d, tris[keep])
    return hit


def all_placed(parts: list[Part]) -> np.ndarray:
    """Every copy of the parts with their inlays, where they stand."""
    out = []
    for p in parts:
        base = np.linalg.inv(p.first.transform)
        for m in [p.mesh] + [i.mesh for i in p.inlays]:
            flat = np.c_[m.triangles.reshape(-1, 3), np.ones(len(m.triangles) * 3)]
            out += [((c.transform @ base @ flat.T).T[:, :3]).reshape(-1, 3, 3) for c in p.copies]
    return np.concatenate(out) if out else np.zeros((0, 3, 3))


def check_enclosure(design: Design) -> list[str]:
    """The cover encloses every held part (spec, "What the mount holds"):
    rays from its faces along +-x, +-y and +z meet a printed part or another
    held part, except from the faces EXPOSED declares, in their direction
    (the screen only over its active area, the inlet's and the switch's only
    their outermost face that way). Run once the cover and the deck
    are in the design, with the plan (INNER_X) that the cover is drawn to.
    A grille's region (zone/vent/inlet, zone/vent/outlet) counts as closed:
    check_air holds every opening through it to VENT_OPENING_MAX."""
    cover = part_named(design, COVER)
    p = params_of(design)
    if cover is None or part_named(design, DECK) is None or not design.held or "INNER_X" not in p:
        return []
    vents = [m.triangles for n, m in design.zone_meshes.items() if n in (VENT_IN, VENT_OUT)]
    printed = np.concatenate([all_placed(design.parts)] + vents)
    held_tris = {n: m.triangles for n, m in design.held.items()}
    failures = []
    for name, mesh in sorted(design.held.items()):
        # its own body too: a face behind the part's own front (a switch's
        # body behind its bezel) is covered by it
        blockers = np.concatenate([printed] + list(held_tris.values()))
        pts, nrm = surface_samples(mesh, ENCLOSE_STEP)
        pts = pts + nrm * 0.01
        for d in RAY_DIRECTIONS:
            sel = nrm @ np.asarray(d) > 0.5
            exp = EXPOSED.get(name)
            if exp is not None and tuple(exp[0]) == d:
                if exp[1] is None:
                    # only the part's outermost face that way (the mating
                    # face, the rocker's front), not every face that looks so
                    # (the face's outline from its triangles' corners), and its
                    # fit round that outline (the panel's cut-out stands FIT off
                    # the housing: a slit, not an opening)
                    k = int(np.argmax(np.abs(d)))
                    oth = [i for i in range(3) if i != k]
                    facing = mesh.triangles[mesh.face_normals @ np.asarray(d) > 0.5]
                    along = facing[..., k] * d[k]
                    front = facing[(along >= along.max() - 0.02).all(axis=1)].reshape(-1, 3)
                    lo_f = front[:, oth].min(axis=0) - EXPOSED_FIT
                    hi_f = front[:, oth].max(axis=0) + EXPOSED_FIT
                    sel &= ~((pts[:, oth] >= lo_f).all(axis=1) & (pts[:, oth] <= hi_f).all(axis=1))
                    if not sel.any():
                        continue
            if exp is not None and tuple(exp[0]) == d and exp[1] == "active":
                b = np.asarray(mesh.bounds)
                c, ext = b.mean(axis=0), b[1] - b[0]
                long = 0 if ext[0] >= ext[1] else 1
                half = np.zeros(2)
                half[long] = p.get("WS35_ACTIVE_LENGTH", 0.0) / 2 + 0.5
                half[1 - long] = p.get("WS35_ACTIVE_WIDTH", 0.0) / 2 + 0.5
                sel &= ~((np.abs(pts[:, 0] - c[0]) <= half[0]) & (np.abs(pts[:, 1] - c[1]) <= half[1]))
            if not sel.any():
                continue
            o = pts[sel]
            out = ~ray_hits_axis(o, d, blockers)
            if out.any():
                where = "".join(f"{'+-'[c_ < 0]}{'xyz'[i]}" for i, c_ in enumerate(d) if c_)
                failures.append(f"{name}: not enclosed towards {where} ({int(out.sum())} points, first at "
                                f"{fmt(o[out][0])})")
    return failures


def check_cover(design: Design) -> list[str]:
    """The lid has no opening above the parts of CLOSED_OVER (rays up from a
    CLOSED_STEP grid over each one's top all meet the cover), and the cover
    lifts straight off with what rides on it (its inlays, the BOOT plunger
    captive in its wall, the bumpers on its rails and a fan fitted in its
    provision): nothing else lies above any face of them that looks up, and
    no face of anything else that looks down lies over them."""
    cover = part_named(design, COVER)
    if cover is None:
        return []
    failures = []
    ct = part_tris(cover)
    for name in CLOSED_OVER:
        if name not in design.held:
            continue
        b = np.asarray(design.held[name].bounds)
        xs = np.arange(b[0][0] + CLOSED_STEP / 2, b[1][0], CLOSED_STEP)
        ys = np.arange(b[0][1] + CLOSED_STEP / 2, b[1][1], CLOSED_STEP)
        pts = np.array([(x, y, b[1][2] + 0.01) for x in xs for y in ys])
        open_ = ~ray_hits_axis(pts, (0, 0, 1), ct)
        if open_.any():
            failures.append(f"{COVER}: an opening in its lid above {name} ({int(open_.sum())} points, first at "
                            f"{fmt(pts[open_][0])})")
    riders = [p for p in design.parts if p.name in (COVER, PLUNGER) or p.name.startswith("bumper")]
    others = [p for p in design.parts if p not in riders]
    above = np.concatenate([all_placed(others)] + [m.triangles for m in design.held.values()])
    rider_tris = all_placed(riders)
    # A fan fitted in its provision rides with the cover too (spec, "Fan fitted").
    fan = design.zone_meshes.get(FAN_ZONE)
    if fan is not None:
        rider_tris = np.concatenate([rider_tris, fan.triangles])
    lo, hi = rider_tris.reshape(-1, 3).min(axis=0), rider_tris.reshape(-1, 3).max(axis=0)
    # Rays up from every face of the riders that looks up, and rays down onto
    # them from every face of the rest that looks down within their plan (a
    # narrow lip over the cover is sampled from below, so it is not missed
    # between the riders' samples).
    up_pts = []
    for part in riders:
        base = np.linalg.inv(part.first.transform)
        for m in [part.mesh] + [i.mesh for i in part.inlays]:
            pts, _ = surface_samples(m, LIFT_STEP, pick=m.face_normals[:, 2] > 1e-3)
            for c in part.copies:
                up_pts.append((part.name, (c.transform @ base @ np.c_[pts, np.ones(len(pts))].T).T[:, :3]))
    if fan is not None:
        up_pts.append((FAN_ZONE, surface_samples(fan, LIFT_STEP, pick=fan.face_normals[:, 2] > 1e-3)[0]))
    for name, q in up_pts:
        q = q + np.array([0, 0, 0.01])
        hit = ray_hits_axis(q, (0, 0, 1), above)
        if hit.any():
            failures.append(f"{name}: something lies above it ({int(hit.sum())} points, first over "
                            f"{fmt(q[hit][0])}): the cover does not lift straight off")
    down = trimesh.Trimesh(above.reshape(-1, 3), np.arange(len(above) * 3).reshape(-1, 3), process=False)
    pick = (down.face_normals[:, 2] < -1e-3) & (above.max(axis=1)[:, 2] >= lo[2]) & \
        (above.max(axis=1)[:, 0] >= lo[0]) & (above.min(axis=1)[:, 0] <= hi[0]) & \
        (above.max(axis=1)[:, 1] >= lo[1]) & (above.min(axis=1)[:, 1] <= hi[1])
    q, _ = surface_samples(down, LIFT_STEP, pick=pick)
    if len(q):
        q = q - np.array([0, 0, 0.01])
        hit = ray_hits_axis(q, (0, 0, -1), rider_tris)
        if hit.any():
            failures.append(f"{COVER}: something lies over it or what rides on it ({int(hit.sum())} points, first "
                            f"under {fmt(q[hit][0])}): the cover does not lift straight off")
    return failures


# ----------------------------------------------------------------- the bumpers (task 8.1)

BUMPER = "bumper"
# A screw that the mount declares as a body: its head and shank, the space
# it fills when driven (zone/screw/<name>). Source: design.md, "Bumpers
# (task group 8): built".
SCREW_PREFIX = "zone/screw/"
# The bumpers stand at least this far proud of the cover, the held parts,
# the screws' heads (not their own) and the mated plug, in every horizontal direction
# (every BUMPER_STEP degrees) and upwards: a flat obstacle or floor meets
# them first. Source: the spec's "Protection"; v1's BUMPER_PROUD and
# BUMPER_STEP.
BUMPER_PROUD = 1.0
BUMPER_STEP = 5.0
# An M3 button head (ISO 7380): Ø5.7, 1.65 tall. Source: ISO 7380; the
# spooder-printed-parts skill, "Fits and fasteners".
BUTTON_HEAD_D = 5.7
BUTTON_HEAD_K = 1.65
# Lifted BUMPER_CATCH, a bumper meets its screw (it is held by it);
# lowered BUMPER_STOP, it meets the cover (its stop on the wedges); pulled
# off its corner along its screw's axis, each half of it meets the cover
# within BUMPER_PULL (its rails keep it on); raised by up to BUMPER_LIFT
# with its screw out, it meets nothing (it comes off with the cover in
# place). Source: tasks.md, task 8.1 (0.5 mm); v1's BUMPER_STOP,
# BUMPER_PULL and lift range.
BUMPER_CATCH = 0.5
BUMPER_STOP = 0.5
BUMPER_PULL = 5.0
BUMPER_LIFT = 80.0
# Samples on a bumper's faces about this far apart. Source: chosen, finer
# than its rails' lips (about 1 mm).
BUMPER_SAMPLE = 0.25


def placed_copies(part: Part) -> list[tuple[str, np.ndarray]]:
    """Each copy of a part with its inlays, where it stands, and its label."""
    base = np.linalg.inv(part.first.transform)
    meshes = [part.mesh] + [i.mesh for i in part.inlays]
    out = []
    for k, c in enumerate(part.copies):
        tris = []
        for m in meshes:
            flat = np.c_[m.triangles.reshape(-1, 3), np.ones(len(m.triangles) * 3)]
            tris.append(((c.transform @ base @ flat.T).T[:, :3]).reshape(-1, 3, 3))
        out.append((part.name if k == 0 else f"{part.name} copy {k + 1}", np.concatenate(tris)))
    return out


def tri_normals(tris: np.ndarray) -> np.ndarray:
    """Each triangle's unit normal (zero for a degenerate one)."""
    n = np.cross(tris[:, 1] - tris[:, 0], tris[:, 2] - tris[:, 0])
    ln = np.linalg.norm(n, axis=1)
    return n / np.where(ln > 1e-12, ln, 1.0)[:, None]


def face_samples(tris: np.ndarray, pick: np.ndarray, step: float) -> np.ndarray:
    """Points about `step` apart on the picked triangles."""
    if not pick.any():
        return np.zeros((0, 3))
    m = trimesh.Trimesh(tris[pick].reshape(-1, 3), np.arange(int(pick.sum()) * 3).reshape(-1, 3), process=False)
    return surface_samples(m, step)[0]


def first_hits(origins: np.ndarray, d, tris: np.ndarray, reach: float) -> np.ndarray:
    """For each origin, whether a ray along d meets the triangles within reach
    (the origin set BACK behind its face, so a face lying on another is met)."""
    if len(origins) == 0 or len(tris) == 0:
        return np.zeros(len(origins), dtype=bool)
    d = np.asarray(d, dtype=float)
    o = origins - d * 1e-3
    box = np.array([o.min(axis=0) - reach - 1, o.max(axis=0) + reach + 1])
    near = tris_near(tris, box)
    if len(near) == 0:
        return np.zeros(len(origins), dtype=bool)
    return ray_first(o, d, near) <= reach + 1e-3


def plug_points(design: Design) -> np.ndarray:
    """The mated plug: the first XT60_PLUG_LENGTH of zone/xt60-plug beyond
    the inlet's mating face (the rest is its lead's bend, which may reach
    past the bumpers), as its box's corners."""
    zone, p = design.zone_meshes.get(PLUG_ZONE), params_of(design)
    if zone is None or INLET not in design.held or "XT60_PLUG_LENGTH" not in p:
        return np.zeros((0, 3))
    inlet = np.asarray(design.held[INLET].bounds)
    zb = np.asarray(zone.bounds).copy()
    off = zb.mean(axis=0) - inlet.mean(axis=0)
    k = int(np.argmax(np.abs(off[:2])))
    if off[k] > 0:
        zb[1][k] = min(zb[1][k], inlet[1][k] + p["XT60_PLUG_LENGTH"])
    else:
        zb[0][k] = max(zb[0][k], inlet[0][k] - p["XT60_PLUG_LENGTH"])
    return np.array([[zb[i][0], zb[j][1], zb[l][2]] for i in (0, 1) for j in (0, 1) for l in (0, 1)])


def screw_heads(design: Design) -> list[tuple[str, np.ndarray]]:
    """The heads of the screws that take an insert (zone/screw-insert/<name>,
    whose screwdriver path starts at the head's seat, the end towards its
    cavity): a Ø BUTTON_HEAD_D disc BUTTON_HEAD_K out from the seat. A
    declared screw (zone/screw/<name>) is a bumper's own, recessed in it, and
    is left out, as v1 left out the bumpers' own fastenings."""
    out = []
    for name, path in sorted(design.zone_meshes.items()):
        if not name.startswith(SCREW_INSERT_PREFIX):
            continue
        cavity = design.zone_meshes.get(INSERT_PREFIX + name[len(SCREW_INSERT_PREFIX):])
        if cavity is None or (SCREW_PREFIX + name[len(SCREW_INSERT_PREFIX):]) in design.zone_meshes:
            continue
        a = cap_axis(path)
        c, cc = np.asarray(path.bounds).mean(axis=0), np.asarray(cavity.bounds).mean(axis=0)
        if (c - cc) @ a < 0:
            a = -a
        v = np.asarray(path.vertices) @ a
        seat = c + a * (float(v.min()) - float(c @ a))
        e1, e2 = axis_frame(a)
        ring = [np.cos(t) * e1 + np.sin(t) * e2 for t in np.linspace(0, 2 * math.pi, 24, endpoint=False)]
        out.append((f"head of {name}", np.array([seat + s * a * BUTTON_HEAD_K + r * BUTTON_HEAD_D / 2
                                                     for s in (0, 1) for r in ring])))
    return out


def check_bumpers(design: Design, complete: bool = False) -> list[str]:
    """The bumpers (spec, "Protection"), run once the cover is drawn, and
    required on the mount itself (`complete`): they reach BUMPER_PROUD
    beyond everything else in every horizontal direction (every BUMPER_STEP
    degrees) and upwards: the cover, every other printed part but the deck
    (which reaches out under the cover to the frame's inserts), every held
    part, the heads of the screws that take inserts (not the bumpers' own)
    and the mated plug. Each copy is held by one
    declared screw (zone/screw/...) through it: lifted BUMPER_CATCH it
    meets that screw; lowered BUMPER_STOP it meets the cover (its stop);
    each half of it (either side of the vertical plane through its screw's
    axis), pulled off along that axis away from the body's middle, meets
    the cover within BUMPER_PULL (its rails); and with the screw out,
    raised by up to BUMPER_LIFT, it meets nothing (it comes off with the
    cover in place). The meeting is read with rays from the copy's faces
    that lead the move, against what it would meet."""
    cover = part_named(design, COVER)
    bumpers = [p for p in design.parts if p.name.startswith(BUMPER)]
    if cover is None:
        return []
    if not bumpers:
        return [f"{COVER}: no bumpers guard it"] if complete else []
    failures = []
    copies = [c for p in bumpers for c in placed_copies(p)]
    pts = np.concatenate([t.reshape(-1, 3) for _, t in copies])
    others = []
    for part in design.parts:
        if part in bumpers or part.name == DECK:
            continue
        others += [(lb, t.reshape(-1, 3)) for lb, t in placed_copies(part)]
    others += [(n, np.asarray(m.vertices)) for n, m in sorted(design.held.items())]
    others += screw_heads(design)
    plug = plug_points(design)
    if len(plug):
        others.append(("mated plug", plug))
    dirs = [(math.cos(math.radians(a)), math.sin(math.radians(a)), 0.0) for a in np.arange(0.0, 360.0, BUMPER_STEP)]
    for d in dirs + [(0.0, 0.0, 1.0)]:
        v = np.asarray(d)
        reach = float((pts @ v).max())
        name, far = max(((n, float((q @ v).max())) for n, q in others), key=lambda t: t[1], default=(None, -math.inf))
        if reach < far + BUMPER_PROUD - 1e-6:
            where = "upwards (their tops)" if d[2] else f"towards {math.degrees(math.atan2(d[1], d[0])) % 360:.0f}°"
            failures.append(f"bumpers: {where} they reach {reach:.2f}, not {BUMPER_PROUD:g} past the {name} at "
                            f"{far:.2f}")
    screws = {n: m for n, m in design.zone_meshes.items() if n.startswith(SCREW_PREFIX)}
    cover_tris = np.concatenate([t for _, t in placed_copies(cover)])
    for label, tris in copies:
        normals = tri_normals(tris)
        box = np.array([tris.reshape(-1, 3).min(axis=0), tris.reshape(-1, 3).max(axis=0)])
        mine = [n for n, m in screws.items() if bounds_overlap(box, np.asarray(m.bounds))]
        if len(mine) != 1:
            failures.append(f"{label}: held by {'no' if not mine else str(len(mine))} declared screw"
                            f"{'' if len(mine) <= 1 else 's'} ({SCREW_PREFIX}...) through it; it needs one")
            continue
        screw = screws[mine[0]]
        sb = np.asarray(screw.bounds)
        near = (tris.max(axis=1) >= sb[0] - 1).all(axis=1) & (tris.min(axis=1) <= sb[1] + 1).all(axis=1)
        up = face_samples(tris, near & (normals[:, 2] > 1e-3), BUMPER_SAMPLE / 2)
        if not first_hits(up, (0, 0, 1), screw.triangles, BUMPER_CATCH).any():
            failures.append(f"{label}: lifted {BUMPER_CATCH:g} mm it meets no screw: {mine[0]} does not hold it")
        down = face_samples(tris, normals[:, 2] < -1e-3, BUMPER_SAMPLE)
        if not first_hits(down, (0, 0, -1), cover_tris, BUMPER_STOP).any():
            failures.append(f"{label}: lowered {BUMPER_STOP:g} mm it meets no {COVER}: nothing stops it")
        a = cap_axis(screw)
        a = np.array([a[0], a[1], 0.0])
        c = sb.mean(axis=0)
        if np.linalg.norm(a) < 1e-6:
            failures.append(f"{label}: its screw {mine[0]} is not horizontal; it cannot be pulled off along it")
        else:
            a /= np.linalg.norm(a)
            if a[:2] @ c[:2] < 0:
                a = -a
            side = np.array([-a[1], a[0], 0.0])
            centroid = tris.mean(axis=1)
            for sign, end in ((1.0, "one end"), (-1.0, "the other end")):
                half = ((centroid - c) @ side) * sign > 0
                lead = face_samples(tris, half & (normals @ a > 1e-3), BUMPER_SAMPLE)
                if not first_hits(lead, a, cover_tris, BUMPER_PULL).any():
                    failures.append(f"{label}: {end}, pulled up to {BUMPER_PULL:g} mm off the {COVER} along its "
                                    f"screw, meets nothing: it comes off its rail")
        rest = [t for lb, t in copies if lb != label] + [t for _, t in
                                                         (x for p in design.parts if p not in bumpers
                                                          for x in placed_copies(p))]
        rest += [m.triangles for m in design.held.values()]
        blockers = np.concatenate(rest) if rest else np.zeros((0, 3, 3))
        blockers = blockers[blockers.min(axis=1)[:, 2] <= box[1][2] + BUMPER_LIFT]
        q = face_samples(tris, normals[:, 2] > 1e-3, BUMPER_SAMPLE * 4) + np.array([0, 0, 1e-3])
        hit = ray_hits_axis(q, (0, 0, 1), blockers) if len(q) else np.zeros(0, dtype=bool)
        if hit.any():
            failures.append(f"{label}: with its screw out, something lies above it (first over {fmt(q[hit][0])}): "
                            f"it does not lift off with the {COVER} in place")
        else:
            bn = tri_normals(blockers)
            over = (bn[:, 2] < -1e-3) & (blockers.max(axis=1)[:, 2] >= box[0][2]) & \
                (blockers.max(axis=1)[:, 0] >= box[0][0]) & (blockers.min(axis=1)[:, 0] <= box[1][0]) & \
                (blockers.max(axis=1)[:, 1] >= box[0][1]) & (blockers.min(axis=1)[:, 1] <= box[1][1])
            q = face_samples(blockers, over, BUMPER_SAMPLE * 4) - np.array([0, 0, 1e-3])
            hit = ray_hits_axis(q, (0, 0, -1), tris) if len(q) else np.zeros(0, dtype=bool)
            if hit.any():
                failures.append(f"{label}: with its screw out, something lies over it (first under "
                                f"{fmt(q[hit][0])}): it does not lift off with the {COVER} in place")
    return failures


def box_of(mesh: trimesh.Trimesh) -> np.ndarray:
    return np.asarray(mesh.bounds, dtype=float)


def passage(a: np.ndarray, b: np.ndarray) -> float:
    """The area air passes between two boxes: the largest face of the
    region they share, or the face they touch on (0 when they meet along
    an edge or not at all)."""
    s = np.minimum(a[1], b[1]) - np.maximum(a[0], b[0])
    if (s < -MESH_TOL).any():
        return 0.0
    s = np.clip(s, 0.0, None)
    if (s > MESH_TOL).sum() < 2:
        return 0.0
    return float(max(s[1] * s[2], s[0] * s[2], s[0] * s[1]))


def box_gap(a: np.ndarray, b: np.ndarray) -> float:
    return float(np.linalg.norm(np.maximum(0.0, np.maximum(b[0] - a[1], a[0] - b[1]))))


def opening_width(cells: np.ndarray) -> float:
    """An opening's inscribed width on the grid, in cells: twice the largest
    distance from a cell's centre to the nearest cell's centre outside it,
    plus sqrt(2): the inscribed circle's centre lies within sqrt(2)/2 of an
    open cell's centre, so the reading is never short (and up to 1 + sqrt(2)
    cells wide). Worked in chunks, so a wide open region costs no more
    memory than a narrow one."""
    lo = cells.min(axis=0) - 1
    mine = np.zeros(tuple(cells.max(axis=0) - lo + 2), dtype=bool)
    mine[cells[:, 0] - lo[0], cells[:, 1] - lo[1]] = True
    pad = np.pad(mine, 1)
    near = np.zeros_like(mine)
    for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        near |= pad[1 + di:pad.shape[0] - 1 + di, 1 + dj:pad.shape[1] - 1 + dj]
    outside = np.argwhere(near & ~mine).astype(float)
    inside = (cells - lo).astype(float)
    best = 0.0
    for i in range(0, len(inside), 1024):
        c = inside[i:i + 1024]
        dmin = np.full(len(c), np.inf)
        for j in range(0, len(outside), 1024):
            e = outside[j:j + 1024]
            dmin = np.minimum(dmin, np.sqrt(((c[:, None, :] - e[None, :, :]) ** 2).sum(-1)).min(axis=1))
        best = max(best, float(dmin.max()))
    return 2 * best + math.sqrt(2.0)


def vent_area(zone: np.ndarray, blockers: np.ndarray) -> tuple[float, int, float, float, bool]:
    """A grille's open area through its wall (the zone's thinner horizontal
    axis): the share of a VENT_STEP grid across the zone whose rays, from
    the wall's inside out, meet nothing of the cover (or a bumper) within
    the wall and VENT_REACH beyond it. With the axis, the outward sign and
    the widest opening that reaches into the zone (its inscribed width,
    the grid run on VENT_OPENING_MAX past the zone's edges so an opening
    across them is measured whole), and whether an opening crosses the
    zone's edge (its area would be counted short)."""
    ext = zone[1] - zone[0]
    k = int(np.argmin(ext[:2]))
    centre = zone.mean(axis=0)
    out = 1.0 if centre[k] > 0 else -1.0
    a, b = [i for i in range(3) if i != k]
    m = VENT_OPENING_MAX
    ua = np.arange(zone[0][a] - m + VENT_STEP / 2, zone[1][a] + m, VENT_STEP)
    ub = np.arange(zone[0][b] - m + VENT_STEP / 2, zone[1][b] + m, VENT_STEP)
    A, B = np.meshgrid(ua, ub, indexing="ij")
    o = np.zeros((A.size, 3))
    o[:, a], o[:, b] = A.ravel(), B.ravel()
    o[:, k] = (zone[0][k] if out > 0 else zone[1][k]) - out * 1e-3
    d = np.zeros(3)
    d[k] = out
    reach = ext[k] + VENT_REACH
    box = np.array([o.min(axis=0), o.max(axis=0)])
    box[1 if out > 0 else 0][k] += out * reach
    near = tris_near(blockers, np.sort(box, axis=0), pad=0.01)
    if len(near):
        open_ = np.ones(len(o), dtype=bool)
        maybe = ray_hits_axis(o, d, near)
        open_[maybe] = ray_first(o[maybe], d, near) > reach
    else:
        open_ = np.ones(len(o), dtype=bool)
    grid = open_.reshape(A.shape)
    in_zone = ((A >= zone[0][a]) & (A <= zone[1][a]) & (B >= zone[0][b]) & (B <= zone[1][b]))
    widest = 0.0
    crosses = False
    seen = np.zeros_like(grid)
    for i0, j0 in zip(*np.nonzero(grid & in_zone)):
        if seen[i0, j0]:
            continue
        stack, cells = [(i0, j0)], []
        seen[i0, j0] = True
        while stack:
            i, j = stack.pop()
            cells.append((i, j))
            for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
                p, q = i + di, j + dj
                if 0 <= p < grid.shape[0] and 0 <= q < grid.shape[1] and grid[p, q] and not seen[p, q]:
                    seen[p, q] = True
                    stack.append((p, q))
        c = np.array(cells)
        widest = max(widest, opening_width(c) * VENT_STEP)
        crosses |= not bool(in_zone[c[:, 0], c[:, 1]].all())
    area = float(open_[in_zone.ravel()].sum() * VENT_STEP * VENT_STEP)
    return area, k, out, widest, crosses


def check_air(design: Design) -> list[str]:
    """The passive air channel (spec, "Cooling"): from the inlet's grille,
    low, through connected boxes past the converter, to the outlet's grille,
    high on another side. The inlet's net open area is measured through the
    cover; every box's cross-section (its smallest face) and every passage
    between consecutive boxes and the grilles are no smaller, nor is the
    outlet's open area; every opening through a grille is at most
    VENT_OPENING_MAX across. No printed or held part enters a box (the
    overlap check), nor a route (the route check). The fan's provision is
    required and sits behind a grille that it covers, with a clear hole through the wall
    at each of its four screws. Required once the cover is drawn over the
    converter."""
    zm = design.zone_meshes
    air = sorted((int(n[len(AIR_PREFIX):]), n) for n in zm if n.startswith(AIR_PREFIX) and n[len(AIR_PREFIX):].isdigit())
    cover = part_named(design, COVER)
    if not air and VENT_IN not in zm and VENT_OUT not in zm:
        if cover is not None and CLOSED_OVER[0] in design.held:
            return [f"{COVER}: no air channel ({AIR_PREFIX}1, {VENT_IN}, {VENT_OUT}) past {CLOSED_OVER[0]}"]
        return []
    failures = [f"air channel: no {v}" for v in (VENT_IN, VENT_OUT) if v not in zm]
    if not air:
        failures.append(f"air channel: no {AIR_PREFIX}1")
    elif [n for n, _ in air] != list(range(1, len(air) + 1)):
        failures.append(f"air channel: its boxes are numbered {[n for n, _ in air]}, not 1 to {len(air)}")
    if cover is None:
        failures.append(f"air channel: no {COVER} to measure its grilles in")
    if failures:
        return failures
    for _, n in air:
        m = zm[n]
        if abs(m.volume - float(np.prod(np.ptp(m.vertices, axis=0)))) > 1e-3 * m.volume:
            failures.append(f"{n}: not a box square to the axes")
    if failures:
        return failures
    blockers = np.concatenate([part_tris(cover)] + [all_placed([p]) for p in design.parts if p.name.startswith("bumper")])
    vin, vout = box_of(zm[VENT_IN]), box_of(zm[VENT_OUT])
    area, k_in, s_in, w_in, x_in = vent_area(vin, blockers)
    area_out, k_out, s_out, w_out, x_out = vent_area(vout, blockers)
    for v, x in ((VENT_IN, x_in), (VENT_OUT, x_out)):
        if x:
            failures.append(f"{v}: an opening runs out across its edge (the grille's region must hold every opening "
                            f"whole, or its open area is counted short)")
    for v, w in ((VENT_IN, w_in), (VENT_OUT, w_out)):
        if w > VENT_OPENING_MAX + 1e-6:
            failures.append(f"{v}: an opening {w:.2f} mm across through it, more than {VENT_OPENING_MAX} (a grille "
                            f"counts as closed)")
    if area <= 0:
        return failures + [f"{VENT_IN}: the cover leaves nothing open through it"]
    if area_out < area - 1e-6:
        failures.append(f"{VENT_OUT}: the cover leaves {area_out:.0f} mm² open through it, less than the inlet's "
                        f"{area:.0f} mm²")
    if vin.mean(axis=0)[2] >= vout.mean(axis=0)[2]:
        failures.append(f"{VENT_IN}: its middle (z {vin.mean(axis=0)[2]:.2f}) is not below the outlet's "
                        f"(z {vout.mean(axis=0)[2]:.2f}): the inlet must be low and the outlet high")
    if k_in == k_out and s_in == s_out:
        failures.append(f"{VENT_OUT}: on the same side as the inlet")
    boxes = [(n, box_of(zm[n])) for _, n in air]
    for n, b in boxes:
        e = b[1] - b[0]
        least = float(min(e[1] * e[2], e[0] * e[2], e[0] * e[1]))
        if least < area - 1e-6:
            failures.append(f"{n}: its cross-section is {least:.0f} mm², smaller than the inlet's net open area "
                            f"{area:.0f} mm²")
    chain = [(VENT_IN, vin)] + boxes + [(VENT_OUT, vout)]
    for (na, a), (nb, b) in zip(chain, chain[1:]):
        pa = passage(a, b)
        if pa < area - 1e-6:
            failures.append(f"air channel: {na} to {nb} passes {pa:.0f} mm², less than the inlet's net open area "
                            f"{area:.0f} mm²")
    conv = design.held.get(CLOSED_OVER[0])
    if conv is not None:
        gap = min(box_gap(b, box_of(conv)) for _, b in boxes)
        if gap > AIR_PAST + 1e-6:
            failures.append(f"air channel: passes {CLOSED_OVER[0]} no nearer than {gap:.2f} mm (at most {AIR_PAST})")
    if FAN_ZONE in zm:
        failures += fan_failures(design, box_of(zm[FAN_ZONE]), blockers)
    else:
        failures.append(f"{COVER}: no {FAN_ZONE} keeps the provision for a fan behind a grille")
    return failures


def fan_failures(design: Design, fan: np.ndarray, blockers: np.ndarray) -> list[str]:
    """The fan's provision: FAN_SIDE x FAN_SIDE x FAN_THICKNESS, its face on
    the inside of a grille it covers, and the wall open at each of its four
    screws (FAN_HOLE_SPACING apart)."""
    p = params_of(design)
    zm = design.zone_meshes
    for k_ in ("FAN_SIDE", "FAN_THICKNESS", "FAN_HOLE_SPACING"):
        if k_ not in p:
            return [f"{FAN_ZONE}: the design has no parameter {k_}"]
    vent = next((v for v in (VENT_IN, VENT_OUT) if bounds_touch(fan, box_of(zm[v]))), None)
    if vent is None:
        return [f"{FAN_ZONE}: not behind either grille"]
    v = box_of(zm[vent])
    ext = v[1] - v[0]
    k = int(np.argmin(ext[:2]))
    out = 1.0 if v.mean(axis=0)[k] > 0 else -1.0
    a, b = [i for i in range(3) if i != k]
    failures = []
    fe = fan[1] - fan[0]
    if abs(fe[k] - p["FAN_THICKNESS"]) > MESH_TOL or abs(fe[a] - p["FAN_SIDE"]) > MESH_TOL or \
            abs(fe[b] - p["FAN_SIDE"]) > MESH_TOL:
        failures.append(f"{FAN_ZONE}: {fe[a]:.1f} x {fe[b]:.1f} x {fe[k]:.1f}, not FAN_SIDE x FAN_SIDE x FAN_THICKNESS")
    face = fan[1][k] if out > 0 else fan[0][k]
    wall = v[0][k] if out > 0 else v[1][k]
    if abs(face - wall) > MESH_TOL:
        failures.append(f"{FAN_ZONE}: its face is {abs(face - wall):.2f} mm from the wall's inside behind {vent}")
    if v[0][a] < fan[0][a] - MESH_TOL or v[1][a] > fan[1][a] + MESH_TOL or v[0][b] < fan[0][b] - MESH_TOL or \
            v[1][b] > fan[1][b] + MESH_TOL:
        failures.append(f"{FAN_ZONE}: does not cover {vent}")
    c = fan.mean(axis=0)
    h = p["FAN_HOLE_SPACING"] / 2
    d = np.zeros(3)
    d[k] = out
    for sa in (-1, 1):
        for sb in (-1, 1):
            centre = c.copy()
            centre[a] += sa * h
            centre[b] += sb * h
            centre[k] = face - out * 1e-3
            pts = [centre.copy()]
            for ang in np.linspace(0, 2 * math.pi, 8, endpoint=False):
                q = centre.copy()
                q[a] += FAN_SCREW_R * math.cos(ang)
                q[b] += FAN_SCREW_R * math.sin(ang)
                pts.append(q)
            pts = np.array(pts)
            box = np.array([pts.min(axis=0) - 0.01, pts.max(axis=0) + 0.01])
            box[1 if out > 0 else 0][k] = face + out * (ext[k] + VENT_REACH)
            near = tris_near(blockers, np.sort(box, axis=0), pad=0.01)
            if len(near) and (ray_first(pts, d, near) <= ext[k] + VENT_REACH).any():
                failures.append(f"{FAN_ZONE}: the wall is not open for its screw at {fmt(centre)}")
    return failures


def run_checks(design: Design, measurements: dict, readme: str, complete: bool = False) -> list[str]:
    """Every check on a read design. `complete`: the mount itself, whose
    route table must be drawn whole once any route is."""
    failures = check_features(design) + check_parts(design) + splitter_failures(design.held)
    if any(p.mesh is None for p in design.parts):
        return failures
    failures += measurement_failures(design.parameters, measurements, readme)
    if complete:
        # The README's parts table describes the mount, not a test design.
        failures += readme_parts_failures(design.parts, readme)
    failures += check_fit(design)
    failures += check_cover_budget(design)
    failures += check_plug(design)
    failures += check_overlaps(design)
    failures += check_overhangs(design)
    failures += check_deck_inserts(design)
    if complete:
        # The mount only: the test designs place held boxes anywhere, over
        # the frame's floor inserts too (`test_floor_screws` tests it).
        failures += check_floor_screws(design)
    failures += check_power_panel(design)
    failures += check_clamp(design)
    failures += check_routes(design, complete)
    failures += check_route_sections(design)
    failures += check_route_offsets(design)
    failures += check_route_space(design)
    failures += check_splitters(design)
    failures += check_bezel(design)
    failures += check_plunger(design)
    failures += check_access(design)
    failures += check_enclosure(design)
    failures += check_cover(design)
    failures += check_bumpers(design, complete)
    failures += check_air(design)
    failures += insert_failures(design)
    failures += check_markings(design)
    failures += check_sensor_provisions(design, complete)
    failures += check_frame_clearance(design)
    failures += check_sleeves(design, complete)
    # Both openings and their routes are required on the mount (task 5.4).
    failures += check_servo_entry(design, complete=complete)
    # Task 5.5: both entries are laid in, so both slots and their retainers
    # are required on the mount (complete); a test design is checked once it
    # declares a slot.
    failures += check_servo_slots(design, complete)
    failures += check_bridge_holder(design, complete)
    return failures


# --------------------------------------------------------------------------- export and layout


def step_name(step_body: str) -> str:
    """A STEP solid's body name as compare-step lists it ("cover-inlays (2)"
    is the second solid of "cover-inlays")."""
    return re.sub(r" \(\d+\)$", "", step_body)


def step_failures(part: str, step_bodies: list[str], inlays: list[dict]) -> list[str]:
    """A part's STEP file holds its own solid first, then each inlay entry's
    solids in list order, every solid named after its body: 1 + the sum of
    the entries' `solids`."""
    names = [step_name(b) for b in step_bodies]
    want = [part] + [e["body"] for e in inlays for _ in range(e["solids"])]
    failures = []
    known = {part} | {e["body"] for e in inlays}
    for n in dict.fromkeys(names):
        if n not in known:
            failures.append(f"{part}: its STEP file holds a solid named {n!r}, neither the part's nor an inlay "
                            f"entry's body")
    if len(names) != len(want):
        failures.append(f"{part}: its STEP file holds {len(names)} solids, not 1 + the inlays' "
                        f"{len(want) - 1}")
    elif not failures and names != want:
        failures.append(f"{part}: its STEP file's solids are in the order {names}, not the part's own first, "
                        f"then each inlay entry's in list order")
    return failures


def three_mf_failures(part: str, path: Path, bodies: list[str], volumes: list[float] | None = None) -> list[str]:
    """The 3MF holds one object (the one build item) whose parts are the
    part's body and its inlay bodies, in that order, each a closed mesh of
    its body's volume (within PRINT_VOLUME_TOL)."""
    ns = {"m": "http://schemas.microsoft.com/3dmanufacturing/core/2015/02"}
    with zipfile.ZipFile(path) as z:
        root = ET.fromstring(z.read("3D/3dmodel.model"))
    objects = {o.get("id"): o for o in root.iterfind("m:resources/m:object", ns)}
    items = root.findall("m:build/m:item", ns)
    if len(items) != 1:
        return [f"{part}: {path.name} has {len(items)} build items, not one object"]
    obj = objects.get(items[0].get("objectid"))
    comps = obj.findall("m:components/m:component", ns) if obj is not None else []
    if any(c.get("objectid") not in objects for c in comps):
        return [f"{part}: {path.name}'s object refers to a part it does not hold"]
    names = [objects[c.get("objectid")].get("name") for c in comps]
    if names != bodies:
        return [f"{part}: {path.name}'s object holds the parts {names}, not {bodies}"]
    failures = []
    for comp, name, want in zip(comps, names, volumes or [None] * len(names)):
        mesh_el = objects[comp.get("objectid")].find("m:mesh", ns)
        verts = np.array([[float(v.get(k)) for k in "xyz"] for v in mesh_el.iterfind("m:vertices/m:vertex", ns)]) \
            if mesh_el is not None else np.zeros((0, 3))
        tris = np.array([[int(t.get(k)) for k in ("v1", "v2", "v3")] for t in mesh_el.iterfind("m:triangles/m:triangle", ns)]) \
            if mesh_el is not None else np.zeros((0, 3), dtype=int)
        if len(tris) == 0:
            failures.append(f"{part}: {path.name}'s part {name} has no triangles")
            continue
        mesh = trimesh.Trimesh(verts, tris, process=False)
        if not mesh.is_watertight or (want is not None and abs(mesh.volume - want) > PRINT_VOLUME_TOL * want):
            body = f", the body is {want:.1f} mm³" if want is not None else ""
            failures.append(f"{part}: {path.name}'s part {name} re-reads as {'a closed' if mesh.is_watertight else 'an open'} "
                            f"mesh of {mesh.volume:.1f} mm³{body}")
    return failures


def placed_step_failures(part: Part, imported: dict, step_rel: str) -> list[str]:
    """The STEP file, read into a new design, holds the part's first copy
    and its inlays where the design places them: the bounding box within
    PLACE_BOX, the volume within PLACE_VOLUME."""
    meshes = [part.mesh] + [i.mesh for i in part.inlays]
    want_box = np.array([np.min([m.bounds[0] for m in meshes], axis=0), np.max([m.bounds[1] for m in meshes], axis=0)])
    want_vol = part.first.volume + sum(i.mesh.volume for i in part.inlays)
    bodies = imported.get("bodies", [])
    if not bodies:
        return [f"{part.name}: {step_rel} re-reads with no bodies"]
    box = np.array([np.min([b["bbox"]["min"] for b in bodies], axis=0), np.max([b["bbox"]["max"] for b in bodies], axis=0)])
    vol = sum(b["volume"] for b in bodies)
    off = float(np.abs(box - want_box).max())
    if off > PLACE_BOX or abs(vol - want_vol) > PLACE_VOLUME * want_vol:
        return [f"{part.name}: {step_rel} re-reads {off:.3f} mm off the design's copy, {vol:.1f} mm³ against "
                f"{want_vol:.1f} mm³ (not in the frame top's coordinates?)"]
    return []


def placements_of(part: Part) -> list[list[list[float]]]:
    """Each copy's placement relative to the exported (first) copy, 3 x 4."""
    base = np.linalg.inv(part.first.transform)
    return [np.round((c.transform @ base)[:3], 9).tolist() for c in part.copies]


def placement_failures(name: str, placements: list, mesh: trimesh.Trimesh, copies: list[Copy]) -> list[str]:
    """Placing the exported part at each placement reproduces each copy of
    the part in the design: bounding box within PLACE_BOX, volume within
    PLACE_VOLUME. The mesh's own triangulation error (its volume against
    the first copy's exact one) is taken out of the volume first: a thin
    part with a large curved face (a bumper's arc at r 78.7) loses more
    than PLACE_VOLUME to its chords alone, the same in every copy."""
    failures = []
    bias = mesh.volume / copies[0].volume if copies and copies[0].volume else 1.0
    if abs(bias - 1) > PLACE_MESH_VOLUME:
        failures.append(f"{name}: its mesh's volume is {abs(bias - 1) * 100:.3f} % off its exact one, more than "
                        f"its triangles can lose ({PLACE_MESH_VOLUME * 100:g} %)")
    if len(placements) != len(copies):
        return failures + [f"{name}: {len(placements)} placements, but the design places it {len(copies)} times"]
    if not placements or not np.allclose(np.array(placements[0]), np.eye(4)[:3]):
        failures.append(f"{name}: its first placement is not the identity")
    for i, (pl, c) in enumerate(zip(placements, copies)):
        m = np.vstack([np.array(pl, dtype=float), [0, 0, 0, 1]])
        rot = m[:3, :3]
        if not np.allclose(rot @ rot.T, np.eye(3), atol=1e-6) or np.linalg.det(rot) < 0:
            failures.append(f"{name}: placement {i + 1} is not a rotation and a translation")
            continue
        placed = mesh.copy()
        placed.apply_transform(m)
        box_off = float(np.abs(placed.bounds - c.bbox).max())
        vol_off = abs(placed.volume - c.volume * bias) / c.volume
        if box_off > PLACE_BOX or vol_off > PLACE_VOLUME:
            failures.append(f"{name}: placement {i + 1} misses the design's copy at {c.occurrence or 'the root'} "
                            f"(box {box_off:.3f} mm off, volume {vol_off * 100:.3f} % off)")
    return failures


def step_solids_of(mitcad: Mitcad, design: Path, body: str, occurrence: str | None, work: Path) -> list[str]:
    """The STEP solids a body exports as, by name."""
    work.mkdir(parents=True, exist_ok=True)
    step = work / f"solids-{re.sub(r'[^A-Za-z0-9]+', '_', body)}.step"
    mitcad.export(design, step, [body], occurrence=occurrence, schema="ap242")
    # Only the listing is read here (export_parts compares the geometry), so
    # no limits: a part in a placed component is written in the frame top's
    # coordinates, not its component's.
    return mitcad.compare_step(design, step, [body], limits=False)["step_bodies"]


def export_parts(mitcad: Mitcad, design: Design, stage: Path, work: Path) -> tuple[list[dict], list[str]]:
    """Each distinct part once into stage/print and stage/step, re-read; the
    layout's part entries and the failures."""
    (stage / "print").mkdir(parents=True)
    (stage / "step").mkdir(parents=True)
    failures, entries = [], []
    for part in sorted(design.parts, key=lambda p: p.name):
        occ = part.first.occurrence or None
        inlays = [{"body": i.name, "colour": COLOURS.get(i.appearance, str(i.appearance)),
                   "solids": len(step_solids_of(mitcad, design.path, i.uid, occ, work))} for i in part.inlays]
        bodies = [part.uid] + [i.uid for i in part.inlays]
        names = [part.name] + [i.name for i in part.inlays]
        print_rel = f"print/{part.name}.{'3mf' if part.inlays else 'stl'}"
        step_rel = f"step/{part.name}.step"
        mitcad.export(design.path, stage / print_rel, bodies, occurrence=occ)
        mitcad.export(design.path, stage / step_rel, bodies, occurrence=occ, schema="ap242")
        # Re-read the print file.
        if part.inlays:
            failures += three_mf_failures(part.name, stage / print_rel, names,
                                          [part.first.volume] + [i.mesh.volume for i in part.inlays])
        else:
            mesh = load_stl(stage / print_rel)
            if not mesh.is_watertight or abs(mesh.volume - part.first.volume) > PRINT_VOLUME_TOL * part.first.volume:
                failures.append(f"{part.name}: {print_rel} re-reads as {'a closed' if mesh.is_watertight else 'an open'} "
                                f"mesh of {mesh.volume:.1f} mm³, the part is {part.first.volume:.1f} mm³")
        # Re-read the STEP file against the design: its surfaces against the
        # bodies (compare-step works in the bodies' component coordinates,
        # so a part in a placed component is compared there through a second
        # export), and the file as read into a new design against the first
        # copy as placed (the frame top's coordinates).
        local = not part.first.path
        if not local:
            check_step = work / f"component-{part.name}.step"
            work.mkdir(parents=True, exist_ok=True)
            mitcad.export(design.path, check_step, bodies, schema="ap242", coordinates="component")
            cmp = mitcad.compare_step(design.path, check_step, bodies)
            if cmp.get("exceeded"):
                failures.append(f"{part.name}: its STEP export differs from the design: "
                                f"{', '.join(map(str, cmp['exceeded']))}")
        cmp = mitcad.compare_step(design.path, stage / step_rel, bodies, limits=local)
        if cmp.get("exceeded"):
            failures.append(f"{part.name}: {step_rel} differs from the design: {', '.join(map(str, cmp['exceeded']))}")
        failures += step_failures(part.name, cmp.get("step_bodies", []), inlays)
        failures += placed_step_failures(part, mitcad.import_report(stage / step_rel), step_rel)
        entries.append({"name": part.name, "step": step_rel, "print": print_rel,
                        "colour": COLOURS.get(part.appearance, str(part.appearance)),
                        "inlays": inlays, "placements": placements_of(part)})
        failures += placement_failures(part.name, entries[-1]["placements"], part.mesh, part.copies)
    files = sorted(p.relative_to(stage).as_posix() for p in stage.rglob("*") if p.is_file())
    want = sorted([e["print"] for e in entries] + [e["step"] for e in entries])
    if files != want:
        failures.append(f"the staged files are {files}, not one print and one STEP file per distinct part")
    return entries, failures


AXIS_SIDES = ("x", "y", "z")


def wire_side(term: np.ndarray, boxes: list[np.ndarray]) -> str | None:
    """The side a terminal's wires enter from: the face of its box beyond
    which the route boxes that share volume with it reach furthest (+x when
    a route runs on from its +x face), or None when no route reaches it."""
    best, side = 0.0, None
    for box in boxes:
        if not bounds_overlap(box, term):
            continue
        for i, axis in enumerate(AXIS_SIDES):
            for sign, reach in (("+", box[1][i] - term[1][i]), ("-", term[0][i] - box[0][i])):
                if reach > best + 1e-9:
                    best, side = reach, f"{sign}{axis}"
    return side


def layout_of(parts: list[dict], design: Design) -> dict:
    """The mount's published description (design.md, "`layout.json`
    schema"): the parts, each held part's box, each terminal's point (its
    box's centre), the side its wires enter from and its splitter polarity,
    and each route's boxes in their number order, the terminals it reaches
    and its inline parts (by held name)."""
    held = [{"name": n.removeprefix("held/"), "box": np.round(m.bounds, 6).tolist()}
            for n, m in sorted(design.held.items())]
    routes, _ = route_boxes(design)
    terms = terminal_boxes(design)
    all_boxes = [b[2] for boxes in routes.values() for b in boxes]
    terminals = []
    for t, tb in sorted(terms.items()):
        block = end_key(t)
        terminals.append({"name": t, "at": np.round(tb.mean(axis=0), 6).tolist(),
                          "wire_side": wire_side(tb, all_boxes),
                          "polarity": {"+": "+", "-": "\u2212"}[SPLITTER_POLARITY[f"held/{block}"]] if block in (PLUS, MINUS) else None})
    out_routes = []
    for r, boxes in sorted(routes.items()):
        spec = ROUTES.get(r)
        reached = [t for t, tb in sorted(terms.items()) if any(bounds_overlap(b[2], tb) for b in boxes)]
        if spec is not None:
            order = {e: i for i, e in enumerate(spec.ends)}
            reached.sort(key=lambda t: (order.get(end_key(t), len(order)), t))
        out_routes.append({"name": r, "boxes": [np.round(b[2], 6).tolist() for b in boxes], "ends": reached,
                           "inline": [i.removeprefix("held/") for i in (spec.inline if spec else ())]})
    return {"schema": 1, "frame": "frame-top", "units": "mm", "parts": parts, "held": held,
            "terminals": terminals, "routes": out_routes}


def layout_failures(layout: dict) -> list[str]:
    """The layout description against its schema, as a consumer reads it."""
    f = []
    if layout.get("schema") != 1:
        return [f"layout: schema {layout.get('schema')!r}, not 1"]
    if layout.get("frame") != "frame-top" or layout.get("units") != "mm":
        f.append("layout: frame and units must be frame-top and mm")
    keys = {"schema", "frame", "units", "parts", "held", "terminals", "routes"}
    if set(layout) != keys:
        f.append(f"layout: keys {sorted(layout)}, not {sorted(keys)}")
    names = [p.get("name") for p in layout.get("parts", [])]
    if len(names) != len(set(names)):
        f.append("layout: two parts share a name")
    for p in layout.get("parts", []):
        n = p.get("name")
        if set(p) != {"name", "step", "print", "colour", "inlays", "placements"}:
            f.append(f"{n}: layout keys {sorted(p)}")
            continue
        if p["step"] != f"step/{n}.step" or p["print"] not in (f"print/{n}.stl", f"print/{n}.3mf"):
            f.append(f"{n}: files {p['step']}, {p['print']} do not follow the part's name")
        if p["colour"] not in ("black", "orange"):
            f.append(f"{n}: colour {p['colour']!r}; only black and orange")
        for e in p["inlays"]:
            if set(e) != {"body", "colour", "solids"} or e["colour"] not in ("black", "orange") \
                    or not isinstance(e["solids"], int) or e["solids"] < 1:
                f.append(f"{n}: inlay entry {e} is not a body, a colour (black or orange) and a solid count")
        if bool(p["inlays"]) != p["print"].endswith(".3mf"):
            f.append(f"{n}: a part with inlays prints from a 3MF, one without from an STL")
        pls = p["placements"]
        if not pls or any(np.array(m).shape != (3, 4) for m in pls):
            f.append(f"{n}: placements must be 3 x 4 matrices, at least one")
        elif not np.allclose(np.array(pls[0]), np.eye(4)[:3]):
            f.append(f"{n}: its first placement is not the identity")
    for h in layout.get("held", []):
        if np.array(h.get("box")).shape != (2, 3):
            f.append(f"held {h.get('name')}: box must be two corners")
    tnames = set()
    for t in layout.get("terminals", []):
        n = t.get("name")
        tnames.add(n)
        if set(t) != {"name", "at", "wire_side", "polarity"} or np.array(t.get("at")).shape != (3,):
            f.append(f"terminal {n}: not a name, a point, a wire side and a polarity")
        elif t["wire_side"] not in [f"{s}{a}" for s in "+-" for a in AXIS_SIDES] + [None]:
            # None: no route reaches it (the bridge's buttons, which the
            # BOOT plunger's check reads, take no wire).
            f.append(f"terminal {n}: wire side {t['wire_side']!r} is not an axis side or null")
        elif t["polarity"] not in ("+", "\u2212", None):
            f.append(f"terminal {n}: polarity {t['polarity']!r}")
    held_names = {h.get("name") for h in layout.get("held", [])}
    for r in layout.get("routes", []):
        n = r.get("name")
        if set(r) != {"name", "boxes", "ends", "inline"} or not r.get("boxes") \
                or any(np.array(b).shape != (2, 3) for b in r["boxes"]):
            f.append(f"route {n}: not a name, boxes (two corners each, at least one), ends and inline parts")
            continue
        if len(r["ends"]) < 2 or any(e not in tnames for e in r["ends"]):
            f.append(f"route {n}: ends {r['ends']} are not two or more of the layout's terminals")
        if any(i not in held_names for i in r["inline"]):
            f.append(f"route {n}: inline parts {r['inline']} are not all held parts")
    return f


def layout_design_failures(layout: dict, design: Design) -> list[str]:
    """The layout lists every terminal and route body of the design (a
    layout that leaves the wiring out fails, naming what is missing)."""
    f = []
    want_t = sorted(terminal_boxes(design))
    have_t = sorted(t.get("name") for t in layout.get("terminals", []))
    if have_t != want_t:
        f.append(f"layout: terminals {sorted(set(want_t) - set(have_t))} missing, "
                 f"{sorted(set(have_t) - set(want_t))} not in the design")
    want_r = sorted(route_boxes(design)[0])
    have_r = sorted(r.get("name") for r in layout.get("routes", []))
    if have_r != want_r:
        f.append(f"layout: routes {sorted(set(want_r) - set(have_r))} missing, "
                 f"{sorted(set(have_r) - set(want_r))} not in the design")
    return f


def dump_layout(layout: dict) -> str:
    """Deterministic text: sorted keys, numbers rounded to 6 decimals."""
    def tidy(v):
        if isinstance(v, float):
            r = round(v, 6)
            return 0.0 if r == 0 else r
        if isinstance(v, list):
            return [tidy(x) for x in v]
        if isinstance(v, dict):
            return {k: tidy(x) for k, x in v.items()}
        return v
    return json.dumps(tidy(layout), sort_keys=True, indent=2) + "\n"


# --------------------------------------------------------------------------- the build


def build_design(mitcad: Mitcad, work: Path, checks: Path) -> tuple[Path, list[str]]:
    """Steps 2 to 5: build from mount.json, check the round trip, finish and
    run the expectations. The finished design and the failures so far."""
    work.mkdir(parents=True, exist_ok=True)
    model = work / "mount.mitcad"
    mitcad.run(HERE / "mount.json", model)
    failures = mitcad.export_script_check(model, work)
    design = work / "design.mitcad"
    mitcad.run(HERE / "finish.json", design, open_=model)
    out = mitcad.cli("run", checks, "--open", design, check=False)
    if out.returncode != 0:
        text = (out.stdout + out.stderr).strip()
        failures.append(f"{checks.name}: exit {out.returncode}: {text.splitlines()[-1] if text else 'no output'}")
    return design, failures


def build(write: bool, checks: Path = HERE / "checks.json") -> int:
    try:
        mitcad = Mitcad.locate()
        if GATE.exists():
            shutil.rmtree(GATE)
        design_path, failures = build_design(mitcad, GATE, checks)
        design = read_design(mitcad, design_path, GATE / "meshes")
        measurements = json.loads((HERE / "measurements.json").read_text())
        failures += run_checks(design, measurements, (HERE / "README.md").read_text(), complete=True)
        failures += planned_failures(measurements, TASKS_MD.read_text() if TASKS_MD.exists() else None)
        if failures:
            return report(failures)
        stage = GATE / "stage"
        parts, failures = export_parts(mitcad, design, stage, GATE / "solids")
        layout = layout_of(parts, design)
        failures += layout_failures(layout) + layout_design_failures(layout, design)
        if failures:
            return report(failures)
    except CheckError as e:
        return report([str(e)])
    print(f"check.py: {len(design.parts)} parts, every check passes")
    if not write:
        return 0
    for sub in ("print", "step"):
        target = HERE / sub
        if target.exists():
            shutil.rmtree(target)
        shutil.move(stage / sub, target)
    (HERE / "layout.json").write_text(dump_layout(layout))
    print(f"check.py: wrote print/, step/ and layout.json ({len(parts)} distinct parts)")
    return 0


# The named views of finish.json that cad-preview renders, and the render's
# size and samples. Path-traced renders are not byte-repeatable, so the
# images are regenerated on demand and not gated. Source: design.md, "Renders
# replace cad-preview".
PREVIEW_VIEWS = ("top", "iso", "underside")
PREVIEW_SIZE = "1600x1200"
PREVIEW_SAMPLES = 64


def preview(out: Path) -> int:
    """Build the design (no checks) and render its named views to out/."""
    try:
        mitcad = Mitcad.locate()
        work = BUILD / "preview"
        if work.exists():
            shutil.rmtree(work)
        work.mkdir(parents=True)
        mitcad.run(HERE / "mount.json", work / "mount.mitcad")
        mitcad.run(HERE / "finish.json", work / "design.mitcad", open_=work / "mount.mitcad")
        staged = work / "images"
        staged.mkdir()
        for view in PREVIEW_VIEWS:
            mitcad.cli("render", work / "design.mitcad", "-o", staged / f"{view}.png", "--view", view,
                       "--size", PREVIEW_SIZE, "--samples", PREVIEW_SAMPLES)
    except CheckError as e:
        return report([str(e)])
    # Only the named views are replaced: other images in out/ stay.
    out.mkdir(parents=True, exist_ok=True)
    for view in PREVIEW_VIEWS:
        shutil.move(staged / f"{view}.png", out / f"{view}.png")
    print(f"check.py: rendered {', '.join(PREVIEW_VIEWS)} to {out}")
    return 0


def report(failures: list[str]) -> int:
    print(f"check.py: {len(failures)} failure(s); nothing written", file=sys.stderr)
    for f in failures:
        print(f"  - {f}", file=sys.stderr)
    return 1


# --------------------------------------------------------------------------- tests


TEST = HERE / "test"


class Built:
    """Each test design built and read once, in parallel."""
    mitcad: Mitcad | None = None
    work: Path | None = None
    designs: dict[str, Design] = {}

    @classmethod
    def setup(cls):
        if cls.designs:
            return
        mitcad = Mitcad.locate()
        if cls.work is None:
            cls.work = Path(tempfile.mkdtemp(prefix="mount-check-"))

        def one(script: Path):
            out = cls.work / script.stem
            out.mkdir(exist_ok=True)
            mitcad.run(script, out / f"{script.stem}.mitcad")
            return script.stem, read_design(mitcad, out / f"{script.stem}.mitcad", out / "meshes")

        with ThreadPoolExecutor(max_workers=max(2, (os.cpu_count() or 4) // 2)) as pool:
            cls.designs = dict(pool.map(one, sorted(TEST.glob("*.json"))))
        cls.mitcad = mitcad

    @classmethod
    def get(cls, name: str) -> Design:
        cls.setup()
        return cls.designs[name]


MOUNT_MEASUREMENTS = json.loads((HERE / "measurements.json").read_text())


def failures_of(name: str) -> list[str]:
    # A test design carries only the measurements its checks read (the
    # frame's, the plug's), so it is checked against those entries alone,
    # and against the README's table, which lists the nominal ones.
    design = Built.get(name)
    return run_checks(design, {k: v for k, v in MOUNT_MEASUREMENTS.items() if k in design.parameters},
                      (HERE / "README.md").read_text())


class TestBadDesigns(unittest.TestCase):
    """Each check fails on its bad design, naming the fault, and passes on
    its good twin (which passes every check)."""

    def assertFails(self, bad: str, *phrases: str):
        found = failures_of(bad)
        for phrase in phrases:
            self.assertTrue(any(phrase in f for f in found), f"{bad}: no failure with {phrase!r} in {found}")

    def assertPasses(self, good: str):
        self.assertEqual(failures_of(good), [], good)

    def test_empty_design_passes(self):
        self.assertPasses("empty")

    def test_deck_with_all_holes_passes(self):
        self.assertPasses("deck")

    def test_deck_hole_moved_fails(self):
        self.assertFails("deck-hole-moved", "deck: no clear M3 hole at insert (20.00, 73.00)")
        self.assertEqual(len(failures_of("deck-hole-moved")), 1)

    def test_body_in_route_fails(self):
        self.assertFails("route-in-deck", "deck enters zone/route-test")
        self.assertPasses("route-clear")
        held = Built.get("route-clear").held["held/board"]
        self.assertTrue(np.allclose(held.bounds, [[0, -50, 30.75], [20, -35, 35.75]], atol=1e-6))
        self.assertEqual(layout_of([], Built.get("route-clear"))["held"],
                         [{"name": "board", "box": [[0.0, -50.0, 30.75], [20.0, -35.0, 35.75]]}])

    def test_overhang_50_fails_40_passes(self):
        self.assertFails("overhang-50", "block: a downward face", "needs support")
        self.assertPasses("overhang-40")

    def test_round_horizontal_hole_fails_teardrop_passes(self):
        self.assertFails("hole-round", "block: a curved face looks down")
        self.assertPasses("hole-teardrop")

    def test_outside_keep_clear_fails(self):
        self.assertFails("keep-clear-out", "tab: reaches r 82", "outside the legs' keep-clear region")
        self.assertPasses("keep-clear-in")

    def test_over_the_bed_fails(self):
        self.assertFails("bed-over", "post: does not fit the 256 mm bed as printed")
        self.assertPasses("bed-fits")

    def test_two_solids_fail_naming_the_part(self):
        self.assertFails("two-solids", "clip: 2 solids, not one")
        # Two blocks sharing only an edge share mesh vertices: still two solids.
        self.assertFails("two-solids-edge", "clip: 2 solids, not one")
        # Moved, its two solids export as one unnamed compound: named, not counted.
        self.assertFails("two-solids-moved", "clip: its STEP solid is named 'COMPOUND'")

    def test_inlays_not_counted_against_the_part(self):
        self.assertPasses("inlay")
        plate = next(p for p in Built.get("inlay").parts if p.name == "plate")
        self.assertEqual([i.name for i in plate.inlays], ["plate-inlays"])

    def test_third_colour_fails(self):
        self.assertFails("inlay-red", "plate-inlays: appearance 'petg-red'")

    def test_copies_pass(self):
        self.assertPasses("bumpers")
        bumper = next(p for p in Built.get("bumpers").parts if p.name == "bumper")
        self.assertEqual(len(bumper.copies), 4)

    def test_mated_plug_inside_keep_clear(self):
        self.assertPasses("plug-in")
        self.assertFails("plug-out", "zone/xt60-plug: reaches r", "outside the legs' keep-clear region")
        self.assertFails("plug-short", "zone/xt60-plug: reaches 25.00 mm beyond the inlet's mating face, less than "
                                       "XT60_PLUG_LENGTH + WIRE_12AWG_BEND_R + WIRE_12AWG_OD (38.00)")
        self.assertFails("plug-missing", "held/xt60e-inlet: no zone/xt60-plug body")
        self.assertFails("plug-gap", "zone/xt60-plug: starts 0.20 mm beyond the inlet's mating face")
        self.assertFails("plug-offset", "zone/xt60-plug: its centre lies 5.00 mm off the inlet's in x")

    def test_held_part_outside_the_cover_fails(self):
        self.assertFails("cover-budget-out", "held/box: reaches |x| or |y| 60.00 and |x| + |y| 110.00, outside "
                                             "the cover's inside")
        self.assertFails("cover-budget-side", "held/box: reaches |x| or |y| 64.00 and |x| + |y| 74.00, outside "
                                              "the cover's inside")
        self.assertFails("cover-budget-tall", "held/box: its top at z 59.80 is above the lid's underside less "
                                              "FIT (59.70)")

    def test_power_panel(self):
        self.assertPasses("panel")
        self.assertFails("panel-clip-wall", "power-panel: the wall at the KCD4 cut-out's clip edge is 1.40 mm",
                         "not KCD4_CLIP_GRIP 1 ± 0.05")
        self.assertFails("panel-thin", "power-panel: its wall is 1.50 mm", "thinner than WALL (2.4) outside the clip "
                                       "pocket")
        self.assertFails("panel-clear-short", "zone/kcd4-clear: 40.00 mm deep behind the panel's inner face at the "
                                              "cut-out, less than KCD4_CLEAR_DEPTH (47)")
        self.assertFails("panel-clamp-far", "inlet-clamp: does not cross both zone/route/inlet-pos-to-fuse and "
                                            "zone/route/inlet-neg-to-minus within 15 mm")
        self.assertFails("panel-clamp-u", "inlet-clamp: does not cross both")
        self.assertPasses("panel-clamp-fuse")
        self.assertFails("panel-clamp-fuse-gap", "inlet-clamp: does not cross both")
        self.assertFails("panel-unguarded", "held/kcd4-switch: a flat plate pressed on the panel at 0°")
        self.assertFails("panel-ribs", "held/kcd4-switch: a straight edge pressed on the panel")
        self.assertFalse(any("flat plate" in f for f in failures_of("panel-ribs")))

    def test_routes(self):
        self.assertPasses("routes")
        self.assertFails("routes-tx-crossed", "zone/route/link-tx: ends at terminal/j6/14, which is not its terminal",
                         "zone/route/link-tx: does not reach terminal/j6/13")
        self.assertFails("routes-pin16-third", "terminal/j6/16: 3 routes end at it (buck-out-neg, link-gnd, sense)")
        self.assertFails("routes-bend-tight", "zone/route/inlet-neg-to-minus: turns from",
                         "without room for a 12 AWG bend of inner radius WIRE_12AWG_BEND_R (13.5)")
        self.assertFails("routes-inline-elsewhere", "held/divider enters zone/route/buck-out-to-j6",
                         "held/divider: not wholly inside one box of its route zone/route/sense")

    def test_layout_lists_the_wiring(self):
        """layout.json carries every terminal and route of the design
        (design.md, "`layout.json` schema"); one that leaves them out, as
        the build wrote it before task 11.1, fails."""
        d = Built.get("routes")
        layout = json.loads(dump_layout(layout_of([], d)))
        self.assertEqual(layout_failures(layout), [])
        self.assertEqual(layout_design_failures(layout, d), [])
        terms = {t["name"]: t for t in layout["terminals"]}
        self.assertEqual(sorted(terms), sorted(terminal_boxes(d)))
        self.assertEqual(terms["wago-221-420-plus"]["polarity"], "+")
        self.assertEqual(terms["wago-221-420-minus/1"]["polarity"], "\u2212")
        self.assertIsNone(terms["j6/17"]["polarity"])
        self.assertTrue(all(t["wire_side"] for n, t in terms.items() if any(n in r["ends"] for r in layout["routes"])))
        odd = [dict(t, wire_side="x") if t["name"] == "j6/17" else t for t in layout["terminals"]]
        self.assertEqual(layout_failures(dict(layout, terminals=odd)),
                         ["terminal j6/17: wire side 'x' is not an axis side or null"])
        routes = {r["name"]: r for r in layout["routes"]}
        self.assertEqual(routes["buck-out-to-j6"]["ends"], ["buck/out+", "j6/17"])
        self.assertEqual(routes["buck-out-to-j6"]["inline"], ["schottky"])
        self.assertEqual(routes["sense"]["inline"], ["divider"])
        self.assertEqual(len(routes["plus-to-buck"]["boxes"]), 3)
        empty = dict(layout, terminals=[], routes=[])
        found = layout_design_failures(empty, d)
        self.assertEqual(len(found), 2, found)
        self.assertTrue(found[0].startswith("layout: terminals ['buck/in+'"), found)
        self.assertTrue(found[1].startswith("layout: routes ['buck-in-neg'"), found)
        bad = dict(layout, routes=[dict(routes["sense"], ends=["j6/8"]), dict(routes["link-tx"], inline=["nothing"])])
        self.assertEqual(layout_failures(bad), ["route sense: ends ['j6/8'] are not two or more of the layout's "
                                                "terminals", "route link-tx: inline parts ['nothing'] are not all "
                                                "held parts"])

    def test_wire_side(self):
        term = np.array([[0, 0, 0], [1, 1, 1]], dtype=float)
        self.assertEqual(wire_side(term, [np.array([[0.2, 0.2, 0.2], [5, 0.8, 0.8]])]), "+x")
        self.assertEqual(wire_side(term, [np.array([[0.2, -3, 0.2], [0.8, 0.8, 0.8]])]), "-y")
        self.assertIsNone(wire_side(term, [np.array([[2, 2, 2], [3, 3, 3]])]))

    def test_splitters(self):
        self.assertPasses("splitters")
        self.assertFails("routes-plus-on-minus", "zone/route/plus-to-buck: a positive route ends at the − splitter")
        self.assertFails("routes-buck-neg-on-minus", "zone/route/buck-in-neg: ends at the − splitter, which takes only "
                                                     "the inlet's negative and the servo converter's input")
        self.assertFails("splitters-low-wall", "held/wago-221-420-minus and held/wago-221-420-plus: no wall at least "
                                               "as high as the blocks between them")
        self.assertFails("splitters-unkeyed", "held/wago-221-420-plus: its pocket also seats it turned round",
                         "held/wago-221-420-minus: its pocket also seats it turned round")

    def test_bezel_plunger_and_access(self):
        for good in ("bezel", "plunger", "access"):
            self.assertPasses(good)
        self.assertFails("bezel-window-small", "cover: hides the screen's active area")
        self.assertFails("bezel-shallow", "held/ws35-board: its screen is 3.30 mm below the lid's top, less than "
                                          "BEZEL_DEPTH (4)")
        self.assertFails("plunger-short", "boot-plunger: meets its stop after 0.30 mm of travel, before it presses")
        self.assertFails("plunger-rest", "boot-plunger: 0.00 mm from terminal/ws35/boot at rest")
        self.assertFails("plunger-near-reset", "boot-plunger: its end is 1.00 mm from terminal/ws35/reset")
        self.assertFails("access-blocked", "block enters zone/access/bridge-5v-disconnect")
        self.assertFails("access-under", "terminal/bridge-5v-disconnect: under held/ws35-board's footprint")

    def test_cover_enclosure_lift_and_air(self):
        self.assertPasses("cover")
        self.assertFails("cover-open", "held/servo-converter: not enclosed towards -y")
        self.assertFails("cover-vented", "cover: an opening in its lid above held/servo-converter")
        self.assertFails("cover-trapped", "cover: something lies above it")
        self.assertFails("cover-lip", "cover: something lies over it or what rides on it")
        self.assertFails("cover-no-air", "cover: no air channel")
        self.assertFails("air-narrow", "zone/air/2: its cross-section is 88 mm², smaller than the inlet's net open "
                                       "area 139 mm²")
        self.assertFails("air-gap", "air channel: zone/air/1 to zone/air/2 passes 0 mm²")
        self.assertFails("air-same-side", "zone/vent/outlet: on the same side as the inlet")
        self.assertFails("air-high-inlet", "the inlet must be low and the outlet high")
        self.assertFails("air-outlet-small", "zone/vent/outlet: the cover leaves 48 mm² open through it, less than "
                                             "the inlet's 139 mm²")
        self.assertFails("air-far", "air channel: passes held/servo-converter no nearer than 2.50 mm")
        self.assertFails("vent-hole", "zone/vent/inlet: an opening 8.35 mm across through it")
        self.assertFails("fan-shut", "zone/fan: the wall is not open for its screw")
        self.assertFails("fan-missing", "cover: no zone/fan keeps the provision for a fan")
        self.assertFails("fan-small", "zone/fan: 30.0 x 25.0 x 10.0, not FAN_SIDE x FAN_SIDE x FAN_THICKNESS")
        self.assertFails("fan-off-wall", "zone/fan: its face is 1.00 mm from the wall's inside")
        self.assertFails("enclose-inlet", "held/xt60e-inlet: not enclosed towards -y")
        self.assertFails("cover-fan-trapped", "zone/fan: something lies above it")
        self.assertFails("vent-extra", "held/servo-converter: not enclosed towards -y")
        self.assertFails("vent-crossing", "zone/vent/inlet: an opening runs out across its edge")

    def test_bumpers(self):
        self.assertPasses("bumper-guard")
        self.assertFails("bumper-short", "bumpers: upwards (their tops) they reach 50.50, not 1 past the cover at 50.00")
        self.assertFails("bumper-loose", "bumper: lifted 0.5 mm it meets no screw: zone/screw/s1 does not hold it")
        self.assertFails("bumper-trapped", "bumper: with its screw out, something lies above it")
        self.assertFails("bumper-no-rail", "bumper: lowered 0.5 mm it meets no cover: nothing stops it",
                         "bumper: one end, pulled up to 5 mm off the cover along its screw, meets nothing")
        self.assertFails("bumper-unscrewed", "bumper: held by no declared screw (zone/screw/...) through it")
        self.assertFails("bumper-outreached", "bumpers: towards 45° they reach 19.45, not 1 past the held/probe at 22.34",
                         "bumpers: upwards (their tops) they reach 52.00, not 1 past the head of "
                         "zone/screw-insert/lid at 51.65",
                         "bumpers: towards 270° they reach 18.00, not 1 past the mated plug at 33.00")

    def test_insert_cavities(self):
        self.assertPasses("inserts")
        self.assertPasses("insert-through")
        self.assertPasses("insert-into-hollow")
        self.assertFails("insert-slot-across", "zone/insert/top (in block): 0.30 mm of material round it")
        self.assertFails("insert-hollow-shallow", "zone/insert/top (in block): its relief hole goes 0.30 mm below the "
                                                  "cavity, less than INSERT_M3_RELIEF_EXTRA (1)")
        self.assertFails("insert-straight", "zone/insert/top (in block): bottom Ø4.00, not Ø3.90")
        self.assertFails("insert-thin", "zone/insert/top (in block): 1.60 mm of material round it",
                         "less than the 2 mm minimum")
        self.assertFails("insert-no-relief", "zone/insert/top (in block): no relief hole")
        self.assertFails("insert-chamfer", "zone/insert/top (in block): a chamfer at its mouth")
        self.assertFails("insert-round", "zone/insert/side (in block): horizontal as printed but round")
        self.assertFails("insert-undeclared", "zone/screw-insert/top: a screw position that takes an M3 x 4.6 x 4.0 "
                                              "insert, but no zone/insert/top cavity")

    def test_markings(self):
        self.assertPasses("markings")
        self.assertFails("markings-thin", "plate-inlays: a stroke about 0.6 mm wide")
        self.assertFails("markings-wide", "plate: an engraving 3.5 mm wide on its bed face")

    def test_measurement_changed_fails_naming_both_values(self):
        self.assertFails("measurement-changed", "FRAME_FLOOR_Z: the design's parameter is 21 mm, "
                                                "measurements.json says 20 mm")


class TestExport(unittest.TestCase):
    """The export, its re-reading and the layout description."""

    @classmethod
    def setUpClass(cls):
        Built.setup()
        cls.out = {}
        for name in ("inlay", "bumpers", "deck", "inlay-moved"):
            d = Built.get(name)
            stage = Built.work / f"stage-{name}"
            cls.out[name] = export_parts(Built.mitcad, d, stage, Built.work / f"solids-{name}") + (stage,)

    def test_inlay_part_exports_3mf_of_two_parts_and_counted_step(self):
        parts, failures, stage = self.out["inlay"]
        self.assertEqual(failures, [])
        plate = next(p for p in parts if p["name"] == "plate")
        self.assertEqual(plate["print"], "print/plate.3mf")
        self.assertEqual(plate["inlays"], [{"body": "plate-inlays", "colour": "orange", "solids": 2}])
        self.assertEqual(three_mf_failures("plate", stage / "print/plate.3mf", ["plate", "plate-inlays"]), [])

    def test_3mf_part_of_the_wrong_volume_fails(self):
        _, _, stage = self.out["inlay"]
        plate = next(p for p in Built.get("inlay").parts if p.name == "plate")
        found = three_mf_failures("plate", stage / "print/plate.3mf", ["plate", "plate-inlays"],
                                  [plate.first.volume, 2 * plate.inlays[0].mesh.volume])
        self.assertEqual(len(found), 1, found)
        self.assertTrue(found[0].startswith("plate: plate.3mf's part plate-inlays re-reads as a closed mesh of"), found)
        # An open part fails without volumes to compare, too.
        broken = Built.work / "open.3mf"
        with zipfile.ZipFile(stage / "print/plate.3mf") as z, zipfile.ZipFile(broken, "w") as out:
            for item in z.infolist():
                data = z.read(item)
                if item.filename == "3D/3dmodel.model":
                    data = re.sub(rb"<triangle [^>]*/>", b"", data, count=1)
                out.writestr(item, data)
        found = three_mf_failures("plate", broken, ["plate", "plate-inlays"])
        self.assertEqual(found, [f for f in found if "re-reads as an open mesh" in f], found)
        self.assertEqual(len(found), 1, found)

    def test_one_file_per_distinct_part(self):
        parts, failures, stage = self.out["bumpers"]
        self.assertEqual(failures, [])
        self.assertEqual(sorted(p.name for p in stage.rglob("*") if p.is_file()),
                         ["bumper.step", "bumper.stl", "deck.step", "deck.stl"])
        bumper = next(p for p in parts if p["name"] == "bumper")
        self.assertEqual(len(bumper["placements"]), 4)

    def test_moved_inlay_solid_without_its_name_fails(self):
        _, failures, _ = self.out["inlay-moved"]
        # A moved body of one solid exports as 'SOLID', of several as 'COMPOUND' (task 1.0).
        self.assertTrue(any(re.match(r"plate: its STEP file holds a solid named '(SOLID|COMPOUND)'", f)
                            for f in failures), failures)

    def test_step_order_inlays_first_fails(self):
        d = Built.get("inlay")
        plate = d.parts[0] if d.parts[0].name == "plate" else d.parts[1]
        step = Built.work / "reversed.step"
        Built.mitcad.export(d.path, step, [i.uid for i in plate.inlays] + [plate.uid], schema="ap242")
        bodies = Built.mitcad.compare_step(d.path, step, [plate.uid] + [i.uid for i in plate.inlays])["step_bodies"]
        found = step_failures("plate", bodies, [{"body": "plate-inlays", "colour": "orange", "solids": 2}])
        self.assertTrue(any(f.startswith("plate: its STEP file's solids are in the order") for f in found), found)

    def test_step_solid_count_and_stray_name_fail(self):
        found = step_failures("plate", ["plate", "plate-inlays"], [{"body": "plate-inlays", "colour": "orange", "solids": 2}])
        self.assertTrue(any("holds 2 solids, not 1 + the inlays' 2" in f for f in found), found)
        found = step_failures("plate", ["plate", "deck"], [])
        self.assertTrue(any("plate: its STEP file holds a solid named 'deck'" in f for f in found), found)

    def test_placements_reproduce_copies(self):
        d = Built.get("bumpers")
        bumper = next(p for p in d.parts if p.name == "bumper")
        pls = placements_of(bumper)
        self.assertEqual(placement_failures("bumper", pls, bumper.mesh, bumper.copies), [])
        transposed = [pls[0], pls[1][:]]
        rot = np.array(pls[1])[:, :3].T
        transposed[1] = np.c_[rot, np.array(pls[1])[:, 3]].tolist()
        found = placement_failures("bumper", transposed + pls[2:], bumper.mesh, bumper.copies)
        self.assertTrue(any(f.startswith("bumper: placement 2 misses") for f in found), found)
        found = placement_failures("bumper", pls[:3], bumper.mesh, bumper.copies)
        self.assertEqual(found, ["bumper: 3 placements, but the design places it 4 times"])
        # A mesh 1 % off its exact volume is more than its triangles lose.
        swollen = bumper.mesh.copy()
        swollen.apply_scale(1.01 ** (1 / 3))
        found = placement_failures("bumper", pls, swollen, bumper.copies)
        self.assertTrue(any(f.startswith("bumper: its mesh's volume is 1.000 % off") for f in found), found)

    def test_layout_written_to_schema(self):
        parts, _, _ = self.out["inlay"]
        layout = layout_of(parts, Built.get("inlay"))
        self.assertEqual(layout_failures(layout), [])
        text = dump_layout(layout)
        self.assertEqual(dump_layout(json.loads(text)), text)
        back = json.loads(text)
        self.assertEqual(back["schema"], 1)
        self.assertEqual([p["name"] for p in back["parts"]], ["deck", "plate"])

    def test_layout_refuses_other_colours_and_schemas(self):
        parts, _, _ = self.out["inlay"]
        layout = json.loads(dump_layout(layout_of(parts, Built.get("inlay"))))
        layout["parts"][0]["colour"] = "red"
        self.assertTrue(any("colour 'red'" in f for f in layout_failures(layout)))
        layout["schema"] = 2
        self.assertEqual(layout_failures(layout), ["layout: schema 2, not 1"])


class TestUnits(unittest.TestCase):
    """The parts of the checks that need no MitCad."""

    def test_measurements_against_parameters(self):
        params = {"A": {"value": 2.0, "group": "measurements", "text": "2 mm"},
                  "B": {"value": 1.0, "group": "measurements", "text": "1 mm"},
                  "C": {"value": 5.0, "text": "5 mm"}}
        m = {"A": {"value": 2.0, "unit": "mm", "status": "nominal", "source": "s", "read_by": "check.py: x"},
             "D": {"value": 1.0, "unit": "mm", "status": "measured", "source": "s", "read_by": "reference-only"}}
        found = measurement_failures(params, m, "## Measure before printing\n\n| `A` | 2 |\n| `D` | 1 |\n")
        self.assertEqual(found, ["D: in measurements.json (1.0 mm) but no parameter of the design has the name",
                                 "B: a parameter of the 'measurements' group (1 mm) with no entry in measurements.json"])
        found = measurement_failures(params, m, "## Other\n\n| `A` | 2 |\n")
        self.assertIn("A: nominal, but not in the README's \"Measure before printing\" table", found)
        self.assertIn("D: measured, but not in the README's \"Measure before printing\" table", found)

    def test_measurement_without_reader_fails(self):
        params = {"A": {"value": 2.0, "group": "measurements", "text": "2 mm"}}
        table = "## Measure before printing\n\n| `A` | 2 |\n"
        for read_by in ("planned: task 3.1, the held box", "mount.json: the deck", "check.py: the fit check",
                        "reference-only"):
            m = {"A": {"value": 2.0, "unit": "mm", "status": "nominal", "source": "s", "read_by": read_by}}
            self.assertEqual(measurement_failures(params, m, table), [], read_by)
        for read_by in (None, "", "later", "check.py:", "planned: soon", "planned: task ", "planned: task someday"):
            m = {"A": {"value": 2.0, "unit": "mm", "status": "nominal", "source": "s"}}
            if read_by is not None:
                m["A"]["read_by"] = read_by
            found = measurement_failures(params, m, table)
            self.assertEqual(len(found), 1, (read_by, found))
            self.assertTrue(found[0].startswith(f"A: read_by {read_by!r} names no reader"), found)

    def test_readme_value_differs_from_parameter_fails(self):
        params = {"A": {"value": 2.0, "group": "measurements", "text": "2 mm"}}
        m = {"A": {"value": 2.0, "unit": "mm", "status": "nominal", "source": "s", "read_by": "reference-only"}}
        self.assertEqual(measurement_failures(params, m, "## Measure before printing\n\n| `A` | `2.0` | x |\n"), [])
        found = measurement_failures(params, m, "## Measure before printing\n\n| `A` | 2.5 | x |\n")
        self.assertEqual(found, ["A: the design's parameter is 2 mm, the README's table's value is '2.5'"])
        found = measurement_failures(params, m, "## Measure before printing\n\n| `A` | about 2 | x |\n")
        self.assertEqual(found, ["A: the design's parameter is 2 mm, the README's table's value is 'about 2'"])
        # The Measured column records the reading: a confirmation within
        # tolerance may differ from a kept value; a measured entry needs it.
        row = "## Measure before printing\n\n| `A` | 2 | nominal | s | r | `2.05` (calipers, 2026-12-02) |\n"
        self.assertEqual(measurement_failures(params, m, row), [])
        not_yet = "## Measure before printing\n\n| `A` | 2 | measured | s | r | not yet |\n"
        self.assertEqual(measurement_failures(params, m, not_yet), [])
        m["A"]["status"] = "measured"
        self.assertEqual(measurement_failures(params, m, row), [])
        self.assertEqual(measurement_failures(params, m, not_yet),
                         ["A: status measured, but the README's table records no measurement (value, method and date)"])

    def test_readme_parts_table_against_parts(self):
        def part(name, appearance, copies, down, inlays=()):
            cs = [Copy("", "", np.eye(4), np.zeros((2, 3)), 1.0) for _ in range(copies)]
            return Part(name, name, appearance, {"face": "f0"}, cs,
                        [Inlay(f"{name}-inlays", f"{name}-i", a) for a in inlays], down=np.array(down, dtype=float))
        parts = [part("deck", "petg-black", 1, (0, 0, -1)),
                 part("bumper", "petg-orange", 4, (0, 0, 1)),
                 part("cover", "petg-black", 1, (0, 0, 1), inlays=("petg-orange",))]
        table = ("## Parts and colours\n\n| File | Part | Copies | Colour | Print orientation |\n|---|---|---|---|---|\n"
                 "| `print/deck.stl` | the deck | 1 | black | flat, as in the file |\n"
                 "| `print/bumper.stl` | a bumper | 4 | orange | on its top |\n"
                 "| `print/cover.3mf` | the cover | 1 | black, orange inlays | lid down |\n\n## Printing\n")
        self.assertEqual(readme_parts_failures(parts, table), [])
        cases = {
            "| `print/bumper.stl` | a bumper | 4 |": ("| `print/bumper.stl` | a bumper | 3 |",
                                                     "README: print/bumper.stl copies '3', the design places 4"),
            "| 1 | black | flat": ("| 1 | orange | flat",
                                   "README: print/deck.stl colour 'orange', the part is 'black'"),
            "black, orange inlays": ("black, black inlays",
                                     "README: print/cover.3mf colour 'black, black inlays', the part is "
                                     "'black, orange inlays'"),
            "| 4 | orange | on": ("| 4 | orangey | on",
                                 "README: print/bumper.stl colour 'orangey', the part is 'orange'"),
            "| 1 | black | flat, as": ("| 1 | black, orange inlays | flat, as",
                                       "README: print/deck.stl colour 'black, orange inlays', the part is 'black'"),
            "flat, as in the file": ("flat on its underside",
                                     "README: print/deck.stl orientation 'flat on its underside', but the part "
                                     "prints as it lies in its file (bed face down [0.0, 0.0, -1.0])"),
            "flat, as in the file |": ("flat, not as in the file |",
                                       "README: print/deck.stl orientation 'flat, not as in the file', but the part "
                                       "prints as it lies in its file (bed face down [0.0, 0.0, -1.0])"),
            "on its top |": ("on its top, as in the file |",
                             "README: print/bumper.stl orientation 'on its top, as in the file', but the part "
                             "prints turned from its file (bed face down [0.0, 0.0, 1.0])"),
            "`print/cover.3mf`": ("`print/cover.stl`", "README: print/cover.3mf is not in \"Parts and colours\""),
        }
        for old, (new, want) in cases.items():
            found = readme_parts_failures(parts, table.replace(old, new))
            self.assertIn(want, found, (old, found))
        extra = table.replace("\n\n## Printing", "\n| `print/fan-holder.stl` | gone | 1 | black | x |\n\n## Printing")
        self.assertEqual(readme_parts_failures(parts, extra),
                         ["README: print/fan-holder.stl in \"Parts and colours\" is no part's print file"])
        twice = table.replace("\n\n## Printing", "\n| `print/deck.stl` | the deck | 1 | black | as in the file |"
                                                 "\n\n## Printing")
        self.assertIn("README: print/deck.stl is listed twice in \"Parts and colours\"",
                      readme_parts_failures(parts, twice))
        # A row in another section is not the parts table.
        self.assertIn("README: print/deck.stl is not in \"Parts and colours\"",
                      readme_parts_failures(parts, table.replace("## Parts and colours", "## Output")))

    def test_planned_reader_of_a_done_task_fails(self):
        m = {"A": {"read_by": "planned: task 3.1 and task 4.3a, the box"}, "B": {"read_by": "check.py: x"},
             "C": {"read_by": "planned: task 5.2, the holder (task 3.1 measures it)"}}
        tasks = "## 3. Layout\n\n- [x] 3.1 Build the study.\n- [ ] 4.3a Splitter checks.\n- [ ] 5.2 Holder.\n"
        self.assertEqual(planned_failures(m, tasks),
                         ["A: read_by 'planned: task 3.1 and task 4.3a, the box', but task 3.1 is done: name its reader"])
        self.assertEqual(planned_failures(m, tasks.replace("[x] 3.1", "[ ] 3.1")), [])
        found = planned_failures(m, None)
        self.assertEqual([f.split(":")[0] for f in found], ["A", "C"])
        self.assertTrue(all("the change is archived" in f for f in found), found)

    def test_splitter_without_polarity_fails(self):
        self.assertEqual(splitter_failures(["held/wago-221-420-plus", "held/wago-221-420-minus", "held/board"]), [])
        for bad in ("held/wago-221-420-spare", "held/wago-221-420", "held/wago-221-420plus"):
            found = splitter_failures(["held/wago-221-420-plus", bad])
            self.assertEqual(len(found), 1, found)
            self.assertTrue(found[0].startswith(f"{bad}: a WAGO 221-420 with no polarity"), found)
        self.assertEqual(sorted(SPLITTER_POLARITY.values()), ["+", "-"])

    def test_keep_clear_edge_between_inside_vertices_fails(self):
        p = {"KEEP_CLEAR_R": 78.8, "KEEP_CLEAR_TAB_X": 24.0, "KEEP_CLEAR_TAB_Y": 79.0, "FRAME_FLOOR_Z": 20.0}
        # (24, 79) is in the tab and (40, 67.8) in the disc (r 78.72), but
        # the edge between them leaves both, deepest near (26.8, 77.0).
        pts = np.array([[0, 0, 30], [24, 79, 30], [40, 67.8, 30]], dtype=float)
        edges = np.array([[0, 1], [1, 2], [2, 0]])
        found = keep_clear_failures("corner", pts, edges, p)
        self.assertEqual(len(found), 1, found)
        self.assertTrue(found[0].startswith("corner: reaches r 81.5"), found)
        self.assertIn("mm outside the legs' keep-clear region", found[0])
        # Inside: along the tab and inside the disc.
        pts = np.array([[0, 0, 30], [24, 79, 30], [0, 79, 30], [70, 0, 30]], dtype=float)
        edges = np.array([[0, 1], [1, 2], [2, 0], [0, 3]])
        self.assertEqual(keep_clear_failures("inside", pts, edges, p), [])
        # A vertex outside, and below the floor.
        pts = np.array([[0, 0, 19], [80, 0, 30]], dtype=float)
        found = keep_clear_failures("low", pts, np.array([[0, 1]]), p)
        self.assertEqual(len(found), 2, found)

    def test_route_table(self):
        # Every end the table names is a terminal of one block or of a J6 pin
        # at most twice; every inline part is in one route.
        self.assertEqual(sorted(INLINE_PARTS), ["held/divider", "held/schottky", "held/wago-221-413-minus",
                                                "held/wago-221-413-plus"])
        uses: dict = {}
        for name, r in ROUTES.items():
            for t in r.ends:
                if t.startswith("j6/"):
                    uses.setdefault(t, []).append(name)
        self.assertTrue(all(len(v) <= J6_MAX_ROUTES for v in uses.values()), uses)
        self.assertEqual(sorted(n for n, r in ROUTES.items() if MINUS in r.ends), sorted(MINUS_ROUTES))
        self.assertEqual(end_key("wago-221-420-minus/3"), MINUS)

    @staticmethod
    def box(lo, hi) -> trimesh.Trimesh:
        lo, hi = np.asarray(lo, dtype=float), np.asarray(hi, dtype=float)
        return trimesh.creation.box(bounds=[lo, hi])

    def test_every_route_end(self):
        # Each run of the table: its ends in a line along x, one box over
        # them passes; the last end moved to a terminal not its own fails,
        # naming the route.
        for name, r in ROUTES.items():
            for wrong in (False, True):
                ends = list(r.ends[:-1]) + (["nowhere/x"] if wrong else [r.ends[-1]])
                terms = {f"terminal/{t}": self.box((10 * i - 1, -1, -1), (10 * i + 1, 1, 1)) for i, t in enumerate(ends)}
                zone = {f"zone/route/{name}": self.box((-1, -2, -2), (10 * (len(ends) - 1) + 1, 2, 2))}
                d = Design(Path("x"), [], {"WIRE_12AWG_BEND_R": {"value": 13.5}, "WIRE_12AWG_OD": {"value": 4.5}}, [],
                           {}, [], [], [], [], zone, terms)
                found = check_routes(d)
                if wrong:
                    self.assertIn(f"zone/route/{name}: ends at terminal/nowhere/x, which is not its terminal "
                                  f"(its ends: {', '.join(r.ends)})", found)
                    self.assertIn(f"zone/route/{name}: does not reach terminal/{r.ends[-1]}", found)
                else:
                    self.assertEqual(found, [], name)

    def test_heavy_terminal_on_a_side_fails(self):
        terms = {"terminal/inlet/+": self.box((-1, 0, -1), (1, 2, 1)),
                 "terminal/fuse/in": self.box((-1, 18, 1), (1, 20, 4))}
        zone = {"zone/route/inlet-pos-to-fuse": self.box((-3, 0, -3), (3, 40, 3))}
        d = Design(Path("x"), [], {"WIRE_12AWG_BEND_R": {"value": 13.5}, "WIRE_12AWG_OD": {"value": 4.5}}, [], {}, [],
                   [], [], [], zone, terms)
        self.assertEqual(check_routes(d), ["zone/route/inlet-pos-to-fuse: terminal/fuse/in lies on the side of "
                                           "zone/route/inlet-pos-to-fuse, not at its end: the 12 AWG wire would turn "
                                           "inside it"])

    def test_access_envelopes(self):
        part = Part("block", "u", "petg-black", None, [])
        params = {k: {"value": v} for k, v in (("USB_C_PLUG_LENGTH", 30.0), ("USB_C_PLUG_WIDTH", 12.5),
                                                 ("USB_C_PLUG_THICKNESS", 7.0))}
        held = {"held/servo-2040": self.box((-31, -21, 30), (31, 21, 42)),
                WS35: self.box((-46, -30, 58), (46, 30, 70))}
        good = {"zone/access/s2040-usbc": self.box((31, -6.25, 32), (61, 6.25, 39)),
                "zone/access/ws35-usbc": self.box((46, -6.25, 60), (76, 6.25, 67)),
                "zone/access/ws35-tf": self.box((-40, -45, 62), (-29, -30, 63.5))}

        def run(zones):
            return check_access(Design(Path("x"), [], params, [part], held, [], [], [], [], zones))

        self.assertEqual(run(good), [])
        for zone in good:
            found = run({k: v for k, v in good.items() if k != zone})
            self.assertEqual(len(found), 1, found)
            self.assertIn(f"no {zone} envelope", found[0])
        short = dict(good, **{"zone/access/s2040-usbc": self.box((31, -6.25, 32), (51, 6.25, 39))})
        self.assertTrue(any(f.startswith("zone/access/s2040-usbc: 20.0 mm long") and "USB-C plug" in f
                            for f in run(short)))
        off = dict(good, **{"zone/access/ws35-usbc": self.box((49, -6.25, 60), (79, 6.25, 67))})
        self.assertTrue(any(f.startswith("zone/access/ws35-usbc: starts 3.00 mm from") for f in run(off)))
        small = dict(good, **{"zone/access/ws35-tf": self.box((-40, -40, 62), (-29, -30, 63.5))})
        self.assertTrue(any(f.startswith("zone/access/ws35-tf: 10.0 mm long") and "TF card" in f for f in run(small)))
        self.assertEqual(check_access(Design(Path("x"), [], params, [], held, [], [], [], [], {})), [])

    def part(self, name, lo, hi) -> Part:
        mesh = self.box(lo, hi)
        copy = Copy("", "", np.eye(4), np.array([lo, hi], dtype=float), float(mesh.volume))
        return Part(name, name, "petg-black", None, [copy], mesh=mesh)

    def test_clamp_within_its_pad_of_each_wire(self):
        terms = {"terminal/inlet/+": self.box((0, 38, 1), (2, 40, 3)), "terminal/inlet/-": self.box((10, 38, 1), (12, 40, 3))}
        panel = self.part(PANEL, (-30, 40, 0), (-20, 42, 10))
        bar = self.part(CLAMP, (-2, 30, 7), (14, 33, 9))

        def found(neg_top):
            zones = {"zone/route/inlet-pos-to-fuse": self.box((-1, 10, 0), (3, 40, 6)),
                     "zone/route/inlet-neg-to-minus": self.box((9, 10, 0), (13, 40, neg_top))}
            return check_clamp(Design(Path("x"), [], {}, [panel, bar], {}, [], [], [], [], zones, terms))

        self.assertEqual(found(6), [])
        # The bar 1 mm over the + wire's box is 3 mm over the - wire's lower box.
        self.assertEqual(len(found(4)), 1)
        # A bar stepped down to the lower wire presses both.
        step = self.part(CLAMP, (-2, 30, 6), (5, 33, 9))
        step.mesh = trimesh.util.concatenate([step.mesh, self.box((5, 30, 4), (14, 33, 9))])
        zones = {"zone/route/inlet-pos-to-fuse": self.box((-1, 10, 0), (3, 40, 6)),
                 "zone/route/inlet-neg-to-minus": self.box((9, 10, 0), (13, 40, 4))}
        self.assertEqual(check_clamp(Design(Path("x"), [], {}, [panel, step], {}, [], [], [], [], zones, terms)), [])
        # A tail longer than the box is wide still leaves along the box's run.
        long_tails = {"terminal/inlet/+": self.box((0, 34, 1), (2, 40, 3)),
                      "terminal/inlet/-": self.box((10, 34, 1), (12, 40, 3))}
        zones = {"zone/route/inlet-pos-to-fuse": self.box((-1, 10, 0), (3, 40, 6)),
                 "zone/route/inlet-neg-to-minus": self.box((9, 10, 0), (13, 40, 6))}
        bar = self.part(CLAMP, (-2, 25, 7), (14, 28, 9))
        self.assertEqual(check_clamp(Design(Path("x"), [], {}, [panel, bar], {}, [], [], [], [], zones, long_tails)), [])

    def test_splitter_wall_up_to_the_taller_block(self):
        held = {"held/wago-221-420-plus": self.box((0, 0, 0), (10, 10, 10)),
                "held/wago-221-420-minus": self.box((20, 0, 5), (30, 10, 15))}
        for z0, h, ok in ((0, 11, False), (0, 16, True), (2.6, 16, False)):
            # The last: the wall open under its lowest 2.6 mm.
            wall = self.part("wall", (14, -2, z0), (16, 12, h))
            found = check_splitters(Design(Path("x"), [], {}, [wall], held, [], [], [], []))
            self.assertEqual(any("no wall at least as high as the blocks" in f for f in found), not ok, (z0, h, found))
        # The wall opened where a route leaves the blocks (no wall may stand
        # in it).
        walls = [self.part("wall-a", (14, -2, 0), (16, 3, 16)), self.part("wall-b", (14, 7, 0), (16, 12, 16))]
        # Separated only through a route at the blocks' faces: not a route
        # off them in the gap, nor one inside a block.
        for route, ok in ((None, False), (((10, 2.5, -1), (20, 7.5, 17)), True),
                          (((14.5, 2.5, -1), (15.5, 7.5, 17)), False),
                          (((1, 2.5, -1), (9, 7.5, 17)), False)):
            zones = {} if route is None else {"zone/route/r": self.box(*route)}
            found = check_splitters(Design(Path("x"), [], {}, walls, held, [], [], [], [], zones))
            self.assertEqual(any("no wall at least as high as the blocks" in f for f in found), not ok, (route, found))

    def test_imu_pad_place(self):
        conv = self.box((29.5, -39, 28.85), (51, 34, 56.85))
        bosses = [self.part("boss-a", (-63, -2, 26), (-60, 1, 31.84)), self.part("boss-b", (-48, -2, 26), (-45, 1, 31.84))]
        imu = ((-64, -8, 31.85), (-44, 7, 34.85))
        for lo, hi, parts, want in ((*imu, bosses, None),
                                    ((-72, -8, 31.85), (-52, 7, 34.85), [], "more than 60"),
                                    ((5, -8, 31.85), (25, 7, 34.85), [], "less than 10"),
                                    # Above the converter, 10 mm clear of it in z: its outline overlaps.
                                    ((30, -8, 66.85), (50, 7, 69.85), [], "less than 10"),
                                    (*imu, bosses[:1], "both ends"),
                                    # One support across its middle: no boss at either end.
                                    (*imu, [self.part("mid", (-55, -2, 26), (-53, 1, 31.84))], "both ends"),
                                    (*imu, [], None)):
            held = {"held/imu": self.box(lo, hi), "held/servo-converter": conv}
            found = check_sensor_provisions(Design(Path("x"), [], {}, parts, held, [], [], [], []))
            if want is None:
                self.assertEqual(found, [], (lo, found))
            else:
                self.assertTrue(any(want in f for f in found), (lo, found))
        missing = check_sensor_provisions(Design(Path("x"), [], {}, bosses, {}, [], [], [], []), complete=True)
        self.assertTrue(any("no held/imu" in f for f in missing), missing)

    def slab_with_holes(self, lo, hi, holes) -> trimesh.Trimesh:
        """A box with rectangular holes through it along z (x0, y0, x1, y1
        each), as boxes around them (holes apart in x)."""
        xs = sorted({lo[0], hi[0], *[h[0] for h in holes], *[h[2] for h in holes]})
        pieces = []
        for x0, x1 in zip(xs, xs[1:]):
            inside = [h for h in holes if h[0] <= x0 and h[2] >= x1]
            ys = sorted({lo[1], hi[1], *[h[1] for h in inside], *[h[3] for h in inside]})
            for y0, y1 in zip(ys, ys[1:]):
                if not any(h[1] <= y0 and h[3] >= y1 for h in inside):
                    pieces.append(self.box((x0, y0, lo[2]), (x1, y1, hi[2])))
        return trimesh.util.concatenate(pieces)

    def deck_part(self, holes, rim: float = 0.0, steps: int = 1, extra=(), round_rim: bool = False) -> Part:
        """A deck (z 25.8 to 28.8) with holes; with `rim`, each hole's edges
        at both faces relieved by `rim` in `steps` layers, layer i widened by
        rim * (1 - i / steps) (one step, or a staircase standing in for a
        45° chamfer at least that size; with `round_rim`, layer i widened by
        what a radius `rim` clears at the layer's deeper face, a staircase
        just inside that radius); `extra` boxes join it."""
        layers = []
        if rim:
            t = rim / steps
            for i in range(steps):
                e = rim_depth((i + 1) * t, rim) if round_rim else rim * (1 - i / steps)
                wide = [(h[0] - e, h[1] - e, h[2] + e, h[3] + e) for h in holes]
                layers.append(self.slab_with_holes((-70, -70, 28.8 - (i + 1) * t), (70, 70, 28.8 - i * t), wide))
                layers.append(self.slab_with_holes((-70, -70, 25.8 + i * t), (70, 70, 25.8 + (i + 1) * t), wide))
        layers.append(self.slab_with_holes((-70, -70, 25.8 + rim), (70, 70, 28.8 - rim), holes))
        mesh = trimesh.util.concatenate(layers + [self.box(lo, hi) for lo, hi in extra])
        copy = Copy("", "", np.eye(4), np.asarray(mesh.bounds), float(mesh.volume))
        return Part(DECK, DECK, "petg-black", None, [copy], mesh=mesh)

    def test_frame_clearance(self):
        # The frame: a floor (z 16 to 20) with an opening at x 0 to 10, and a
        # rim at x 50 to 60 up to 25.75, just under the deck.
        frame = trimesh.util.concatenate([self.slab_with_holes((-60, -60, 16), (50, 60, 20), [(0, 0, 10, 10)]),
                                          self.box((50, -60, 16), (60, 60, 25.75))]).triangles
        holes = [(2, 2, 4, 5), (-20, 2, -18, 5), (52, 2, 54, 5)]
        deck = self.deck_part(holes)

        def found(zones, parts=(deck,)):
            z = {name: self.box(lo, hi) for name, (lo, hi) in zones.items()}
            return check_frame_clearance(Design(Path("x"), [], {}, list(parts), {}, list(z), [], [], [], z), frame)

        over_open = {"zone/tie/a": ((2, 2, 25.8), (4, 5, 28.8))}
        over_floor = {"zone/tie/b": ((-20, 2, 25.8), (-18, 5, 28.8))}
        self.assertEqual(found(over_open), [])
        self.assertEqual(found(over_floor), [])
        rim = found({"zone/tie/c": ((52, 2, 25.8), (54, 5, 28.8))})
        self.assertTrue(any("zone/tie/c: the frame top rises to z 25.75 under it, 0.05 mm under" in f for f in rim), rim)
        # A rib of deck 0.2 mm wide across a hole, and a frame rib 0.2 mm wide
        # rising to z 25 under one, both narrower than any sampling grid.
        webbed = self.deck_part(holes, extra=[((2.9, 2, 25.8), (3.1, 5, 28.8))])
        self.assertTrue(any("zone/tie/a: does not run clear" in f for f in found(over_open, (webbed,))))
        ribbed = trimesh.util.concatenate([trimesh.Trimesh(frame.reshape(-1, 3), np.arange(len(frame) * 3).reshape(-1, 3)),
                                           self.box((3.0, 0, 16), (3.2, 10, 25))]).triangles
        z = {"zone/tie/a": self.box((2, 2, 25.8), (4, 5, 28.8))}
        found_rib = check_frame_clearance(Design(Path("x"), [], {}, [deck], {}, list(z), [], [], [], z), ribbed)
        self.assertTrue(any("zone/tie/a: the frame top rises to z 25.00" in f for f in found_rib), found_rib)
        # A face exactly TIE_GAP under the deck passes, 0.0005 mm higher fails.
        for top, ok in ((24.3, True), (24.3005, False), (24.4, False)):
            flat = self.box((-60, -60, 16), (60, 60, top)).triangles
            got = check_frame_clearance(Design(Path("x"), [], {}, [deck], {}, list(z), [], [], [], z), flat)
            self.assertEqual(got == [], ok, (top, got))
        # The frame through the deck's underside (its top at 26): no gap at all.
        high = trimesh.util.concatenate([self.box((-60, -60, 16), (60, 60, 26))]).triangles
        found_high = check_frame_clearance(Design(Path("x"), [], {}, [deck], {}, list(z), [], [], [], z), high)
        self.assertTrue(any("zone/tie/a: the frame top rises to z" in f for f in found_high), found_high)
        closed = found({"zone/tie/d": ((-30, 2, 25.8), (-28, 5, 28.8))})
        self.assertTrue(any("zone/tie/d: does not run clear through the deck" in f for f in closed), closed)
        self.assertTrue(any("no part 'deck'" in f for f in found(over_open, ())))
        self.assertEqual(found({}), [])

    def test_sleeves(self):
        params = {k: {"value": v} for k, v in (("SCHOTTKY_SLEEVE_D", 6.0), ("SCHOTTKY_SLEEVE_LENGTH", 20.0),
                                                ("SCHOTTKY_BODY_D", 2.7), ("SCHOTTKY_BODY_LENGTH", 5.2))}
        route = {"zone/route/buck-out-to-j6": self.box((-1, -1, -1), (7, 21, 7))}

        def found(hi, p=params, zones=route):
            held = {"held/schottky": self.box((0, 0, 0), hi)}
            return check_sleeves(Design(Path("x"), [], p, [], held, list(zones), [], [], [], zones))

        self.assertEqual(found((6, 20, 6)), [])
        self.assertTrue(any("smaller than its sleeve" in f for f in found((5, 20, 6))))
        self.assertTrue(any("smaller than its sleeve" in f for f in found((6, 18, 6))))
        fat = dict(params, SCHOTTKY_BODY_D={"value": 6.5})
        self.assertTrue(any("SCHOTTKY_BODY_D (6.5) does not fit" in f for f in found((6, 20, 6), fat)))
        self.assertTrue(any("is not reserved" in f for f in found((6, 20, 6), params, {})))
        # Without the sleeve's measurements: not checked, except on the mount.
        held = {"held/schottky": self.box((0, 0, 0), (1, 1, 1))}
        bare = Design(Path("x"), [], {}, [], held, list(route), [], [], [], route)
        self.assertEqual(check_sleeves(bare), [])
        self.assertTrue(any("has no SCHOTTKY_SLEEVE_D" in f for f in check_sleeves(bare, complete=True)))

    def test_bridge_holder(self):
        # A board 60 x 90 with four standoffs 4 mm square at its holes (40 x
        # 60 apart), their ends at z 6; a holder of four cups, each a floor
        # under a standoff's end and walls FIT round it, joined by a frame
        # 0.5 under the board's back.
        params = {k: {"value": v} for k, v in (("WS35_HOLE_SPACING_LONG", 60.0), ("WS35_HOLE_SPACING_SHORT", 40.0),
                                                ("WS35_STANDOFF_D", 4.0), ("FIT", 0.3))}
        holes = [(x, y) for x in (-20.0, 20.0) for y in (-30.0, 30.0)]
        board = trimesh.util.concatenate([self.box((-30, -45, 10), (30, 45, 17))] +
                                         [self.box((x - 2, y - 2, 6), (x + 2, y + 2, 10.001)) for x, y in holes])

        def holder(drop=0.0, walls=True, extra=(), slot=False):
            # The rear bar in pieces round two 3.4 mm square holes at x -10 and 10.
            boxes = [self.box((-23, -33, 4), (-11.7, -27, 5)), self.box((-8.3, -33, 4), (8.3, -27, 5)),
                     self.box((11.7, -33, 4), (23, -27, 5))]
            # (pieces that do not overlap, so that inside_mesh's parity holds)
            # (with `slot`, the hole at x 10 is a slot open along y)
            boxes += [self.box((x0, y0, 4), (x0 + 3.4, y0 + 1.3, 5)) for x0 in ((-11.7,) if slot else (-11.7, 8.3))
                      for y0 in (-33, -28.3)]
            boxes += [self.box((-23, 27, 4), (23, 33, 5))]
            for k, (x, y) in enumerate(holes):
                z = 6.0 - (drop if k == 0 else 0.0)
                boxes.append(self.box((x - 3, y - 3, 4), (x + 3, y + 3, z)))
                if walls:
                    boxes += [self.box((x - 3, y - 3, z), (x - 2.3, y + 3, z + 0.5)),
                              self.box((x + 2.3, y - 3, z), (x + 3, y + 3, z + 0.5)),
                              self.box((x - 2.3, y - 3, z), (x + 2.3, y - 2.3, z + 0.5)),
                              self.box((x - 2.3, y + 2.3, z), (x + 2.3, y + 3, z + 0.5))]
            boxes += [self.box(lo, hi) for lo, hi in extra]
            mesh = trimesh.util.concatenate(boxes)
            copy = Copy("", "", np.eye(4), np.asarray(mesh.bounds), float(mesh.volume))
            return Part(HOLDER, HOLDER, "petg-black", None, [copy], mesh=mesh)

        def rod(x, y, z0, z1):
            return trimesh.creation.cylinder(radius=2.0, height=z1 - z0, sections=64).apply_translation((x, y, (z0 + z1) / 2))

        paths = {f"{M2_PATH_PREFIX}{k}": rod(x, y, -20, 4.5) for k, (x, y) in enumerate(holes)}
        # The holder's own screws: through holes in its rear bar at x -10 and 10.
        paths.update({f"{HOLDER_SCREW_PREFIX}{k}": trimesh.creation.cylinder(radius=2.0, height=15.0, sections=64)
                      .apply_translation((x, -30, 12.5)) for k, x in enumerate((-10, 10))})

        def found(part=None, zones=None, complete=True):
            zones = paths if zones is None else zones
            parts = [holder() if part is None else part]
            return check_bridge_holder(Design(Path("x"), [], params, parts, {WS35: board}, list(zones), [], [], [],
                                              zones), complete)

        self.assertEqual(found(), [])
        # A standoff short of its floor (1 mm above it).
        short = found(holder(drop=1.0))
        self.assertTrue(any("standoff at (-20.0, -30.0) does not bear on it" in f for f in short), short)
        # Bearing under the board's back away from the holes.
        flat = found(holder(extra=[((-5, -5, 5), (5, 5, 10))]))
        self.assertTrue(any("bears on it away from its holes" in f for f in flat), flat)
        # Without the cups' walls the board can slide.
        loose = found(holder(walls=False))
        self.assertTrue(any("moved 1 mm along +x the board meets nothing of it" in f for f in loose), loose)
        self.assertTrue(any("along -y" in f for f in loose), loose)
        # A hole without its M2 screw's path.
        some = {k: v for k, v in paths.items() if k != f"{M2_PATH_PREFIX}0"}
        self.assertTrue(any("no M2 screw's path" in f and "(-20.0, -30.0)" in f for f in found(zones=some)))
        # A path too thin, or not reaching below the holder.
        tiny = dict(paths, **{f"{M2_PATH_PREFIX}0": self.box((-20.5, -30.5, -20), (-19.5, -29.5, 4.5))})
        self.assertTrue(any(f"{M2_PATH_PREFIX}0: not a solid cylinder" in f for f in found(zones=tiny)))
        short = dict(paths, **{f"{M2_PATH_PREFIX}0": rod(-20, -30, 0, 4.5)})
        self.assertTrue(any(f"{M2_PATH_PREFIX}0: does not run from a seat" in f for f in found(zones=short)))
        # The holder's own screws: one path alone, or one that stops short.
        one = {k: v for k, v in paths.items() if k != f"{HOLDER_SCREW_PREFIX}1"}
        self.assertTrue(any("1 screw paths into the deck" in f for f in found(zones=one)))
        low = dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": rod(10, -30, 5, 8)})
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: does not run from" in f for f in found(zones=low)))
        # A path of two thin crossed bars, 4 mm across its bounds.
        cross = trimesh.util.concatenate([self.box((8, -30.25, 5), (12, -29.75, 20)), self.box((9.75, -32, 5), (10.25, -28, 20))])
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: not a solid cylinder" in f
                            for f in found(zones=dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": cross}))))
        # Two parallel bars 1.6 x 4, 0.8 apart (12.8 mm² in section), and the
        # first screw's path with a sliver at x 32 that moves its bounds' centre.
        bars = trimesh.util.concatenate([self.box((8, -32, 5), (9.6, -28, 20)), self.box((10.4, -32, 5), (12, -28, 20))])
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: not a solid cylinder" in f
                            for f in found(zones=dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": bars}))))
        sliver = trimesh.util.concatenate([paths[f"{HOLDER_SCREW_PREFIX}0"], self.box((31.9, -30.1, 19.8), (32, -29.9, 20))])
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: not a solid cylinder" in f
                            for f in found(zones=dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": sliver}))))
        # A slot open along y: the centre ray is clear but the holder is not all round it.
        open_ = found(holder(slot=True))
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: not over a screw hole" in f for f in open_), open_)
        # Away from the holder, or on the same screw as the other.
        away = dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": trimesh.creation.cylinder(radius=2.0, height=15.0, sections=64)
                              .apply_translation((40, 0, 12.5))})
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: not over a screw hole" in f for f in found(zones=away)))
        same = dict(paths, **{f"{HOLDER_SCREW_PREFIX}1": paths[f"{HOLDER_SCREW_PREFIX}0"]})
        self.assertTrue(any(f"{HOLDER_SCREW_PREFIX}1: on the same screw" in f for f in found(zones=same)))
        # No holder: required on the mount only.
        bare = Design(Path("x"), [], params, [self.part("deck", (-1, -1, 0), (1, 1, 1))], {WS35: board}, [], [], [],
                      [], {})
        self.assertEqual(check_bridge_holder(bare), [])
        self.assertEqual(check_bridge_holder(bare, complete=True), [f"{WS35}: no {HOLDER} holds it"])
        # The M2 paths may pass through any part but the holder.
        self.assertTrue(overlap_allowed("power-panel", f"{M2_PATH_PREFIX}0"))
        self.assertFalse(overlap_allowed(HOLDER, f"{M2_PATH_PREFIX}0"))
        self.assertFalse(overlap_allowed(WS35, f"{M2_PATH_PREFIX}0"))

    def test_plug_turn_length(self):
        # Two 10 mm corridors at 45 degrees: 2 * 10 * sqrt(2) - 2 * w.
        self.assertAlmostEqual(plug_turn_length(10, 10, 4.5), 20 * math.sqrt(2) - 9, places=3)
        self.assertEqual(plug_turn_length(4, 10, 4.5), 0.0)
        # A vertical box and a run along y that share only 2 mm across the
        # turn: the plug cannot lie in the 2 mm the two have in common.
        p = {"SERVO_PLUG_WIDTH": 8.0, "SERVO_PLUG_THICKNESS": 4.5, "SERVO_PLUG_LENGTH": 15.0}
        up = np.array([[0, 0, 0], [10, 10, 20.0]])
        self.assertEqual(servo_turn_failures("r", "a", up, "b", np.array([[0, 0, 20], [10, 40, 30.0]]), p), [])
        off = servo_turn_failures("r", "a", up, "b", np.array([[8, 0, 20], [18, 40, 30.0]]), p)
        self.assertTrue(any("cannot turn from a to b" in f for f in off), off)

    def test_servo_entry(self):
        # The frame's two side openings, the deck open over them, one plug-wide
        # vertical route from each opening and one along y to the header.
        windows = [(-40, 5, -20, 25), (20, 5, 40, 25)]
        frame = self.slab_with_holes((-60, -60, 16), (60, 60, 20), windows).triangles
        params = {k: {"value": v} for k, v in (("SERVO_PLUG_WIDTH", 8.0), ("SERVO_PLUG_THICKNESS", 4.5),
                                                ("SERVO_PLUG_LENGTH", 15.0), ("SERVO_LEAD_WIDTH", 3.0),
                                                ("SERVO_LEAD_THICKNESS", 1.2))}

        def design(left=(-38, 8, -26, 20), right=(26, 8, 38, 20), deck_holes=None, up=12.0, along=(12.0, 12.0),
                   sides=SERVO_SIDES, rim=1.1, steps=11, extra=(), round_rim=False):
            ends = {"left": left, "right": right}
            holes = [ends[s] for s in sides] if deck_holes is None else deck_holes
            terms, zones = {}, {}
            for s in sides:
                x0, y0, x1, y1 = ends[s]
                terms[f"terminal/servo-lead-entry-{s}"] = self.box((x0, y0, 25.75), (x1, y1, 29.35))
                cx = (x0 + x1) / 2
                zones[f"zone/route/servo-leads-{s}/1"] = self.box((cx - up / 2, y0, 28.85), (cx + up / 2, y0 + up, 50))
                zones[f"zone/route/servo-leads-{s}/2"] = self.box((cx - along[0] / 2, y0, 50),
                                                                  (cx + along[0] / 2, 60, 50 + along[1]))
            return Design(Path("x"), [], params, [self.deck_part(holes, rim, steps, extra, round_rim)], {}, list(zones),
                          list(terms), [], [], zones, terms)

        def found(**kw):
            return check_servo_entry(design(**kw), frame, complete=True)

        self.assertEqual(found(), [])
        # A 1 mm radius (a staircase of 0.01 mm steps just inside it) passes.
        self.assertEqual(found(rim=1.0, steps=100, round_rim=True), [])
        # A closed deck.
        self.assertTrue(any("servo-lead-entry-left: closed" in f for f in found(deck_holes=[(26, 8, 38, 20)])))
        # An opening narrower than the plug (4 mm across).
        narrow = found(left=(-38, 8, -34, 20), deck_holes=[(-38, 8, -34, 20), (26, 8, 38, 20)])
        self.assertTrue(any("servo-lead-entry-left: 4.00 x 12.00 mm across, narrower than a servo plug" in f
                            for f in narrow), narrow)
        # An opening off the frame's window.
        off = found(left=(-18, 8, -6, 20), deck_holes=[(-18, 8, -6, 20), (26, 8, 38, 20)])
        self.assertTrue(any("servo-lead-entry-left: not wholly over a side opening" in f for f in off), off)
        # A route section a plug cannot pass (12 x 4).
        thin = found(along=(12.0, 4.0))
        self.assertTrue(any("zone/route/servo-leads-left/2: 4.00 x 12.00 mm across, narrower" in f for f in thin), thin)
        # A route too small for its nine leads (8.5 x 5: the plug passes).
        small = found(along=(8.5, 5.0))
        self.assertTrue(any("zone/route/servo-leads-left/2: 42.5 mm² across, less than 1.5 times" in f for f in small),
                        small)
        # A corner too tight for the plug's length (8.2 mm corridors).
        tight = found(up=8.2, along=(8.2, 8.2))
        self.assertTrue(any("cannot turn from zone/route/servo-leads-left/1 to zone/route/servo-leads-left/2" in f
                            for f in tight), tight)
        # Rims too small: a 0.5 mm step, 0.55 and 0.85 mm chamfers, and 0.2 mm
        # of a side left square in an otherwise chamfered rim.
        self.assertTrue(any("servo-lead-entry-left: its top rim on its -x side" in f for f in found(rim=0.5, steps=1)))
        self.assertTrue(any("servo-lead-entry-left: its bottom rim on its -y side" in f for f in found(rim=0.55)))
        self.assertTrue(any("servo-lead-entry-left: its top rim" in f for f in found(rim=0.85, steps=85)))
        spot = found(extra=[((-39.2, 13.9, 27.6), (-38, 14.1, 28.8))])
        self.assertEqual([f for f in spot if "rim" in f],
                         ["terminal/servo-lead-entry-left: its top rim on its -x side is not chamfered or rounded by 1 mm "
                          "(1 of 9 pieces)"], spot)
        # A square rim with a slot 2 mm out from it, where the face is first
        # looked for: every piece still fails.
        slotted = found(rim=0.0, deck_holes=[(-38, 8, -26, 20), (-40.2, 12.5, -39.8, 15.5), (26, 8, 38, 20)])
        self.assertTrue(any("servo-lead-entry-left: its top rim on its -x side is not chamfered or rounded by 1 mm "
                            "(9 of 9 pieces)" in f for f in slotted), slotted)
        # Square rims (no chamfer).
        square = found(rim=0.0)
        self.assertTrue(any("servo-lead-entry-left: its top rim on its -x side is not chamfered" in f for f in square),
                        square)
        self.assertTrue(any("servo-lead-entry-right: its bottom rim on its +y side is not chamfered" in f
                            for f in square), square)
        # A frame rib 0.2 mm wide under an opening.
        ribbed = trimesh.util.concatenate([trimesh.Trimesh(frame.reshape(-1, 3), np.arange(len(frame) * 3).reshape(-1, 3)),
                                           self.box((-32.1, 5, 16), (-31.9, 25, 20))]).triangles
        rib = check_servo_entry(design(), ribbed, complete=True)
        self.assertTrue(any("servo-lead-entry-left: not wholly over a side opening" in f for f in rib), rib)
        # One side missing.
        one = found(sides=("left",))
        self.assertTrue(any("servo-lead-entry-right: missing" in f for f in one), one)
        self.assertTrue(any("zone/route/servo-leads-right: missing" in f for f in one), one)
        # Nothing at all: required on the mount, not on a test design.
        bare = Design(Path("x"), [], params, [self.deck_part([])], {}, [], [], [], [])
        self.assertTrue(any("no servo lead entry" in f for f in check_servo_entry(bare, frame, complete=True)))
        self.assertEqual(check_servo_entry(bare, frame), [])

    def test_servo_slots(self):
        # The left opening and a slot from it to the deck's -x edge (x -70),
        # its retainer filling the slot short of the opening.
        params = {k: {"value": v} for k, v in (("SERVO_PLUG_THICKNESS", 4.5), ("SERVO_PLUG_LENGTH", 15.0))}
        opening = (-38, 8, -26, 20)
        entry = {"terminal/servo-lead-entry-left": self.box((-38, 8, 25.75), (-26, 20, 29.35))}

        def retainer_part(lo, hi, name="servo-retainer-left", ax=0, sign=-1.0, rim=1.1, steps=11):
            """A box with its face towards the opening (its +x face for a slot
            running -x) chamfered at top and bottom by `rim` in steps."""
            lo, hi = np.array(lo, dtype=float), np.array(hi, dtype=float)
            pieces = []
            for i in range(steps if rim else 0):
                e, t = rim * (1 - i / steps), rim / steps
                for z0, z1 in ((hi[2] - (i + 1) * t, hi[2] - i * t), (lo[2] + i * t, lo[2] + (i + 1) * t)):
                    a, b = lo.copy(), hi.copy()
                    a[2], b[2] = z0, z1
                    if sign < 0:
                        b[ax] -= e
                    else:
                        a[ax] += e
                    pieces.append(self.box(a, b))
            core_lo, core_hi = lo.copy(), hi.copy()
            core_lo[2], core_hi[2] = lo[2] + rim, hi[2] - rim
            mesh = trimesh.util.concatenate(pieces + [self.box(core_lo, core_hi)])
            copy = Copy("", "", np.eye(4), np.asarray(mesh.bounds), float(mesh.volume))
            return Part(name, name, "petg-black", None, [copy], mesh=mesh)

        def found(slot=(-70, 11.5, -38, 16.5), cut=None, top=44.0, retainer=((-68, 11.5, 25.8), (-40, 16.5, 28.8)),
                  extra_parts=(), held=None, complete=False, rim=1.1, retainer_rim=1.1):
            cut = slot if cut is None else cut
            holes = [opening] + ([cut] if cut else [])
            parts = [self.deck_part(holes, rim, 11 if rim else 1)] + list(extra_parts)
            if retainer is not None:
                parts.append(retainer_part(*retainer, rim=retainer_rim))
            zones = {} if slot is None else {"zone/servo-slot-left": self.box((slot[0], slot[1], 25.8),
                                                                              (slot[2], slot[3], top))}
            d = Design(Path("x"), [], params, parts, held or {}, list(zones), list(entry), [], [], zones, entry)
            return check_servo_slots(d, complete=complete)

        self.assertEqual(found(), [])
        # No slot: required on the mount only.
        self.assertEqual(found(slot=None, cut=False), [])
        none = found(slot=None, cut=False, complete=True)
        self.assertTrue(any("servo-lead-entry-left: no lay-in slot (zone/servo-slot-left)" in f for f in none), none)
        # A slot narrower than the plug's housing is thick (4 mm).
        narrow = found(slot=(-70, 12, -38, 16), retainer=((-68, 12, 25.8), (-40, 16, 28.8)))
        self.assertTrue(any("zone/servo-slot-left: 4.00 mm wide, narrower than a servo plug's housing" in f
                            for f in narrow), narrow)
        # The deck left across it, and a slot stopping short of the edge.
        closed = found(cut=False)
        self.assertTrue(any("zone/servo-slot-left: closed: the deck crosses it" in f for f in closed), closed)
        short = found(slot=(-60, 11.5, -38, 16.5), retainer=((-58, 11.5, 25.8), (-40, 16.5, 28.8)))
        self.assertTrue(any("zone/servo-slot-left: stops short of the deck's outer edge" in f for f in short), short)
        # Square rims along the slot.
        square = found(rim=0.0)
        self.assertTrue(any("zone/servo-slot-left: its top rim on its -y side is not chamfered" in f for f in square),
                        square)
        # A space that does not rise a plug's length above the deck.
        low = found(top=35.0)
        self.assertTrue(any("zone/servo-slot-left: its space runs from z 25.80 to 35.00" in f for f in low), low)
        # A held part and a printed part across it.
        held = found(held={"held/board": self.box((-60, 10, 30), (-55, 18, 35))})
        self.assertTrue(any("zone/servo-slot-left: held/board stands across it" in f for f in held), held)
        printed = found(extra_parts=[self.part("column", (-58, 13, 28.8), (-54, 17, 40))])
        self.assertTrue(any("zone/servo-slot-left: column stands across it" in f for f in printed), printed)
        # The retainer: missing, half the slot's width, and into the leads' space.
        self.assertTrue(any("no servo-retainer-left closes it" in f for f in found(retainer=None)))
        half = found(retainer=((-68, 11.5, 25.8), (-40, 14, 28.8)))
        self.assertTrue(any("servo-retainer-left: does not close zone/servo-slot-left" in f for f in half), half)
        deep = found(retainer=((-68, 11.5, 25.8), (-34, 16.5, 28.8)))
        self.assertTrue(any("servo-retainer-left: enters the leads' space" in f for f in deep), deep)
        # A square retainer where the bundle bears on it.
        square_r = found(retainer_rim=0.0)
        self.assertTrue(any("servo-retainer-left: its top rim on its -x side is not chamfered" in f for f in square_r),
                        square_r)
        # The deck standing across the slot above the plate (a column), and a
        # deck rib 0.2 mm wide just beyond the slot's end, between any rays.
        arch = self.deck_part([opening, (-70, 11.5, -38, 16.5)], 1.1, 11, extra=[((-58, 10, 28.8), (-54, 18, 40))])
        d = Design(Path("x"), [], params, [arch, retainer_part((-68, 11.5, 25.8), (-40, 16.5, 28.8))], {},
                   ["zone/servo-slot-left"], list(entry), [], [],
                   {"zone/servo-slot-left": self.box((-70, 11.5, 25.8), (-38, 16.5, 44))}, entry)
        above = check_servo_slots(d)
        self.assertTrue(any("zone/servo-slot-left: the deck stands across it above the plate" in f for f in above),
                        above)
        rib = self.deck_part([opening, (-70, 11.5, -38, 16.5)], 1.1, 11, extra=[((-72, 13.9, 25.8), (-70, 14.1, 28.8))])
        d.parts[0] = rib
        ribbed = check_servo_slots(d)
        self.assertTrue(any("zone/servo-slot-left: stops short of the deck's outer edge" in f for f in ribbed), ribbed)
        # Slots running +x and +y from a right-hand opening pass, and fail
        # when the deck is left across them.
        r_entry = {"terminal/servo-lead-entry-right": self.box((26, 8, 25.75), (38, 20, 29.35))}
        for slot, ret, ax in (((38, 11.5, 70, 16.5), ((40, 11.5, 25.8), (68, 16.5, 28.8)), 0),
                              ((29.5, 20, 34.5, 70), ((29.5, 22, 25.8), (34.5, 68, 28.8)), 1)):
            for cut in (True, False):
                holes = [(26, 8, 38, 20)] + ([slot] if cut else [])
                z = {"zone/servo-slot-right": self.box((slot[0], slot[1], 25.8), (slot[2], slot[3], 44))}
                d = Design(Path("x"), [], params, [self.deck_part(holes, 1.1, 11),
                                                  retainer_part(*ret, name="servo-retainer-right", ax=ax, sign=1.0)],
                           {}, list(z), list(r_entry), [], [], z, r_entry)
                got = check_servo_slots(d)
                if cut:
                    self.assertEqual(got, [], (slot, got))
                else:
                    self.assertTrue(any("zone/servo-slot-right: closed" in f for f in got), (slot, got))
        # Its retainer, the cover and the bumpers may share the slot's space.
        self.assertTrue(overlap_allowed("servo-retainer-left", "zone/servo-slot-left"))
        self.assertTrue(overlap_allowed("cover", "zone/servo-slot-left"))
        self.assertFalse(overlap_allowed("servo-retainer-right", "zone/servo-slot-left"))
        self.assertFalse(overlap_allowed("plus-holder", "zone/servo-slot-left"))

    def test_runs_through_an_inlay(self):
        # A 0.6 mm inlay flush in a 2.4 mm wall: one 2.4 mm run of material.
        wall = self.box((0, 0, 0), (10, 10, 1.8)).triangles
        inlay = self.box((2, 2, 1.8), (8, 8, 2.4)).triangles
        runs = material_runs(np.array([[5.0, 5.0, 5.0], [1.0, 1.0, 5.0]]), (0, 0, -1), [wall, inlay])
        self.assertEqual([[(round(a, 6), round(b, 6)) for a, b in r] for r in runs],
                         [[(2.6, 5.0)], [(3.2, 5.0)]])

    def test_strokes(self):
        def rects(*rs):
            tris = []
            for x0, y0, x1, y1 in rs:
                tris += [[(x0, y0), (x1, y0), (x1, y1)], [(x0, y0), (x1, y1), (x0, y1)]]
            return np.array(tris, dtype=float)

        def to3d(q):
            return np.array([q[0], q[1], 0.0])

        self.assertIsNone(narrow_failure("s", rects((0, 0, 0.8, 10)), to3d))
        self.assertIsNotNone(narrow_failure("s", rects((0, 0, 0.76, 10)), to3d))
        self.assertIsNotNone(narrow_failure("s", rects((0, 0, 0.6, 10)), to3d))
        # An octagonal ring 0.5 mm wide, outer radius 1.6 mm.
        ang = np.radians(np.arange(0, 360, 45) + 22.5)
        outer, inner = np.c_[np.cos(ang), np.sin(ang)] * 1.6, np.c_[np.cos(ang), np.sin(ang)] * 1.1
        ring = np.array([t for k in range(8) for t in ([outer[k], outer[(k + 1) % 8], inner[(k + 1) % 8]],
                                                       [outer[k], inner[(k + 1) % 8], inner[k]])])
        self.assertIsNotNone(narrow_failure("s", ring, to3d))
        # Small features narrower than a stroke everywhere: a dot, a short dash.
        for small in ((0, 0, 0.3, 0.3), (0, 0, 0.8, 0.5), (0, 0, 0.85, 0.2)):
            self.assertIsNotNone(narrow_failure("s", rects(small), to3d), small)
        # Two 2 mm squares joined by a 0.5 mm neck 1.2 mm long, triangulated
        # as one face (the squares' edges split where the neck meets them).
        neck = np.array([[(0, 0), (2, 0), (2, 0.75)], [(0, 0), (2, 0.75), (2, 1.25)], [(0, 0), (2, 1.25), (2, 2)],
                         [(0, 0), (2, 2), (0, 2)], [(2, 0.75), (3.2, 0.75), (3.2, 1.25)],
                         [(2, 0.75), (3.2, 1.25), (2, 1.25)], [(5.2, 2), (3.2, 2), (3.2, 1.25)],
                         [(5.2, 2), (3.2, 1.25), (3.2, 0.75)], [(5.2, 2), (3.2, 0.75), (3.2, 0)],
                         [(5.2, 2), (3.2, 0), (5.2, 0)]], dtype=float)
        self.assertIsNotNone(narrow_failure("s", neck, to3d))
        # A 45° stripe 2 mm wide passes, its acute corners apart.
        c = 2 / math.sqrt(2) * 2
        stripe = np.array([[(0, 0), (c, 0), (10 + c, 10)], [(0, 0), (10 + c, 10), (10, 10)]], dtype=float)
        self.assertIsNone(narrow_failure("s", stripe, to3d))

    def test_complete_route_table(self):
        mesh = trimesh.creation.box(extents=(2, 2, 2))
        d = Design(Path("x"), [], {}, [], {}, [], [], [], [], {"zone/route/link-tx": mesh})
        missing = [f for f in check_routes(d, complete=True) if "the run is not drawn" in f]
        self.assertEqual(len(missing), len(ROUTES) - 1)
        self.assertFalse(any("the run is not drawn" in f for f in check_routes(d)))
        self.assertEqual(check_routes(Design(Path("x"), [], {}, [], {}, [], [], [], []), complete=True), [])

    def test_overlap_allowed(self):
        self.assertTrue(overlap_allowed("held/schottky", "zone/route/buck-out-to-j6/2"))
        self.assertFalse(overlap_allowed("held/schottky", "zone/route/sense"))
        self.assertTrue(overlap_allowed("held/kcd4-switch", "zone/kcd4-clear"))
        self.assertFalse(overlap_allowed("held/buck", "zone/kcd4-clear"))
        self.assertTrue(overlap_allowed("cover-inlays", "zone/access/ws35-usbc"))
        self.assertFalse(overlap_allowed("deck", "zone/access/ws35-usbc"))
        self.assertTrue(overlap_allowed("deck", "zone/insert/a"))
        self.assertTrue(overlap_allowed("cover", "zone/vent/inlet"))
        self.assertTrue(overlap_allowed("cover-inlays", "zone/vent/outlet"))
        self.assertFalse(overlap_allowed("cover", "zone/vent/rear"))
        self.assertFalse(overlap_allowed("deck", "zone/vent/outlet"))

    def test_route_space(self):
        # A run in a zone ROUTE_ZONES opens to it passes; in any other zone,
        # or sharing space with another run, it fails; a run's own boxes may
        # overlap.
        pairs = [{"names": ["zone/route/switch-to-converter/1", CLEAR_ZONE], "volume": 5.0},
                 {"names": ["zone/route/link-tx", CLEAR_ZONE], "volume": 4.0},
                 {"names": ["zone/servo-converter-air", "zone/route/plus-to-buck/2"], "volume": 3.0},
                 {"names": ["zone/route/sense/1", "zone/route/link-gnd"], "volume": 8.0},
                 {"names": ["zone/route/sense/1", "zone/route/sense/2"], "volume": 8.0},
                 {"names": ["zone/kcd4-clear", "zone/power-panel-recess"], "volume": 9.0},
                 {"names": ["held/fuse", "zone/route/sense/1"], "volume": 2.0}]
        d = Design(Path("x"), [], {}, [], {}, [], [], pairs, [])
        self.assertEqual(check_route_space(d), [
            "zone/route/link-tx enters zone/kcd4-clear (4.00 mm³)",
            "zone/route/plus-to-buck/2 enters zone/servo-converter-air (3.00 mm³)",
            "zone/route/sense/1 and zone/route/link-gnd: two runs share space (8.00 mm³)"])

    def test_bend_for_two_conductors(self):
        # A turn with room for one 14 AWG wire (inner radius 11.4, outer
        # 15.2 from the corner) passes for one conductor and fails for the
        # pair side by side, which needs 19.0.
        a = np.array([[0.0, 0.0, 0.0], [7.2, 15.2, 4.0]])     # along y, from the corner
        b = np.array([[0.0, 8.0, 0.0], [15.2, 15.2, 4.0]])    # along x
        self.assertEqual(bend_failures("x", "a", a, "b", b, 11.4, 3.8, 14, 1), [])
        self.assertEqual(bend_failures("x", "a", a, "b", b, 11.4, 3.8, 14, 2), [
            "zone/route/x: turns from a to b without room for a 14 AWG bend of inner radius WIRE_14AWG_BEND_R "
            "(11.4) and the wire's diameter WIRE_14AWG_OD (3.8) for 2 conductors side by side"])

    def test_bend_box_too_thin_across(self):
        # Room in the plane of the turn, but a box thinner than the wire
        # across it: the wire cannot lie in it.
        a = np.array([[0.0, 0.0, 0.0], [7.2, 15.2, 2.0]])
        b = np.array([[0.0, 8.0, 0.0], [15.2, 15.2, 4.0]])
        self.assertEqual(bend_failures("x", "a", a, "b", b, 11.4, 3.8, 14, 1), [
            "zone/route/x: a is 2.00 mm thick across its turn, less than the wire's diameter WIRE_14AWG_OD (3.8)"])
        # The converter's stacked pairs need four wires' depth across the turn.
        a4 = np.array([[0.0, 0.0, 0.0], [11.0, 19.0, 3.8]])
        b4 = np.array([[0.0, 8.0, 0.0], [19.0, 19.0, 3.8]])
        self.assertEqual(bend_failures("x", "a", a4, "b", b4, 11.4, 3.8, 14, 2, 4), [
            "zone/route/x: a is 3.80 mm thick across its turn, less than 4 wires' diameters WIRE_14AWG_OD (15.2)",
            "zone/route/x: b is 3.80 mm thick across its turn, less than 4 wires' diameters WIRE_14AWG_OD (15.2)"])
        self.assertEqual(ROUTES["converter-to-ext"].across, 4)
        # Each deep enough, but offset across the turn: no depth in common.
        a5 = np.array([[0.0, 0.0, 0.0], [11.0, 19.0, 15.2]])
        b5 = np.array([[0.0, 8.0, 15.2], [19.0, 19.0, 30.4]])
        self.assertEqual(bend_failures("x", "a", a5, "b", b5, 11.4, 3.8, 14, 2, 4), [
            "zone/route/x: a and b share 0.00 mm across their turn, less than 4 wires' diameters WIRE_14AWG_OD (15.2)"])

    def test_heavy_route_section(self):
        # The old minus-to-converter: one box rising 21.1 mm between the −
        # splitter (below) and the converter's input (above), 4 × 1 mm
        # across its run, too thin for a 14 AWG wire of 3.8 (task 11.1's
        # review). A 4 × 4 box passes this check only: the route's fix also
        # needs its turns drawn as boxes of their own, so that bend_failures
        # reads them (a route of one box has none).
        lo_end = np.array([[31.0, -40.0, 33.0], [35.0, -39.0, 35.0]])
        hi_end = np.array([[31.0, -40.0, 52.0], [35.0, -39.0, 54.1]])
        thin = np.array([[31.0, -40.0, 33.0], [35.0, -39.0, 54.1]])
        self.assertEqual(run_axis(thin, [lo_end, hi_end]), 2)
        self.assertEqual(section_failures("minus-to-converter", "zone/route/minus-to-converter/1", thin, 2, 3.8, 14), [
            "zone/route/minus-to-converter: zone/route/minus-to-converter/1 is 1.00 × 4.00 mm across its run along "
            "z, too small for a wire of WIRE_14AWG_OD (3.8): it needs 3.8 × 3.8"])
        wide = np.array([[31.0, -40.0, 33.0], [35.0, -36.0, 54.1]])
        self.assertEqual(section_failures("m", "b", wide, 2, 3.8, 14), [])
        # A stub between two terminals runs across its thin side: the old
        # fuse-to-plus/1 (1 mm long in y between the fuse and the splitter).
        stub = np.array([[-12.0, 16.7, 46.0], [-7.5, 17.7, 52.75]])
        fuse_out = np.array([[-12.0, 15.0, 47.0], [-7.5, 16.9, 51.0]])
        plus = np.array([[-12.0, 17.5, 47.0], [-7.5, 20.0, 51.0]])
        self.assertEqual(run_axis(stub, [fuse_out, plus]), 1)
        self.assertEqual(section_failures("f", "b", stub, 1, 4.5), [])
        # The mount's own terminals stand 2.45 mm apart in z but only 0.6 mm
        # in y, apart only along y: the stub still runs along y (the
        # centres' spread would read z).
        fuse_out_real = np.array([[-11.5, 16.2, 46.5], [-8.0, 16.9, 49.8]])
        plus_real = np.array([[-11.5, 17.5, 48.95], [-8.0, 18.2, 52.25]])
        self.assertEqual(run_axis(stub, [fuse_out_real, plus_real]), 1)
        # Two terminals touching face to face (the converter's input and
        # the - splitter's upper row) give the stub its axis too.
        conv_in = np.array([[31.5, -39.5, 50.6], [34.5, -38.5, 53.6]])
        minus_up = np.array([[31.5, -40.5, 50.6], [34.5, -39.5, 53.6]])
        level = np.array([[31.0, -40.0, 50.1], [35.0, -39.0, 54.1]])
        self.assertEqual(run_axis(level, [conv_in, minus_up]), 1)
        self.assertEqual(section_failures("m", "b", level, 1, 2.9, 16), [])
        # In a route of several boxes each box runs along its longest axis;
        # the converter's stacked pairs need 2 × 4 wires square to it.
        self.assertEqual(run_axis(thin, []), 2)
        pairs = np.array([[0.0, 0.0, 0.0], [20.0, 8.0, 15.2]])
        self.assertEqual(section_failures("c", "b", pairs, 0, 3.8, 14, 2, 4), [])
        self.assertEqual(len(section_failures("c", "b", np.array([[0.0, 0.0, 0.0], [20.0, 7.0, 15.2]]), 0, 3.8, 14,
                                              2, 4)), 1)

    def test_heavy_route_offset(self):
        # The inlet's negative into the - splitter's lower row: box 3 along
        # y (z 38.7 to 44.7) then box 4 along y (z 38.7 to 49.8), the
        # terminal at box 4's far end. As built (the terminal at z 44.6 to
        # 47.5, a 2.15 mm step up from 42.45, od/2 under box 3's top) 19.5
        # mm passes. A terminal at z 47 to 49.8 is a 4.55 mm step, which a
        # 12 AWG S-bend (R 15.75) makes in 16.3 mm: 19.5 mm passes, 12.5
        # does not, naming the route and the box.
        p = {"WIRE_12AWG_BEND_R": {"value": 13.5}, "WIRE_12AWG_OD": {"value": 4.5}}
        def design(length, z0=44.6, z1=47.5):
            term = {"terminal/wago-221-420-minus/1": self.box((13, -40.5, z0), (19, -39.5, z1)),
                    "terminal/inlet/-": self.box((13, 0, 39.5), (19, 1, 42.4))}
            zone = {"zone/route/inlet-neg-to-minus/3": self.box((12, -40 + length, 38.7), (20.46, 0.5, 44.7)),
                    "zone/route/inlet-neg-to-minus/4": self.box((12, -40, 38.7), (20.46, -40 + length, 49.8))}
            return Design(Path("x"), [], p, [], {}, [], [], [], [], zone, term)

        self.assertEqual(check_route_offsets(design(19.5)), [])
        self.assertEqual(check_route_offsets(design(19.5, 47.0, 49.8)), [])
        self.assertEqual(check_route_offsets(design(12.5, 47.0, 49.8)), [
            "zone/route/inlet-neg-to-minus: in zone/route/inlet-neg-to-minus/4 the wire steps 4.55 mm across its run "
            "between terminal/wago-221-420-minus/1 and zone/route/inlet-neg-to-minus/3 in 12.50 mm, less than the "
            "16.31 mm a 12 AWG S-bend of inner radius WIRE_12AWG_BEND_R (13.5) needs"])
        # Two collinear 4.5 mm boxes overlapping 5 mm along y, 4.5 mm apart
        # across x: the wire steps 4.5 mm within the overlap, which needs
        # 16.22 mm (the round-2 review's case).
        zone = {"zone/route/fuse-to-plus/1": self.box((0, 0, 0), (4.5, 30, 4.5)),
                "zone/route/fuse-to-plus/2": self.box((4.5, 25, 0), (9, 55, 4.5))}
        found = check_route_offsets(Design(Path("x"), [], p, [], {}, [], [], [], [], zone, {}))
        self.assertEqual(found, ["zone/route/fuse-to-plus: in zone/route/fuse-to-plus/1 and zone/route/fuse-to-plus/2 "
                                 "the wire steps 4.50 mm across its run between zone/route/fuse-to-plus/1 and "
                                 "zone/route/fuse-to-plus/2 in 5.00 mm, less than the 16.22 mm a 12 AWG S-bend of "
                                 "inner radius WIRE_12AWG_BEND_R (13.5) needs"])
        # The converter's output run carries 2 x 4 wires: two collinear boxes
        # each 5.8 x 11.6 mm (at 16 AWG) and offset 1 mm across share no
        # place for the bundle's centre, though single wires' centres would
        # overlap; end to end they fail, with the step at the face.
        p16 = {"WIRE_16AWG_BEND_R": {"value": 8.7}, "WIRE_16AWG_OD": {"value": 2.9}}
        zone = {"zone/route/converter-to-ext/1": self.box((0, 0, 0), (5.8, 30, 11.6)),
                "zone/route/converter-to-ext/2": self.box((1, 30, 0), (6.8, 60, 11.6))}
        found = check_route_offsets(Design(Path("x"), [], p16, [], {}, [], [], [], [], zone, {}))
        self.assertEqual(len(found), 1, found)
        self.assertIn("the wire steps 1.00 mm across its run", found[0])
        zone["zone/route/converter-to-ext/2"] = self.box((0, 30, 0), (5.8, 60, 11.6))
        self.assertEqual(check_route_offsets(Design(Path("x"), [], p16, [], {}, [], [], [], [], zone, {})), [])
        # A step of 2R or more needs at least 2R along the run.
        self.assertEqual(len(offset_failures("x", "b", np.zeros((2, 3)), 1, [
            ("a", 0.0, np.array([[0, 0, 0], [1, 0, 1]], dtype=float)),
            ("c", 20.0, np.array([[0, 20, 40], [1, 20, 41]], dtype=float))], 13.5, 4.5)), 1)

    def test_floor_screws(self):
        # The rear-left floor screw at (-12.86, -19.06), its head seated at
        # z 27 in the deck's counterbore: the old inlet clamp's bar over it
        # (y up to -18.2 at z 35.7) meets its head and its screwdriver; the
        # bar moved clear passes, and a part far above still blocks the
        # screwdriver (it has no end), not the head.
        # The seat: the counterbore's floor, which the rays down find first.
        deck = trimesh.creation.box(bounds=[[-30.0, -30.0, 25.8], [0.0, 0.0, 27.0]])
        bar = lambda y0: trimesh.creation.box(bounds=[[-17.0, y0, 35.7], [-4.52, y0 + 6.0, 37.7]]).triangles
        pos = [(-12.86, -19.06)]
        found = floor_screw_failures(deck, bar(-18.2), pos)
        self.assertEqual(len(found), 2, found)
        self.assertTrue(found[0].startswith("deck: the floor screw at (-12.86, -19.06): its screwdriver meets"), found)
        self.assertTrue(found[1].startswith("deck: the floor screw at (-12.86, -19.06): its head meets"), found)
        self.assertEqual(floor_screw_failures(deck, bar(-15.9), pos), [])
        high = trimesh.creation.box(bounds=[[-14.0, -20.0, 80.0], [-12.0, -18.0, 82.0]]).triangles
        found = floor_screw_failures(deck, high, pos)
        self.assertEqual(len(found), 1, found)
        self.assertIn("its screwdriver meets", found[0])
        # Exact, not sampled: an edge 1.97 mm from the axis enters the 4 mm
        # screwdriver; at 2.03 mm it does not. A thin sliver between where
        # rays would sample still counts.
        edge = lambda d: trimesh.creation.box(bounds=[[-12.86 + d, -25.0, 60.0], [-5.0, -10.0, 62.0]]).triangles
        self.assertEqual(len(floor_screw_failures(deck, edge(1.97), pos)), 1)
        self.assertEqual(floor_screw_failures(deck, edge(2.03), pos), [])
        sliver = trimesh.creation.box(bounds=[[-11.2, -19.11, 60.0], [-11.0, -19.01, 62.0]]).triangles
        self.assertEqual(len(floor_screw_failures(deck, sliver, pos)), 1)
        # Tangent counts as meeting; a box enclosing the head's whole column
        # (no face in it) fails the head; a slanted face that reaches the
        # axis only below the seat is clipped away; a broad face above the
        # seat containing the axis, every edge farther than r, fails.
        self.assertEqual(len(floor_screw_failures(deck, edge(2.0), pos)), 1)
        around = trimesh.creation.box(bounds=[[-17.86, -24.06, 26.0], [-7.86, -14.06, 40.0]]).triangles
        found = floor_screw_failures(deck, around, pos)
        self.assertEqual(len(found), 2, found)   # its top face crosses the screwdriver
        self.assertIn("its head meets", found[1])
        # Centred on the axis, the ray up runs through the top face's
        # diagonal, an edge two faces share: one crossing, not two.
        self.assertTrue(inside_closed(around, (-12.86, -19.06, 27.01)))
        # Two overlapping parts round the head's column, as separate solids:
        # the head fails (their joined parity would be even).
        other = trimesh.creation.box(bounds=[[-18.86, -25.06, 25.5], [-6.86, -13.06, 40.5]]).triangles
        both = np.concatenate([around, other])
        self.assertFalse(inside_closed(both, (-12.86, -19.06, 27.01)))
        found = floor_screw_failures(deck, both, pos, solids=[around, other])
        self.assertTrue(any("its head meets" in f for f in found), found)
        x0, y0 = -12.86, -19.06
        slant = np.array([[[x0, y0, 20.0], [x0 + 12.0, y0 - 1.0, 40.0], [x0 + 12.0, y0 + 1.0, 40.0]]])
        self.assertEqual(tris_in_column(slant, x0, y0, 2.0, 27.01, 38.66), 0)
        self.assertEqual(tris_in_column(slant, x0, y0, 2.0, 20.0, 38.66), 1)
        broad = np.array([[[x0 - 10.0, y0 - 10.0, 30.0], [x0 + 10.0, y0 - 10.0, 30.0], [x0, y0 + 10.0, 30.0]]])
        self.assertEqual(tris_in_column(broad, x0, y0, 2.0, 27.01, 38.66), 1)

    def test_usb_cable_zones_in_the_study(self):
        # With no printed parts but USB_CABLE_BEND_R named, each USB-C
        # envelope and its cable zone are required; a short or missing cable
        # zone fails, and the TF slot's envelope is not yet asked for.
        params = {k: {"value": v} for k, v in (("USB_C_PLUG_LENGTH", 40.0), ("USB_C_PLUG_WIDTH", 13.0),
                                                 ("USB_C_PLUG_THICKNESS", 9.0), ("USB_CABLE_BEND_R", 20.0))}
        held = {"held/servo-2040": self.box((-31, -21, 30), (31, 21, 42)),
                WS35: self.box((-46, -30, 58), (46, 30, 70))}
        zones = {"zone/access/s2040-usbc": self.box((-71, -6.5, 32), (-31, 6.5, 41)),
                 "zone/access/s2040-usbc-cable": self.box((-96, -6.5, 32), (-71, 6.5, 61)),
                 "zone/access/ws35-usbc": self.box((46, -6.5, 60), (86, 6.5, 69)),
                 "zone/access/ws35-usbc-cable": self.box((86, -6.5, 60), (111, 6.5, 89))}

        def run(zs):
            return check_access(Design(Path("x"), [], params, [], held, [], [], [], [], zs))
        self.assertEqual(run(zones), [])
        short = dict(zones, **{"zone/access/ws35-usbc-cable": self.box((86, -6.5, 60), (100, 6.5, 89))})
        self.assertEqual(run(short), ["zone/access/ws35-usbc-cable: reaches 14.0 mm beyond the plug, less than "
                                      "USB_CABLE_BEND_R (20)"])
        low = dict(zones, **{"zone/access/s2040-usbc-cable": self.box((-96, -6.5, 32), (-71, 6.5, 50))})
        self.assertEqual(run(low), ["zone/access/s2040-usbc-cable: rises 9.0 mm above the plug, less than "
                                    "USB_CABLE_BEND_R (20)"])
        aside = dict(zones, **{"zone/access/s2040-usbc-cable": self.box((-96, 10, 32), (-71, 23, 61))})
        self.assertEqual(run(aside), ["zone/access/s2040-usbc-cable: does not span the plug's section where it leaves "
                                      "the plug"])
        gone = {k: v for k, v in zones.items() if k != "zone/access/s2040-usbc-cable"}
        self.assertEqual(run(gone), ["zone/access/s2040-usbc: no zone/access/s2040-usbc-cable keeps room for the "
                                     "cable to bend away beyond the plug"])
        no_bend = {k: v for k, v in params.items() if k != "USB_CABLE_BEND_R"}
        self.assertEqual(check_access(Design(Path("x"), [], no_bend, [], held, [], [], [], [], {})), [])

    def test_converter_leads_read_their_gauge(self):
        # The servo converter's runs read its own leads' gauge (16 AWG), not
        # the 12's.
        zone = {"zone/route/converter-to-ext/1": self.box((0, 0, 0), (11, 30, 8)),
                "zone/route/converter-to-ext/2": self.box((0, 19, 0), (40, 30, 8))}
        d = Design(Path("x"), [], {"WIRE_12AWG_BEND_R": {"value": 13.5}, "WIRE_12AWG_OD": {"value": 4.5}}, [], {},
                   [], [], [], [], zone, {})
        self.assertIn("zone/route/converter-to-ext: the design has no WIRE_16AWG_BEND_R or WIRE_16AWG_OD for its "
                      "bends", check_routes(d))
        self.assertEqual(ROUTES["switch-to-converter"].gauge, 16)
        self.assertEqual(ROUTES["minus-to-converter"].gauge, 16)
        self.assertEqual(ROUTES["converter-to-ext"].gauge, 16)
        self.assertEqual(ROUTES["inlet-pos-to-fuse"].gauge, 12)

    def test_cover_budget_holds_routes(self):
        # A route box outside the cover's inside fails like a held part.
        p = {"INNER_X": {"value": 60.0}, "INNER_DIAG": {"value": 90.0}}
        zones = {"zone/route/sense/1": self.box((50, 30, 30), (58, 42, 32)),
                 "zone/servo-converter-air": self.box((50, 30, 30), (58, 42, 32))}
        d = Design(Path("x"), [], p, [], {}, [], [], [], [], zones)
        self.assertEqual(check_cover_budget(d), [
            "zone/route/sense/1: reaches |x| or |y| 58.00 and |x| + |y| 100.00, outside the cover's inside "
            "(INNER_X 60.00, INNER_DIAG 90.00)"])

    def test_cap_axis_keeps_a_diagonal_axis(self):
        # A cylinder along (-1, 1, 0): abs() of its normals would fold its
        # axis onto (1, 1, 0), its sides' direction (a bumper's screw at the
        # front-left corner).
        a = np.array([-1.0, 1.0, 0.0]) / math.sqrt(2)
        m = trimesh.creation.cylinder(radius=2.0, height=4.0, sections=72)
        m.apply_transform(trimesh.geometry.align_vectors([0, 0, 1], a))
        self.assertAlmostEqual(abs(float(cap_axis(m) @ a)), 1.0, places=4)

    def test_distinct_names(self):
        d = Design(Path("x"), [], {}, [], {}, [], [], [], ["deck: two printed bodies share the name"])
        self.assertEqual(check_parts(d), ["deck: two printed bodies share the name"])

    def test_failed_feature_named(self):
        d = Design(Path("x"), [{"name": "Box3", "uid": "F4", "status": "error", "error": "no body", "suppressed": False}],
                   {}, [], {}, [], [], [], [])
        self.assertEqual(check_features(d), ["Box3 (F4): error: no body"])

    def test_mount_measurements_file(self):
        found = measurement_failures({k: {"value": v["value"], "group": "measurements"}
                                      for k, v in MOUNT_MEASUREMENTS.items()},
                                     MOUNT_MEASUREMENTS, (HERE / "README.md").read_text())
        self.assertEqual(found, [])
        tasks = TASKS_MD.read_text() if TASKS_MD.exists() else None
        self.assertEqual(planned_failures(MOUNT_MEASUREMENTS, tasks), [])


class TestGate(unittest.TestCase):
    """The pinned MitCad, and the gate's promise to write nothing on a
    failure and never touch the interactive working copy."""

    def mitcad_sh(self, exe: Path) -> subprocess.CompletedProcess:
        return subprocess.run([str(ROOT / "tools" / "mitcad.sh")], capture_output=True, text=True,
                              env={**os.environ, "MITCAD": str(exe)})

    def stub(self, version: str) -> Path:
        d = Path(tempfile.mkdtemp(prefix="mitcad-stub-"))
        self.addCleanup(shutil.rmtree, d, ignore_errors=True)
        exe = d / "mitcad"
        exe.write_text(f"#!/bin/sh\necho 'mitcad-cli {version}'\n")
        exe.chmod(0o755)
        return exe

    PIN = re.search(r"^VERSION=(\S+)$", (ROOT / "tools" / "mitcad.sh").read_text(), re.M).group(1)

    def test_other_version_refused(self):
        out = self.mitcad_sh(self.stub(self.PIN + "-other"))
        self.assertNotEqual(out.returncode, 0)
        self.assertIn(f"is mitcad-cli {self.PIN}-other, the pin is mitcad-cli {self.PIN}", out.stderr)

    def test_other_file_of_the_right_version_refused(self):
        out = self.mitcad_sh(self.stub(self.PIN))
        self.assertNotEqual(out.returncode, 0)
        self.assertIn("has SHA-256", out.stderr)

    def test_pinned_file_passes(self):
        exe = Mitcad.locate().exe
        out = self.mitcad_sh(Path(exe))
        self.assertEqual((out.returncode, out.stdout.strip()), (0, exe), out.stderr)

    def snapshot(self) -> dict:
        files = [HERE / "layout.json", BUILD / "mount.mitcad"]
        for sub in ("print", "step"):
            files += sorted((HERE / sub).rglob("*"))
        return {str(f): f.read_bytes() for f in files if f.is_file()}

    def test_failed_check_writes_nothing_and_working_copy_kept(self):
        made = not (BUILD / "mount.mitcad").exists()
        if made:
            BUILD.mkdir(parents=True, exist_ok=True)
            (BUILD / "mount.mitcad").write_bytes(b"an unexported interactive edit")
        try:
            before = self.snapshot()
            d = Path(tempfile.mkdtemp(prefix="mount-checks-"))
            self.addCleanup(shutil.rmtree, d, ignore_errors=True)
            bad = d / "checks.json"
            bad.write_text(json.dumps([{"expect": {"feature": "no-such-feature", "status": "ok"}}]))
            self.assertEqual(build(write=True, checks=bad), 1)
            self.assertEqual(self.snapshot(), before)
            self.assertEqual(build(write=False), 0)
            self.assertEqual(self.snapshot(), before)
        finally:
            if made:
                (BUILD / "mount.mitcad").unlink()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--check", action="store_true", help="build and check only; write nothing")
    ap.add_argument("--test", action="store_true", help="run the tests")
    ap.add_argument("--preview", action="store_true", help="render the named views to images/ (or --out)")
    ap.add_argument("--out", type=Path, default=HERE / "images", help="where --preview writes")
    args = ap.parse_args()
    if args.preview:
        return preview(args.out)
    if args.test:
        try:
            result = unittest.main(argv=[sys.argv[0]], exit=False, verbosity=1).result
        finally:
            if Built.work is not None:
                shutil.rmtree(Built.work, ignore_errors=True)
        return 0 if result.wasSuccessful() else 1
    return build(write=not args.check)


if __name__ == "__main__":
    sys.exit(main())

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
                  pairs, problems, zone_meshes)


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
    """Every held part lies inside the cover's planned inside: |x| and |y| at
    most INNER_X, |x| + |y| at most INNER_DIAG (the octagon inside the
    cover's walls; design.md, "Feasibility first: a footprint budget"), and,
    when the design names it, its top at most LID_UNDER_Z - FIT (the lid's
    underside, with the same clearance as INNER_X and INNER_DIAG). Run when the design names the plan (the footprint study and
    later)."""
    p = {k: v["value"] for k, v in design.parameters.items()}
    if "INNER_X" not in p or "INNER_DIAG" not in p:
        return []
    failures = []
    for name, mesh in sorted(design.held.items()):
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
    enters a reserved zone (a route, an air channel, a clear space)."""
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


def run_checks(design: Design, measurements: dict, readme: str) -> list[str]:
    failures = check_features(design) + check_parts(design) + splitter_failures(design.held)
    if any(p.mesh is None for p in design.parts):
        return failures
    failures += measurement_failures(design.parameters, measurements, readme)
    failures += check_fit(design)
    failures += check_cover_budget(design)
    failures += check_plug(design)
    failures += check_overlaps(design)
    failures += check_overhangs(design)
    failures += check_deck_inserts(design)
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
    PLACE_VOLUME."""
    failures = []
    if len(placements) != len(copies):
        return [f"{name}: {len(placements)} placements, but the design places it {len(copies)} times"]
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
        vol_off = abs(placed.volume - c.volume) / c.volume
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


def layout_of(parts: list[dict], design: Design) -> dict:
    """The mount's published description (design.md, "`layout.json`
    schema"). Held parts, terminals and routes come with the layout's
    bodies in later task groups; they are empty while the design has none."""
    held = [{"name": n.removeprefix("held/"), "box": np.round(m.bounds, 6).tolist()}
            for n, m in sorted(design.held.items())]
    return {"schema": 1, "frame": "frame-top", "units": "mm", "parts": parts, "held": held,
            "terminals": [], "routes": []}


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
        failures += run_checks(design, measurements, (HERE / "README.md").read_text())
        failures += planned_failures(measurements, TASKS_MD.read_text() if TASKS_MD.exists() else None)
        if failures:
            return report(failures)
        stage = GATE / "stage"
        parts, failures = export_parts(mitcad, design, stage, GATE / "solids")
        layout = layout_of(parts, design)
        failures += layout_failures(layout)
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

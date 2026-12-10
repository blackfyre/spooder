"""The frame and material checks of a built design (design.md, "Named mount
frames" and "Materials"), on the answers of MitCad's headless MCP server.

Every function here works on answers already read (`mount_frames`,
`feature`, `edges`, `bodies`, `materials`, `appearances`), so the tests run
them on recorded answers; build.py asks the server.

Frames. The source README's frame table (`## Mount frames`, one `### <part>`
table per part) names every mount frame of every part, with the expression
of `hardware/spooder-assembly/geometry.py` that gives it in the part's own
coordinates: a 4 x 4 transform whose columns are the frame's x, y and z axes
and its origin. Each built part must carry exactly the frames its table
names, none on a fixed reference, each within `ORIGIN_TOLERANCE` and
`AXIS_TOLERANCE` of its expression. The frames `geometry.py` itself requires
(`required_frames`: the placing frame of every reference part it places, and
the receiving frames of its pivots and cradles) must be in the table and on
the part, so removing a row and its frame together still fails. A frame in
`HOLE_AXIS_FRAMES` must also lie on its hole's axis, read from the hole's
circular edge (a check that does not need `geometry.py`).

Materials. Every visible body of a part is PETG Black or PETG Orange
(`ACCENT_PARTS`), with the density of solid PETG and its colour: PETG Black
the base colour MitCad 0.77.0 gives `filament_black` (`BLACK_COLOUR`), PETG
Orange `ORANGE`. Hidden
bodies (a per-part design's frozen references) are not checked; a body
without a `visible` key is visible.
"""

from __future__ import annotations

import ast
import importlib.util
import math
import re
from dataclasses import dataclass
from pathlib import Path

from discovery import SKETCH_INTERNALS, fixed_reference_failures, normalise

FRAME_SECTION = "## Mount frames"
FRAME_HEADER = ("Frame", "Kind", "Mates with", "Geometry", "geometry.py")
KINDS = ("rigid", "revolute")
# A frame matches its geometry.py expression when its origin is within this
# (mm) and each axis within this (unit vectors) of the expression's.
ORIGIN_TOLERANCE = 1e-6
AXIS_TOLERANCE = 1e-9
# A transform from an expression is rigid when its rotation is orthonormal
# and right-handed to this.
RIGID_TOLERANCE = 1e-9

# The frame each part is placed by: the source frame of the `frames(...)`
# mate geometry.py places it with (design.md, "Named mount frames"), or for
# Foot Right, which geometry.py places by a mirror chain, its screw hole's
# frame. Frame Top and Frame Bottom are placed at the body frame by the
# assembly (both at the identity), each by its `body` frame.
PLACING_FRAMES = {
    "Frame Top": "body", "Frame Bottom": "body",
    "Servo Mount": "cradle", "Bearing Axle Mount": "seat", "Hubcap": "seat",
    "Coxa Horn Connector": "coxa_axis", "Coxa Bearing Connector": "coxa_axis",
    "Coxa Horn Side": "pair", "Coxa Bearing Side": "pair",
    "Femur Horn Side": "hip", "Femur Bearing Side": "hip", "Femur Support": "support",
    "Tibia Right": "knee", "Tibia Left": "knee", "Tibia Support": "support",
    "Foot Left": "foot", "Foot Right": "foot", "Foot Shaft": "collar", "Foot Tip": "tip",
}
BODY_PARTS = ("Frame Top", "Frame Bottom")
# geometry.py's groups of placed parts (each a function giving part name ->
# placement); names that are not reference parts (the MG996R) are skipped.
PLACEMENT_GROUPS = ("fixed_parts", "coxa_parts", "femur_parts", "tibia_parts")
# The receiving frames of geometry.py's cradles: the hip cradle on the coxa
# side plate the femur servo's mount is screwed to, the knee cradle on the
# tibia plate that clamps the knee servo's mount. The pivots' and the coxa
# cradles' frames are Frame Top's, one per pivot (`required_frames`).
CRADLE_FRAMES = (("Coxa Horn Side", "hip_cradle"), ("Tibia Right", "knee_cradle"))
# Frames that must lie on a hole's axis, with the hole's radius (mm): Foot
# Right's frame is on its own sketch (design.md, "Spike findings"), which
# repeats the mirror and the move, so it is checked against the hole itself.
# The radius is the feet's screw hole's (HOLE_RADIUS, 1.6 mm).
HOLE_AXIS_FRAMES = {("Foot Right", "foot"): 1.6}
HOLE_RADIUS_TOLERANCE = 1e-6
# Feature types a frame's placement is followed through for fixed
# references (a frame on a body's face follows the model by itself).
PLACEMENT_TYPES = frozenset({"joint_origin", "sketch", "construction_plane", "construction_axis",
                             "construction_point"})
FEATURE_UID = re.compile(r"\bF\d+\b")

# Materials (design.md, "Materials"): the accent parts are PETG Orange,
# every other part PETG Black.
ACCENT_PARTS = frozenset({"Servo Mount", "Femur Support", "Tibia Support", "Foot Left", "Foot Right", "Hubcap"})
BLACK, ORANGE_NAME = "PETG Black", "PETG Orange"
PETG_DENSITY = 1.27  # g/cm³, solid PETG
DENSITY_TOLERANCE = 1e-9
BLACK_APPEARANCE = "filament_black"  # PETG Black takes its base colour unchanged
# filament_black's base colour as MitCad 0.77.0 gives it (design.md, "Spike
# findings"), pinned so that a design that changes filament_black itself
# fails; a MitCad pin change that changes it is a reviewed edit here.
BLACK_COLOUR = "#1f2022"
ORANGE = "#e2551d"  # Spooder's accent (electronics-mount-v2)
COLOUR_TOLERANCE = 1e-9


def hex_colour(text: str) -> tuple[float, float, float]:
    return tuple(int(text[i:i + 2], 16) / 255 for i in (1, 3, 5))


def expected_material(part: str) -> str:
    return ORANGE_NAME if part in ACCENT_PARTS else BLACK


# --------------------------------------------------------------------------- the frame table


@dataclass(frozen=True)
class FrameRow:
    part: str
    frame: str
    kind: str
    mates: str
    geometry: str
    expression: str
    line: int
    file: str


def cells(line: str) -> list[str]:
    return [c.strip() for c in line.strip().strip("|").split("|")]


def parse_frame_table(text: str, label: str) -> tuple[dict[tuple[str, str], FrameRow], list[str]]:
    """The rows of the README's frame tables, by (part, frame), and what is
    wrong with them. Each `### <part>` heading under `## Mount frames`
    starts that part's table."""
    rows: dict[tuple[str, str], FrameRow] = {}
    failures: list[str] = []
    lines = text.splitlines()
    try:
        start = next(i for i, ln in enumerate(lines) if ln.strip() == FRAME_SECTION)
    except StopIteration:
        return rows, [f"{label}: no frame table (no '{FRAME_SECTION}' section)"]
    part, header = None, False
    for i in range(start + 1, len(lines)):
        ln, n = lines[i].strip(), i + 1
        if ln.startswith("## "):
            break
        if ln.startswith("### "):
            part, header = ln[4:].strip(), False
            continue
        if not ln.startswith("|"):
            continue
        row = cells(ln)
        if tuple(row) == FRAME_HEADER:
            if part is None:
                failures.append(f"{label}:{n}: a frame table outside a '### <part>' heading")
            header = True
            continue
        if all(set(c) <= set("-: ") for c in row):
            continue
        if part is None or not header:
            failures.append(f"{label}:{n}: a table row outside a part's frame table "
                            f"(header | {' | '.join(FRAME_HEADER)} |)")
            continue
        if len(row) != len(FRAME_HEADER):
            failures.append(f"{label}:{n}: {part}: a frame row has {len(row)} cells, not {len(FRAME_HEADER)}")
            continue
        frame, kind, mates, geometry, expression = row
        frame = frame.strip("`")
        if not (expression.startswith("`") and expression.endswith("`") and expression.count("`") == 2):
            failures.append(f"{label}:{n}: {part}: frame {frame!r}: the geometry.py expression is one code span")
            continue
        if kind not in KINDS:
            failures.append(f"{label}:{n}: {part}: frame {frame!r}: kind {kind!r} is not one of {', '.join(KINDS)}")
            continue
        if (part, frame) in rows:
            failures.append(f"{label}:{n}: {part}: frame {frame!r} is listed twice")
            continue
        rows[(part, frame)] = FrameRow(part, frame, kind, mates, geometry, expression[1:-1].strip(), n, label)
    if not rows and not failures:
        failures.append(f"{label}: the '{FRAME_SECTION}' section lists no frame")
    return rows, failures


# --------------------------------------------------------------------------- geometry.py


def load_geometry(path: Path):
    """geometry.py as a module, or None when it is gone (mitcad-assembly
    retires it, and the comparison with it)."""
    if not path.is_file():
        return None
    spec = importlib.util.spec_from_file_location("spooder_assembly_geometry", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def inv(m):
    """The inverse of a rigid 4 x 4 transform."""
    r = [[m[j][i] for j in range(3)] for i in range(3)]
    t = [-sum(r[i][k] * m[k][3] for k in range(3)) for i in range(3)]
    return ((*r[0], t[0]), (*r[1], t[1]), (*r[2], t[2]), (0.0, 0.0, 0.0, 1.0))


def frame_matrix(g, origin, x, z):
    """The frame at `origin` with its z along `z` and its x along the part of
    `x` square to z (as geometry.frames reads a source frame)."""
    zz = g.unit(z)
    xx = g.unit(g.sub(x, g.scale(zz, g.dot(x, zz))))
    return g.mat(xx, g.cross(zz, xx), zz, tuple(float(c) for c in origin))


def namespace(g) -> dict:
    """What a table expression may name: geometry.py's public names, and
    `frame(origin, x, z)` and `inv(m)`."""
    ns = {k: v for k, v in vars(g).items() if not k.startswith("_")}
    ns["frame"] = lambda origin, x, z: frame_matrix(g, origin, x, z)
    ns["inv"] = inv
    return ns


ALLOWED_NODES = (ast.Expression, ast.Call, ast.Name, ast.Load, ast.Constant, ast.Tuple, ast.UnaryOp, ast.USub,
                 ast.UAdd, ast.BinOp, ast.Add, ast.Sub, ast.Mult, ast.Div, ast.Subscript, ast.Starred)


def evaluate(expression: str, ns: dict):
    """A table expression's value. Only calls, names from `ns`, numbers and
    texts, tuples, arithmetic and subscripts are allowed: no attributes, no
    builtins."""
    tree = ast.parse(expression, mode="eval")
    for node in ast.walk(tree):
        if not isinstance(node, ALLOWED_NODES):
            raise ValueError(f"{type(node).__name__} is not allowed")
        if isinstance(node, ast.Name) and node.id not in ns:
            raise ValueError(f"{node.id!r} is not a name of geometry.py")
    return eval(compile(tree, "<frame table>", "eval"), {"__builtins__": {}}, ns)  # noqa: S307 (checked AST)


def rigid_failure(m) -> str | None:
    try:
        rows = [[float(v) for v in row] for row in m]
    except (TypeError, ValueError):
        return "not a 4 x 4 transform"
    if len(rows) != 4 or any(len(r) != 4 for r in rows) or rows[3] != [0.0, 0.0, 0.0, 1.0]:
        return "not a 4 x 4 transform"
    cols = [[rows[i][j] for i in range(3)] for j in range(3)]
    for a in range(3):
        for b in range(3):
            d = sum(cols[a][k] * cols[b][k] for k in range(3))
            if abs(d - (1.0 if a == b else 0.0)) > RIGID_TOLERANCE:
                return "its rotation is not orthonormal"
    cx = [cols[0][1] * cols[1][2] - cols[0][2] * cols[1][1], cols[0][2] * cols[1][0] - cols[0][0] * cols[1][2],
          cols[0][0] * cols[1][1] - cols[0][1] * cols[1][0]]
    if sum(cx[k] * cols[2][k] for k in range(3)) < 0:
        return "it is a reflection, not a frame"
    return None


def expected_frames(rows: dict[tuple[str, str], FrameRow], g) -> tuple[dict, list[str]]:
    """Each row's frame from its geometry.py expression, by (part, frame)."""
    ns, out, failures = namespace(g), {}, []
    for key, row in rows.items():
        try:
            m = evaluate(row.expression, ns)
        except Exception as e:  # noqa: BLE001 (any error in the expression is reported)
            failures.append(f"{row.file}:{row.line}: {row.part}: frame {row.frame!r}: `{row.expression}`: {e}")
            continue
        why = rigid_failure(m)
        if why:
            failures.append(f"{row.file}:{row.line}: {row.part}: frame {row.frame!r}: `{row.expression}`: {why}")
            continue
        out[key] = m
    return out, failures


def required_frames(g, reference_parts) -> tuple[set[tuple[str, str]], list[str]]:
    """The frames geometry.py's placements require, by (part, frame): the
    placing frame of every reference part it places (and of Frame Top and
    Frame Bottom), Frame Top's `leg_N` and `coxa_cradle_N` for each pivot,
    and the cradles' receiving frames (`CRADLE_FRAMES`). Only parts named by
    a reference STL count."""
    names = set(reference_parts)
    placed = set(BODY_PARTS)
    for fn in PLACEMENT_GROUPS:
        placed |= set(getattr(g, fn)())
    required, failures = set(), []
    for part in sorted(placed & names):
        if part not in PLACING_FRAMES:
            failures.append(f"geometry.py places {part!r}, but no placing frame is named for it (PLACING_FRAMES)")
        else:
            required.add((part, PLACING_FRAMES[part]))
    if "Frame Top" in names:
        for n in range(len(g.PIVOTS)):
            required |= {("Frame Top", f"leg_{n}"), ("Frame Top", f"coxa_cradle_{n}")}
    required |= {key for key in CRADLE_FRAMES if key[0] in names}
    return required, failures


def completeness_failures(required, rows, built_parts) -> list[str]:
    """A required frame missing from the table, or on a part no group builds."""
    failures = []
    for part, frame in sorted(required):
        if (part, frame) not in rows:
            failures.append(f"{part}: frame {frame!r}, which geometry.py requires, is missing from the frame table")
        if part not in built_parts:
            failures.append(f"{part}: frame {frame!r}, which geometry.py requires, is on no built part (no group "
                            f"script builds {part!r})")
    return failures


# --------------------------------------------------------------------------- frames on a design


def result(answer):
    """An MCP answer's result (`{"document": ..., "result": ...}`) or the
    answer itself."""
    return answer.get("result") if isinstance(answer, dict) and "result" in answer else answer


def frames_by_part(design: str, answer, components: dict[str, str], single_part: str | None = None
                   ) -> tuple[dict[str, dict[str, dict]], list[str]]:
    """The `mount_frames` answer's frames by part and name. In a group design
    (asked with the root active), each frame's occurrence path names its
    part through `components` (occurrence uid -> part name); in a per-part
    design (`single_part`), every frame is the part's own."""
    out: dict[str, dict[str, dict]] = {}
    failures: list[str] = []
    ans = result(answer)
    if not isinstance(ans, dict) or not isinstance(ans.get("frames"), list):
        return out, [f"{design}: mount_frames gave no frames list"]
    if single_part is None and ans.get("component") not in (None, "C0"):
        failures.append(f"{design}: mount_frames was answered for component {ans.get('component')}, not the root, "
                        "so other parts' frames are not listed")
    for f in ans["frames"]:
        if not isinstance(f, dict):
            continue
        name, path = f.get("name"), str(f.get("path") or "")
        if single_part is not None:
            part = single_part if not path else None
            if part is None:
                failures.append(f"{design}: frame {name!r} belongs to a placed occurrence ({path}), not the part")
                continue
        else:
            part = components.get(path.split("/")[-1]) if path else None
            if part is None:
                failures.append(f"{design}: frame {name!r} ({f.get('feature')}) is on no part"
                                + (f" (occurrence {path})" if path else " (the root's own)"))
                continue
        frames = out.setdefault(part, {})
        if name in frames:
            failures.append(f"{design}: part {part!r}: frame {name!r} is there twice")
            continue
        frames[name] = f
    return out, failures


def vector(v) -> tuple[float, float, float] | None:
    try:
        out = tuple(float(c) for c in v)
    except (TypeError, ValueError):
        return None
    return out if len(out) == 3 and all(math.isfinite(c) for c in out) else None


def frame_axes(f: dict) -> dict[str, tuple[float, float, float]] | None:
    fr = f.get("frame") if isinstance(f, dict) else None
    if not isinstance(fr, dict):
        return None
    out = {k: vector(fr.get(k)) for k in ("origin", "x_axis", "y_axis", "z_axis")}
    return None if any(v is None for v in out.values()) else out


def distance(a, b) -> float:
    return math.sqrt(sum((p - q) ** 2 for p, q in zip(a, b)))


def deviation_failure(design: str, part: str, row: FrameRow, f: dict, m) -> str | None:
    """The frame's deviation from its expression, when beyond the tolerance."""
    axes = frame_axes(f)
    if axes is None:
        return f"{design}: part {part!r}: frame {row.frame!r}: mount_frames gave no origin and axes"
    want = {"origin": tuple(m[i][3] for i in range(3)), "x_axis": tuple(m[i][0] for i in range(3)),
            "y_axis": tuple(m[i][1] for i in range(3)), "z_axis": tuple(m[i][2] for i in range(3))}
    dev = {k: distance(axes[k], want[k]) for k in want}
    axis_dev = max(dev["x_axis"], dev["y_axis"], dev["z_axis"])
    if dev["origin"] <= ORIGIN_TOLERANCE and axis_dev <= AXIS_TOLERANCE:
        return None
    return (f"{design}: part {part!r}: frame {row.frame!r} deviates from `{row.expression}`: origin "
            f"{dev['origin']:.3g} mm (limit {ORIGIN_TOLERANCE:g}), x axis {dev['x_axis']:.3g}, y axis "
            f"{dev['y_axis']:.3g}, z axis {dev['z_axis']:.3g} (limit {AXIS_TOLERANCE:g})")


def referenced_features(definition) -> set[str]:
    """The feature uids a definition names, outside a sketch's own geometry."""
    found: set[str] = set()

    def visit(node, in_sketch: bool):
        if isinstance(node, dict):
            sketch = isinstance(node.get("type"), str) and normalise(node["type"]) == "sketch"
            for key, value in node.items():
                visit(value, in_sketch or (sketch and key in SKETCH_INTERNALS))
        elif isinstance(node, list):
            for value in node:
                visit(value, in_sketch)
        elif isinstance(node, str) and not in_sketch:
            found.update(FEATURE_UID.findall(node))

    visit(definition, False)
    return found


def fixed_frame_failures(design: str, part: str, name: str, uid: str, feature) -> list[str]:
    """A frame placed on a fixed reference: its own definition, or that of a
    sketch or construction feature its placement goes through. `feature`
    gives a feature's `feature` query answer by uid (None when unknown)."""
    failures, seen, todo = [], set(), [uid]
    while todo:
        f = todo.pop()
        if f in seen:
            continue
        seen.add(f)
        answer = result(feature(f))
        kind = normalise(answer["type"]) if isinstance(answer, dict) and isinstance(answer.get("type"), str) else ""
        placement = f == uid or kind in PLACEMENT_TYPES
        if not kind or (placement and not isinstance(answer.get("def"), dict)):
            # Unread (no answer, no type, or a placement without its
            # definition), a feature's fixed reference would go unseen.
            failures.append(f"{design}: part {part!r}: frame {name!r}: feature {f} "
                            + ("(the frame's own) " if f == uid else "(on its placement) ") + "could not be read")
            continue
        if not placement:
            continue  # a body's face follows the model
        definition = answer["def"]
        for why in fixed_reference_failures(definition, f):
            failures.append(f"{design}: part {part!r}: frame {name!r} is placed on a fixed reference: {why}")
        todo += sorted(referenced_features(definition) - seen)
    return failures


def hole_axis_failure(design: str, part: str, name: str, f: dict, edges_answer, radius: float) -> str | None:
    """The frame's origin on, and its z along, the axis of the nearest
    circular edge of the given radius."""
    axes = frame_axes(f)
    if axes is None:
        return f"{design}: part {part!r}: frame {name!r}: mount_frames gave no origin and axes"
    ans = result(edges_answer)
    edges = ans.get("edges") if isinstance(ans, dict) else ans
    best = None
    for e in edges or []:
        if not isinstance(e, dict) or e.get("curve") != "circle":
            continue
        try:
            r = float(e.get("radius"))
        except (TypeError, ValueError):
            continue
        c, a = vector(e.get("center")), vector(e.get("normal"))
        if abs(r - radius) > HOLE_RADIUS_TOLERANCE or c is None or a is None or math.hypot(*a) == 0:
            continue
        n = math.hypot(*a)
        a = tuple(v / n for v in a)
        d = tuple(o - p for o, p in zip(axes["origin"], c))
        along = sum(p * q for p, q in zip(d, a))
        off = math.hypot(*(p - along * q for p, q in zip(d, a)))
        # How far z leans off the axis's line, either sign: |z x a|, the
        # sideways part, which grows with the angle (1 - |z.a| grows with its
        # square, so 10^-9 on it would admit 4.5e-5 rad).
        z = axes["z_axis"]
        tilt = math.hypot(z[1] * a[2] - z[2] * a[1], z[2] * a[0] - z[0] * a[2], z[0] * a[1] - z[1] * a[0])
        if best is None or off < best[0]:
            best = (off, tilt, e.get("name"))
    if best is None:
        return f"{design}: part {part!r}: frame {name!r}: no circular edge of radius {radius:g} mm (its hole)"
    off, tilt, _ = best
    if off > ORIGIN_TOLERANCE or tilt > AXIS_TOLERANCE:
        return (f"{design}: part {part!r}: frame {name!r} is off its hole's axis (r {radius:g} mm): origin "
                f"{off:.3g} mm from the axis (limit {ORIGIN_TOLERANCE:g}), z axis |z x a| = {tilt:.3g} "
                f"(limit {AXIS_TOLERANCE:g})")
    return None


def part_frame_failures(design: str, part: str, found: dict[str, dict], rows: dict[tuple[str, str], FrameRow],
                        expected: dict, required, feature, edges) -> list[str]:
    """One part's frames against its table rows: every row's frame present,
    of the row's kind (the mount's `joint`), none on a fixed reference, each
    matching its expression, and no frame
    the table does not name; every frame geometry.py requires present.
    `feature(uid)` and `edges(radius)` read the design."""
    failures = []
    names = {f for p, f in rows if p == part}
    if not names:
        failures.append(f"{design}: part {part!r} has no row in the source README's frame table")
    for frame in sorted({f for p, f in required if p == part} - set(found)):
        failures.append(f"{design}: part {part!r}: frame {frame!r}, which geometry.py requires, is missing")
    for frame in sorted(names - set(found) - {f for p, f in required if p == part}):
        failures.append(f"{design}: part {part!r}: frame {frame!r} (in the frame table) is missing")
    for frame in sorted(set(found) - names):
        failures.append(f"{design}: part {part!r}: frame {frame!r} is not in the source README's frame table")
    for frame in sorted(names & set(found)):
        f = found[frame]
        kind, joint = rows[(part, frame)].kind, f.get("joint") or "rigid"  # MitCad's default is rigid
        if joint != kind:
            failures.append(f"{design}: part {part!r}: frame {frame!r} is a {joint} mount, but the frame table "
                            f"makes it {kind}")
        failures += fixed_frame_failures(design, part, frame, str(f.get("feature")), feature)
        if (part, frame) in expected:
            why = deviation_failure(design, part, rows[(part, frame)], f, expected[(part, frame)])
            if why:
                failures.append(why)
        if (part, frame) in HOLE_AXIS_FRAMES:
            radius = HOLE_AXIS_FRAMES[(part, frame)]
            why = hole_axis_failure(design, part, frame, f, edges(radius), radius)
            if why:
                failures.append(why)
    return failures


# --------------------------------------------------------------------------- materials


def visible(body: dict) -> bool:
    return body.get("visible", True) is not False


def bodies_by_part(answer, components: dict[str, str], single_part: str | None = None) -> dict[str, list[dict]]:
    """The visible bodies by part: in a group design by their `component`
    (component uid -> part name), in a per-part design all of them."""
    out: dict[str, list[dict]] = {}
    for b in result(answer) or []:
        if not isinstance(b, dict) or not visible(b):
            continue
        part = single_part if single_part is not None else components.get(str(b.get("component")))
        if part is not None:
            out.setdefault(part, []).append(b)
    return out


def material_failures(design: str, part: str, bodies: list[dict], materials, appearances) -> list[str]:
    """Each of the part's visible bodies made of its material (PETG Black or
    PETG Orange), with PETG's density and the material's colour."""
    want = expected_material(part)
    mats = {m.get("id"): m for m in result(materials) or [] if isinstance(m, dict)}
    apps = {a.get("id"): a for a in result(appearances) or [] if isinstance(a, dict)}
    if not bodies:
        return [f"{design}: part {part!r} has no visible body"]
    colour = hex_colour(BLACK_COLOUR if want == BLACK else ORANGE)
    failures = []
    for b in bodies:
        what = f"{design}: part {part!r}: body {b.get('name')!r} ({b.get('uid')})"
        mat_id = b.get("material")
        if not mat_id:
            failures.append(f"{what} has no material; it is {want}")
            continue
        m = mats.get(mat_id)
        if m is None:
            failures.append(f"{what}: material {mat_id!r} is not in the design's materials")
            continue
        if m.get("name") != want:
            failures.append(f"{what} is {m.get('name')!r}, not {want}")
            continue
        try:
            density = float(m.get("density"))
        except (TypeError, ValueError):
            density = math.nan
        if not abs(density - PETG_DENSITY) <= DENSITY_TOLERANCE:
            failures.append(f"{what}: {want} has density {m.get('density')} g/cm³, not {PETG_DENSITY}")
        app = m.get("appearance")
        base = vector(apps.get(app, {}).get("base_color"))
        if base is None:
            failures.append(f"{what}: {want}'s appearance {app!r} has no base colour")
        elif max(abs(p - q) for p, q in zip(base, colour)) > COLOUR_TOLERANCE:
            failures.append(f"{what}: {want} has colour {to_hex(base)}, not {to_hex(colour)}"
                            + (f" ({BLACK_APPEARANCE}'s)" if want == BLACK else ""))
        if b.get("appearance") not in (None, app):
            failures.append(f"{what} shows appearance {b.get('appearance')!r}, not its material's {app!r}")
    return failures


def to_hex(c) -> str:
    return "#" + "".join(f"{max(0, min(255, round(v * 255))):02x}" for v in c)

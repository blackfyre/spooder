# /// script
# requires-python = "==3.12.*"
# dependencies = [
#     "build123d==0.13.0",
# ]
# [tool.uv]
# exclude-newer = "2026-10-01T00:00:00Z"
# ///
"""Export Spooder's assembly as layered outlines for the assembly page.

    uv run --locked --quiet --script tools/assembly-page/extract.py   # -> build/assembly-page/geometry.json

Every part is read from the same files the FreeCAD assembly uses
(hardware/spooder-assembly/assembly.py) and placed by the same transforms
(hardware/spooder-assembly/geometry.py), so the page draws the checked
assembly, not a redrawing of it.

Each part is cut into layers along its print axis: the axis normal to most
of its flat faces. A layer runs between two heights where the part has flat
faces normal to that axis, and its outline is the part's section at the
layer's middle. Chamfers and rounds that run across a layer are drawn as the
section there. Each layer is cut into GRID cells, so that depth sorting has pieces
small enough to order (each edge marked as the outline's or as a cut
between cells), and holes too small to see into
(under HOLE_CUT across) are kept as circles to draw on the faces, not cut.

The electronics mount's boards and cable routes come from its layout
(hardware/spooder-electronics-mount/layout.py): each board's envelope as a
part, each route as its boxes and terminals.
"""

from __future__ import annotations

import json
import math
import sys
import time
from pathlib import Path

from build123d import GeomType, Mesher, Plane, Rectangle, import_step

ROOT = Path(__file__).resolve().parents[2]
ASSEMBLY = ROOT / "hardware/spooder-assembly"
MOUNT = ROOT / "hardware/spooder-electronics-mount"
STEP_DIR = ROOT / "hardware/parametric-reference-parts/aecert-hexapod-v1/step"
STL_DIR = ROOT / "hardware/aecert-hexapod-v1/stl"
SERVO_STEP = ROOT / "hardware/mg996r/MG996R.step"
OUT = ROOT / "build/assembly-page/geometry.json"

sys.path.insert(0, str(ASSEMBLY))
sys.path.insert(0, str(MOUNT))
import geometry as g  # noqa: E402

STEP_PARTS = ["Frame Top", "Frame Bottom", "Servo Mount", "Bearing Axle Mount", "Hubcap",
              "Coxa Horn Connector", "Coxa Horn Side", "Coxa Bearing Connector", "Coxa Bearing Side",
              "Femur Horn Side", "Femur Bearing Side", "Femur Support",
              "Foot Left", "Foot Right", "Foot Shaft", "Foot Tip"]
STL_PARTS = ["Tibia Left", "Tibia Right", "Tibia Support"]

LEVEL_MERGE = 0.9  # mm: flat faces closer than this along the axis make one level
LAYER_MIN = 0.3  # mm: thinner layers are dropped
HOLE_CUT = 2.5  # mm: inner outlines wider than this are cut (a post or a screw goes through them); smaller ones are drawn
SIMPLIFY = 0.08  # mm: outlines simplified to within this
GRID = 12.0  # mm: layers are cut into cells this size, for depth sorting
VOIDS = True  # draw the small holes
# Parts whose most-flat axis is not the one they read best in layers: the
# Servo Mount's ring stands along z, but its many small faces normal to x win;
# the feet lie flat against the tibia plates, their post standing along z.
AXIS = {"Servo Mount": "z", "Foot Left": "z", "Foot Right": "z"}
# Parts that pass through others (a servo through its plates' windows, the
# foot shaft through the feet) are cut finer, so no cell straddles the other part.
CELL = {"MG996R": 5.0, "Foot Shaft": 4.0, "Foot Tip": 4.0, "Servo Mount": 7.0,
        # Large plates that nothing passes through: coarser, to keep the page small.
        "Frame Top": 24.0, "Frame Bottom": 24.0, "mount/deck": 24.0, "mount/cover": 24.0, "mount/bumper": 24.0}

# The whole robot is drawn small: a coarser cut of every part for it.
FINE = dict(LEVEL_MERGE=LEVEL_MERGE, LAYER_MIN=LAYER_MIN, SIMPLIFY=SIMPLIFY, GRID=GRID, VOIDS=True)
COARSE = dict(LEVEL_MERGE=1.2, LAYER_MIN=1.2, SIMPLIFY=0.3, GRID=40.0, VOIDS=False)


MEDIUM_CELL = {"MG996R": 11.0, "Servo Mount": 13.0}


def detail(settings):
    globals().update(settings)


# --------------------------------------------------------------------------- axes

# (u, v, a) for each print axis, right-handed: u x v = a.
FRAMES = {"x": ((0, 1, 0), (0, 0, 1), (1, 0, 0)), "y": ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
          "z": ((1, 0, 0), (0, 1, 0), (0, 0, 1))}
AXIS_INDEX = {"x": 0, "y": 1, "z": 2}


def xyz(v):
    return (v.X, v.Y, v.Z)


def flat_levels(shape):
    """For each axis, the total area of flat faces normal to it and their heights."""
    area = {"x": 0.0, "y": 0.0, "z": 0.0}
    heights = {"x": [], "y": [], "z": []}
    for f in shape.faces():
        if f.geom_type != GeomType.PLANE:
            continue
        n = f.normal_at()
        comps = {"x": n.X, "y": n.Y, "z": n.Z}
        for k, c in comps.items():
            if abs(abs(c) - 1) < 1e-4:
                area[k] += f.area
                heights[k].append((xyz(f.center())[AXIS_INDEX[k]], f.area))
    return area, heights


def merged(levels):
    """Heights closer than LEVEL_MERGE merged, each to its largest face's height."""
    levels = sorted(levels)
    out = []
    for h, a in levels:
        if out and h - out[-1][2] < LEVEL_MERGE:
            if a > out[-1][1]:
                out[-1] = (h, a, out[-1][2])
            continue
        out.append((h, a, h))
    return [h for h, _, _ in out]


# --------------------------------------------------------------------------- outlines


def loop_points(wire, uvw, step=0.5):
    """A wire's points in the layer's (u, v) coordinates, in order, starting at
    its smallest point, so that the same outline always gives the same points
    whatever order OpenCascade hands its edges in."""
    u, v, _ = uvw
    edges = wire.order_edges() if hasattr(wire, "order_edges") else wire.edges()
    pts = []
    for k, e in enumerate(edges):
        n = max(2, int(e.length / step) + 1)
        seg = [e.position_at(i / (n - 1)) for i in range(n)]
        if pts:
            if (seg[0] - pts[-1]).length > (seg[-1] - pts[-1]).length:
                seg = seg[::-1]
        elif len(edges) > 1:
            ends = (edges[1].position_at(0), edges[1].position_at(1))
            if min((seg[0] - q).length for q in ends) < min((seg[-1] - q).length for q in ends):
                seg = seg[::-1]
        pts.extend(seg[:-1])
    flat = [(round(p.X * u[0] + p.Y * u[1] + p.Z * u[2], 4), round(p.X * v[0] + p.Y * v[1] + p.Z * v[2], 4)) for p in pts]
    if not flat:
        return flat
    start = min(range(len(flat)), key=lambda i: flat[i])
    return flat[start:] + flat[:start]


def simplified(pts, tol=None):
    tol = SIMPLIFY if tol is None else tol
    """Douglas-Peucker on a closed loop."""
    if len(pts) < 4:
        return pts

    def dp(seq):
        a, b = seq[0], seq[-1]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy) or 1e-12
        best, idx = -1.0, 0
        for i in range(1, len(seq) - 1):
            d = abs(dx * (seq[i][1] - a[1]) - dy * (seq[i][0] - a[0])) / L
            if d > best:
                best, idx = d, i
        if best <= tol:
            return [a, b]
        return dp(seq[: idx + 1])[:-1] + dp(seq[idx:])

    far = max(range(len(pts)), key=lambda i: math.dist(pts[0], pts[i]))
    out = dp(pts[: far + 1])[:-1] + dp(pts[far:] + [pts[0]])[:-1]
    return out


def area2(pts):
    return sum(pts[i][0] * pts[(i + 1) % len(pts)][1] - pts[(i + 1) % len(pts)][0] * pts[i][1] for i in range(len(pts))) / 2


def circle_fit(pts):
    cx = sum(p[0] for p in pts) / len(pts)
    cy = sum(p[1] for p in pts) / len(pts)
    rs = [math.dist(p, (cx, cy)) for p in pts]
    r = sum(rs) / len(rs)
    return (cx, cy, r, max(abs(x - r) for x in rs))


def rounded(pts):
    return [[round(x, 3), round(y, 3)] for x, y in pts]


def chunk_loops(face, uvw, cell):
    """The face's loops (outer CCW, holes CW) and, per edge, whether it is a
    cut along the cell's sides (drawn neither as an edge nor as a wall)."""
    u0, u1, v0, v1 = cell
    loops, cuts = [], []
    for k, w in enumerate([face.outer_wire()] + list(face.inner_wires())):
        pts = simplified(loop_points(w, uvw))
        if len(pts) < 3:
            continue
        ccw = area2(pts) > 0
        if (k == 0) != ccw:
            pts = pts[::-1]
        start = min(range(len(pts)), key=lambda i: pts[i])
        pts = pts[start:] + pts[:start]
        flags = []
        for i in range(len(pts)):
            a, b = pts[i], pts[(i + 1) % len(pts)]
            on = any(abs(a[j] - c) < 1e-3 and abs(b[j] - c) < 1e-3 for j, c in ((0, u0), (0, u1), (1, v0), (1, v1))
                     if c is not None)
            flags.append(on)
        loops.append(rounded(pts))
        cuts.append(flags)
    return loops, cuts


def layer_of(shape, axis, s0, s1, grid=None):
    from build123d import Face  # noqa: PLC0415

    u, v, a = FRAMES[axis]
    uvw = (u, v, a)
    GRID = grid or globals()["GRID"]
    s = (s0 + s1) / 2
    plane = Plane(origin=tuple(c * s for c in a), x_dir=u, z_dir=a)
    sec = shape.intersect(plane * Rectangle(6000, 6000))
    if sec is None:
        return None
    chunks, area = [], 0.0
    for face in sec.faces():
        cut, small = [], []
        for w in face.inner_wires():
            bb = w.bounding_box()
            (small if max(bb.size.X, bb.size.Y, bb.size.Z) < HOLE_CUT else cut).append(w)
        f = Face(face.outer_wire(), cut) if small else face
        area += f.area
        voids = []
        for w in (small if VOIDS else []):
            pts = loop_points(w, uvw, 0.3)
            cx, cy, r, err = circle_fit(pts)
            voids.append({"c": [round(cx, 3), round(cy, 3)], "r": round(r, 3)} if err < 0.12 * r + 0.05 else
                         {"c": [round(cx, 3), round(cy, 3)], "pts": rounded(simplified(pts, 0.05))})
        # Cut into grid cells, so that depth sorting has pieces to work with.
        pts = loop_points(f.outer_wire(), uvw, 2.0)
        us, vs = [p[0] for p in pts], [p[1] for p in pts]
        iu = range(math.floor(min(us) / GRID), math.floor(max(us) / GRID) + 1)
        iv = range(math.floor(min(vs) / GRID), math.floor(max(vs) / GRID) + 1)
        single = len(iu) == 1 and len(iv) == 1
        for i in iu:
            for j in iv:
                cell = (i * GRID, (i + 1) * GRID, j * GRID, (j + 1) * GRID)
                if single:
                    parts = [f]
                else:
                    cu, cv = (cell[0] + cell[1]) / 2, (cell[2] + cell[3]) / 2
                    origin = tuple(u[k] * cu + v[k] * cv + a[k] * s for k in range(3))
                    rect = Plane(origin=origin, x_dir=u, z_dir=a) * Rectangle(GRID, GRID)
                    got = f.intersect(rect)
                    parts = got.faces() if got is not None else []
                for part in parts:
                    if part.area < 0.05:
                        continue
                    loops, cuts = chunk_loops(part, uvw, cell if not single else (None, None, None, None))
                    if not loops:
                        continue
                    mine = [vd for vd in voids if cell[0] <= vd["c"][0] < cell[1] and cell[2] <= vd["c"][1] < cell[3]]
                    chunks.append({"loops": loops, "cuts": cuts, "voids": mine})
    if not chunks:
        return None
    for c in chunks:
        c["voids"].sort(key=lambda vd: tuple(vd["c"]))
    chunks.sort(key=lambda c: (min(p[0] for p in c["loops"][0]), min(p[1] for p in c["loops"][0]), len(c["loops"][0])))
    return {"s0": round(s0, 3), "s1": round(s1, 3), "area": round(area, 2), "chunks": chunks}


def layers_of(name, shape):
    area, heights = flat_levels(shape)
    axis = AXIS.get(name, max(area, key=area.get))
    bb = shape.bounding_box()
    lo, hi = xyz(bb.min)[AXIS_INDEX[axis]], xyz(bb.max)[AXIS_INDEX[axis]]
    levels = merged(heights[axis] + [(lo, 1e9), (hi, 1e9)])
    levels = [h for h in levels if lo - 1e-6 <= h <= hi + 1e-6]
    layers = []
    for s0, s1 in zip(levels, levels[1:]):
        if s1 - s0 < LAYER_MIN:
            continue
        layer = layer_of(shape, axis, s0, s1, CELL.get(name) if VOIDS else None)
        if layer:
            layers.append(layer)
    # Neighbouring layers with the same section merge into one.
    out = []
    for layer in layers:
        if out and abs(out[-1]["area"] - layer["area"]) < 1e-3 * max(1.0, layer["area"]) and \
                len(out[-1]["chunks"]) == len(layer["chunks"]) and abs(out[-1]["s1"] - layer["s0"]) < 1e-6:
            out[-1]["s1"] = layer["s1"]
            continue
        out.append(layer)
    chunks = sum(len(x["chunks"]) for x in out)
    print(f"  {name}: axis {axis}, {len(out)} layers, {chunks} chunks", file=sys.stderr)
    return {"axis": axis, "bbox": [list(xyz(bb.min)), list(xyz(bb.max))], "layers": out}


def matrix(m):
    return [[round(x, 6) for x in row] for row in m[:3]]


def location_matrix(loc):
    t = loc.wrapped.Transformation()
    return [[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]


def load_sources():
    """Every source part by the name the page uses, and the mount's layout."""
    import layout  # noqa: PLC0415 - the mount's own module

    sources = {}
    for label in STEP_PARTS:
        sources[label] = import_step(str(STEP_DIR / f"{label}.step"))
    for label in STL_PARTS:
        sources[label] = Mesher().read(str(STL_DIR / f"{label}.stl"))[0]
    sources["MG996R"] = import_step(str(SERVO_STEP))
    asm = layout.assembly()
    for p in asm.parts:
        sources[f"mount/{p.name}"] = import_step(str(MOUNT / "step" / f"{p.name}.step"))
    for h in asm.held:
        sources[f"held/{h.name}"] = h.shape
    return sources, asm


def main():
    started = time.time()
    sources, asm = load_sources()
    mount = [{"part": f"mount/{p.name}", "colour": p.colour,
              "placements": [matrix(g.IDENTITY)] + [location_matrix(loc) for loc in p.copies]} for p in asm.parts]
    held = [{"part": f"held/{h.name}", "name": h.name} for h in asm.held]

    parts, coarse = {}, {}
    detail(FINE)
    for name, shape in sources.items():
        parts[name] = layers_of(name, shape)
    detail(COARSE)
    for name, shape in sources.items():
        coarse[name] = layers_of(name, shape)
    # The body's six coxa servos and mounts: between the fine and the coarse cut.
    detail(FINE)
    medium = {}
    saved = dict(CELL)
    CELL.update(MEDIUM_CELL)
    for name in MEDIUM_CELL:
        medium[name] = layers_of(name, sources[name])
    CELL.clear()
    CELL.update(saved)

    pose = g.default_pose()
    legs = []
    for leg in range(6):
        world = g.leg_world(leg, *pose)
        legs.append({"leg": leg, "pivot": list(g.PIVOTS[leg]), "angle": g.leg_angle(leg),
                     "parts": [{"group": k.split("/")[0], "part": k.split("/")[1], "m": matrix(m)}
                               for k, m in world.items()]})
    routes = [{"name": r.name, "boxes": [list(b) for b in r.boxes], "cover_off": r.cover_off,
               "ends": [{"name": t.name, "held": t.held, "region": list(t.region), "side": list(t.side)}
                        for t in r.ends]} for r in asm.routes]
    screws = [{"name": s.name, "head": list(s.head), "axis": list(s.axis)} for s in asm.screws]
    data = {
        "source": "hardware/spooder-assembly/geometry.py, the parts' STEP and STL files, the mount's layout.py",
        "pose": {"coxa": pose[0], "femur": pose[1], "tibia": pose[2]},
        "constants": {"hip_x": g.HIP_X, "femur_length": g.FEMUR_LENGTH, "tibia_length": g.tibia_length(),
                      "stance_distance": g.STANCE_DISTANCE, "stance_z": g.STANCE_Z,
                      "frame_top_z": g.FRAME_TOP_Z},
        "parts": parts,
        "coarse": coarse,
        "medium": medium,
        "body": [{"part": "Frame Bottom", "m": matrix(g.IDENTITY)}, {"part": "Frame Top", "m": matrix(g.IDENTITY)}],
        "legs": legs,
        "mount": mount,
        "held": held,
        "routes": routes,
        "screws": screws,
        "fans": [{"name": f.name, "origin": list(f.origin), "outward": list(f.outward), "exhaust": f.exhaust,
                  "size": list(f.size)} for f in asm.fans],
    }
    OUT.parent.mkdir(parents=True, exist_ok=True)
    OUT.write_text(json.dumps(data, separators=(",", ":")))
    print(f"wrote {OUT.relative_to(ROOT)} ({OUT.stat().st_size // 1024} KB) in {time.time() - started:.0f} s",
          file=sys.stderr)


if __name__ == "__main__":
    main()

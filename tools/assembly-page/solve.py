# /// script
# requires-python = "==3.12.*"
# dependencies = [
#     "build123d==0.13.0",
# ]
# [tool.uv]
# exclude-newer = "2026-10-01T00:00:00Z"
# ///
"""Choose each part's way on, and check that no part passes through another,
on the exact CAD solids.

    uv run --locked --quiet --script tools/assembly-page/solve.py [figure ...] [--check]

With --check it keeps the moves in moves.json and only checks the explode.

Reads build/assembly-page/plan.json (node tools/assembly-page/build.mjs
--plan: each figure's steps and every part's placement) and writes
build/assembly-page/moves.json, every part's straight path home, for
build.mjs to draw.

Each part comes home along a straight line from its exploded place. It tries
its preferred direction first (its step's move, or its print axis pointing
away from the parts fitted before it), then its other axes and the world's,
and keeps the first along which it passes through nothing: at shares of the
path from 0 to 1, its common volume with every part already fitted, and with
the parts of its own step chosen before it (moving with it), is computed with
OpenCascade on the same solids the FreeCAD assembly places. A pair fails when
that volume grows beyond what the two share at rest by more than TOL: at rest
the CAD's own fits already overlap a little (the MG996R model is slightly
larger than the space its mounts leave, hardware/spooder-assembly/README.md),
and a part sliding out along its fit only shrinks that.

A part that leaves the same way as an earlier part whose path its own path
meets goes GAP further than it, so that exploded they stand apart.

Then the page's explode is checked the same way. live.js moves one step at a
time (a step leaves once the one after it is out, and comes back once the one
before it is home, snapped exactly), so every frame of it is one step in
flight with the earlier steps home and the later ones out. Where a step's
path runs into a later step's part, out, that part goes further out along
its way while its own way on stays clear.

A step's move is kept as it is when the step is fixed or the move is zero; a
step marked together moves each unit's parts (a leg's block) as one. Exits 1 if any part has no
clear way on or any explode frame has a crossing.
"""

from __future__ import annotations

import json
import sys
import time

from build123d import Location, Shape
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.gp import gp_Trsf

import extract  # the same sources and paths as the geometry export

PLAN = extract.ROOT / "build/assembly-page/plan.json"
MOVES = extract.ROOT / "build/assembly-page/moves.json"
TOL = 1.0  # mm³ a pair may overlap beyond its rest overlap (OpenCascade's noise on touching faces)
SHARES = (0.02, 0.05, 0.1, 0.15, 0.2, 0.3, 0.4, 0.5, 0.65, 0.8, 1.0)
DISTANCE = 55.0  # mm, a part's default way out
GAP = 30.0  # mm further a step goes than an earlier step it touches that leaves the same way
# (u, v, a) of each print axis, as extract.py's FRAMES.
FRAMES = {"x": ((0, 1, 0), (0, 0, 1), (1, 0, 0)), "y": ((0, 0, 1), (1, 0, 0), (0, 1, 0)),
          "z": ((1, 0, 0), (0, 1, 0), (0, 0, 1))}


def placed(shape, m):
    t = gp_Trsf()
    t.SetValues(*m[0], *m[1], *m[2])
    return Shape.cast(BRepBuilderAPI_Transform(shape.wrapped, t, True).Shape())


def unit(v):
    n = sum(x * x for x in v) ** 0.5
    return tuple(x / n for x in v)


def rotate(m, v):
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


class Figure:
    def __init__(self, name, plan, sources):
        self.name = name
        self.plan = plan
        self.order = plan["order"]
        self.parts = []
        for k, p in enumerate(plan["parts"]):
            shape = placed(sources[p["source"]], p["m"])
            bb = shape.bounding_box()
            name = f'{p["step"]}.{p["source"]}' + (f' (leg {p["unit"]})' if p.get("unit") is not None and len(plan["order"]) and plan.get("units") else "")
            self.parts.append({**p, "i": k, "name": name, "shape": shape,
                               "lo": (bb.min.X, bb.min.Y, bb.min.Z), "hi": (bb.max.X, bb.max.Y, bb.max.Z),
                               "centre": tuple((bb.min.X + bb.max.X, bb.min.Y + bb.max.Y, bb.min.Z + bb.max.Z)[i] / 2
                                               for i in range(3))})
        self.rest = {}

    @staticmethod
    def offset(p, share, move=None):
        return tuple(x * share for x in (move if move is not None else p["move"]))

    @staticmethod
    def near(a, oa, b, ob):
        return all(a["lo"][i] + oa[i] <= b["hi"][i] + ob[i] and b["lo"][i] + ob[i] <= a["hi"][i] + oa[i] for i in range(3))

    @staticmethod
    def touching(a, b, margin=1.0):
        return all(a["lo"][i] - margin <= b["hi"][i] and b["lo"][i] - margin <= a["hi"][i] for i in range(3))

    @staticmethod
    def common(a, oa, b, ob):
        sa = a["shape"] if not any(oa) else a["shape"].moved(Location(oa))
        sb = b["shape"] if not any(ob) else b["shape"].moved(Location(ob))
        try:
            v = sa & sb
            return v.volume if v else 0.0
        except Exception:  # noqa: BLE001 - an OpenCascade failure counts as a crossing, never as clear
            return float("inf")

    def rest_of(self, a, b):
        key = (min(a["i"], b["i"]), max(a["i"], b["i"]))
        if key not in self.rest:
            z = (0.0, 0.0, 0.0)
            self.rest[key] = self.common(a, z, b, z) if self.near(a, z, b, z) else 0.0
        return self.rest[key]

    def excess(self, a, oa, b, ob):
        """How far the pair's common volume exceeds its rest overlap, 0 if not."""
        if oa == ob or not self.near(a, oa, b, ob):
            return 0.0
        return max(0.0, self.common(a, oa, b, ob) - self.rest_of(a, b) - TOL)

    def path_excess(self, moving, fitted):
        """moving: [(part, move)]; the worst excess along their paths, and the pair."""
        worst, pair = 0.0, None
        for s in SHARES:
            for k, (a, ma) in enumerate(moving):
                oa = self.offset(a, s, ma)
                for b in fitted:
                    e = self.excess(a, oa, b, (0.0, 0.0, 0.0))
                    if e > worst:
                        worst, pair = e, (a["name"], b["name"], s)
                for b, mb in moving[:k]:
                    e = self.excess(a, oa, b, self.offset(b, s, mb))
                    if e > worst:
                        worst, pair = e, (a["name"], b["name"], s)
        return worst, pair

    def candidates(self, part, preferred):
        u, v, a = (unit(rotate(part["m"], d)) for d in FRAMES[part["axis"]])
        dirs = [preferred, a, tuple(-x for x in a), u, tuple(-x for x in u), v, tuple(-x for x in v),
                (0, 0, 1), (0, 0, -1), (1, 0, 0), (-1, 0, 0), (0, 1, 0), (0, -1, 0)]
        out = []
        for d in dirs:
            if d is None or not any(d):
                continue
            d = unit(d)
            if not any(sum(x * y for x, y in zip(d, o)) > 0.999 for o in out):
                out.append(d)
        return out

    def reach(self, parts, d, distance, fitted):
        """The distance along d that clears, by the gap, every earlier part
        leaving the same way whose path these parts' path meets: exploded,
        they stand apart, and in the explode the earlier part (which leaves
        later) never runs into them."""
        gap = self.plan.get("gap") or GAP

        def box(p, move):
            return (tuple(min(p["lo"][i], p["lo"][i] + move[i]) - 1.0 for i in range(3)),
                    tuple(max(p["hi"][i], p["hi"][i] + move[i]) + 1.0 for i in range(3)))

        need = distance
        for _ in range(6):
            grown = need
            for p in parts:
                lo, hi = box(p, tuple(x * need for x in d))
                for q in fitted:
                    if not q["move"]:
                        continue
                    along = sum(x * y for x, y in zip(d, q["move"]))
                    qlo, qhi = box(q, q["move"])
                    if along > 0 and all(lo[i] <= qhi[i] and qlo[i] <= hi[i] for i in range(3)):
                        grown = max(grown, along + gap)
            if grown == need:
                break
            need = grown
        return need

    def preferred(self, step, lead, fitted):
        if step["move"]:
            return unit(step["move"])
        anchor_parts = fitted or [p for p in self.parts if p["step"] == step["id"]]
        anchor = tuple(sum(p["centre"][i] for p in anchor_parts) / len(anchor_parts) for i in range(3))
        a = unit(rotate(lead["m"], FRAMES[lead["axis"]][2]))
        side = sum((lead["centre"][i] - anchor[i]) * a[i] for i in range(3))
        return a if abs(side) < 1 else tuple(x * (1 if side > 0 else -1) for x in a)

    def solve(self, log):
        failures = []
        fitted = []
        for step in self.plan["steps"]:
            here = [p for p in self.parts if p["step"] == step["id"]]
            distance = step["distance"] or (sum(x * x for x in step["move"]) ** 0.5 if step["move"] else DISTANCE)
            fixed = step["move"] is not None and (step["fixed"] or not any(step["move"]))
            moving = []
            if fixed:
                for p in here:
                    p["move"] = p["move"] or step["move"]
                moving = [(p, p["move"]) for p in here]
                worst, pair = self.path_excess(moving, fitted)
                if worst > 0:
                    failures.append((step["id"], "the step", worst, pair))
            elif step["together"] and not any(p["move"] for p in here):
                # One way on for each unit (a leg's block), all its parts as one.
                for unit in sorted({p.get("unit", 0) for p in here}):
                    group = [p for p in here if p.get("unit", 0) == unit]
                    best = None
                    for d in self.candidates(group[0], self.preferred(step, group[0], fitted)):
                        move = tuple(x * self.reach(group, d, distance, fitted) for x in d)
                        worst, pair = self.path_excess(moving + [(p, move) for p in group], fitted)
                        if best is None or worst < best[0]:
                            best = (worst, move, pair)
                        if worst == 0:
                            break
                    for p in group:
                        p["move"] = best[1]
                    moving += [(p, best[1]) for p in group]
                    if best[0] > 0:
                        failures.append((step["id"], f"unit {unit}", best[0], best[2]))
            else:
                for p in sorted(here, key=lambda q: q["move"] is None):  # given moves first: the others see them
                    if p["move"] is None:
                        best = None
                        for d in self.candidates(p, self.preferred(step, p, fitted)):
                            move = tuple(x * self.reach([p], d, distance, fitted) for x in d)
                            worst, pair = self.path_excess(moving + [(p, move)], fitted)
                            if best is None or worst < best[0]:
                                best = (worst, move, pair)
                            if worst == 0:
                                break
                        p["move"] = best[1]
                        if best[0] > 0:
                            failures.append((step["id"], p["source"], best[0], best[2]))
                    moving.append((p, p["move"]))
            fitted += here
            log(f"  {self.name}: {step['id']} placed")
        return failures

    def explode(self):
        """The page's explode, step by step: live.js moves one step at a time
        (each starts once the one before it has arrived, snapped exactly), so
        every frame is one step in flight with the earlier steps home and the
        later ones out. Returns {(moving part, other part): (excess, step,
        the other part)}."""
        found = {}
        index = {sid: k for k, sid in enumerate(self.order)}
        for k, sid in enumerate(self.order):
            movers = [p for p in self.parts if p["step"] == sid]
            others = [(q, self.offset(q, 0.0 if index[q["step"]] < k else 1.0)) for q in self.parts if q["step"] != sid]
            for s in SHARES:
                for a in movers:
                    oa = self.offset(a, s)
                    for b, ob in others:
                        e = self.excess(a, oa, b, ob)
                        if e > 0:
                            key = (a["name"], b["name"])
                            if e > found.get(key, (0.0,))[0]:
                                found[key] = (e, sid, b)
        return found

    def spread(self, log, rounds=8):
        """Where a step's path runs into a later step's part out in the
        explode, that later part's unit goes further out along its way, as long
        as its own way on stays clear."""
        for _ in range(rounds):
            found = self.explode()
            later = {}
            for (a, b), (e, sid, other) in found.items():
                if self.order.index(other["step"]) > self.order.index(sid):
                    later[(other["step"], other.get("unit", 0), tuple(other["move"]))] = other
            if not later:
                return found
            for (step, unit, move), other in later.items():
                group = [p for p in self.parts if p["step"] == step and p.get("unit", 0) == unit and tuple(p["move"]) == move]
                length = sum(x * x for x in move) ** 0.5
                if length == 0:
                    continue
                bigger = tuple(x * (length + 20.0) / length for x in move)
                fitted = [p for p in self.parts if self.order.index(p["step"]) < self.order.index(step)]
                worst, _ = self.path_excess([(p, bigger) for p in group], fitted)
                if worst == 0:
                    for p in group:
                        p["move"] = bigger
        return self.explode()


def main():
    if not PLAN.is_file():
        sys.exit("build/assembly-page/plan.json is missing: run node tools/assembly-page/build.mjs --plan")
    plan = json.loads(PLAN.read_text())
    check = "--check" in sys.argv
    only = [a for a in sys.argv[1:] if not a.startswith("--")]
    sources, _ = extract.load_sources()
    moves = json.loads(MOVES.read_text()) if MOVES.is_file() else {}
    failed = 0
    for name, fig in plan.items():
        if only and name not in only:
            continue
        t = time.time()
        f = Figure(name, fig, sources)
        if check:
            for p, m in zip(f.parts, moves[name]["moves"]):
                p["move"] = tuple(m)
            failures = []
        else:
            failures = f.solve(lambda m: None)
        for step, what, worst, pair in failures:
            print(f"  {name}: {step} {what}: no clear way on, {worst:.2f} mm³ beyond rest ({pair[0]} × {pair[1]} at share {pair[2]})")
        boom = f.explode() if check else f.spread(lambda m: None)
        for (a, b), (e, sid, _) in sorted(boom.items(), key=lambda x: -x[1][0]):
            print(f"  {name}: explode: {a}, moving, × {b}, {e:.2f} mm³ beyond rest")
        failed += len(failures) + len(boom)
        moves[name] = {"moves": [list(p["move"]) for p in f.parts]}
        print(f"{name}: {len(failures)} without a clear way on, {len(boom)} crossings in the explode ({time.time() - t:.0f} s)")
    MOVES.write_text(json.dumps(moves))
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()

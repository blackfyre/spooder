"""The README comparisons of a built design: figures a source README states
about its parts, measured on the live built design (design.md, "The coxa
comparison is measured on the live built design", under "Assumptions of
task group 4").

Every function here works on answers already read (the `faces` query with
`geometry: true` of each compared part's body), so the tests run them on
recorded answers; build.py asks MitCad's headless MCP server, on the group
design it has just built.

The coxa comparison (`aecert-hexapod-v1`, the coxa group). The source
README's table under `COXA_TABLE_HEADER` gives, per coxa part, each value of
the coxa link geometry that `hardware/aecert-hexapod-v1/README.md` records:
the recorded figure, the model's, and `disagrees` where they differ by more
than `DISAGREEMENT`. Each model figure must be within `MATCH` of the value
measured on the built design; each recorded figure must be the record's
(`COXA_RECORDED`, held there by `COXA_RECORD_PHRASES`); and the mark must
stand exactly where the measured value and the model figure each differ
from the record by more than `DISAGREEMENT`. The source README's licence
line must state the author's awareness (`LICENCE_PHRASES`).

Each value is found from the body's faces, not from the script's
parameters: on a connector, the coxa axis is the vertical axis that most of
its vertical cylindrical faces share (the seat's and the hole's through its
floor), the insert hole's axis the level axis that most of its level
cylindrical faces share (the insert hole's and the ear clearances'), the
ring's faces the largest downward and upward planar faces; on a side plate,
the four screw holes are the vertical cylindrical faces of the smallest
radius among those that turn more than half way round their axis (a
window's rounded corners turn a quarter), the ears the two holes furthest apart, the outline the planar faces
at its ends and the ears' half discs.
"""

from __future__ import annotations

import itertools
import math

COXA_TABLE_HEADER = "| Value | Part | Recorded (mm) | Model (mm) | Disagreement |"
COXA_CONNECTORS = ("Coxa Horn Connector", "Coxa Bearing Connector")
COXA_SIDES = ("Coxa Horn Side", "Coxa Bearing Side")
COXA_PARTS = COXA_CONNECTORS + COXA_SIDES

# The coxa link geometry as recorded. Source: hardware/aecert-hexapod-v1/
# README.md, "The coxa link is two vertical side plates (68.25 × 48 mm) ...
# their own 28.5 mm hole pair, ... ears 30.10 mm either side of that pair's
# middle ... Each tongue's insert hole lies at its ring's mid-height (4.025 mm
# from either face of the 8.05 mm ring), 21.5 mm from the coxa axis".
CONNECTOR_RECORDED = {"Insert hole from the coxa axis": 21.5, "Ring height": 8.05,
                      "Insert hole above the underside": 4.025}
SIDE_RECORDED = {"Each ear from the hole pair's middle": 30.10, "Hole pair spacing": 28.5,
                 "Side plate length": 68.25, "Side plate width": 48.0}
COXA_RECORDED = {**CONNECTOR_RECORDED, **SIDE_RECORDED}
# The phrases that hold them there, so that a reworded record fails too.
COXA_RECORD_PHRASES = ("21.5 mm from the coxa axis", "8.05 mm ring", "4.025 mm from either face",
                       "ears 30.10 mm either side", "28.5 mm hole pair", "(68.25 × 48 mm)")
LICENCE_PREFIX = "- Licence: "
LICENCE_PHRASES = ("upstream states no licence", "the author knows about Spooder's derived models",
                   "has raised no concerns", "informal", "grants no licence")
MATCH = 0.01  # mm: a measured value against the table's model figure
DISAGREEMENT = 0.05  # mm: the model against the record
MARKER = "`disagrees`"
# Faces are level, vertical, parallel or on one axis within these.
DIRECTION_TOLERANCE = 1e-9
POSITION_TOLERANCE = 1e-6


class Unmeasurable(Exception):
    """A body whose faces do not hold the value (a missing face)."""


def _vec(v) -> tuple[float, ...]:
    return tuple(float(c) for c in v)


def _dot(a, b) -> float:
    return sum(p * q for p, q in zip(a, b))


def _sub(a, b) -> tuple[float, ...]:
    return tuple(p - q for p, q in zip(a, b))


def _unit(a) -> tuple[float, ...]:
    n = math.sqrt(_dot(a, a))
    if n == 0:
        raise Unmeasurable("a zero direction")
    return tuple(c / n for c in a)


def _cross(a, b) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def face_list(answer) -> list[dict]:
    """The faces of a `faces` answer (a list, or `{"faces": [...]}`, either
    perhaps wrapped in `{"result": ...}`)."""
    if isinstance(answer, dict) and "result" in answer:
        answer = answer["result"]
    if isinstance(answer, dict):
        answer = answer.get("faces")
    return [f for f in answer or [] if isinstance(f, dict)]


def cylinders(faces, vertical: bool) -> list[tuple[tuple, tuple, float]]:
    """The cylindrical faces with a vertical (or level) axis, as (point on
    the axis, direction, radius)."""
    out = []
    for f in faces:
        if f.get("surface") != "cylinder" or f.get("axis") is None or f.get("origin") is None:
            continue
        axis = _unit(_vec(f["axis"]))
        if (abs(abs(axis[2]) - 1) < DIRECTION_TOLERANCE) if vertical else (abs(axis[2]) < DIRECTION_TOLERANCE):
            out.append((_vec(f["origin"]), axis, float(f["radius"])))
    return out


def planes(faces, normal) -> list[tuple[tuple, float]]:
    """The planar faces whose outward normal is `normal`, as (point on the
    plane, area)."""
    out = []
    for f in faces:
        if f.get("surface") != "plane" or f.get("normal") is None or f.get("origin") is None:
            continue
        n = _unit(_vec(f["normal"]))
        if all(abs(p - q) < DIRECTION_TOLERANCE for p, q in zip(n, normal)):
            out.append((_vec(f["origin"]), float(f.get("area") or 0.0)))
    return out


def _same_line(a, b) -> bool:
    """Two (point, direction, radius) cylinders on one axis."""
    (p, d, _), (q, e, _) = a, b
    if abs(abs(_dot(d, e)) - 1) > DIRECTION_TOLERANCE:
        return False
    off = _sub(q, p)
    rest = _sub(off, tuple(_dot(off, d) * c for c in d))
    return math.sqrt(_dot(rest, rest)) < POSITION_TOLERANCE


def _shared_axis(cyls) -> tuple[tuple, tuple]:
    """The axis most of `cyls` lie on (point, direction)."""
    if not cyls:
        raise Unmeasurable("no cylindrical face")
    best = max(cyls, key=lambda c: (sum(_same_line(c, o) for o in cyls), c[2]))
    return best[0], best[1]


def _largest_plane(faces, normal) -> tuple:
    found = planes(faces, normal)
    if not found:
        raise Unmeasurable(f"no planar face facing {normal}")
    return max(found, key=lambda p: p[1])[0]


def connector_values(faces) -> dict[str, list[float]]:
    """A coxa connector's compared values from its body's faces."""
    axis_p, axis_d = _shared_axis(cylinders(faces, vertical=True))
    hole_p, hole_d = _shared_axis(cylinders(faces, vertical=False))
    under = _largest_plane(faces, (0.0, 0.0, -1.0))[2]
    top = _largest_plane(faces, (0.0, 0.0, 1.0))[2]
    n = _cross(axis_d, hole_d)
    if math.sqrt(_dot(n, n)) < DIRECTION_TOLERANCE:
        raise Unmeasurable("the insert hole's axis is parallel to the coxa axis")
    return {"Insert hole from the coxa axis": [abs(_dot(_sub(hole_p, axis_p), _unit(n)))],
            "Ring height": [top - under],
            "Insert hole above the underside": [hole_p[2] - under]}


def side_values(faces) -> dict[str, list[float]]:
    """A coxa side plate's compared values from its body's faces."""
    vertical = cylinders(faces, vertical=True)
    thickness = _largest_plane(faces, (0.0, 0.0, 1.0))[2] - _largest_plane(faces, (0.0, 0.0, -1.0))[2]
    # A hole's face turns more than half way round its axis over the plate's
    # thickness; a rounded corner's turns a quarter.
    areas = {}
    for f in faces:
        if f.get("surface") == "cylinder" and f.get("origin") is not None:
            areas.setdefault((_vec(f["origin"]), float(f["radius"])), float(f.get("area") or 0.0))
    holes = [c for c in vertical if areas.get((c[0], c[2]), 0.0) > math.pi * c[2] * thickness]
    if not holes:
        raise Unmeasurable("no vertical hole")
    smallest = min(r for _, _, r in holes)
    centres: list[tuple[float, float]] = []
    for p, _, r in holes:
        c = (p[0], p[1])
        if abs(r - smallest) < POSITION_TOLERANCE and all(math.dist(c, o) > POSITION_TOLERANCE for o in centres):
            centres.append(c)
    if len(centres) != 4:
        raise Unmeasurable(f"{len(centres)} screw holes of the smallest radius, not 4")
    ears = max(itertools.combinations(centres, 2), key=lambda e: math.dist(*e))
    pair = [c for c in centres if c not in ears]
    middle = ((pair[0][0] + pair[1][0]) / 2, (pair[0][1] + pair[1][1]) / 2)
    u2 = _unit(_sub(ears[1], ears[0]))
    v2 = _unit(_sub(((ears[0][0] + ears[1][0]) / 2, (ears[0][1] + ears[1][1]) / 2), middle))
    u, v = (u2[0], u2[1], 0.0), (v2[0], v2[1], 0.0)
    ends = [_dot(p, u) for p, _ in planes(faces, u) + planes(faces, tuple(-c for c in u))]
    if len(ends) < 2:
        raise Unmeasurable("no end faces")
    discs = [(p, r) for p, _, r in vertical if r > smallest + POSITION_TOLERANCE
             and any(math.dist((p[0], p[1]), e) < POSITION_TOLERANCE for e in ears)]
    near = [_dot(p, v) for p, _ in planes(faces, tuple(-c for c in v))]
    if not discs or not near:
        raise Unmeasurable("no ear disc or no edge facing away from the ears")
    far = max(_dot((p[0], p[1], 0.0), v) + r for p, r in discs)
    return {"Each ear from the hole pair's middle": [abs(_dot(_sub((*e, 0.0), (*middle, 0.0)), u)) for e in ears],
            "Hole pair spacing": [math.dist(*pair)],
            "Side plate length": [max(ends) - min(ends)],
            "Side plate width": [far - min(near)]}


def coxa_values(part: str, faces) -> dict[str, list[float]]:
    faces = face_list(faces)
    return connector_values(faces) if part in COXA_CONNECTORS else side_values(faces)


def coxa_table(text: str, label: str) -> tuple[dict[tuple[str, str], tuple[float, float, str]], list[str]]:
    """The source README's coxa comparison: (value, part) -> (recorded,
    model, disagreement cell), and what is wrong with the table."""
    lines = text.splitlines()
    if COXA_TABLE_HEADER not in lines:
        return {}, [f"{label}: no coxa comparison table ({COXA_TABLE_HEADER})"]
    start = lines.index(COXA_TABLE_HEADER) + 2
    rows, failures = {}, []
    for n, line in enumerate(itertools.takewhile(lambda ln: ln.startswith("| "), lines[start:]), start + 1):
        cells = [c.strip() for c in line.strip().strip("|").split("|")]
        try:
            recorded, model = float(cells[2]), float(cells[3])
            row = (recorded, model, cells[4])
        except (IndexError, ValueError):
            failures.append(f"{label}:{n}: a coxa comparison row is not value | part | recorded | model | mark")
            continue
        if not (math.isfinite(recorded) and math.isfinite(model)):
            failures.append(f"{label}:{n}: a coxa comparison row's figures are not finite numbers")
        elif (cells[0], cells[1]) in rows:
            failures.append(f"{label}:{n}: the coxa comparison has a second row {cells[0]!r} for {cells[1]}")
        else:
            rows[(cells[0], cells[1])] = row
    return rows, failures


def coxa_failures(source_readme: str, record: str, measured: dict[str, dict[str, list[float]]],
                  label: str, record_label: str) -> list[str]:
    """The coxa comparison: the table against the values measured on the
    built design (`measured`, by part), the recorded column against the
    record, the disagreement marks, and the licence line."""
    table, failures = coxa_table(source_readme, label)
    expected = {(v, p) for p in COXA_CONNECTORS for v in CONNECTOR_RECORDED}
    expected |= {(v, p) for p in COXA_SIDES for v in SIDE_RECORDED}
    for key in sorted(expected - set(table)):
        failures.append(f"{label}: the coxa comparison has no row {key[0]!r} for {key[1]}")
    for key in sorted(set(table) - expected):
        failures.append(f"{label}: the coxa comparison's row {key[0]!r} for {key[1]} is not a compared value")
    for phrase in COXA_RECORD_PHRASES:
        if phrase not in record:
            failures.append(f"{record_label}: the coxa link's record no longer says {phrase!r}; update "
                            "comparisons.py's recorded values")
    for (value, part), (recorded, model, cell) in sorted(table.items()):
        if (value, part) not in expected:
            continue
        what = f"{label}: {part}: {value}"
        if recorded != COXA_RECORDED[value]:
            failures.append(f"{what}: recorded {recorded}, the record says {COXA_RECORDED[value]}")
        if cell not in ("", MARKER):
            failures.append(f"{what}: the disagreement cell is {cell!r}, not empty or {MARKER}")
        if (cell == MARKER) != (abs(model - recorded) > DISAGREEMENT):
            failures.append(f"{what} is {model} against {recorded} recorded; the mark is {cell!r}")
        got = measured.get(part, {}).get(value)
        if got is None:
            failures.append(f"{what}: not measured on the built design")
            continue
        for g in got:
            if abs(g - model) > MATCH:
                failures.append(f"{what} is {g:.3f} mm on the built design, {model} in the table")
            if (cell == MARKER) != (abs(g - recorded) > DISAGREEMENT):
                failures.append(f"{what} is {g:.3f} mm on the built design against {recorded} recorded; "
                                f"the mark is {cell!r}")
    licence = next((ln for ln in source_readme.splitlines() if ln.startswith(LICENCE_PREFIX)), "")
    for phrase in LICENCE_PHRASES:
        if phrase not in licence:
            failures.append(f"{label}: the licence line does not say {phrase!r}")
    return failures

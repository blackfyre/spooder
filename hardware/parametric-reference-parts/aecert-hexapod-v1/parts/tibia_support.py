"""Tibia Support: the spacer clamped between the two tibia plates.

Its plan follows the same outer and inner arc pairs and the same two bars
as the plates (`_tibia.py`).  The open cradle has a 5 mm floor, two locating
nubs and a side tunnel; the two plate screws pass through its rounded ends.
Coordinates are the STL's.
"""

import math

import _tibia
from build123d import Cylinder, Line, Plane, Polygon, Pos, chamfer, extrude, make_face

# The support's local (s, t) frame in this STL.  Source: circle fits to the
# two through holes, (179.0060, 190.5360) and (221.5190, 177.1350), against
# `_tibia.SUPPORT_HOLES`; t is reflected in the STL's y axis.
ORIGIN_X = 107.4806
ORIGIN_Y = 194.8464

# Source: horizontal faces at z 0 and 14.9.  The outside edges are inset
# 1 mm at z 0.5 and 14.4 by 45 degree chamfers.
HEIGHT = 14.9
EDGE_CHAMFER = 1.0

# Source: circle fits to the rounded ends of horizontal sections through
# the full-height shell.  The open cradle uses the r4 rounds shared with
# the plate's first pocket.
OUTER_CORNER_RADIUS = 7.0
CAVITY_CORNER_RADIUS = _tibia.CORNER_RADIUS

# Source: circle fits through z 0 to 14.9, centred as above.
SCREW_HOLE_RADIUS = 2.2

# Source: circle fits at z 0.5 to 4.5.  These blind pilot holes start at the
# cradle's top and leave a 0.5 mm floor in the underside.
PILOT_HOLE_RADIUS = 0.8
PILOT_HOLE_BOTTOM_Z = 0.5
PILOT_HOLE_DEPTH = 4.0
PILOT_HOLES = [(97.4024, 15.4394), (99.1204, 8.8604)]

# Between the lower cradle and the two upper nubs is one constant cap from
# z 4.5 to 5.0. Source: its boundary in horizontal sections through that
# interval, transformed into the support frame.  The polygon reaches into
# the shell's wall, where the union absorbs it; its part inside the cavity
# is 49.38 mm2 (49.323 mm2 in the STL's sections).
CAP_BOTTOM_Z = 4.5
CAP_HEIGHT = 0.5
CAP_POINTS = [
    (105.5884, 5.2334), (105.0854, 7.1614), (98.2154, 5.3684), (94.9064, 18.0434),
    (101.8734, 19.8624), (104.3994, 10.1864), (105.1134, 11.4064), (102.6304, 20.9184),
    (102.6304, 22.9184), (93.7584, 20.4554), (93.7584, 18.4554), (97.9764, 2.3254),
    (97.9764, 0.3254), (105.5884, 3.2334),
]

# The lower cradle is the part of the open pocket between two parallel
# faces.  Source: their planes in sections z 1 to 4.5, normal 14.626° in
# the support frame, at offsets 95.388 and 104.587 mm (the STL's vertices
# on them, z 0.9 to 4.6, at 95.3871 to 95.3885 and 104.5871 to 104.5879).  Its free bottom and
# bottom edge has a 1.0 mm 45° chamfer.
CRADLE_ANGLE = 14.626
CRADLE_MIN_OFFSET = 95.3880
# The other wall has two parallel sections joined by a short diagonal:
# source points B (105.1134, 11.4064) and C (104.3274, 10.0644) in the
# support frame, from sections z 1 to 4.5.
CRADLE_MAX_HIGH_OFFSET = 104.5874
CRADLE_MAX_LOW_OFFSET = 103.4880
CRADLE_TRANSITION_HIGH = -15.5053
CRADLE_TRANSITION_LOW = -16.6053
CRADLE_HEIGHT = 4.5
CRADLE_BOTTOM_CHAMFER = 1.0

# Above the cradle, two locating nubs remain against the pocket walls up to
# z 10.4.  Source: their vertices in the horizontal section at z 6; points
# are in the support frame, in boundary order.  The parts lying behind the
# pocket wall are intentionally included and disappear in the union.
NUB_BOTTOM_Z = 5.0
NUB_TOP_Z = 10.4
NUBS = [
    [(94.0834, 18.5394), (94.7324, 18.7094), (95.0994, 17.3064), (95.5504, 17.4234),
     (95.3584, 18.1614), (101.8734, 19.8624), (101.6714, 20.6354),
     (101.6714, 22.6354), (94.0834, 20.5394)],
    [(105.5884, 5.2344), (105.0854, 7.1614), (98.8434, 5.5324), (98.6474, 6.2804),
     (98.0204, 6.1174), (98.9204, 2.6674), (98.9204, 0.6674), (101.4394, 1.6054),
     (105.5884, 3.2344)],
]

# The side tunnel is a constant trapezoid normal to the 35° foot-end
# direction.  Source: its two vertical side planes and sloped floor/roof:
# at width offsets 53.6260 and 56.2262 mm its z spans are 4.8257..10.0743
# and 2.2257..12.6743 mm.  The floor and roof are 45° planes.
TUNNEL_ANGLE = 35.0
TUNNEL_WIDTH_MIN = 53.6260
TUNNEL_WIDTH_MAX = 56.2262
TUNNEL_MIN_Z = (4.8257, 2.2257)
TUNNEL_MAX_Z = (10.0743, 12.6743)
TUNNEL_START = 95.0
TUNNEL_LENGTH = 20.0


def place(shape):
    """Reflect local t to STL y, then translate into the STL coordinates."""
    return Pos(ORIGIN_X, ORIGIN_Y, 0) * shape.mirror(Plane.XZ)


def outer_plan():
    return _tibia.band(
        *_tibia.outer_circles(),
        (_tibia.FIRST_BAR_ANGLE, _tibia.SLOT_END_OFFSET),
        (_tibia.SECOND_BAR_ANGLE, _tibia.FIRST_POCKET_END_OFFSET + _tibia.BAR_WIDTH),
        OUTER_CORNER_RADIUS,
    )


def cavity_plan():
    return _tibia.band(
        *_tibia.inner_circles(),
        (_tibia.FIRST_BAR_ANGLE, _tibia.SLOT_END_OFFSET + _tibia.BAR_WIDTH),
        (_tibia.SECOND_BAR_ANGLE, _tibia.FIRST_POCKET_END_OFFSET),
        CAVITY_CORNER_RADIUS,
    )


def cradle_plan():
    """The strip of the pocket occupied by the lower cradle."""
    a = math.radians(CRADLE_ANGLE)
    n = (math.cos(a), math.sin(a))
    tangent = (-n[1], n[0])
    reach = 100.0
    def point(normal_offset, tangent_offset):
        return (normal_offset * n[0] + tangent_offset * tangent[0],
                normal_offset * n[1] + tangent_offset * tangent[1])

    points = [point(CRADLE_MIN_OFFSET, -reach), point(CRADLE_MAX_LOW_OFFSET, -reach),
              point(CRADLE_MAX_LOW_OFFSET, CRADLE_TRANSITION_LOW),
              point(CRADLE_MAX_HIGH_OFFSET, CRADLE_TRANSITION_HIGH),
              point(CRADLE_MAX_HIGH_OFFSET, reach), point(CRADLE_MIN_OFFSET, reach)]
    return cavity_plan() & Polygon(*points, align=None)


def bottom_chamfer_edges(solid):
    """Bottom perimeter edges except the low wall and its transition,
    which the STL carries vertically to z 0."""
    a = math.radians(CRADLE_ANGLE)
    n = (math.cos(a), math.sin(a))
    edges = []
    for edge in _tibia.horizontal_edges(solid, 0):
        centre = edge.center()
        offset_at_centre = centre.X * n[0] + centre.Y * n[1]
        tangent_at_centre = centre.X * -n[1] + centre.Y * n[0]
        is_low_wall = abs(offset_at_centre - CRADLE_MAX_LOW_OFFSET) <= 1e-3
        is_transition = CRADLE_TRANSITION_LOW < tangent_at_centre < CRADLE_TRANSITION_HIGH
        if not (is_low_wall or is_transition):
            edges.append(edge)
    return edges


def tunnel():
    """The trapezoidal tunnel cutter, extruded through the curved wall."""
    a = math.radians(TUNNEL_ANGLE)
    axis = (math.cos(a), math.sin(a))
    width = (math.sin(a), -math.cos(a))

    def point(w, z):
        return (TUNNEL_START * axis[0] + w * width[0], TUNNEL_START * axis[1] + w * width[1], z)

    face = make_face([
        Line(point(TUNNEL_WIDTH_MIN, TUNNEL_MIN_Z[0]), point(TUNNEL_WIDTH_MAX, TUNNEL_MIN_Z[1])),
        Line(point(TUNNEL_WIDTH_MAX, TUNNEL_MIN_Z[1]), point(TUNNEL_WIDTH_MAX, TUNNEL_MAX_Z[1])),
        Line(point(TUNNEL_WIDTH_MAX, TUNNEL_MAX_Z[1]), point(TUNNEL_WIDTH_MIN, TUNNEL_MAX_Z[0])),
        Line(point(TUNNEL_WIDTH_MIN, TUNNEL_MAX_Z[0]), point(TUNNEL_WIDTH_MIN, TUNNEL_MIN_Z[0])),
    ])
    return extrude(face, TUNNEL_LENGTH, dir=(axis[0], axis[1], 0))


def build():
    body = extrude(outer_plan(), HEIGHT) - extrude(cavity_plan(), HEIGHT)
    body = chamfer(_tibia.horizontal_edges(body, HEIGHT), EDGE_CHAMFER)

    cradle = extrude(cradle_plan(), CRADLE_HEIGHT)
    body += cradle
    body += Pos(0, 0, CAP_BOTTOM_Z) * extrude(Polygon(*CAP_POINTS, align=None), CAP_HEIGHT)
    body = chamfer(bottom_chamfer_edges(body), CRADLE_BOTTOM_CHAMFER)

    for points in NUBS:
        body += Pos(0, 0, NUB_BOTTOM_Z) * extrude(Polygon(*points, align=None), NUB_TOP_Z - NUB_BOTTOM_Z)

    body -= tunnel()

    for point in _tibia.SUPPORT_HOLES:
        body -= Pos(*point, 0) * Cylinder(SCREW_HOLE_RADIUS, HEIGHT, align=_tibia.BOTTOM)
    for point in PILOT_HOLES:
        body -= Pos(*point, PILOT_HOLE_BOTTOM_Z) * Cylinder(PILOT_HOLE_RADIUS, PILOT_HOLE_DEPTH, align=_tibia.BOTTOM)
    return place(body)


PARTS = [
    {
        "name": "Tibia Support",
        "stl": "hardware/aecert-hexapod-v1/stl/Tibia Support.stl",
        "build": build,
    },
]

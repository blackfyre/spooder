"""The tibia plate that Tibia Left and Tibia Right share, and the plan
geometry Tibia Support follows.

Both plates are the same 8.2 mm plate in mirror image, each placed in its
own STL at its own angle; only the hole at the foot end differs (a
countersunk screw hole in Tibia Left, the insert hole in Tibia Right, each
built in its own file). The plate is modelled once here, in the plate's own
frame, and each side places it (`place`) from its measured origin and angle.

The plate's frame: the origin is midway between the Servo Mount's two screw
holes, s runs along the tibia from the Servo Mount towards the foot, and t
is s turned 90° anticlockwise as Tibia Right lies (seen from +z); Tibia Left
is its mirror image. z is the STLs' own: both plates lie at the same height.

At the knee end the plate is a fork round the Servo Mount: two arms as long
as the mount (57 mm) and as wide overall (37 mm), with the mount's r7 corners
outside and a 20 mm slot between them. From the mount on, the plate follows
two pairs of large arcs, each pair tangent to the arms' outer and inner
sides: the outer pair is the outline, the inner pair bounds the slot's end
and two pockets. Bars 8 mm wide, at angles across the plate, separate the
slot from the first pocket and the two pockets; the foot end is a straight
edge, with a wall 12 mm thick inside it. Every inside corner of the slot's
end, the pockets and the foot end is rounded r4. Every edge of the outline
and of the first pocket has a 1 mm chamfer, top and bottom; the second
pocket only underneath.

Dimensions are measured from `Tibia Left.stl` and `Tibia Right.stl` with
trimesh: horizontal sections at z -12 (line and circle fits to the section
loops, transformed into the plate's frame by each side's origin and angle),
profiles of the holes from their vertices, and the levels of the horizontal
faces. The two STLs agree on every value here to 0.005 mm or better.
"""

import math

from build123d import (Align, Axis, CenterArc, Cone, Cylinder, Line, Plane, Pos, Rot, ThreePointArc, chamfer,
                       extrude, fillet, make_face, revolve)

BOTTOM = (Align.CENTER, Align.CENTER, Align.MIN)

# Levels. Source: the downward face at z -16.021 and the upward face at
# z -7.821, the same in both STLs.
BOTTOM_Z = -16.0213
THICKNESS = 8.2
# 45° chamfers: the outline and the first pocket are 1 mm in at z -8.821 and
# -15.021 (sections at z -15.9 to -7.84), the second pocket underneath only.
EDGE_CHAMFER = 1.0

# The fork round the Servo Mount (sections at z -12): the arms run from
# s -28.5 to 28.5 (the mount's 57 mm length), their outer sides at t ±18.5
# (its 37 mm width) with r7 corners at the arms' ends, the slot between them
# 20 mm wide; the slot's sides run straight on to s 27.4.
MOUNT_LENGTH = 57.0
MOUNT_WIDTH = 37.0
MOUNT_CORNER_RADIUS = 7.0
SLOT_WIDTH = 20.0
SLOT_STRAIGHT_END = 27.4
# The Servo Mount's two screw holes, across the fork at s 0 (circle fits,
# z -15.9 to -7.9): radius 1.6, plain in Tibia Left, countersunk underneath
# in Tibia Right.
SERVO_HOLE_SPACING = 28.5
SCREW_RADIUS = 1.6

# The arcs, each tangent to an arm's side where the straight side ends and
# centred on the +t side (circle fits over each arc's vertices, to 0.001 mm):
# the outline's, from the arms' outer sides at s 28.5, and the inner pair,
# from the slot's sides at s 27.4.
OUTER_POSITIVE_RADIUS = 290.311  # tangent at t +18.5
OUTER_NEGATIVE_RADIUS = 196.612  # tangent at t -18.5
INNER_POSITIVE_RADIUS = 264.61  # tangent at t +10
INNER_NEGATIVE_RADIUS = 208.288  # tangent at t -10

# The straight edges across the plate, each as the angle of its normal from
# +s and its distance from the origin along that normal (line fits to the
# edges' end vertices): the slot's end at 66.70 and the first pocket's start
# 8 mm on (the first bar), the first pocket's end at 106.48 and the second
# pocket's start 8 mm on (the second bar), the foot end at 160.4625 and the
# second pocket's end 12 mm inside it.
FIRST_BAR_ANGLE = 12.815
SLOT_END_OFFSET = 66.70
SECOND_BAR_ANGLE = 25.626
FIRST_POCKET_END_OFFSET = 106.48
BAR_WIDTH = 8.0
FOOT_END_ANGLE = 35.0
FOOT_END_OFFSET = 160.4625
FOOT_WALL = 12.0
# The rounds at the slot's end, the pockets' corners and the foot end.
CORNER_RADIUS = 4.0

# The Tibia Support's two screw holes, on the bars' centre lines (circle
# fits): radius 1.6, each with a 45° countersink underneath to radius 2.75 at
# the bottom face (1.15 mm deep, the hole's vertices at z -16.021 and
# -14.871). The hole at the foot end, 6 mm inside the foot end, is countersunk
# the same in Tibia Left and is Tibia Right's insert hole.
SUPPORT_HOLES = [(71.5254, 4.3104), (114.0384, 17.7084)]
COUNTERSINK_RADIUS = 2.75
FOOT_HOLE = (161.1835, 39.1105)
# Beside it, 5.98 mm away along the foot end, a blind hole from the top face
# (vertex rings, z -12.821 to -7.821): radius 2.15, 5 mm deep, its floor
# rounded r1.15 into the wall (a flat r1 at the bottom); its mouth flares
# out along a circle of radius 1.435 centred 3.506 mm off the axis and
# 1.363 mm below the top face (a fit to the flare's vertex rings, to
# 0.018 mm), to radius 3.06 at the top face.
PEG_HOLE = (157.7552, 44.0068)
PEG_RADIUS = 2.15
PEG_DEPTH = 5.0
PEG_FLOOR_ROUND = 1.15
PEG_FLARE_RADIUS = 1.435
PEG_FLARE_CENTRE_R = 3.506
PEG_FLARE_CENTRE_DEPTH = 1.363


def top_z():
    return BOTTOM_Z + THICKNESS


def normal(angle):
    a = math.radians(angle)
    return math.cos(a), math.sin(a)


def line_circle(angle, offset, centre, radius):
    """Where the straight edge (normal at `angle`, `offset` from the origin)
    meets a circle centred on the +t side: the meet nearer the circle's
    bottom, where the plate is."""
    n = normal(angle)
    d = (-n[1], n[0])
    # The foot of the perpendicular from the centre, then along the line.
    k = offset - (n[0] * centre[0] + n[1] * centre[1])
    foot = (centre[0] + k * n[0], centre[1] + k * n[1])
    h = math.sqrt(radius * radius - k * k)
    p = (foot[0] + h * d[0], foot[1] + h * d[1])
    q = (foot[0] - h * d[0], foot[1] - h * d[1])
    return min(p, q, key=lambda v: v[1])


def arc(centre, radius, start, end):
    """The arc of a circle from point `start` to point `end`, the short way."""
    a0 = math.degrees(math.atan2(start[1] - centre[1], start[0] - centre[0]))
    a1 = math.degrees(math.atan2(end[1] - centre[1], end[0] - centre[0]))
    sweep = (a1 - a0 + 180.0) % 360.0 - 180.0
    return CenterArc(centre, radius, a0, sweep)


def corners_at(face, points, radius):
    """The face with its corners at `points` rounded to `radius`."""
    vertices = [v for v in face.vertices() if any(math.hypot(v.X - p[0], v.Y - p[1]) < 1e-6 for p in points)]
    return fillet(vertices, radius)


def band(positive, negative, start, end, radius):
    """The region between two circles centred on the +t side (outside
    `positive`, inside `negative`, each a (centre, radius)) and between two
    straight edges (`start` and `end`, each an (angle, offset), the region
    on the far side of `start` and the near side of `end`), its four corners
    rounded to `radius`."""
    corners = [line_circle(*start, *negative), line_circle(*end, *negative), line_circle(*end, *positive),
               line_circle(*start, *positive)]
    a, b, c, d = corners
    face = make_face([arc(*negative, a, b), Line(b, c), arc(*positive, c, d), Line(d, a)])
    return corners_at(face, corners, radius)


def outer_circles():
    """The outline's two arcs, as (centre, radius)."""
    s = MOUNT_LENGTH / 2
    w = MOUNT_WIDTH / 2
    return ((s, w + OUTER_POSITIVE_RADIUS), OUTER_POSITIVE_RADIUS), ((s, -w + OUTER_NEGATIVE_RADIUS),
                                                                      OUTER_NEGATIVE_RADIUS)


def inner_circles():
    """The inner pair of arcs, as (centre, radius)."""
    s = SLOT_STRAIGHT_END
    w = SLOT_WIDTH / 2
    return ((s, w + INNER_POSITIVE_RADIUS), INNER_POSITIVE_RADIUS), ((s, -w + INNER_NEGATIVE_RADIUS),
                                                                      INNER_NEGATIVE_RADIUS)


def outline():
    """The plate's outline with the slot, as a face in the plate's frame."""
    (cp, rp), (cn, rn) = outer_circles()
    (ip, irp), (inn, irn) = inner_circles()
    end, w, slot = MOUNT_LENGTH / 2, MOUNT_WIDTH / 2, SLOT_WIDTH / 2
    foot = (FOOT_END_ANGLE, FOOT_END_OFFSET)
    slot_end = (FIRST_BAR_ANGLE, SLOT_END_OFFSET)
    arm_neg, arm_pos = (-end, -w), (-end, w)
    foot_neg, foot_pos = line_circle(*foot, cn, rn), line_circle(*foot, cp, rp)
    slot_pos, slot_neg = line_circle(*slot_end, ip, irp), line_circle(*slot_end, inn, irn)
    edges = [
        Line(arm_neg, (end, -w)),
        arc(cn, rn, (end, -w), foot_neg),
        Line(foot_neg, foot_pos),
        arc(cp, rp, foot_pos, (end, w)),
        Line((end, w), arm_pos),
        Line(arm_pos, (-end, slot)),
        Line((-end, slot), (SLOT_STRAIGHT_END, slot)),
        arc(ip, irp, (SLOT_STRAIGHT_END, slot), slot_pos),
        Line(slot_pos, slot_neg),
        arc(inn, irn, slot_neg, (SLOT_STRAIGHT_END, -slot)),
        Line((SLOT_STRAIGHT_END, -slot), (-end, -slot)),
        Line((-end, -slot), arm_neg),
    ]
    face = make_face(edges)
    face = corners_at(face, [arm_neg, arm_pos], MOUNT_CORNER_RADIUS)
    return corners_at(face, [foot_neg, foot_pos, slot_pos, slot_neg], CORNER_RADIUS)


def pockets():
    """The two pockets, as faces in the plate's frame: the first between the
    bars, the second between the second bar and the foot end's wall."""
    positive, negative = inner_circles()
    first = band(positive, negative, (FIRST_BAR_ANGLE, SLOT_END_OFFSET + BAR_WIDTH),
                 (SECOND_BAR_ANGLE, FIRST_POCKET_END_OFFSET), CORNER_RADIUS)
    second = band(positive, negative, (SECOND_BAR_ANGLE, FIRST_POCKET_END_OFFSET + BAR_WIDTH),
                  (FOOT_END_ANGLE, FOOT_END_OFFSET - FOOT_WALL), CORNER_RADIUS)
    return first, second


def horizontal_edges(solid, z):
    return [e for e in solid.edges() if abs(e.center().Z - z) < 1e-6 and e.bounding_box().size.Z < 1e-6]


def countersunk_hole(point):
    """A screw hole through the plate, countersunk underneath."""
    x, y = point
    sink = COUNTERSINK_RADIUS - SCREW_RADIUS
    return (Pos(x, y, BOTTOM_Z) * Cylinder(SCREW_RADIUS, THICKNESS, align=BOTTOM)
            + Pos(x, y, BOTTOM_Z) * Cone(COUNTERSINK_RADIUS, SCREW_RADIUS, sink, align=BOTTOM))


def peg_hole():
    """The blind hole beside the foot hole, as a solid of revolution."""
    x, y = PEG_HOLE
    top = top_z()
    floor = top - PEG_DEPTH
    r, k = PEG_RADIUS, PEG_FLOOR_ROUND
    fr, fc, fd = PEG_FLARE_RADIUS, PEG_FLARE_CENTRE_R, PEG_FLARE_CENTRE_DEPTH
    centre_z = top - fd
    # The flare leaves the bore where its circle crosses r = PEG_RADIUS, and
    # meets the top face where it crosses z = top.
    meet_z = centre_z + math.sqrt(fr * fr - (fc - r) ** 2)
    top_r = fc - math.sqrt(fr * fr - fd * fd)
    mid = math.radians((math.degrees(math.atan2(meet_z - centre_z, r - fc))
                        + math.degrees(math.atan2(top - centre_z, top_r - fc))) / 2)
    pts = {
        "axis_floor": (0, 0, floor), "floor": (r - k, 0, floor),
        "wall": (r, 0, floor + k), "meet": (r, 0, meet_z), "rim": (top_r, 0, top),
        "above": (top_r, 0, top + 1.0), "axis_top": (0, 0, top + 1.0),
    }
    q = math.radians(-45.0)  # the floor round's midpoint
    profile = make_face([
        Line(pts["axis_floor"], pts["floor"]),
        ThreePointArc(pts["floor"], (r - k + k * math.cos(q), 0, floor + k + k * math.sin(q)), pts["wall"]),
        Line(pts["wall"], pts["meet"]),
        ThreePointArc(pts["meet"], (fc + fr * math.cos(mid), 0, centre_z + fr * math.sin(mid)), pts["rim"]),
        Line(pts["rim"], pts["above"]),
        Line(pts["above"], pts["axis_top"]),
        Line(pts["axis_top"], pts["axis_floor"]),
    ])
    return Pos(x, y, 0) * revolve(profile, Axis.Z)


def servo_holes():
    """The centres of the Servo Mount's two screw holes."""
    half = SERVO_HOLE_SPACING / 2
    return [(0.0, -half), (0.0, half)]


def plate(countersunk_servo_holes):
    """The plate in its own frame, without the hole at the foot end; the
    Servo Mount's screw holes plain or countersunk underneath."""
    top = top_z()
    body = Pos(0, 0, BOTTOM_Z) * extrude(outline(), THICKNESS)
    first, second = pockets()
    body -= Pos(0, 0, BOTTOM_Z) * extrude(first, THICKNESS)
    body = chamfer(horizontal_edges(body, BOTTOM_Z) + horizontal_edges(body, top), EDGE_CHAMFER)
    # The second pocket is chamfered underneath only.
    before = {tuple(round(c, 6) for c in e.center()) for e in horizontal_edges(body, BOTTOM_Z)}
    body -= Pos(0, 0, BOTTOM_Z) * extrude(second, THICKNESS)
    new = [e for e in horizontal_edges(body, BOTTOM_Z) if tuple(round(c, 6) for c in e.center()) not in before]
    body = chamfer(new, EDGE_CHAMFER)

    for x, y in servo_holes():
        if countersunk_servo_holes:
            body -= countersunk_hole((x, y))
        else:
            body -= Pos(x, y, BOTTOM_Z) * Cylinder(SCREW_RADIUS, THICKNESS, align=BOTTOM)
    for point in SUPPORT_HOLES:
        body -= countersunk_hole(point)
    body -= peg_hole()
    return body


def place(shape, origin, angle, mirrored):
    """A shape in the plate's frame, placed in a side's STL: mirrored in the
    s axis for Tibia Left, turned so that s points along `angle` (degrees
    from +x) and moved to `origin`."""
    if mirrored:
        shape = shape.mirror(Plane.XZ)
    return Pos(origin[0], origin[1], 0) * Rot(0, 0, angle) * shape

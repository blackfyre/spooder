"""Where every part of Spooder sits: the assembly's geometry, in plain Python.

No dependencies, so the same module runs under FreeCADCmd (assembly.py) and
in the unit tests (test_geometry.py). It holds:

- the 4 x 4 rigid transforms (`Mat`) and the helpers that build them;
- each part's placement from its source file's own coordinates (the STL's or
  STEP's) into the frame of the group it moves with, from the features it
  mates by (hole axes, faces), measured on the parts (the constants below,
  each with its source);
- the robot's tree: the body, and per leg the fixed coxa servo, the coxa
  link, the femur and the tibia, each group turning about its joint;
- the default pose, solved from the parts' own link lengths.

Frames. The body frame is the frame STLs' (x right, y forward, z up, the
coxa pivots at z 0: `core/movement/body_geometry.h`). A leg's frame L has its
origin at the coxa pivot, x outward along the leg, z up, y = z x x. Every
servo has a cradle frame C: the origin on the shaft's axis in the mid-plane
of its Servo Mount's ring, z along the shaft (out of the horn), x from the
shaft towards the middle of the mount's 28.5 mm screw pair, y = z x x.

The assembly reading follows `hardware/aecert-hexapod-v1/BOM.md` ("How the
parts go together") and `hardware/aecert-hexapod-v1/README.md`; what it adds
for the femur and the tibia is in this folder's README ("Assembly reading").
"""

from __future__ import annotations

import math

Vec = tuple[float, float, float]
Mat = tuple[tuple[float, float, float, float], ...]

# --------------------------------------------------------------------------- transforms

IDENTITY: Mat = ((1.0, 0.0, 0.0, 0.0), (0.0, 1.0, 0.0, 0.0), (0.0, 0.0, 1.0, 0.0), (0.0, 0.0, 0.0, 1.0))


def sub(a: Vec, b: Vec) -> Vec:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def add(a: Vec, b: Vec) -> Vec:
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def scale(a: Vec, k: float) -> Vec:
    return (a[0] * k, a[1] * k, a[2] * k)


def dot(a: Vec, b: Vec) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vec, b: Vec) -> Vec:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def norm(a: Vec) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vec) -> Vec:
    n = norm(a)
    if n < 1e-12:
        raise ValueError("zero vector")
    return scale(a, 1.0 / n)


def mat(ex: Vec, ey: Vec, ez: Vec, t: Vec = (0.0, 0.0, 0.0)) -> Mat:
    """The transform whose rotation takes the unit axes to ex, ey, ez (its
    columns), then translates by t."""
    return ((ex[0], ey[0], ez[0], t[0]), (ex[1], ey[1], ez[1], t[1]), (ex[2], ey[2], ez[2], t[2]),
            (0.0, 0.0, 0.0, 1.0))


def mul(a: Mat, b: Mat) -> Mat:
    """a after b."""
    return tuple(tuple(sum(a[i][k] * b[k][j] for k in range(4)) for j in range(4)) for i in range(4))


def chain(*ms: Mat) -> Mat:
    out = IDENTITY
    for m in ms:
        out = mul(out, m)
    return out


def apply(m: Mat, p: Vec) -> Vec:
    return tuple(m[i][0] * p[0] + m[i][1] * p[1] + m[i][2] * p[2] + m[i][3] for i in range(3))


def rotate(m: Mat, v: Vec) -> Vec:
    return tuple(m[i][0] * v[0] + m[i][1] * v[1] + m[i][2] * v[2] for i in range(3))


def det3(m: Mat) -> float:
    return (m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]))


def translation(t: Vec) -> Mat:
    return mat((1, 0, 0), (0, 1, 0), (0, 0, 1), t)


def rotation(axis: Vec, degrees: float) -> Mat:
    """Rotation about `axis` through the origin, right-handed."""
    x, y, z = unit(axis)
    a = math.radians(degrees)
    c, s, C = math.cos(a), math.sin(a), 1 - math.cos(a)
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s, 0.0),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s, 0.0),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C, 0.0), (0.0, 0.0, 0.0, 1.0))


def mirror(normal: Vec, point: Vec) -> Mat:
    """Reflection in the plane through `point` square to `normal`."""
    n = unit(normal)
    d = dot(n, point)
    rows = []
    for i in range(3):
        row = [(1.0 if i == j else 0.0) - 2 * n[i] * n[j] for j in range(3)]
        rows.append((*row, 2 * d * n[i]))
    return (*rows, (0.0, 0.0, 0.0, 1.0))


def frames(src_origin: Vec, src_x: Vec, src_z: Vec, dst_origin: Vec, dst_x: Vec, dst_z: Vec) -> Mat:
    """The rigid transform taking a source frame (origin, x and z directions)
    onto a destination frame: src_origin to dst_origin, src_x along dst_x,
    src_z along dst_z. src_x and dst_x need not be square to their z: only
    their parts square to it count."""

    def basis(x: Vec, z: Vec) -> tuple[Vec, Vec, Vec]:
        z = unit(z)
        x = unit(sub(x, scale(z, dot(x, z))))
        return x, cross(z, x), z

    sx, sy, sz = basis(src_x, src_z)
    dx, dy, dz = basis(dst_x, dst_z)
    # R = D S^T: each source axis onto its destination axis.
    r = [[dx[i] * sx[j] + dy[i] * sy[j] + dz[i] * sz[j] for j in range(3)] for i in range(3)]
    t = sub(dst_origin, tuple(sum(r[i][j] * src_origin[j] for j in range(3)) for i in range(3)))
    return ((*r[0], t[0]), (*r[1], t[1]), (*r[2], t[2]), (0.0, 0.0, 0.0, 1.0))


# Axis images for `frames`.
X: Vec = (1.0, 0.0, 0.0)
Y: Vec = (0.0, 1.0, 0.0)
Z: Vec = (0.0, 0.0, 1.0)


def neg(v: Vec) -> Vec:
    return (-v[0], -v[1], -v[2])


# --------------------------------------------------------------------------- the servo and its cradle

# Servo Mount (hardware/parametric-reference-parts/aecert-hexapod-v1/parts/servo_mount.py):
# the ring's centre, its 15 mm walls from z 6 to 21, the ear pads' top at
# z 26; the 28.5 mm screw pair runs along y through the centre.
MOUNT_CENTRE = (219.605, 139.404)
MOUNT_RING_MID_Z = 13.5
MOUNT_PAD_TOP_Z = 26.0
# The servo's shaft sits this far from the screw pair's middle, along the
# mount's x, away from the cable notch (at the window's -x end): 9.9 mm, the
# same offset the Bearing Axle Mount's axle has from its screws
# (bearing_axle_mount.py, AXLE_X).
SHAFT_OFF_PAIR = 9.9
# Half the gap between the plates that clamp a mount's ring (15 mm), which
# the coxa connectors' tongues, the Tibia Support and the stacked foot halves
# also fill.
HALF_GAP = 7.5

# MG996R (hardware/mg996r/MG996R.step, measured in FreeCAD): the shaft
# points along -y; its axis at x 10.5, z 0; the ears' face that rests on
# the pads at y -28.4 (the other at -30.6); the spline's tip at y -44.4 and
# the body's bottom at y 0. The body (x -20.25 to 20.25) is centred 10.5 mm
# from the shaft; the mount's window is centred 9.9 mm from it, and the
# model is 0.2 mm longer than the window: the model sits 0.4 to 0.6 mm into
# the window's wall at the cable end (`EXPECTED_OVERLAPS`). The shaft is
# kept on its axis.
SERVO_SHAFT_X = 10.5
SERVO_EAR_Y = -28.4
SERVO_TIP_Y = -44.4
# The spline's tip above the pads' top: 16.0 mm.
TIP_ABOVE_PADS = SERVO_EAR_Y - SERVO_TIP_Y
PAD_TOP_C = MOUNT_PAD_TOP_Z - MOUNT_RING_MID_Z  # 12.5 mm above the ring's mid-plane
TIP_C = PAD_TOP_C + TIP_ABOVE_PADS  # 28.5

# Overlaps the interference check expects, each with its bound (mm³, about
# 15 % over the measured value), between a servo and the parts of its own
# joint (same leg and group, or the body's frame for a coxa servo). The
# MG996R model is a little larger than the space Aecert's parts leave it
# (clones vary by a few tenths: hardware/mg996r/README.md):
# - its body, 40.5 mm long and 0.6 mm off the window's centre, in the
#   Servo Mount's 40.3 mm window (152 mm³);
# - its body's bottom, 28.4 mm from the ears' face, where the plate on the
#   bearing side and the Bearing Axle Mount over it leave 28.3 mm (coxa
#   link) or 28.2 mm (tibia): 0.1 to 0.2 mm into the Bearing Axle Mount
#   (30 and 61 mm³), and its body against the window's ends in the plate it
#   passes through (Coxa Bearing Side's 40 mm window, the body reaching
#   0.85 mm past it at the cable end, 122 mm³; the tibia plates 3 to 4 mm³)
#   and in Frame Top (88 mm³).
EXPECTED_OVERLAPS = {
    ("MG996R", "Servo Mount"): 175.0,
    ("MG996R", "Bearing Axle Mount"): 70.0,
    ("MG996R", "Coxa Bearing Side"): 140.0,
    ("MG996R", "Tibia Left"): 10.0,
    ("MG996R", "Tibia Right"): 10.0,
    ("MG996R", "Frame Top"): 100.0,
}

# Bearing Axle Mount (bearing_axle_mount.py): the axle, its 9.4 mm base
# from z 0, the key's top at 19.1.
BAM_AXLE = (362.366, 134.888)
BAM_KEY_TOP = 19.1

# Hubcap (hubcap.py): its centre, the underside at z 45.225, the square
# pocket in it.
HUBCAP_CENTRE = (159.037, 194.727)
HUBCAP_BASE_Z = 45.225


def mount_in_cradle() -> Mat:
    """Servo Mount STL -> cradle: the shaft side (+x) towards the shaft, the
    pads (+z) towards the horn."""
    cx, cy = MOUNT_CENTRE
    return frames((cx + SHAFT_OFF_PAIR, cy, MOUNT_RING_MID_Z), neg(X), Z, (0, 0, 0), X, Z)


def servo_in_cradle() -> Mat:
    """MG996R STEP -> cradle: the shaft on the axis, pointing along +z, the
    ears on the pads, the body towards the screw pair."""
    return frames((SERVO_SHAFT_X, SERVO_EAR_Y, 0), neg(X), neg(Y), (0, 0, PAD_TOP_C), X, Z)


def bam_in_cradle(plate: float) -> Mat:
    """Bearing Axle Mount STL -> cradle: on the outer face of the plate (this
    thick) on the side away from the horn, its axle on the shaft's axis, its
    screws over the mount's screw pair."""
    return frames((*BAM_AXLE, 0), X, Z, (0, 0, -(HALF_GAP + plate)), neg(X), neg(Z))


def hubcap_in_cradle(base: float) -> Mat:
    """Hubcap STL -> cradle: on the axis, its underside (with the pocket over
    the axle's key) on the face at z `base` (negative: the bearing side),
    facing the bearing."""
    return frames((*HUBCAP_CENTRE, HUBCAP_BASE_Z), X, Z, (0, 0, base), X, neg(Z))


# --------------------------------------------------------------------------- the body and the coxa servos

# Frame Top spans z 16 to 25.75 at the arms, Frame Bottom -15.75 to 1
# (hardware/aecert-hexapod-v1/README.md): the coxa Servo Mount's ring fills
# z 1 to 16, so its mid-plane is at z 8.5, and its shaft points down.
FRAME_TOP_Z = 25.75
FRAME_TOP_THICKNESS = 9.75
COXA_RING_MID_Z = 8.5

# The coxa pivots and the legs' directions, in servo output order
# (core/movement/body_geometry.h, PIVOTS): legs 0-2 on the left, front to
# rear; 3-5 on the right, rear to front.
PIVOTS: tuple[Vec, ...] = ((-60.41, 89.56, 0.0), (-97.50, 0.0, 0.0), (-60.41, -89.56, 0.0),
                           (60.41, -89.56, 0.0), (97.50, 0.0, 0.0), (60.41, 89.56, 0.0))


def leg_angle(leg: int) -> float:
    """The leg's outward direction, degrees from +x: through its pivot."""
    x, y, _ = PIVOTS[leg]
    return math.degrees(math.atan2(y, x))


def coxa_cradle_in_leg() -> Mat:
    """Coxa cradle -> leg frame: the shaft points down, the screw pair lies
    inboard of the pivot."""
    return frames((0, 0, 0), X, Z, (0, 0, COXA_RING_MID_Z), neg(X), neg(Z))


# --------------------------------------------------------------------------- the coxa link

# The femur axis lies HIP_X out from the coxa axis (the connectors' insert
# holes 21.5 mm out, the side plates' ears 25.5 mm inside their hole pair's
# middle: hardware/aecert-hexapod-v1/README.md), at the pivots' height, 9.9 mm
# below the middle of the side plates' hole pair.
HIP_X = 47.0
COXA_PLATE = 8.3  # _coxa.THICKNESS
COXA_PLATE_MIDDLES = {"Coxa Horn Side": (510.685, 131.269), "Coxa Bearing Side": (509.947, 180.627)}
# The connectors (coxa_horn_connector.py, coxa_bearing_connector.py): the
# axis, the ring's underside, its height 8.05 with the insert hole at
# mid-height under the plates' ears, 9.9 + 30.10 = 40.0 mm above and
# 30.10 - 9.9 = 20.2 mm below the pivots.
RING_HEIGHT = 8.05
HORN_CONNECTOR = ((96.5, 0.0), -43.35)
BEARING_CONNECTOR = ((309.467, 94.013), 36.908)
EAR_OFFSET = 30.10
LOWER_EAR_Z = SHAFT_OFF_PAIR - EAR_OFFSET  # -20.2
UPPER_EAR_Z = SHAFT_OFF_PAIR + EAR_OFFSET  # 40.0


def coxa_link_in_leg() -> dict[str, Mat]:
    """The coxa link's parts, STL -> leg frame (coxa angle 0)."""
    (hx, hy), hz = HORN_CONNECTOR
    (bx, by), bz = BEARING_CONNECTOR
    out = {
        # Tongue along +x (outward), the fin up towards the frame, the
        # horn's recess open upwards to the coxa servo.
        "Coxa Horn Connector": frames((hx, hy, hz), X, Z, (0, 0, LOWER_EAR_Z - RING_HEIGHT / 2), X, Z),
        # Its STL has the tongue along -x and the bearing's seat open
        # upwards: turned over, the seat opens down onto the bearing on the
        # frame's axle and the fin points down towards the frame.
        "Coxa Bearing Connector": frames((bx, by, bz), neg(X), Z, (0, 0, UPPER_EAR_Z + RING_HEIGHT / 2), X, neg(Z)),
    }
    # The side plates stand upright, their hole pair along the leg, the ears
    # inward, the countersunk upper face outward; the Horn Side on the femur
    # servo's horn side (HORN_SIDE), the Bearing Side on the other. So the
    # Bearing Side's cable slot (+x in its STL) lies below the window.
    s = HORN_SIDE
    mx, my = COXA_PLATE_MIDDLES["Coxa Horn Side"]
    out["Coxa Horn Side"] = frames((mx, my, 0), neg(Y), Z, (HIP_X, s * HALF_GAP, SHAFT_OFF_PAIR), X, scale(Y, s))
    mx, my = COXA_PLATE_MIDDLES["Coxa Bearing Side"]
    out["Coxa Bearing Side"] = frames((mx, my, 0), neg(Y), Z, (HIP_X, -s * HALF_GAP, SHAFT_OFF_PAIR), X,
                                      scale(Y, -s))
    return out


def hip_cradle_in_leg() -> Mat:
    """Femur cradle -> leg frame: the shaft towards HORN_SIDE, the screw pair
    above. The femur then runs out along the cradle's FEMUR_DIR."""
    return frames((0, 0, 0), X, Z, (HIP_X, 0, 0), Z, scale(Y, HORN_SIDE))


# --------------------------------------------------------------------------- the femur

# Femur Horn Side and Femur Bearing Side (_femur.py, femur_*_side.py): each
# 8.35 mm thick, its first bore's axis, the second AXIS_TO_AXIS (110) along
# +x; a horn recess from z 2.1 (horn side) or a bearing pocket from z 1.35
# (bearing side) open at the upper face, which faces the servos; the recess
# round the middle hole, 63.5 mm from the first bore, down to z 5.3 (horn)
# or 5.35 (bearing), in which the Femur Support's ends sit.
FEMUR_PLATE = 8.35
FEMUR_LENGTH = 110.0
FEMUR_BORES = {"Femur Horn Side": (344.581, 171.827), "Femur Bearing Side": (343.226, 205.315)}
HORN_FLOOR_Z = 2.1
BEARING_FLOOR_Z = 1.35
RECESS_FLOOR_Z = {"Femur Horn Side": 5.3, "Femur Bearing Side": 5.35}
MIDDLE_HOLE_OFFSET = 63.5
# Femur Support (femur_support.py): along y from 51.765, 56.7 mm long; its
# section's centre (x 278.446, mid-height of z -0.675 to 6.096), 33.2 mm
# across in x and 6.77 mm in z.
SUPPORT_START_Y = 51.765
SUPPORT_LENGTH = 56.7
SUPPORT_CENTRE = (278.446, (-0.675 + 6.096) / 2)

# The horn's recess floor lies this far beyond the spline's tip. Source: the
# coxa joint (hardware/aecert-hexapod-v1/README.md): the Coxa Horn
# Connector's underside 24.2 mm below the pivots, its recess floor 1.95 mm
# above that, the coxa spline's tip at -20.0.
HORN_FLOOR_BEYOND_TIP = (-20.0) - (-24.225 + 1.95)  # 2.275

# The horn plate's faces in the cradle (the same at the hip and the knee,
# both servos' mounts centred between their plates on the femur's mid-plane):
HORN_PLATE_OUTER = TIP_C + HORN_FLOOR_BEYOND_TIP + HORN_FLOOR_Z  # 32.875
HORN_PLATE_INNER = HORN_PLATE_OUTER - FEMUR_PLATE  # 24.525
# The support's ends on the recesses' floors set the gap between the plates.
FEMUR_GAP = SUPPORT_LENGTH - (FEMUR_PLATE - RECESS_FLOOR_Z["Femur Horn Side"]) - (
    FEMUR_PLATE - RECESS_FLOOR_Z["Femur Bearing Side"])  # 50.65
BEARING_PLATE_INNER = HORN_PLATE_INNER - FEMUR_GAP  # -26.125
BEARING_PLATE_OUTER = BEARING_PLATE_INNER - FEMUR_PLATE  # -34.475
# The support's middle: between the recesses' floors.
SUPPORT_MID_Z = (HORN_PLATE_OUTER - RECESS_FLOOR_Z["Femur Horn Side"]
                 + BEARING_PLATE_OUTER + RECESS_FLOOR_Z["Femur Bearing Side"]) / 2

# Which bore is the hip is not fixed by the parts (both ends alike); the
# first, which puts the support 63.5 mm from the hip and 46.5 mm from the
# knee, keeps it clear of the coxa link's plates as the femur rises (README,
# "Assembly reading"); the photograph under HORN_SIDE agrees.
HIP_BORE_FIRST = True

# The side of the leg (its frame's y) on which the horns are: -y. Source: a
# photograph of an assembled Spooder leg (2026-11-16), the leg pointing to
# the right with its femur raised and the horns towards the camera, so on
# the leg's -y side; its tibia bows outward, away from the body, which this
# side gives and +y does not (the plates' countersinks fix their faces, so
# the horn side alone sets the bow).
HORN_SIDE = -1
# The femur's direction in the hip cradle: outward along the leg.
FEMUR_DIR = scale(Y, HORN_SIDE)


def femur_in_hip_cradle() -> dict[str, Mat]:
    """The femur's parts, STL -> hip cradle, the femur along +y (its angle
    0: level, along the leg)."""
    sign = 1 if HIP_BORE_FIRST else -1
    out = {}
    bx, by = FEMUR_BORES["Femur Horn Side"]
    first = (bx if HIP_BORE_FIRST else bx + FEMUR_LENGTH, by, 0)
    out["Femur Horn Side"] = frames(first, scale(X, sign), Z, (0, 0, HORN_PLATE_OUTER), FEMUR_DIR, neg(Z))
    bx, by = FEMUR_BORES["Femur Bearing Side"]
    first = (bx if HIP_BORE_FIRST else bx + FEMUR_LENGTH, by, 0)
    out["Femur Bearing Side"] = frames(first, scale(X, sign), Z, (0, 0, BEARING_PLATE_OUTER), FEMUR_DIR, Z)
    # The support lies diagonally in the recesses, along the web between the
    # slots (the slots' 45° sides run the same way on both plates, mirrored),
    # its 33.2 mm width along them.
    middle = (SUPPORT_CENTRE[0], SUPPORT_START_Y + SUPPORT_LENGTH / 2, SUPPORT_CENTRE[1])
    along = MIDDLE_HOLE_OFFSET if HIP_BORE_FIRST else FEMUR_LENGTH - MIDDLE_HOLE_OFFSET
    diagonal = unit((1.0, -1.0, 0.0))
    out["Femur Support"] = frames(middle, X, neg(Y), (0, HORN_SIDE * along, SUPPORT_MID_Z), diagonal, Z)
    return out


# --------------------------------------------------------------------------- the tibia

# Tibia Right and Tibia Left (hardware/aecert-hexapod-v1/stl, measured with
# trimesh: sections at z -12, circle fits; not yet modelled parametrically):
# 8.2 mm plates, z -16.02 to -7.82 in both STLs; the countersinks are at the
# lower face, so the upper face (-7.82) faces the gap. Their fork at the knee
# end clamps the Servo Mount by a 28.5 mm pair, the pads in the fork's slot;
# the foot end holds the foot halves by a screw and a post.
TIBIA_PLATE = 8.2
TIBIA_INNER_Z = -7.82
TIBIA_HOLES = {
    # the 28.5 mm pair, the post's hole (r 2.094), the foot screw's hole
    # (Tibia Right: the insert's, r 2.197, blind from the inner face; Tibia
    # Left: r 1.6, countersunk), the Tibia Support's pair (r 1.6, 44.59 mm).
    "Tibia Right": {"pair": ((697.223, 28.188), (704.882, 55.626)), "post": (864.843, 41.933),
                    "screw": (866.807, 36.333), "support": ((815.694, 28.376), (771.126, 26.847))},
    "Tibia Left": {"pair": ((853.468, 82.117), (848.755, 110.236)), "post": (688.250, 113.750),
                   "screw": (685.698, 108.373), "support": ((779.857, 88.728), (735.732, 94.972))},
}
# Tibia Support (stl, sections at z 1 and 7.4): z 0 to 14.9, its two insert
# holes (r 2.2, through); its outline lies on the plates' only when turned
# over relative to Tibia Right's STL (in plan: 0.4 mm² outside the plate,
# against 84 to 144 mm² the other three ways), its first hole on Tibia
# Right's first support hole.
SUPPORT_HOLES = ((221.521, 177.119), (179.005, 190.556))
SUPPORT_HEIGHT = 14.9


def _mid(a, b):
    return ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)


def knee_in_stl(plate: str) -> tuple[float, float]:
    """The knee's axis in a tibia plate's STL: SHAFT_OFF_PAIR from the pair's
    middle, square to the pair, towards the fork's tips (away from the
    foot)."""
    h = TIBIA_HOLES[plate]
    (a, b), post = h["pair"], h["post"]
    m = _mid(a, b)
    n = unit((b[1] - a[1], -(b[0] - a[0]), 0))
    if n[0] * (post[0] - m[0]) + n[1] * (post[1] - m[1]) > 0:
        n = neg(n)
    return (m[0] + SHAFT_OFF_PAIR * n[0], m[1] + SHAFT_OFF_PAIR * n[1])


def plate_in_knee(plate: str) -> Mat:
    """A tibia plate's STL -> the knee frame K: the origin on the knee's
    axis in the gap's mid-plane, z along the knee servo's shaft (Tibia Right,
    on the horn side, at +z), x towards the post's hole."""
    kx, ky = knee_in_stl(plate)
    px, py = TIBIA_HOLES[plate]["post"]
    right = plate == "Tibia Right"
    # The inner face (STL z -7.82) at z +-7.5: the mid-plane's STL z.
    mid_z = TIBIA_INNER_Z + HALF_GAP
    return frames((kx, ky, mid_z), (px - kx, py - ky, 0), Z, (0, 0, 0), X, neg(Z) if right else Z)


def stl_to_knee(plate: str, p: tuple[float, float], z: float = None) -> Vec:
    zz = TIBIA_INNER_Z if z is None else z
    return apply(plate_in_knee(plate), (p[0], p[1], zz))


def support_in_knee() -> Mat:
    """Tibia Support STL -> K: its holes on the plates', between them."""
    b1 = stl_to_knee("Tibia Right", TIBIA_HOLES["Tibia Right"]["support"][0])
    b2 = stl_to_knee("Tibia Right", TIBIA_HOLES["Tibia Right"]["support"][1])
    a1, a2 = SUPPORT_HOLES
    # Turned over relative to Tibia Right's STL, which is itself turned over
    # in K: the support's +z is K's +z.
    return frames((a1[0], a1[1], 0), (a2[0] - a1[0], a2[1] - a1[1], 0), Z,
                  (b1[0], b1[1], -SUPPORT_HEIGHT / 2), sub(b2, b1), Z)


# The foot. Foot Left (_feet.py): the boss's top at z 7.45 against Tibia
# Right's inner face, its post (r 2) in the plate's post hole and its screw
# hole on the plate's insert; Foot Right is its mirror image, against Tibia
# Left. The post fixes the hand: this way round the block lies towards the
# knee and the shaft runs out past the tibia's end, 195 mm from the knee
# (hardware/aecert-hexapod-v1/README.md: 195 at rest); the other way the
# foot would stand out beyond the plates and the tip lie inside them.
FOOT_HOLE = (110.064, 97.811)
FOOT_POST = (116.041, 97.811)
FOOT_BOSS_TOP = 7.45
# Foot Right's STL is Foot Left's reflected across x = MIRROR_X and moved by
# RIGHT_OFFSET_Y (foot_right.py).
FOOT_MIRROR_X = 124.4452
FOOT_RIGHT_OFFSET_Y = -1.0691
# The shaft lies in the halves' tented channel (along y, its axis at x
# 114.552 on the halves' joint face, z 0), its collar in the block's pocket
# (centred at y 59.893); its long end runs out past the boss to the tip.
CHANNEL_X = 114.552
POCKET_Y = 59.893
# Foot Shaft (foot_shaft.py): along x, its axis at y 328.699, z 11.788; the
# collar from x 961.484 to 965.484, standing up (+z) from the shaft; the
# tongue's end at x 1018.402.
SHAFT_AXIS = (328.699, 11.788)
COLLAR_MID_X = (961.484 + 965.484) / 2
TONGUE_END_X = 1018.402
# Foot Tip (foot_tip.py): upright, on (564.063, 128.0); the socket's roof at
# z -47.036, on the tongue's end; the top at -42.685; the socket 4.4 mm in
# x (the tongue's 4 mm height) by 6.6 in y (its 5 mm width).
TIP_CENTRE = (564.063, 128.0)
TIP_SOCKET_ROOF = -47.036
TIP_TOP = -42.685


def foot_left_in_knee() -> Mat:
    hole = stl_to_knee("Tibia Right", TIBIA_HOLES["Tibia Right"]["screw"])
    post = stl_to_knee("Tibia Right", TIBIA_HOLES["Tibia Right"]["post"])
    return frames((*FOOT_HOLE, 0), sub((*FOOT_POST, 0), (*FOOT_HOLE, 0)), Z, (hole[0], hole[1], 0), sub(post, hole),
                  Z)


def foot_right_in_knee() -> Mat:
    # Foot Right's STL point q is Foot Left's M_x(q - offset); assembled, it
    # is Foot Left's placed point reflected in K's mid-plane.
    unshift = translation((0, -FOOT_RIGHT_OFFSET_Y, 0))
    to_left = chain(mirror(X, (FOOT_MIRROR_X, 0, 0)), unshift)
    return chain(mirror(Z, (0, 0, 0)), foot_left_in_knee(), to_left)


def shaft_in_foot_left() -> Mat:
    """Foot Shaft STL -> Foot Left STL: along +y, its collar (+z) towards
    the pocket's end (-x)."""
    return frames((COLLAR_MID_X, *SHAFT_AXIS), X, Z, (CHANNEL_X, POCKET_Y, 0), Y, neg(X))


def tip_in_shaft() -> Mat:
    """Foot Tip STL -> Foot Shaft STL: on the tongue, its socket's roof on
    the tongue's end, its 4.4 mm across the tongue's height."""
    return frames((*TIP_CENTRE, TIP_SOCKET_ROOF), X, Z, (TONGUE_END_X, *SHAFT_AXIS), Z, X)


def tip_point_in_knee() -> Vec:
    """The foot's end: the tip's top on its axis."""
    m = chain(foot_left_in_knee(), shaft_in_foot_left(), tip_in_shaft())
    return apply(m, (*TIP_CENTRE, TIP_TOP))


def knee_cradle_in_knee() -> Mat:
    """Knee cradle -> K: x towards the mount's screw pair (the middle of the
    plates' pair)."""
    a, b = TIBIA_HOLES["Tibia Right"]["pair"]
    m = stl_to_knee("Tibia Right", _mid(a, b))
    return frames((0, 0, 0), X, Z, (0, 0, 0), (m[0], m[1], 0), Z)


def tibia_in_knee() -> dict[str, Mat]:
    """Every part that moves with the tibia, STL -> K."""
    cradle = knee_cradle_in_knee()
    out = {
        "Tibia Right": plate_in_knee("Tibia Right"),
        "Tibia Left": plate_in_knee("Tibia Left"),
        "Tibia Support": support_in_knee(),
        "Foot Left": foot_left_in_knee(),
        "Foot Right": foot_right_in_knee(),
        "Foot Shaft": chain(foot_left_in_knee(), shaft_in_foot_left()),
        "Foot Tip": chain(foot_left_in_knee(), shaft_in_foot_left(), tip_in_shaft()),
        "Servo Mount": chain(cradle, mount_in_cradle()),
        "MG996R": chain(cradle, servo_in_cradle()),
        "Bearing Axle Mount": chain(cradle, bam_in_cradle(TIBIA_PLATE)),
        # Keyed to the tibia's axle, on the femur's bearing side.
        "Hubcap": chain(cradle, hubcap_in_cradle(BEARING_PLATE_OUTER)),
    }
    return out


def knee_to_femur() -> Mat:
    """K -> the femur's frame at the knee (the hip cradle's axes, origin on
    the knee): the tip straight on along the femur (+y) at tibia angle 0."""
    t = tip_point_in_knee()
    return frames((0, 0, 0), (t[0], t[1], 0), Z, (0, 0, 0), FEMUR_DIR, Z)


def tibia_length() -> float:
    """Knee axis to the foot's end, square to the axis."""
    t = tip_point_in_knee()
    return math.hypot(t[0], t[1])


# --------------------------------------------------------------------------- the robot's tree

# Joint angles, degrees: coxa about +z (0 along the leg), femur elevation
# (0 level, + up), tibia relative to the femur (0 straight on, - folded down).
# A group's joint turns it about its axis in its parent's frame.
COXA_AXIS: Vec = Z
FEMUR_AXIS: Vec = neg(Y)
TIBIA_AXIS: Vec = neg(Y)

# The default pose: every foot STANCE_DISTANCE out from its pivot along the
# leg (core/movement/gait.h), STANCE_Z below the pivots.
STANCE_DISTANCE = 190.0
STANCE_Z = -120.0


def solve_leg(distance: float, z: float) -> tuple[float, float]:
    """(femur, tibia) angles putting the foot's end `distance` out from the
    pivot and `z` above it, the knee up."""
    r, l1, l2 = distance - HIP_X, FEMUR_LENGTH, tibia_length()
    d = math.hypot(r, z)
    if not abs(l1 - l2) < d < l1 + l2:
        raise ValueError(f"unreachable: {d:.1f} mm from the hip")
    up = math.acos((l1 * l1 + d * d - l2 * l2) / (2 * l1 * d))
    knee = math.acos((l1 * l1 + l2 * l2 - d * d) / (2 * l1 * l2))
    return math.degrees(math.atan2(z, r) + up), -(180.0 - math.degrees(knee))


# Leg-frame-aligned versions of the groups' contents: each group's parts in
# a frame with the leg's axes and the joint at the origin.
HIP_TO_LEG_AXES = hip_cradle_in_leg()  # cradle -> leg, origin at the hip
HIP_ROTATION = chain(translation((-HIP_X, 0, 0)), HIP_TO_LEG_AXES)


def femur_parts() -> dict[str, Mat]:
    """STL -> femur group frame (leg axes, origin on the hip)."""
    return {k: chain(HIP_ROTATION, m) for k, m in femur_in_hip_cradle().items()}


def tibia_parts() -> dict[str, Mat]:
    """STL -> tibia group frame (leg axes, origin on the knee, straight on)."""
    to = chain(HIP_ROTATION, knee_to_femur())
    return {k: chain(to, m) for k, m in tibia_in_knee().items()}


def coxa_parts() -> dict[str, Mat]:
    """STL -> coxa group frame (the leg frame turned with the coxa)."""
    out = coxa_link_in_leg()
    hip = hip_cradle_in_leg()
    out["Servo Mount"] = chain(hip, mount_in_cradle())
    out["MG996R"] = chain(hip, servo_in_cradle())
    out["Bearing Axle Mount"] = chain(hip, bam_in_cradle(COXA_PLATE))
    # Keyed to the femur's axle, on the femur's bearing side.
    out["Hubcap"] = chain(hip, hubcap_in_cradle(BEARING_PLATE_OUTER))
    return out


# The coxa's hubcap sits on the Coxa Bearing Connector's upper face, keyed to
# the frame's axle.
COXA_HUBCAP_BASE_C = -(UPPER_EAR_Z + RING_HEIGHT / 2 - COXA_RING_MID_Z)  # -35.525


def fixed_parts() -> dict[str, Mat]:
    """STL -> leg frame: the coxa servo, its mount, the frame's axle mount
    and the coxa's hubcap, which do not turn with the coxa."""
    c = coxa_cradle_in_leg()
    return {
        "Servo Mount": chain(c, mount_in_cradle()),
        "MG996R": chain(c, servo_in_cradle()),
        "Bearing Axle Mount": chain(c, bam_in_cradle(FRAME_TOP_THICKNESS)),
        "Hubcap": chain(c, hubcap_in_cradle(COXA_HUBCAP_BASE_C)),
    }


def knee_offset() -> Vec:
    """The knee in the femur group's frame: FEMUR_LENGTH out along the femur."""
    return apply(HIP_ROTATION, scale(FEMUR_DIR, FEMUR_LENGTH))


def leg_placement(leg: int) -> Mat:
    return chain(translation(PIVOTS[leg]), rotation(Z, leg_angle(leg)))


def joint(base: Vec, axis: Vec, degrees: float) -> Mat:
    return chain(translation(base), rotation(axis, degrees))


def leg_world(leg: int, coxa: float, femur: float, tibia: float) -> dict[str, Mat]:
    """Every part of a leg, STL -> body frame, keyed '<group>/<part>'."""
    root = leg_placement(leg)
    cg = chain(root, joint((0, 0, 0), COXA_AXIS, coxa))
    fg = chain(cg, joint((HIP_X, 0, 0), FEMUR_AXIS, femur))
    tg = chain(fg, joint(knee_offset(), TIBIA_AXIS, tibia))
    out = {}
    for group, frame, parts in (("Fixed", root, fixed_parts()), ("Coxa", cg, coxa_parts()),
                                ("Femur", fg, femur_parts()), ("Tibia", tg, tibia_parts())):
        for name, m in parts.items():
            out[f"{group}/{name}"] = chain(frame, m)
    return out


def default_pose() -> tuple[float, float, float]:
    femur, tibia = solve_leg(STANCE_DISTANCE, STANCE_Z)
    return 0.0, femur, tibia


def foot_end_world(leg: int, coxa: float, femur: float, tibia: float) -> Vec:
    tg = chain(leg_placement(leg), joint((0, 0, 0), COXA_AXIS, coxa), joint((HIP_X, 0, 0), FEMUR_AXIS, femur),
               joint(knee_offset(), TIBIA_AXIS, tibia), HIP_ROTATION, knee_to_femur())
    return apply(tg, tip_point_in_knee())

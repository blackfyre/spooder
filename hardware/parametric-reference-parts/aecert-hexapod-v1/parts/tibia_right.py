"""Tibia Right: the tibia's plate on the Servo Mount's other side.

The plate shared with Tibia Left (`_tibia.py`), placed in this STL; its hole
at the foot end is a blind hole from the top face for an M3 heat-set insert,
into which the foot's M3 × 25 screw runs through Tibia Left and both foot
halves. Coordinates are the STL's.
"""

from build123d import Cone, Cylinder, Pos

import _tibia

# The plate's frame in this STL: the origin midway between the Servo Mount's
# screw holes, (697.2445, 28.1902) and (704.8950, 55.6441) (circle fits at
# z -12), and s along the plate towards the foot, at -15.5713° from +x (the
# holes' line turned 90° towards the foot).
ORIGIN = (701.0697, 41.9171)
ANGLE = -15.5713
MIRRORED = False

# The insert hole at the foot end (`_tibia.FOOT_HOLE`; vertex rings at
# z -13.671 to -7.821): radius 2.2 from the top face down to 5.35 mm, then a
# 45° chamfer to its flat floor, radius 1.7, 5.85 mm below the top face.
INSERT_RADIUS = 2.2
INSERT_DEPTH = 5.85
INSERT_FLOOR_CHAMFER = 0.5


def insert_hole():
    x, y = _tibia.FOOT_HOLE
    top = _tibia.top_z()
    floor = top - INSERT_DEPTH
    taper = Pos(x, y, floor) * Cone(INSERT_RADIUS - INSERT_FLOOR_CHAMFER, INSERT_RADIUS, INSERT_FLOOR_CHAMFER,
                                    align=_tibia.BOTTOM)
    bore = Pos(x, y, floor + INSERT_FLOOR_CHAMFER) * Cylinder(INSERT_RADIUS, INSERT_DEPTH - INSERT_FLOOR_CHAMFER + 1.0,
                                                              align=_tibia.BOTTOM)
    return taper + bore


def build():
    plate = _tibia.plate(countersunk_servo_holes=True) - insert_hole()
    return _tibia.place(plate, ORIGIN, ANGLE, MIRRORED)


PARTS = [
    {
        "name": "Tibia Right",
        "stl": "hardware/aecert-hexapod-v1/stl/Tibia Right.stl",
        "build": build,
    },
]

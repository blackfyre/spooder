"""Tibia Left: the tibia's plate on the Servo Mount's screw-head side.

The plate shared with Tibia Right (`_tibia.py`), in mirror image, placed in
this STL; its hole at the foot end is a countersunk screw hole, for the
foot's M3 × 25 screw that runs through this plate and both foot halves into
the insert in Tibia Right. Coordinates are the STL's.
"""

import _tibia

# The plate's frame in this STL: the origin midway between the Servo Mount's
# screw holes, (848.7767, 110.2319) and (853.4456, 82.1170) (circle fits at
# z -12), and s along the plate towards the foot, at 189.4288° from +x (the
# holes' line turned 90° towards the foot); the plate is the mirror image of
# Tibia Right's.
ORIGIN = (851.1111, 96.1745)
ANGLE = 189.4288
MIRRORED = True


def build():
    plate = _tibia.plate(countersunk_servo_holes=False) - _tibia.countersunk_hole(_tibia.FOOT_HOLE)
    return _tibia.place(plate, ORIGIN, ANGLE, MIRRORED)


PARTS = [
    {
        "name": "Tibia Left",
        "stl": "hardware/aecert-hexapod-v1/stl/Tibia Left.stl",
        "build": build,
    },
]

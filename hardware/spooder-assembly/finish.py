"""What each part is made of and how it looks: plain Python, read by
assembly.py and checked by test_finish.py.

Every printed part is PETG, in Spooder's colour scheme: a black base with red
accents. Which parts are red is read from a photograph of an assembled Spooder
leg (2026-11-16): the Servo Mounts (the red rings with hexagonal windows round
each servo), the Tibia Support (red through the tibia's windows), the foot
halves (red between the tibia plates' ends) and the Femur Support (red through
the femur plate's middle hole); a second photograph (2026-11-16) shows the
knee's Hubcap red and the Femur Support red between the femur plates. Every
other printed part shows black.

The two filaments are FreeCAD material cards in materials/ (their UUIDs below),
each with the density of solid PETG and its colour; the colour shown is the
card's. The servos are not printed: they keep FreeCAD's default material and
show SERVO_COLOUR.
"""

MATERIAL_DIR = "materials"
# Material card UUIDs (materials/<name>.FCMat, General: UUID).
MATERIALS = {
    "black": ("PETG-Black", "a2d845de-c130-4a3d-8297-a2d9a823c6c3"),
    "red": ("PETG-Red", "9523efa4-c516-47b2-9cb7-58bb5dce5d55"),
}

# Aecert's parts, by the source labels assembly.py loads them under.
PRINTED = {
    "Frame Top": "black",
    "Frame Bottom": "black",
    "Servo Mount": "red",
    "Bearing Axle Mount": "black",
    "Hubcap": "red",
    "Coxa Horn Connector": "black",
    "Coxa Horn Side": "black",
    "Coxa Bearing Connector": "black",
    "Coxa Bearing Side": "black",
    "Femur Horn Side": "black",
    "Femur Bearing Side": "black",
    "Femur Support": "red",
    "Tibia Left": "black",
    "Tibia Right": "black",
    "Tibia Support": "red",
    "Foot Left": "red",
    "Foot Right": "red",
    "Foot Shaft": "black",
    "Foot Tip": "black",
}

# The electronics mount's parts, by the colour its layout gives them for
# printing (hardware/spooder-electronics-mount/README.md, "Parts and
# colours"): its black parts stay black, its other colours (white, yellow)
# show as the red accent. The cover's inlays (the cover's STEP solids other
# than its largest) are an accent too.
MOUNT = {"black": "black", "white": "red", "yellow": "red"}
COVER_INLAYS = "red"

# The MG996R: black, as the servos in the photograph.
SERVO_COLOUR = (0.08, 0.08, 0.09)

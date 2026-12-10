"""Tests of the assembly's geometry: each placement is a rigid motion, the
mating features it is built from land on each other, and the joint chain
puts the foot where the pose asks."""

import math
import unittest

import geometry as g


def close(a, b, tol):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


class Placements(unittest.TestCase):
    def test_every_placement_is_a_rotation_without_reflection(self):
        groups = {"fixed": g.fixed_parts(), "coxa": g.coxa_parts(), "femur": g.femur_parts(),
                  "tibia": g.tibia_parts()}
        for group, parts in groups.items():
            for name, m in parts.items():
                with self.subTest(group=group, part=name):
                    self.assertAlmostEqual(g.det3(m), 1.0, places=9)
                    for i in range(3):
                        col = (m[0][i], m[1][i], m[2][i])
                        self.assertAlmostEqual(g.norm(col), 1.0, places=9)

    def test_frames_maps_origin_and_axes(self):
        m = g.frames((1, 2, 3), g.X, g.Z, (10, 0, 0), g.Y, g.neg(g.Z))
        self.assertTrue(close(g.apply(m, (1, 2, 3)), (10, 0, 0), 1e-12))
        self.assertTrue(close(g.rotate(m, g.X), g.Y, 1e-12))
        self.assertTrue(close(g.rotate(m, g.Z), g.neg(g.Z), 1e-12))


class CoxaLink(unittest.TestCase):
    def test_connector_insert_holes_lie_on_the_side_plates_ears(self):
        parts = g.coxa_link_in_leg()
        # The insert hole: 21.5 mm along the tongue from the axis, at the
        # ring's mid-height (coxa.json), in each connector's STL.
        (hx, hy), hz = g.HORN_CONNECTOR
        horn_insert = g.apply(parts["Coxa Horn Connector"], (hx + 21.5, hy, hz + g.RING_HEIGHT / 2))
        (bx, by), bz = g.BEARING_CONNECTOR
        bearing_insert = g.apply(parts["Coxa Bearing Connector"], (bx - 21.5, by, bz + g.RING_HEIGHT / 2))
        for plate in ("Coxa Horn Side", "Coxa Bearing Side"):
            mx, my = g.COXA_PLATE_MIDDLES[plate]
            ears = [g.apply(parts[plate], (mx + s * g.EAR_OFFSET, my + 25.5, 0)) for s in (-1, 1)]
            ears_xz = sorted((round(e[0], 6), round(e[2], 6)) for e in ears)
            inserts_xz = sorted((round(p[0], 6), round(p[2], 6)) for p in (horn_insert, bearing_insert))
            with self.subTest(plate=plate):
                self.assertTrue(close(ears_xz[0], inserts_xz[0], 1e-6) and close(ears_xz[1], inserts_xz[1], 1e-6))

    def test_the_underside_is_where_the_firmware_has_it(self):
        # core/movement/body_geometry.h: UNDERSIDE_Z = -24.2.
        (hx, hy), hz = g.HORN_CONNECTOR
        underside = g.apply(g.coxa_link_in_leg()["Coxa Horn Connector"], (hx, hy, hz))
        self.assertAlmostEqual(underside[2], -24.2, delta=0.05)

    def test_the_horns_are_on_the_horn_side(self):
        parts = g.coxa_link_in_leg()
        mx, my = g.COXA_PLATE_MIDDLES["Coxa Horn Side"]
        self.assertLess(g.apply(parts["Coxa Horn Side"], (mx, my, 0))[1] * g.HORN_SIDE, 0 + g.HALF_GAP + 1e-9)
        self.assertGreater(g.apply(parts["Coxa Horn Side"], (mx, my, 0))[1] * g.HORN_SIDE, 0)
        shaft = g.rotate(g.hip_cradle_in_leg(), g.Z)
        self.assertAlmostEqual(shaft[1], g.HORN_SIDE, places=9)


class Femur(unittest.TestCase):
    def test_support_ends_on_the_recess_floors(self):
        m = g.femur_in_hip_cradle()["Femur Support"]
        cx, cz = g.SUPPORT_CENTRE
        ends = sorted(g.apply(m, (cx, y, cz))[2] for y in (g.SUPPORT_START_Y, g.SUPPORT_START_Y + g.SUPPORT_LENGTH))
        horn_floor = g.HORN_PLATE_OUTER - g.RECESS_FLOOR_Z["Femur Horn Side"]
        bearing_floor = g.BEARING_PLATE_OUTER + g.RECESS_FLOOR_Z["Femur Bearing Side"]
        self.assertAlmostEqual(ends[0], bearing_floor, places=6)
        self.assertAlmostEqual(ends[1], horn_floor, places=6)

    def test_bearing_rides_on_the_axle_boss_clear_of_its_base(self):
        # The 7 mm bearing in its pocket, on the Bearing Axle Mount's boss
        # (base 9.4 mm, boss to 17.6 mm, from the plate on the bearing side).
        bam_bottom = -(g.HALF_GAP + g.COXA_PLATE)
        pocket_floor = g.BEARING_PLATE_OUTER + g.BEARING_FLOOR_Z
        bearing = (pocket_floor, pocket_floor + 7.0)
        self.assertGreater(bearing[0], bam_bottom - 17.6)
        self.assertLess(bearing[1], bam_bottom - 9.4)

    def test_both_plates_share_the_bores(self):
        parts = g.femur_in_hip_cradle()
        for plate, (bx, by) in g.FEMUR_BORES.items():
            with self.subTest(plate=plate):
                hip = g.apply(parts[plate], (bx, by, 0))
                knee = g.apply(parts[plate], (bx + g.FEMUR_LENGTH, by, 0))
                self.assertTrue(close(hip[:2], (0, 0), 1e-9))
                self.assertTrue(close(knee[:2], (0, g.HORN_SIDE * g.FEMUR_LENGTH), 1e-9))


# The tibia's holes are circle fits to STL sections: the plates agree to
# about 0.06 mm.
HOLE_TOLERANCE = 0.1


class Tibia(unittest.TestCase):
    def test_the_plates_holes_line_up(self):
        for feature in ("screw", "post"):
            r = g.stl_to_knee("Tibia Right", g.TIBIA_HOLES["Tibia Right"][feature])
            left = g.stl_to_knee("Tibia Left", g.TIBIA_HOLES["Tibia Left"][feature])
            with self.subTest(feature=feature):
                self.assertTrue(close(r[:2], left[:2], HOLE_TOLERANCE))
        rs = sorted(g.stl_to_knee("Tibia Right", p)[:2] for p in g.TIBIA_HOLES["Tibia Right"]["support"])
        ls = sorted(g.stl_to_knee("Tibia Left", p)[:2] for p in g.TIBIA_HOLES["Tibia Left"]["support"])
        for a, b in zip(rs, ls):
            self.assertTrue(close(a, b, HOLE_TOLERANCE))

    def test_plates_lie_either_side_of_the_gap(self):
        for plate, side in (("Tibia Right", 1), ("Tibia Left", -1)):
            m = g.plate_in_knee(plate)
            inner = g.apply(m, (0, 0, g.TIBIA_INNER_Z))[2]
            outer = g.apply(m, (0, 0, g.TIBIA_INNER_Z - g.TIBIA_PLATE))[2]
            with self.subTest(plate=plate):
                self.assertAlmostEqual(inner, side * g.HALF_GAP, places=9)
                self.assertAlmostEqual(outer, side * (g.HALF_GAP + g.TIBIA_PLATE), places=9)

    def test_support_holes_land_on_the_plates(self):
        m = g.support_in_knee()
        placed = sorted(g.apply(m, (x, y, 0))[:2] for x, y in g.SUPPORT_HOLES)
        plate = sorted(g.stl_to_knee("Tibia Right", p)[:2] for p in g.TIBIA_HOLES["Tibia Right"]["support"])
        for a, b in zip(placed, plate):
            self.assertTrue(close(a, b, HOLE_TOLERANCE))

    def test_foot_right_meets_tibia_left(self):
        m = g.foot_right_in_knee()
        # Foot Right's own hole and post: Foot Left's, mirrored and moved.
        hole = (2 * g.FOOT_MIRROR_X - g.FOOT_HOLE[0], g.FOOT_HOLE[1] + g.FOOT_RIGHT_OFFSET_Y, g.FOOT_BOSS_TOP)
        post = (2 * g.FOOT_MIRROR_X - g.FOOT_POST[0], g.FOOT_POST[1] + g.FOOT_RIGHT_OFFSET_Y, g.FOOT_BOSS_TOP)
        screw = g.stl_to_knee("Tibia Left", g.TIBIA_HOLES["Tibia Left"]["screw"])
        post_hole = g.stl_to_knee("Tibia Left", g.TIBIA_HOLES["Tibia Left"]["post"])
        self.assertTrue(close(g.apply(m, hole)[:2], screw[:2], 0.1))
        self.assertTrue(close(g.apply(m, post)[:2], post_hole[:2], 0.1))
        self.assertAlmostEqual(g.apply(m, hole)[2], -g.FOOT_BOSS_TOP, places=6)

    def test_tibia_length_matches_the_record(self):
        # hardware/aecert-hexapod-v1/README.md: 195 mm at rest, knee to tip.
        self.assertAlmostEqual(g.tibia_length(), 195.0, delta=2.0)

    def test_tibia_bows_away_from_the_body(self):
        # The photograph under geometry.HORN_SIDE: hanging down, the tibia's
        # middle lies outward of the line from the knee to the foot's end.
        pose = g.default_pose()
        world = g.leg_world(4, *pose)["Tibia/Tibia Right"]
        knee = g.apply(g.leg_world(4, *pose)["Tibia/MG996R"], (g.SERVO_SHAFT_X, g.SERVO_EAR_Y, 0))
        end = g.foot_end_world(4, *pose)
        # The plate's middle: halfway between its knee and its post, then
        # pushed by the measured bow (its centre line at the tibia's middle
        # lies 20 mm off the knee-post line in Tibia Right's STL, -y side).
        kx, ky = g.knee_in_stl("Tibia Right")
        px, py = g.TIBIA_HOLES["Tibia Right"]["post"]
        middle = g.apply(world, ((kx + px) / 2, (ky + py) / 2 - 20.0, g.TIBIA_INNER_Z))
        t = (middle[2] - knee[2]) / (end[2] - knee[2])
        chord_x = knee[0] + t * (end[0] - knee[0])
        self.assertGreater(middle[0], chord_x)

    def test_tip_is_in_the_legs_mid_plane(self):
        self.assertAlmostEqual(g.tip_point_in_knee()[2], 0.0, places=6)


class Pose(unittest.TestCase):
    def test_default_pose_puts_every_foot_on_the_stance(self):
        pose = g.default_pose()
        for leg in range(6):
            foot = g.foot_end_world(leg, *pose)
            px, py, _ = g.PIVOTS[leg]
            with self.subTest(leg=leg):
                self.assertAlmostEqual(math.hypot(foot[0] - px, foot[1] - py), g.STANCE_DISTANCE, places=6)
                self.assertAlmostEqual(foot[2], g.STANCE_Z, places=6)

    def test_the_joint_chain_matches_the_tree(self):
        # The foot's end through leg_world's Tibia group equals foot_end_world.
        pose = (12.0, 20.0, -95.0)
        world = g.leg_world(2, *pose)["Tibia/Foot Tip"]
        end = g.apply(world, (*g.TIP_CENTRE, g.TIP_TOP))
        self.assertTrue(close(end, g.foot_end_world(2, *pose), 1e-6))

    def test_unreachable_target_is_refused(self):
        with self.assertRaises(ValueError):
            g.solve_leg(1000.0, 0.0)


if __name__ == "__main__":
    unittest.main()

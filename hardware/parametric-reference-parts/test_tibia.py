"""Tests of the Aecert source's tibia group (OpenSpec change
parametric-tibia-group, task 2.3).

    uv run --locked --quiet --script hardware/parametric-reference-parts/build.py --test

The tests discover the source afresh, check that all three part files are
declared, and prove that their named dimensions drive the intended solids.
Tibia Support needs no bridge across its STL's line contact at z 5.0
(design.md), so it has no bridge test.
"""

from __future__ import annotations

import unittest

import build
from discovery import discover
from test_build import AECERT

TIBIA_FILES = {
    "tibia_left.py": "Tibia Left",
    "tibia_right.py": "Tibia Right",
    "tibia_support.py": "Tibia Support",
}
PLATE_RAISE = 0.2  # mm added to the shared bar width
INSERT_RAISE = 0.2  # mm added to Tibia Right's insert radius
MIN_CHANGE = 0.01  # mm3 symmetric difference that establishes a change


def load_aecert():
    """Discover a fresh set of part and helper modules."""
    sources, failures = discover(build.HERE, build.REPO)
    return next((s for s in sources if s.name == AECERT), None), failures


def symmetric_difference_volume(a, b) -> float:
    """The volume occupied by exactly one of the two solids."""
    return (a - b).volume + (b - a).volume


class TibiaGroup(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.source, cls.failures = load_aecert()

    def part(self, name, source=None):
        return next(p for p in (source or self.source).parts if p.name == name)

    def test_the_tibia_group_is_declared(self):
        self.assertEqual(self.failures, [])
        self.assertIsNotNone(self.source, f"no source {AECERT}")
        declared = {p.file.name: p.name for p in self.source.parts if p.file.name in TIBIA_FILES}
        for filename, name in TIBIA_FILES.items():
            self.assertEqual(declared.get(filename), name, f"tibia part {name} is not declared in {filename}")
        self.assertEqual(sorted(declared.values()), sorted(TIBIA_FILES.values()))
        for name in TIBIA_FILES.values():
            self.assertEqual(self.part(name).stl, build.REPO / "hardware" / AECERT / "stl" / f"{name}.stl")

    def test_a_shared_plate_dimension_changes_both_sides(self):
        source, failures = load_aecert()
        self.assertEqual(failures, [])
        parts = [self.part(name, source) for name in ("Tibia Left", "Tibia Right")]
        helper = parts[0].build.__globals__["_tibia"]
        self.assertIs(parts[1].build.__globals__["_tibia"], helper)
        original = helper.BAR_WIDTH
        unchanged = {part.name: part.build() for part in parts}
        helper.BAR_WIDTH += PLATE_RAISE
        try:
            changed = {part.name: part.build() for part in parts}
        finally:
            helper.BAR_WIDTH = original
        for part in parts:
            with self.subTest(part=part.name):
                difference = symmetric_difference_volume(unchanged[part.name], changed[part.name])
                self.assertGreater(difference, MIN_CHANGE,
                                   f"{part.name} did not change with _tibia.BAR_WIDTH")

    def test_insert_radius_changes_tibia_right_only(self):
        source, failures = load_aecert()
        self.assertEqual(failures, [])
        left = self.part("Tibia Left", source)
        right = self.part("Tibia Right", source)
        unchanged = {part.name: part.build() for part in (left, right)}
        module = right.build.__globals__
        original = module["INSERT_RADIUS"]
        module["INSERT_RADIUS"] += INSERT_RAISE
        try:
            changed = {part.name: part.build() for part in (left, right)}
        finally:
            module["INSERT_RADIUS"] = original
        self.assertGreater(symmetric_difference_volume(unchanged[right.name], changed[right.name]), MIN_CHANGE,
                           "Tibia Right did not change with INSERT_RADIUS")
        self.assertAlmostEqual(symmetric_difference_volume(unchanged[left.name], changed[left.name]), 0.0, places=6,
                               msg="Tibia Left changed with Tibia Right's INSERT_RADIUS")


if __name__ == "__main__":
    unittest.main()

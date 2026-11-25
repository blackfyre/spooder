"""Tests of the finish table: every part assembly.py loads has a finish, and
the material cards are the ones finish.py names."""

import ast
import re
import unittest
from pathlib import Path

import finish

HERE = Path(__file__).resolve().parent


def assembly_list(name: str) -> list[str]:
    """A list constant of assembly.py, read without FreeCAD."""
    tree = ast.parse((HERE / "assembly.py").read_text())
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name for t in node.targets):
            return ast.literal_eval(node.value)
    raise KeyError(name)


class Finish(unittest.TestCase):
    def test_every_loaded_part_has_a_finish(self):
        loaded = set(assembly_list("STEP_PARTS")) | set(assembly_list("STL_PARTS"))
        self.assertEqual(loaded, set(finish.PRINTED))

    def test_finishes_name_known_materials(self):
        keys = set(finish.PRINTED.values()) | set(finish.MOUNT.values()) | {finish.COVER_INLAYS}
        self.assertLessEqual(keys, set(finish.MATERIALS))

    def test_photo_accents(self):
        red = {part for part, key in finish.PRINTED.items() if key == "red"}
        self.assertEqual(red, {"Servo Mount", "Femur Support", "Tibia Support", "Foot Left", "Foot Right", "Hubcap"})

    def test_cards_match_the_table(self):
        uuids = set()
        for name, uuid in finish.MATERIALS.values():
            text = (HERE / finish.MATERIAL_DIR / f"{name}.FCMat").read_text()
            general = text.split("Models:")[0]
            with self.subTest(card=name):
                self.assertIn(f'UUID: "{uuid}"', general)
                self.assertIn(f'Name: "{name}"', general)
                self.assertRegex(text, r'Density: "1270 kg/m\^3"')
                self.assertTrue(re.search(r'DiffuseColor: "\([0-9., ]+\)"', text))
            uuids.add(uuid)
        self.assertEqual(len(uuids), len(finish.MATERIALS))


if __name__ == "__main__":
    unittest.main()

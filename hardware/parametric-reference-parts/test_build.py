"""Tests of the parametric reference parts' build: the script contract
(discovery.py, task 2.1), the MitCad wrapper (build.py, task 2.2), the
frame and material checks (part_checks.py, tasks 3.1 and 3.2) and the
README comparisons (comparisons.py, task 4.2) and the source READMEs' parts
tables (task 5.2).

    uv run --locked --quiet --script hardware/parametric-reference-parts/build.py --test

No test runs MitCad. Discovery is tested on small JSON scripts written into
temporary sources. The wrapper is tested on recorded MitCad output in
`testdata/` (`info --json` of a feet group design and of Foot Right's
per-part design, `export-script --check` of a model and of a finished
design, recorded with MitCad 0.77.0 from the spike's feet design), mutated
where a test needs a failure, and through the whole flow with a stand-in for
`mitcad cli` that records its calls; the pin check runs the real
`tools/mitcad.sh` against a stand-in AppImage.

The frame and material checks run on recorded answers of MitCad's headless
MCP server (`testdata/mcp-feet.json`: `mount_frames`, `bodies`,
`materials`, `appearances`, `feature` and `edges` of the spike's feet group
design with its root active and of its two per-part designs, recorded with
MitCad 0.77.0; the materials trimmed to the design's own and the
appearances to the three the check reads), and on answers made from
`geometry.py` for Frame Top.

The coxa comparison runs on recorded `faces` answers (`geometry: true`) of
the four coxa parts in the coxa group design (`testdata/mcp-coxa-faces.json`,
recorded with MitCad 0.77.0 from `aecert-hexapod-v1/coxa.json`, each face
trimmed to the fields the comparison reads and its first name), against the
committed source README and record, each mutated where a test needs a
failure.

The frame comparison runs the same way on recorded `faces` answers of Frame
Top, Frame Bottom, the Servo Mount and the Bearing Axle Mount in the frame
group design (`testdata/mcp-frame-faces.json`, recorded with MitCad 0.77.0
from `aecert-hexapod-v1/frame.json`, each face trimmed the same way and the
plates' to their cylindrical faces), against the committed record.
"""

from __future__ import annotations

import copy
import hashlib
import io
import json
import math
import os
import stat
import subprocess
import tempfile
import time
import unittest
from contextlib import redirect_stdout
from pathlib import Path
from unittest import mock

import build
import comparisons
import part_checks
from discovery import discover

HERE = Path(__file__).resolve().parent
TESTDATA = HERE / "testdata"
NO_GEOMETRY = HERE / "testdata" / "no-geometry.py"  # absent: the frames are not compared with geometry.py
SOURCE = "aecert-hexapod-v1"
STLS = ("Foot Left", "Foot Right", "Foot Tip")


def quiet(fn, *a, **kw):
    out = io.StringIO()
    with redirect_stdout(out):
        value = fn(*a, **kw)
    return value, out.getvalue()


def recorded(name: str):
    text = (TESTDATA / name).read_text()
    return json.loads(text) if name.endswith(".json") else text


def done(stdout: str = "", returncode: int = 0, stderr: str = "") -> subprocess.CompletedProcess:
    return subprocess.CompletedProcess([], returncode, stdout, stderr)


def component(name: str) -> dict:
    return {"cmd": "create_component", "name": name}


def feature(uid: str, definition: dict, component: str = "C1") -> dict:
    return {"cmd": "add_feature", "uid": uid, "name": uid, "component": component, "def": definition}


SKETCH = feature("F1", {"type": "sketch", "plane": "xy",
                        "entities": [{"id": "p1", "type": "point", "at": [0, 0], "fixed": True}],
                        "constraints": [], "dimensions": []})
FINISH = [
    {"cmd": "create_material", "id": "petg_black", "name": "PETG Black", "density": 1.27, "class": "fdm_plastic",
     "appearance": "filament_black", "filament": {"filament_type": "PETG"}},
    {"cmd": "set_body_material", "uid": "F2.b0", "material": "petg_black"},
]


class Temp(unittest.TestCase):
    """A temporary repository (`repo`) with the reference folder
    `hardware/aecert-hexapod-v1/stl/` and a tooling root (`root`)."""

    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.repo = Path(self._tmp.name)
        self.root = self.repo / "tooling"
        self.root.mkdir()
        stl = self.repo / "hardware" / SOURCE / "stl"
        stl.mkdir(parents=True)
        for name in STLS:
            (stl / f"{name}.stl").write_text("solid\nendsolid\n")

    def tearDown(self):
        self._tmp.cleanup()

    def write(self, rel: str, steps) -> Path:
        path = self.root / SOURCE / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text(steps if isinstance(steps, str) else json.dumps(steps))
        return path

    def group(self, name: str = "feet", steps=None, finish=None, checks=None) -> None:
        """A group script with its finish and check scripts (None: the
        default; False: left out)."""
        self.write(f"{name}.json", steps if steps is not None else [component("Foot Left"), SKETCH])
        if finish is not False:
            self.write(f"finish/{name}.json", finish if finish is not None else FINISH)
        if checks is not False:
            self.write(f"checks/{name}.json", checks if checks is not None else [{"expect": {"body": "Foot Left"}}])

    def discover(self):
        return discover(self.root, self.repo)


# --- 2.1 the script contract -------------------------------------------------


class Contract(Temp):
    def refused(self, steps, *needles):
        self.group(steps=steps)
        _, failures = self.discover()
        self.assertTrue(failures, "the script was accepted")
        for needle in needles:
            self.assertTrue(any(needle in f for f in failures), f"{needle!r} not in {failures}")
        return failures

    def test_a_valid_pair_is_accepted(self):
        self.group(steps=[component("Foot Left"), SKETCH, component("Foot Right")])
        sources, failures = self.discover()
        self.assertEqual(failures, [])
        self.assertEqual([s.name for s in sources], [SOURCE])
        (group,) = sources[0].groups
        self.assertEqual((group.name, group.parts), ("feet", ["Foot Left", "Foot Right"]))
        self.assertEqual(group.finish, self.root / SOURCE / "finish" / "feet.json")
        self.assertEqual(group.checks, self.root / SOURCE / "checks" / "feet.json")

    def test_import_file_is_refused_naming_the_script_and_the_step(self):
        self.refused([component("Foot Left"), {"cmd": "import_file", "path": "../stl/Foot Left.stl"}],
                     f"{SOURCE}/feet.json: step 1", "'import_file' is refused")

    def test_insert_component_is_refused(self):
        self.refused([component("Foot Left"), SKETCH, {"cmd": "insert_component", "path": "x.mitcad"}],
                     f"{SOURCE}/feet.json: step 2", "'insert_component'")

    def test_mesh_convert_is_refused(self):
        self.refused([component("Foot Left"), feature("F2", {"type": "mesh_convert", "body": "B1"})],
                     f"{SOURCE}/feet.json: step 1", "'mesh_convert'")

    def test_every_refused_name_in_any_nesting_or_letter_case(self):
        for i, step in enumerate([
            {"cmd": "Import_File", "path": "a.stl"},
            {"cmd": " paste_new "},
            {"cmd": "import_parameters_csv", "path": "p.csv"},
            {"cmd": "import_table_csv", "path": "t.csv"},
            {"cmd": "sketch.import_points", "path": "p.csv"},
            feature("F2", {"type": "base", "bodies": []}),
            feature("F2", {"type": "MESH_SMOOTH"}),
            {"cmd": "batch", "commands": [{"cmd": "import_file", "path": "a.stl"}]},
            feature("F2", {"type": "sketch", "plane": "xy", "entities": [{"type": "import_points", "path": "p"}]}),
        ]):
            with self.subTest(step=step):
                self.group(name=f"g{i}", steps=[component("Foot Left"), step])
                _, failures = self.discover()
                self.assertTrue(any(f"g{i}.json: step 1" in f and "is refused" in f for f in failures), failures)
                for p in (self.root / SOURCE).rglob(f"g{i}.json"):
                    p.unlink()

    def test_a_fixed_sketch_plane_is_refused(self):
        sketch = copy.deepcopy(SKETCH)
        sketch["def"]["plane"] = {"origin": [0, 0, 5], "normal": [0, 0, 1]}
        self.refused([component("Foot Left"), sketch], f"{SOURCE}/feet.json: step 1", "a fixed plane")

    def test_a_fixed_point_and_a_fixed_definition_are_refused(self):
        self.refused([component("Foot Left"), feature("F2", {"type": "joint_origin", "geometry": {"point": [1, 2, 3]},
                                                            "mount": {"name": "foot", "kind": "face"}})],
                     "step 1: a fixed point")
        self.refused([component("Foot Left"),
                      feature("F2", {"type": "construction_plane", "definition": {"type": "fixed", "z": 1}})],
                     "step 1: a reference of type 'fixed'")

    def test_a_fixed_reference_in_every_written_form_is_refused(self):
        sketch = copy.deepcopy(SKETCH)
        sketch["def"]["plane"] = {"type": "fixed", "z": 5}
        for i, step in enumerate([
            feature("F2", {"type": "joint_origin", "geometry": {"point": ["1 mm", "2 mm", "3 mm"]}}),
            feature("F2", {"type": "joint_origin", "geometry": {"point": ["X0", "Y0", "0 mm"]}}),
            feature("F2", {"type": "revolve", "axis": {"origin": [0, 0, 0], "direction": [0, 0, 1]}}),
            feature("F2", {"type": "construction_axis", "definition": {"origin": ["1 mm", "0 mm", "0 mm"]}}),
            sketch,
            feature("F2", {"type": "joint_origin", "geometry": {"sketch": "F1", "curve": "c1"},
                           "frame_override": {"origin": {"x": 1, "y": 2, "z": 3}}}),
            feature("F2", {"type": "joint_origin", "geometry": {"sketch": "F1", "curve": "c1"},
                           "frame_override": {"origin": "V1", "z_axis": [0, 0, 1]}}),
            feature("F2", {"type": "construction_point", "point": {"x": 1, "y": "2 mm", "z": 3}}),
            feature("F2", {"type": "sketch", "plane": {"placed": {"origin": [0, 0, 5], "normal": [0, 0, 1]}},
                           "entities": []}),
            feature("F2", {"type": "construction_plane", "placed": {"origin": [0, 0, 5], "normal": [0, 0, 1]}}),
        ]):
            with self.subTest(step=step):
                self.group(name=f"g{i}", steps=[component("Foot Left"), step])
                _, failures = self.discover()
                self.assertTrue(any(f"g{i}.json: step 1: a fixed" in f or f"g{i}.json: step 1: a reference of type"
                                    in f for f in failures), failures)
                for p in (self.root / SOURCE).rglob(f"g{i}.json"):
                    p.unlink()

    def test_a_face_sketch_placement_and_an_expectation_are_not_fixed_references(self):
        sketch = copy.deepcopy(SKETCH)
        sketch["def"]["plane"] = {"face": "F2:top", "body": "F2.b0",
                                  "placed": {"origin": [0, 0, 7.45], "x_axis": [1, 0, 0], "y_axis": [0, 1, 0]}}
        expect = {"expect": {"query": {"query": "datum", "uid": "F3"}, "result": {"origin": [0, 0, 30]}}}
        self.group(steps=[component("Foot Left"), sketch, expect])
        self.assertEqual(self.discover()[1], [])

    def test_fixed_lines_and_paths_are_refused(self):
        for i, path in enumerate([{"start": [0, 0, 0], "end": [0, 0, 10]},
                                  {"helix": {"center": [0, 0, 0], "axis": [0, 0, 1], "radius": 3, "pitch": 1}},
                                  {"fixed_curves": [{"type": "spline", "poles": [[0, 0, 0], [1, 2, 0], [3, 0, 0]]}]},
                                  {"type": "fixed"}]):
            with self.subTest(path=path):
                self.group(name=f"p{i}", steps=[component("Foot Left"), feature("F2", {"type": "sweep", "path": path})])
                _, failures = self.discover()
                needle = ("a fixed line", "a fixed path (helix)", "a fixed path (fixed_curves)",
                          "a reference of type 'fixed'")[i]
                self.assertTrue(any(f"p{i}.json: step 1: {needle}" in f for f in failures), failures)
                for p in (self.root / SOURCE).rglob(f"p{i}.json"):
                    p.unlink()

    def test_a_command_outside_the_group_commands_or_naming_a_file_is_refused(self):
        cases = [({"cmd": "insert_board", "board": "B1"}, "command 'insert_board' is refused in a group script"),
                 ({"cmd": "post_cut_sheet", "drawing": "D1"}, "command 'post_cut_sheet' is refused in a group script"),
                 ({"cmd": "set_body_material", "uid": "F2.b0"}, "command 'set_body_material' is refused in a group"),
                 (feature("F2", {"type": "derived_part", "design": "a"}), "type 'derived_part' is refused"),
                 (feature("F2", {"type": "PASTE_body"}), "type 'PASTE_body' is refused"),
                 (feature("F2", {"type": "link_design"}), "type 'link_design' is refused"),
                 (feature("F2", {"type": "sketch", "plane": "xy", "font_file": {"path": "f.ttf"}, "entities": [],
                                 "constraints": [], "dimensions": []}), "path 'f.ttf' is refused")]
        for i, (step, needle) in enumerate(cases):
            with self.subTest(step=step):
                self.group(name=f"r{i}", steps=[component("Foot Left"), step])
                _, failures = self.discover()
                self.assertTrue(any(f"r{i}.json: step 1: {needle}" in f for f in failures), failures)
                for p in (self.root / SOURCE).rglob(f"r{i}.json"):
                    p.unlink()

    def test_a_command_that_writes_a_file_is_refused_in_group_and_check_scripts(self):
        save = {"cmd": "save_component_as_design", "component": "Foot Left", "path": "../step/x.mitcad"}
        self.group(steps=[component("Foot Left"), save])
        self.assertTrue(any("feet.json: step 1: command 'save_component_as_design' is refused (it writes a file"
                            in f for f in self.discover()[1]))
        for i, step in enumerate([save, {"cmd": "Export_Step", "path": "x.step"},
                                  {"cmd": "batch", "commands": [{"cmd": "write_file", "path": "x"}]},
                                  {"cmd": "post_cut_sheet", "drawing": "CutSheet1", "path": "/home/u/x.nc"}]):
            with self.subTest(step=step):
                self.group(name=f"c{i}", checks=[{"cmd": "set_parameter", "name": "W", "expression": "1 mm"}, step])
                _, failures = self.discover()
                self.assertTrue(any(f"checks/c{i}.json: step 1:" in f and ("it writes a file" in f
                                    or "reads or writes no file" in f) for f in failures), failures)
                for p in (self.root / SOURCE).rglob(f"c{i}.json"):
                    p.unlink()

    def test_a_script_exported_by_mitcad_passes_the_contract(self):
        # Recorded from MitCad 0.77.0's export-script of a design in inches
        # with a parameter group, a hidden plane, a timeline group, a
        # suppressed feature, a copied occurrence and the marker.
        steps = recorded("export-script-commands.json")
        self.assertEqual({s["cmd"] for s in steps if "cmd" in s},
                         {"set_units", "create_component", "add_parameter", "add_feature", "set_feature_visible",
                          "group_features", "suppress_feature", "rename_body", "copy_occurrence", "set_marker"})
        self.group(steps=steps)
        self.assertEqual(self.discover()[1], [])

    def test_a_check_script_with_set_parameter_and_expectations_is_accepted(self):
        self.group(checks=[{"cmd": "set_parameter", "name": "W", "expression": "1.3 mm"},
                           {"expect": {"query": {"query": "components"},
                                       "result": {"occurrences": [{"path": "O1/O3"}]}}},
                           {"expect": {"body": "Foot Left"}}, {"comment": "the flexure"}])
        self.assertEqual(self.discover()[1], [])

    def test_a_part_added_to_the_group_and_finish_scripts_alone_is_found(self):
        # Spec "A part file is added": the check script is left as it was.
        self.group(steps=[component("Foot Left"), SKETCH])
        self.assertEqual(self.discover()[1], [])
        checks = (self.root / SOURCE / "checks" / "feet.json").read_bytes()
        self.write("feet.json", [component("Foot Left"), SKETCH, component("Foot Tip")])
        self.write("finish/feet.json", FINISH + [{"cmd": "set_body_material", "uid": "F4.b0", "material": "petg_black"}])
        sources, failures = self.discover()
        self.assertEqual(failures, [])
        self.assertEqual(sources[0].groups[0].parts, ["Foot Left", "Foot Tip"])
        self.assertEqual((self.root / SOURCE / "checks" / "feet.json").read_bytes(), checks)

    def test_a_nested_create_component_is_a_part_too(self):
        self.refused([component("Foot Left"), {"cmd": "batch", "commands": [component("Foot Left")]}],
                     "part 'Foot Left' is created twice")

    def test_a_sketch_own_fixed_point_is_accepted(self):
        # A sketch's origin point, fixed in sketch coordinates, follows its plane.
        self.group(steps=[component("Foot Left"), SKETCH])
        self.assertEqual(self.discover()[1], [])

    def test_a_group_script_whose_design_holds_no_part_fails(self):
        self.refused([SKETCH], "feet.json: its design holds no part")

    def test_a_component_named_after_no_stl_fails(self):
        self.refused([component("Foot Left"), component("Foot Middle")],
                     "component 'Foot Middle' is named after no STL")

    def test_a_part_declared_twice_fails(self):
        self.refused([component("Foot Left"), component("Foot Left")], "part 'Foot Left' is created twice")

    def test_a_part_declared_in_two_groups_fails(self):
        self.group("feet")
        self.group("tips", steps=[component("Foot Left")])
        _, failures = self.discover()
        self.assertTrue(any("tips.json: part 'Foot Left' is also created in" in f for f in failures), failures)

    def test_a_group_script_without_its_finish_script_fails(self):
        self.group(finish=False)
        _, failures = self.discover()
        self.assertEqual(failures, [f"{SOURCE}/feet.json: no finish script {SOURCE}/finish/feet.json"])

    def test_a_group_script_without_its_check_script_fails(self):
        self.group(checks=False)
        _, failures = self.discover()
        self.assertEqual(failures, [f"{SOURCE}/feet.json: no check script {SOURCE}/checks/feet.json"])

    def test_a_finish_script_without_its_group_script_fails(self):
        self.group()
        self.write("finish/tips.json", FINISH)
        _, failures = self.discover()
        self.assertEqual(failures, [f"{SOURCE}/finish/tips.json: no group script tips.json beside finish/"])

    def test_a_finish_script_holding_add_feature_fails(self):
        self.group(finish=FINISH + [SKETCH])
        _, failures = self.discover()
        self.assertEqual(len(failures), 1, failures)
        self.assertIn(f"{SOURCE}/finish/feet.json: step 2: command 'add_feature' is refused in a finish script",
                      failures[0])

    def test_a_check_script_without_its_group_script_fails(self):
        self.group()
        self.write("checks/tips.json", [])
        _, failures = self.discover()
        self.assertEqual(failures, [f"{SOURCE}/checks/tips.json: no group script tips.json beside checks/"])

    def test_a_finish_step_with_a_command_that_is_not_text_fails(self):
        self.group(finish=[{"cmd": ["add_feature"]}])
        _, failures = self.discover()
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("finish/feet.json: step 0: command ['add_feature'] is refused", failures[0])

    def test_a_folder_of_scripts_that_is_not_a_source_fails(self):
        self.group()
        stray = self.root / "new-src"
        stray.mkdir()
        (stray / "frame.json").write_text(json.dumps([component("X")]))
        _, failures = self.discover()
        self.assertEqual(failures, ["new-src: holds JSON scripts but is not a source (no reference folder "
                                    "hardware/new-src/stl, finish/ or checks/)"])

    def test_scripts_no_group_would_build_fail(self):
        self.group()
        (self.root / "feet.json").write_text("[]")
        (self.root / SOURCE / "parts").mkdir()
        (self.root / SOURCE / "parts" / "frame.json").write_text("[]")
        (self.root / SOURCE / "Tips.JSON").write_text("[]")
        (self.root / ".vscode").mkdir()
        (self.root / ".vscode" / "settings.json").write_text("{}")
        hidden = self.root / ".wip"
        (hidden / "finish").mkdir(parents=True)
        (hidden / "parts").mkdir()
        (hidden / "parts" / "x.json").write_text("[]")
        scratch = self.repo / "scratch"
        scratch.mkdir()
        (scratch / "frame.json").write_text("[]")
        (self.root / "new-src").symlink_to(scratch, target_is_directory=True)
        _, failures = self.discover()
        failures = [f for f in failures if not f.startswith(".wip: no reference folder")]
        self.assertEqual(sorted(failures), sorted([
            "feet.json: a script beside build.py belongs in a source folder",
            f"{SOURCE}/parts/frame.json: a script lies beside the group scripts or in finish/ or checks/, not in "
            "another folder",
            f"{SOURCE}/Tips.JSON: a script's name ends in .json, in lower case",
            ".wip/parts/x.json: a script lies beside the group scripts or in finish/ or checks/, not in another folder",
            "new-src: holds JSON scripts but is a symbolic link, not a source folder"]))

    def test_a_finish_script_holding_a_nested_command_fails(self):
        nested = dict(FINISH[1], then={"cmd": "import_file", "path": "a.stl"})
        self.group(finish=[FINISH[0], nested])
        _, failures = self.discover()
        self.assertTrue(any("finish/feet.json: step 1: command 'import_file'" in f for f in failures), failures)

    def test_a_script_that_does_not_parse_fails(self):
        self.group(steps="[{")
        _, failures = self.discover()
        self.assertTrue(any(f"{SOURCE}/feet.json: does not parse as JSON" in f for f in failures), failures)

    def test_a_symlinked_source_fails(self):
        self.group()
        (self.root / "linked").symlink_to(self.root / SOURCE, target_is_directory=True)
        sources, failures = self.discover()
        self.assertEqual([s.name for s in sources], [SOURCE])
        self.assertIn("linked: a source is a folder here, not a symbolic link", failures)

    def test_the_committed_source_passes_the_contract(self):
        _, failures = discover(HERE, build.REPO)
        self.assertEqual(failures, [])


# --- 2.2 the wrapper on recorded output -------------------------------------


class RoundTrip(unittest.TestCase):
    def test_the_recorded_model_round_trip_passes(self):
        self.assertEqual(build.round_trip_failures("feet", done(recorded("export-script-model.txt"))), [])

    def test_a_difference_fails_naming_the_group_and_the_first_difference(self):
        first = recorded("export-script-model.txt").splitlines()[0]
        text = f"{first}\nfeature F12: volume 10.0 against 12.0\nfeature F13: missing\n"
        self.assertEqual(build.round_trip_failures("feet", done(text, 1)),
                         ["feet: export-script --check: exit 1: feature F12: volume 10.0 against 12.0"])

    def test_a_non_zero_exit_without_a_difference_line_names_the_last_line(self):
        self.assertEqual(build.round_trip_failures("feet", done("", 5, "mitcad-cli: imported bodies\n")),
                         ["feet: export-script --check: exit 5: mitcad-cli: imported bodies"])

    def test_the_first_difference_is_the_first_line_after_the_export_report(self):
        text = "Exported 3 features (9 steps) to build/cad/replay/feet.json\nfeature F2: 6 faces against 7\n"
        self.assertEqual(build.round_trip_failures("feet", done(text, 1)),
                         ["feet: export-script --check: exit 1: feature F2: 6 faces against 7"])

    def test_an_omitted_line_fails_with_exit_zero(self):
        failures = build.round_trip_failures("feet", done(recorded("export-script-finished.txt")))
        self.assertEqual(failures, ["feet: export-script: Omitted: appearances (1)",
                                    "feet: export-script: Omitted: bodies' visibility, materials and appearances (2)",
                                    "feet: export-script: Omitted: materials (2)"])

    def test_a_skipped_line_fails_with_exit_zero(self):
        text = recorded("export-script-model.txt") + "Skipped: F9 (a linked component)\n"
        self.assertEqual(build.round_trip_failures("feet", done(text)),
                         ["feet: export-script: Skipped: F9 (a linked component)"])


class Timeline(unittest.TestCase):
    def setUp(self):
        self.group = recorded("info-feet-group.json")
        self.part = recorded("info-foot-right-part.json")

    def test_the_recorded_group_design_passes(self):
        self.assertEqual(build.timeline_failures("groups/feet.mitcad", self.group), [])
        self.assertEqual(build.component_failures("groups/feet.mitcad", self.group, ["Foot Left", "Foot Right"]), [])

    def test_a_base_feature_fails_a_group_design_naming_the_design_and_the_step(self):
        self.group["timeline"]["features"].insert(0, {"uid": "F0", "name": "Base1", "type": "base", "status": "ok"})
        self.assertEqual(build.timeline_failures("groups/feet.mitcad", self.group),
                         ["groups/feet.mitcad: step F0 (Base1) is a base feature; a group design holds none"])

    def test_a_base_feature_passes_in_a_per_part_design(self):
        self.assertEqual(self.part["timeline"]["features"][0]["type"], "base")
        self.assertEqual(build.timeline_failures("parts/Foot Right.mitcad", self.part, allow_base=True), [])
        # The same design read as a group design fails, so the pass is the rule's.
        self.assertTrue(build.timeline_failures("parts/Foot Right.mitcad", self.part))

    def test_a_sketch_with_dof_1_fails_naming_the_design_the_sketch_and_its_dof(self):
        sketch = next(f for f in self.group["timeline"]["features"] if f["uid"] == "F4")
        sketch["dof"] = 1
        self.assertEqual(build.timeline_failures("groups/feet.mitcad", self.group),
                         ["groups/feet.mitcad: sketch F4 (Flexure cuts) has 1 degree(s) of freedom; every sketch is "
                          "fully constrained (dof 0)"])

    def test_a_sketch_without_a_dof_fails(self):
        sketch = next(f for f in self.group["timeline"]["features"] if f["uid"] == "F4")
        del sketch["dof"]
        self.assertEqual(len(build.timeline_failures("groups/feet.mitcad", self.group)), 1)

    def test_a_failed_feature_fails(self):
        self.group["timeline"]["features"][1].update(status="error", error="no profile")
        failures = build.timeline_failures("groups/feet.mitcad", self.group)
        self.assertEqual(failures, ["groups/feet.mitcad: step F2 (Boss) did not compute: error: no profile"])

    def test_a_part_placed_0_1_mm_off_the_identity_fails_naming_the_part(self):
        occ = next(o for o in self.group["components"]["occurrences"] if o["name"] == "Foot Right:1")
        occ["world"][1][3] = 0.1
        failures = build.component_failures("groups/feet.mitcad", self.group, ["Foot Left", "Foot Right"])
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("part 'Foot Right' is placed off the identity by 0.1", failures[0])

    def test_a_turned_part_fails(self):
        occ = next(o for o in self.group["components"]["occurrences"] if o["name"] == "Foot Left:1")
        occ["world"][0][:2], occ["world"][1][:2] = [0.0, -1.0], [1.0, 0.0]
        failures = build.component_failures("groups/feet.mitcad", self.group, ["Foot Left", "Foot Right"])
        self.assertTrue(any("'Foot Left' is placed off the identity" in f for f in failures), failures)

    def test_two_components_with_a_part_name_fail(self):
        comps = self.group["components"]["components"]
        twin = dict(next(c for c in comps if c["name"] == "Foot Right"), uid="C3")
        comps.append(twin)
        failures = build.component_failures("groups/feet.mitcad", self.group, ["Foot Left", "Foot Right"])
        self.assertIn("groups/feet.mitcad: 2 components are named 'Foot Right'; a part is one component", failures)

    def test_a_visible_base_body_fails_a_per_part_design(self):
        frozen = next(b for b in self.part["bodies"] if b["uid"] == "F1.b0")
        del frozen["visible"]
        self.assertEqual(build.timeline_failures("parts/Foot Right.mitcad", self.part, allow_base=True),
                         ["parts/Foot Right.mitcad: body 'Foot Left (2)' (F1.b0) of a base feature is visible; only "
                          "hidden frozen references may be base bodies"])

    def test_a_base_feature_without_a_listed_body_fails_a_per_part_design(self):
        del self.part["bodies"]
        self.assertEqual(build.timeline_failures("parts/Foot Right.mitcad", self.part, allow_base=True),
                         ["parts/Foot Right.mitcad: base feature F1 lists no body, so its bodies cannot be checked "
                          "hidden"])

    def test_a_missing_part_and_a_stray_component_fail(self):
        self.assertEqual(build.component_failures("groups/feet.mitcad", self.group, ["Foot Left", "Foot Tip"]),
                         ["groups/feet.mitcad: component 'Foot Right' is not a part (named after no reference STL)",
                          "groups/feet.mitcad: part 'Foot Tip' has no component"])


# --- 2.2 the pin --------------------------------------------------------------


class Pin(Temp):
    def fake_appimage(self, version: str) -> tuple[Path, Path]:
        """A stand-in AppImage that reports `version` and logs each call."""
        log = self.repo / "calls.log"
        exe = self.repo / "Mitcad.AppImage"
        exe.write_text(f'#!/bin/sh\necho "$*" >> "{log}"\n'
                       f'if [ "$*" = "cli --version" ]; then echo "mitcad-cli {version}"; fi\n')
        exe.chmod(exe.stat().st_mode | stat.S_IXUSR)
        return exe, log

    def stopped(self, version: str) -> str:
        exe, log = self.fake_appimage(version)
        self.group(steps=[{"cmd": "import_file", "path": "a.stl"}])  # the scan would fail if it ran
        (self.repo / "build" / "cad" / "models").mkdir(parents=True)
        with mock.patch.dict(os.environ, {"MITCAD": str(exe)}), \
                mock.patch.object(build, "discover", side_effect=AssertionError("the scan ran")) as scan:
            code, out = quiet(build.main, [], root=self.root, repo_root=self.repo,
                              locate=lambda _repo: build.locate(build.REPO))
        self.assertEqual(code, 1)
        scan.assert_not_called()
        self.assertNotIn("is refused", out)
        # MitCad was asked its version and nothing else; nothing was cleared.
        self.assertEqual(log.read_text().splitlines(), ["cli --version"])
        self.assertTrue((self.repo / "build" / "cad" / "models").is_dir())
        return out

    def test_another_version_stops_the_build_naming_it_and_the_pin(self):
        out = self.stopped("0.76.0")
        self.assertIn("is mitcad-cli 0.76.0, the pin is mitcad-cli 0.77.0", out)

    def test_a_wrong_checksum_stops_the_build_naming_it_and_the_pin(self):
        out = self.stopped("0.77.0")
        exe = self.repo / "Mitcad.AppImage"
        found = hashlib.sha256(exe.read_bytes()).hexdigest()
        self.assertIn(f"has SHA-256 {found}, MitCad 0.77.0's is "
                      "086464a484ec87c5a4b5d31fc31b36765fc18183c7c3a24979f4fde55d27c9f5", out)


# --- 2.2 the flow, with a stand-in for mitcad cli ----------------------------


class FakeMitcad(build.Mitcad):
    """Answers `mitcad cli` with the recorded output: `run --save` writes a
    design, `run --open` writes to the design it opens (as a save in place
    would), the per-part script writes each part's design."""

    def __init__(self, fail_checks: bool = False, mcp_answers: dict | None = None):
        super().__init__("mitcad")
        self.calls: list[list[str]] = []
        self.fail_checks = fail_checks
        self.mcp_answers = mcp_answers if mcp_answers is not None else recorded_mcp()

    def cli(self, *args) -> subprocess.CompletedProcess:
        args = [str(a) for a in args]
        self.calls.append(args)
        command = args[0]
        if command == "run":
            script = Path(args[1])
            opened = Path(args[args.index("--open") + 1]) if "--open" in args else None
            saved = Path(args[args.index("--save") + 1]) if "--save" in args else None
            if opened is not None:
                with opened.open("ab") as f:
                    f.write(b" +" + script.name.encode())
            if script.parent.name == "checks" and self.fail_checks:
                return done("", 1, "mitcad-cli: steps[1]: expected a body Foot Middle")
            for step in json.loads(script.read_text()):
                if step.get("cmd") == "save_component_as_design":
                    Path(step["path"]).write_bytes(b"part " + step["component"].encode())
            if saved is not None:
                saved.write_bytes((opened.read_bytes() if opened else b"design") + b" " + script.name.encode())
            return done("{}" if "--json" in args else "")
        if command == "info":
            design = Path(args[1])
            return done(json.dumps(recorded("info-foot-right-part.json" if design.parent.name == "parts"
                                            else "info-feet-group.json")))
        if command == "export-script":
            return done(recorded("export-script-model.txt"))
        raise AssertionError(f"unexpected mitcad cli {args}")

    def mcp(self, workspace: Path) -> "FakeServer":
        self.calls.append(["mcp", str(workspace)])
        return FakeServer(self.mcp_answers)

    def opened(self) -> dict[str, Path]:
        """The design each `run --open` received, by script name."""
        return {Path(c[1]).parent.name + "/" + Path(c[1]).name: Path(c[c.index("--open") + 1])
                for c in self.calls if c[0] == "run" and "--open" in c}


class FakeDocument:
    """A design's recorded MCP answers, by query."""

    def __init__(self, answers: dict):
        self.answers = answers

    def query(self, q: dict):
        key = json.dumps(q, sort_keys=True)
        if key not in self.answers:
            raise build.McpError(f"no recorded answer to {key}")
        return self.answers[key]


class FakeServer:
    def __init__(self, answers: dict):
        self.answers, self.closed = answers, False

    def open(self, design: Path) -> FakeDocument:
        key = "groups/feet" if design.parent.name == "frames" else f"parts/{design.stem}"
        return FakeDocument(self.answers[key])

    def close(self) -> None:
        self.closed = True


def recorded_mcp() -> dict:
    """The recorded MCP answers, with Foot Right's frame turned to the frame
    table's convention (x towards its post, -x), as the port places it; the
    spike's frame kept Foot Left's axes."""
    answers = recorded("mcp-feet.json")
    for key in ("groups/feet", "parts/Foot Right"):
        for f in answers[key][MOUNT_FRAMES]["frames"]:
            if f["occurrence"] in ("Foot Right:1", ""):
                f["frame"]["x_axis"], f["frame"]["y_axis"] = [-1.0, 0.0, 0.0], [0.0, -1.0, 0.0]
    return answers


MOUNT_FRAMES = json.dumps({"query": "mount_frames"})
BODIES = json.dumps({"query": "bodies"})
MATERIALS = json.dumps({"query": "materials"})
APPEARANCES = json.dumps({"query": "appearances"})
SOURCE_README = f"""# Feet

## Mount frames

### Foot Left

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `foot` | rigid | Tibia Right `foot` | the screw hole's axis | `frame((*FOOT_HOLE, 0), sub((*FOOT_POST, 0), (*FOOT_HOLE, 0)), Z)` |

### Foot Right

| Frame | Kind | Mates with | Geometry | geometry.py |
|---|---|---|---|---|
| `foot` | rigid | Tibia Left `foot` | the screw hole's axis | `frame((2 * FOOT_MIRROR_X - FOOT_HOLE[0], FOOT_HOLE[1] + FOOT_RIGHT_OFFSET_Y, 0), neg(X), Z)` |
"""


class Flow(Temp):
    def setUp(self):
        super().setUp()
        self.group(steps=[component("Foot Left"), SKETCH, component("Foot Right")])
        (self.root / SOURCE / "README.md").write_text(SOURCE_README)
        self.paths = build.Paths(self.repo)

    def build(self, mitcad: FakeMitcad, **kw):
        kw.setdefault("geometry_path", NO_GEOMETRY)
        return quiet(build.main, [], root=self.root, repo_root=self.repo, locate=lambda _repo: mitcad, **kw)

    def test_a_passing_build_writes_every_design_and_the_stamp(self):
        mitcad = FakeMitcad()
        code, out = self.build(mitcad)
        self.assertEqual(code, 0, out)
        for path in (self.paths.model("feet"), self.paths.group("feet"), self.paths.part("Foot Left"),
                     self.paths.part("Foot Right")):
            self.assertTrue(path.is_file(), path)
        # The round trip writes its scratch file, never the committed script.
        rt = next(c for c in mitcad.calls if c[0] == "export-script")
        self.assertEqual(rt, ["export-script", str(self.paths.model("feet")), str(self.paths.replay("feet")),
                              "--check"])

    def test_the_committed_scripts_are_byte_identical_after_a_build(self):
        scripts = [self.root / SOURCE / "feet.json", self.root / SOURCE / "finish" / "feet.json",
                   self.root / SOURCE / "checks" / "feet.json"]
        before = [p.read_bytes() for p in scripts]
        code, out = self.build(FakeMitcad())
        self.assertEqual(code, 0, out)
        self.assertEqual([p.read_bytes() for p in scripts], before)

    def test_every_run_on_a_built_design_receives_a_copy(self):
        mitcad = FakeMitcad()
        designs = {}

        def snapshot(fn):
            def wrapped(*args):
                for p in (self.paths.model("feet"), self.paths.group("feet")):
                    if p.is_file():
                        designs.setdefault(p, []).append(p.read_bytes())
                return fn(*args)
            return wrapped

        mitcad.cli = snapshot(mitcad.cli)
        code, out = self.build(mitcad)
        self.assertEqual(code, 0, out)
        opened = mitcad.opened()
        self.assertEqual(opened, {"finish/feet.json": self.paths.finish_copy("feet"),
                                  "checks/feet.json": self.paths.check_copy("feet"),
                                  "save/feet.json": self.paths.save_copy("feet"),
                                  "frames/feet.json": self.paths.frames_copy("feet")})
        for p in opened.values():
            self.assertNotIn(p, (self.paths.model("feet"), self.paths.group("feet")))
        # Each design, once written by its own run --save, never changes.
        for p in (self.paths.model("feet"), self.paths.group("feet")):
            self.assertEqual(len(set(designs[p] + [p.read_bytes()])), 1, p)

    def test_the_stamp_holds_each_committed_script_sha256(self):
        code, out = self.build(FakeMitcad())
        self.assertEqual(code, 0, out)
        scripts = {f"tooling/{SOURCE}/feet.json": self.root / SOURCE / "feet.json",
                   f"tooling/{SOURCE}/finish/feet.json": self.root / SOURCE / "finish" / "feet.json"}
        self.assertEqual(json.loads(self.paths.stamp.read_text()),
                         {"scripts": {k: hashlib.sha256(p.read_bytes()).hexdigest() for k, p in scripts.items()}})

    def test_a_failed_check_leaves_no_stamp_of_an_earlier_run(self):
        code, out = self.build(FakeMitcad())
        self.assertEqual(code, 0, out)
        self.assertTrue(self.paths.stamp.is_file())
        code, out = self.build(FakeMitcad(fail_checks=True))
        self.assertEqual(code, 1)
        self.assertIn("feet: run checks/feet.json: exit 1: mitcad-cli: steps[1]: expected a body Foot Middle", out)
        self.assertFalse(self.paths.stamp.exists())

    def test_mitcad_runs_and_the_stamp_records_the_scanned_bytes(self):
        committed = {"script": self.root / SOURCE / "feet.json",
                     "finish": self.root / SOURCE / "finish" / "feet.json",
                     "checks": self.root / SOURCE / "checks" / "feet.json"}
        scanned = {k: p.read_bytes() for k, p in committed.items()}
        mitcad = FakeMitcad()
        inner = mitcad.cli

        def edit_during_the_build(*args):
            # An export from the GUI rewrites every script while the build runs.
            for p in committed.values():
                p.write_text(json.dumps([{"cmd": "import_file", "path": "a.stl"}]))
            return inner(*args)

        mitcad.cli = edit_during_the_build
        code, out = self.build(mitcad)
        self.assertEqual(code, 0, out)
        runs = {Path(c[1]) for c in mitcad.calls if c[0] == "run"}
        self.assertEqual(runs, {self.paths.script("feet"), self.paths.script("feet", "finish"),
                                self.paths.script("feet", "checks"), self.paths.save_script("feet"),
                                self.paths.frames_script("feet")})
        for kind in committed:
            self.assertEqual(self.paths.script("feet", kind).read_bytes(), scanned[kind], kind)
        self.assertEqual(json.loads(self.paths.stamp.read_text())["scripts"],
                         {f"tooling/{SOURCE}/feet.json": hashlib.sha256(scanned["script"]).hexdigest(),
                          f"tooling/{SOURCE}/finish/feet.json": hashlib.sha256(scanned["finish"]).hexdigest()})

    def test_a_failed_contract_scan_runs_no_script(self):
        self.write("feet.json", [component("Foot Left"), {"cmd": "import_file", "path": "a.stl"}])
        mitcad = FakeMitcad()
        code, out = self.build(mitcad)
        self.assertEqual(code, 1)
        self.assertIn("'import_file' is refused", out)
        self.assertEqual(mitcad.calls, [])

    def test_a_per_part_design_is_checked_allowing_its_base_feature(self):
        mitcad = FakeMitcad()
        code, out = self.build(mitcad)
        self.assertEqual(code, 0, out)
        infos = [Path(c[1]) for c in mitcad.calls if c[0] == "info"]
        self.assertEqual(infos, [self.paths.group("feet"), self.paths.part("Foot Left"), self.paths.part("Foot Right")])

    def test_the_frame_checks_read_a_root_active_copy_through_the_read_only_server(self):
        mitcad = FakeMitcad()
        code, out = self.build(mitcad)
        self.assertEqual(code, 0, out)
        run = next(c for c in mitcad.calls if c[0] == "run" and Path(c[1]) == self.paths.frames_script("feet"))
        self.assertEqual(run[run.index("--open") + 1], str(self.paths.frames_copy("feet")))
        self.assertEqual(json.loads(self.paths.frames_script("feet").read_text()),
                         [{"cmd": "activate_component", "component": "C0"}])
        self.assertIn(["mcp", str(self.paths.cad)], mitcad.calls)

    def test_a_frame_missing_from_the_table_fails_the_build_and_leaves_no_stamp(self):
        (self.root / SOURCE / "README.md").write_text(SOURCE_README.split("### Foot Right")[0])
        code, out = self.build(FakeMitcad())
        self.assertEqual(code, 1)
        self.assertIn("groups/feet.mitcad: part 'Foot Right': frame 'foot' is not in the source README's frame "
                      "table", out)
        self.assertIn("parts/Foot Right.mitcad: part 'Foot Right' has no row in the source README's frame table",
                      out)
        self.assertFalse(self.paths.stamp.exists())

    def test_a_wrong_material_fails_the_build(self):
        answers = recorded_mcp()
        for body in answers["groups/feet"][BODIES]:
            body["material"] = "petg_black"
        code, out = self.build(FakeMitcad(mcp_answers=answers))
        self.assertEqual(code, 1)
        self.assertIn("groups/feet.mitcad: part 'Foot Left': body 'Foot Left' (F2.b0) is 'PETG Black', not PETG "
                      "Orange", out)


class McpClient(unittest.TestCase):
    def fake(self, tmp: str, body: str) -> Path:
        fake = Path(tmp) / "mitcad"
        fake.write_text("#!/usr/bin/env python3\nimport json, os, sys, time\n" + body)
        fake.chmod(0o755)
        return fake

    def test_a_full_queue_does_not_extend_a_request_s_deadline(self):
        with tempfile.TemporaryDirectory() as tmp:
            # Floods non-object JSON lines and notifications, never answering.
            # A JSON true id is no answer to request 1. The flood is finite
            # (10 s), so a regression fails the test instead of hanging it.
            fake = self.fake(tmp, "end = time.monotonic() + 10\nwhile time.monotonic() < end:\n"
                                  "    print('0'); print('null'); print('[]'); print('{\"id\": true, \"result\": {}}'); "
                                  "print(json.dumps({'jsonrpc': '2.0', 'method': 'notifications/message'}))\n")
            start = time.monotonic()
            with self.assertRaisesRegex(build.McpError, "no answer to initialize in 0.3 s"):
                build.McpServer(str(fake), Path(tmp), timeout=0.3)
            self.assertLess(time.monotonic() - start, 5)

    def test_an_answer_that_is_not_an_object_is_an_mcp_error(self):
        with tempfile.TemporaryDirectory() as tmp:
            # Answers every request (by its id) with a list as its result.
            fake = self.fake(tmp, "for line in sys.stdin:\n    m = json.loads(line)\n    if 'id' in m:\n"
                                  "        print(json.dumps({'jsonrpc': '2.0', 'id': m['id'], "
                                  "'result': {} if m['method'] == 'initialize' else [1]}), flush=True)\n")
            server = build.McpServer(str(fake), Path(tmp), timeout=5)
            try:
                with self.assertRaisesRegex(build.McpError, "model_query: the answer is not an object"):
                    server.tool("model_query", {})
            finally:
                server.close()

    def test_notifications_do_not_extend_a_request_s_deadline_and_the_server_is_stopped(self):
        with tempfile.TemporaryDirectory() as tmp:
            fake, pids = Path(tmp) / "mitcad", Path(tmp) / "pid"
            # A server that never answers but sends a notification every 50 ms.
            fake.write_text(f"""#!/usr/bin/env python3
import json, os, sys, time
open({str(pids)!r}, "w").write(str(os.getpid()))
while True:
    print(json.dumps({{"jsonrpc": "2.0", "method": "notifications/message"}}), flush=True)
    time.sleep(0.05)
""")
            fake.chmod(0o755)
            start = time.monotonic()
            with self.assertRaisesRegex(build.McpError, "no answer to initialize in 0.3 s"):
                build.McpServer(str(fake), Path(tmp), timeout=0.3)
            self.assertLess(time.monotonic() - start, 5)
            pid = int(pids.read_text())
            with self.assertRaises(ProcessLookupError):  # stopped and reaped
                os.kill(pid, 0)


# --- 3.1 the frame table and the frame checks ---------------------------------

GEOMETRY = part_checks.load_geometry(build.GEOMETRY)
README = HERE / SOURCE / "README.md"
REFERENCE_STLS = {p.stem for p in (build.REPO / "hardware" / SOURCE / "stl").glob("*.stl")}


def committed_rows() -> dict:
    rows, failures = part_checks.parse_frame_table(README.read_text(), f"{SOURCE}/README.md")
    assert not failures, failures
    return rows


def feet_context(required=None, geometry=True) -> build.FrameContext:
    """The committed frame table's `foot` rows of the two feet (the frames
    the spike's design carries), with their geometry.py frames and the
    frames geometry.py requires of them."""
    rows = {k: r for k, r in committed_rows().items() if k in (("Foot Left", "foot"), ("Foot Right", "foot"))}
    geometry = geometry and GEOMETRY is not None
    expected = part_checks.expected_frames(rows, GEOMETRY)[0] if geometry else {}
    if required is None:
        required = part_checks.required_frames(GEOMETRY, {"Foot Left", "Foot Right"})[0] if geometry else set()
    return build.FrameContext(rows, expected, required)


def check_feet(answers: dict, ctx: build.FrameContext | None = None) -> list[str]:
    """Every check of the feet group design and its two per-part designs on
    (recorded) answers."""
    ctx = ctx or feet_context()
    info = recorded("info-feet-group.json")
    occs, comps = build.part_maps(info, ["Foot Left", "Foot Right"])
    failures = build.design_failures("groups/feet.mitcad", FakeDocument(answers["groups/feet"]),
                                     ["Foot Left", "Foot Right"], ctx, occs, comps)
    for part in ("Foot Left", "Foot Right"):
        failures += build.design_failures(f"parts/{part}.mitcad", FakeDocument(answers[f"parts/{part}"]), [part],
                                          ctx, single_part=part)
    return failures


def frame_of(answers: dict, design: str, occurrence: str) -> dict:
    return next(f for f in answers[design][MOUNT_FRAMES]["frames"] if f["occurrence"] == occurrence)


def frame_top_answers(rows: dict, expected: dict) -> FakeDocument:
    """Frame Top's per-part design as geometry.py would have it: one frame
    per row of its table, each a joint origin on a sketch circle on xy, and
    a PETG Black body."""
    frames, answers = [], {}
    for i, ((part, name), m) in enumerate(sorted((k, v) for k, v in expected.items() if k[0] == "Frame Top")):
        uid, sketch = f"F{2 * i + 10}", f"F{2 * i + 11}"
        frames.append({"feature": uid, "name": name, "occurrence": "", "path": "", "joint": rows[(part, name)].kind,
                       "frame": {"origin": [m[r][3] for r in range(3)], "x_axis": [m[r][0] for r in range(3)],
                                 "y_axis": [m[r][1] for r in range(3)], "z_axis": [m[r][2] for r in range(3)]}})
        answers[json.dumps({"query": "feature", "uid": uid}, sort_keys=True)] = {
            "type": "joint_origin", "def": {"type": "joint_origin", "geometry": {"sketch": sketch, "curve": "c1"},
                                            "mount": {"name": name, "kind": "face",
                                                      "joint": rows[(part, name)].kind}}}
        answers[json.dumps({"query": "feature", "uid": sketch}, sort_keys=True)] = {
            "type": "sketch", "def": {"type": "sketch", "plane": "xy", "entities": [], "constraints": [],
                                      "dimensions": []}}
    answers[MOUNT_FRAMES] = {"component": "C0", "frames": frames}
    answers[BODIES] = [{"uid": "F1.b0", "name": "Frame Top", "material": "petg_black", "appearance": "filament_black"}]
    group = recorded_mcp()["groups/feet"]
    answers[MATERIALS], answers[APPEARANCES] = group[MATERIALS], group[APPEARANCES]
    return FakeDocument(answers)


class FrameTable(unittest.TestCase):
    def test_the_committed_table_parses_and_names_only_reference_parts(self):
        rows = committed_rows()
        self.assertTrue(rows)
        self.assertEqual({p for p, _ in rows} - REFERENCE_STLS, set())

    def test_every_committed_expression_gives_a_frame(self):
        expected, failures = part_checks.expected_frames(committed_rows(), GEOMETRY)
        self.assertEqual(failures, [])
        self.assertEqual(set(expected), set(committed_rows()))

    def test_the_committed_table_holds_every_frame_geometry_py_requires(self):
        required, failures = part_checks.required_frames(GEOMETRY, REFERENCE_STLS)
        self.assertEqual(failures, [])
        self.assertEqual(sorted(required - set(committed_rows())), [])
        # Each reference part geometry.py places has its placing frame; the
        # pivots and both cradles have their receiving frames.
        for key in [("Frame Top", f"coxa_cradle_{n}") for n in range(6)] + [("Frame Top", f"leg_{n}")
                                                                             for n in range(6)]:
            self.assertIn(key, required)
        self.assertIn(("Coxa Horn Side", "hip_cradle"), required)
        self.assertIn(("Tibia Right", "knee_cradle"), required)
        self.assertIn(("Foot Right", "foot"), required)

    def test_both_frames_of_a_rigid_mate_coincide_in_the_assembly(self):
        # Foot Left on Tibia Right and Foot Right on Tibia Left, through the
        # placements geometry.py gives them in the knee frame.
        e = part_checks.expected_frames(committed_rows(), GEOMETRY)[0]
        g = GEOMETRY
        for placed, receiving, plate, placement in (
                (("Foot Left", "foot"), ("Tibia Right", "foot"), "Tibia Right", g.foot_left_in_knee()),
                (("Foot Right", "foot"), ("Tibia Left", "foot"), "Tibia Left", g.foot_right_in_knee()),
                (("Tibia Support", "support"), ("Tibia Right", "support"), "Tibia Right", g.support_in_knee())):
            a = g.chain(placement, e[placed])
            b = g.chain(g.plate_in_knee(plate), e[receiving])
            for i in range(3):
                for j in range(4):
                    self.assertAlmostEqual(a[i][j], b[i][j], places=9, msg=(placed, receiving))

    def test_a_malformed_table_fails_naming_the_row(self):
        text = "## Mount frames\n\n| Frame | Kind | Mates with | Geometry | geometry.py |\n|---|---|---|---|---|\n" \
               "### Foot Left\n\n| Frame | Kind | Mates with | Geometry | geometry.py |\n|---|---|---|---|---|\n" \
               "| `foot` | sliding | x | y | `IDENTITY` |\n| `post` | rigid | x | y | IDENTITY |\n" \
               "| `tip` | rigid | x | y | `IDENTITY` |\n| `tip` | rigid | x | y | `IDENTITY` |\n"
        rows, failures = part_checks.parse_frame_table(text, "README.md")
        self.assertEqual(list(rows), [("Foot Left", "tip")])
        for needle in ("a frame table outside a '### <part>' heading", "kind 'sliding'",
                       "frame 'post': the geometry.py expression is one code span", "frame 'tip' is listed twice"):
            self.assertTrue(any(needle in f for f in failures), (needle, failures))
        self.assertEqual(part_checks.parse_frame_table("# Feet\n", "README.md")[1],
                         ["README.md: no frame table (no '## Mount frames' section)"])

    def test_an_expression_may_name_only_geometry_py_without_attributes_or_builtins(self):
        ns = part_checks.namespace(GEOMETRY)
        for expression in ("math.pi", "__import__('os')", "open('x')", "[IDENTITY][0]", "(lambda: IDENTITY)()"):
            with self.subTest(expression=expression):
                with self.assertRaises(ValueError):
                    part_checks.evaluate(expression, ns)
        row = part_checks.FrameRow("Foot Left", "foot", "rigid", "", "", "mirror(X, (0, 0, 0))", 7, "README.md")
        _, failures = part_checks.expected_frames({("Foot Left", "foot"): row}, GEOMETRY)
        self.assertEqual(failures, ["README.md:7: Foot Left: frame 'foot': `mirror(X, (0, 0, 0))`: it is a "
                                    "reflection, not a frame"])


class Frames(unittest.TestCase):
    def test_the_recorded_feet_pass(self):
        self.assertEqual(check_feet(recorded_mcp()), [])

    def test_a_frame_moved_1e_5_mm_fails_naming_the_part_and_the_frame(self):
        answers = recorded_mcp()
        frame_of(answers, "groups/feet", "Foot Left:1")["frame"]["origin"][0] += 1e-5
        failures = check_feet(answers)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("groups/feet.mitcad: part 'Foot Left': frame 'foot' deviates from `frame((*FOOT_HOLE, 0)",
                      failures[0])
        self.assertIn("origin 1e-05 mm (limit 1e-06)", failures[0])

    def test_a_frame_of_another_joint_kind_than_its_row_fails(self):
        answers = recorded_mcp()
        frame = frame_of(answers, "groups/feet", "Foot Left:1")
        del frame["joint"]  # MitCad's default, rigid, as the row says
        self.assertEqual(check_feet(answers), [])
        frame["joint"] = "revolute"
        self.assertEqual(check_feet(answers), ["groups/feet.mitcad: part 'Foot Left': frame 'foot' is a revolute "
                                               "mount, but the frame table makes it rigid"])

    def test_a_missing_frame_fails(self):
        answers = recorded_mcp()
        frames = answers["groups/feet"][MOUNT_FRAMES]["frames"]
        frames.remove(frame_of(answers, "groups/feet", "Foot Left:1"))
        self.assertEqual(check_feet(answers),
                         ["groups/feet.mitcad: part 'Foot Left': frame 'foot', which geometry.py requires, is missing"])

    def test_a_frame_in_the_table_only_is_missing_when_geometry_py_does_not_require_it(self):
        failures = check_feet(recorded_mcp(), feet_context(required=set()))
        self.assertEqual(failures, [])
        answers = recorded_mcp()
        answers["parts/Foot Left"][MOUNT_FRAMES]["frames"] = []
        self.assertEqual(check_feet(answers, feet_context(required=set())),
                         ["parts/Foot Left.mitcad: part 'Foot Left': frame 'foot' (in the frame table) is missing"])

    def test_a_frame_on_a_fixed_plane_fails(self):
        for kind, mutate in (
                ("its sketch on a fixed plane",
                 lambda a: a[json.dumps({"query": "feature", "uid": "F26"}, sort_keys=True)]["def"].update(
                     plane={"origin": [0, 0, 0], "normal": [0, 0, 1]})),
                ("the frame on a fixed point",
                 lambda a: a[json.dumps({"query": "feature", "uid": "F31"}, sort_keys=True)]["def"].update(
                     geometry={"point": [110.064, 97.811, 0]})),
                ("a fixed construction plane",
                 lambda a: a[json.dumps({"query": "feature", "uid": "F26"}, sort_keys=True)]["def"].update(
                     plane="F99") or a.update({json.dumps({"query": "feature", "uid": "F99"}, sort_keys=True): {
                         "type": "construction_plane", "def": {"type": "fixed", "origin": [0, 0, 0],
                                                               "normal": [0, 0, 1]}}}))):
            with self.subTest(kind=kind):
                answers = recorded_mcp()
                mutate(answers["groups/feet"])
                failures = check_feet(answers)
                self.assertTrue(failures, kind)
                for f in failures:
                    self.assertIn("groups/feet.mitcad: part 'Foot Left': frame 'foot' is placed on a fixed "
                                  "reference", f)

    def test_a_feature_on_a_frame_s_placement_that_cannot_be_read_fails(self):
        answers = recorded_mcp()
        del answers["groups/feet"][json.dumps({"query": "feature", "uid": "F26"}, sort_keys=True)]
        self.assertEqual(check_feet(answers), ["groups/feet.mitcad: part 'Foot Left': frame 'foot': feature F26 (on "
                                               "its placement) could not be read"])

    def test_a_feature_answer_without_its_type_or_definition_is_unread(self):
        for uid, answer in (("F31", {}), ("F31", {"error": "unknown feature"}), ("F26", {"type": "sketch"})):
            with self.subTest(uid=uid, answer=answer):
                answers = recorded_mcp()
                answers["groups/feet"][json.dumps({"query": "feature", "uid": uid}, sort_keys=True)] = answer
                failures = check_feet(answers)
                self.assertEqual(len(failures), 1, failures)
                self.assertIn(f"part 'Foot Left': frame 'foot': feature {uid} (", failures[0])
                self.assertIn("could not be read", failures[0])

    def test_a_frame_on_a_body_face_is_not_followed_into_the_body(self):
        answers = recorded_mcp()
        group = answers["groups/feet"]
        group[json.dumps({"query": "feature", "uid": "F31"}, sort_keys=True)]["def"]["geometry"] = {
            "face": "F{F27:side(c3)}"}
        group[json.dumps({"query": "feature", "uid": "F27"}, sort_keys=True)] = {
            "type": "extrude", "def": {"type": "extrude", "start": {"type": "fixed", "origin": [0, 0, 0]}}}
        self.assertEqual(check_feet(answers), [])

    def test_frame_top_coxa_cradle_2_with_its_z_axis_reversed_fails_naming_the_deviation(self):
        rows = {k: r for k, r in committed_rows().items() if k[0] == "Frame Top"}
        expected = part_checks.expected_frames(rows, GEOMETRY)[0]
        required = {k for k in part_checks.required_frames(GEOMETRY, {"Frame Top"})[0]}
        ctx = build.FrameContext(rows, expected, required)
        doc = frame_top_answers(rows, expected)
        self.assertEqual(build.design_failures("parts/Frame Top.mitcad", doc, ["Frame Top"], ctx,
                                               single_part="Frame Top"), [])
        frame = next(f for f in doc.answers[MOUNT_FRAMES]["frames"] if f["name"] == "coxa_cradle_2")["frame"]
        frame["z_axis"] = [-c for c in frame["z_axis"]]
        failures = build.design_failures("parts/Frame Top.mitcad", doc, ["Frame Top"], ctx, single_part="Frame Top")
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("parts/Frame Top.mitcad: part 'Frame Top': frame 'coxa_cradle_2' deviates from "
                      "`chain(leg_placement(2), coxa_cradle_in_leg())`", failures[0])
        self.assertIn("z axis 2 (limit 1e-09)", failures[0])

    def test_coxa_cradle_3_missing_from_the_part_and_the_table_fails_naming_frame_top(self):
        rows = {k: r for k, r in committed_rows().items() if k[0] == "Frame Top" and k[1] != "coxa_cradle_3"}
        expected = part_checks.expected_frames(rows, GEOMETRY)[0]
        required = part_checks.required_frames(GEOMETRY, {"Frame Top"})[0]
        self.assertIn(("Frame Top", "coxa_cradle_3"), required)
        ctx = build.FrameContext(rows, expected, required)
        failures = build.design_failures("parts/Frame Top.mitcad", frame_top_answers(rows, expected), ["Frame Top"],
                                         ctx, single_part="Frame Top")
        failures += part_checks.completeness_failures(required, rows, {"Frame Top"})
        self.assertEqual(failures, [
            "parts/Frame Top.mitcad: part 'Frame Top': frame 'coxa_cradle_3', which geometry.py requires, is missing",
            "Frame Top: frame 'coxa_cradle_3', which geometry.py requires, is missing from the frame table"])

    def test_a_required_frame_of_a_part_no_group_builds_fails(self):
        required = {("Foot Tip", "tip")}
        rows = {("Foot Tip", "tip"): committed_rows()[("Foot Tip", "tip")]}
        self.assertEqual(part_checks.completeness_failures(required, rows, {"Foot Left", "Foot Right"}),
                         ["Foot Tip: frame 'tip', which geometry.py requires, is on no built part (no group script "
                          "builds 'Foot Tip')"])

    def test_a_per_part_design_missing_a_frame_its_group_design_has_fails(self):
        answers = recorded_mcp()
        answers["parts/Foot Left"][MOUNT_FRAMES]["frames"] = []
        self.assertEqual(check_feet(answers),
                         ["parts/Foot Left.mitcad: part 'Foot Left': frame 'foot', which geometry.py requires, is "
                          "missing"])

    def test_a_per_part_design_with_a_hidden_extra_body_passes(self):
        answers = recorded_mcp()
        bodies = answers["parts/Foot Right"][BODIES]
        self.assertEqual([b.get("visible") for b in bodies], [False, None])  # Foot Left (2), frozen
        bodies[0]["material"] = None
        self.assertEqual(check_feet(answers), [])

    def test_a_frame_the_table_does_not_name_fails(self):
        answers = recorded_mcp()
        extra = copy.deepcopy(frame_of(answers, "groups/feet", "Foot Left:1"))
        extra["name"] = "post"
        answers["groups/feet"][MOUNT_FRAMES]["frames"].append(extra)
        self.assertEqual(check_feet(answers),
                         ["groups/feet.mitcad: part 'Foot Left': frame 'post' is not in the source README's frame "
                          "table"])

    def test_a_frame_on_no_part_and_a_frame_list_of_another_component_fail(self):
        answers = recorded_mcp()
        group = answers["groups/feet"][MOUNT_FRAMES]
        group["frames"][0]["path"] = ""
        group["component"] = "C2"
        failures = check_feet(answers)
        self.assertIn("groups/feet.mitcad: mount_frames was answered for component C2, not the root, so other parts' "
                      "frames are not listed", failures)
        self.assertIn("groups/feet.mitcad: frame 'foot' (F31) is on no part (the root's own)", failures)

    def test_foot_right_off_its_hole_axis_fails_without_geometry_py(self):
        ctx = feet_context(geometry=False)
        answers = recorded_mcp()
        self.assertEqual(check_feet(answers, ctx), [])
        frame_of(answers, "groups/feet", "Foot Right:1")["frame"]["origin"][1] += 1e-5
        failures = check_feet(answers, ctx)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("groups/feet.mitcad: part 'Foot Right': frame 'foot' is off its hole's axis (r 1.6 mm): "
                      "origin 1e-05 mm from the axis", failures[0])

    def test_foot_right_tilted_off_its_hole_axis_fails_and_either_sign_passes(self):
        ctx = feet_context(geometry=False)
        answers = recorded_mcp()
        frame = frame_of(answers, "parts/Foot Right", "")["frame"]
        frame["z_axis"] = [0.0, 0.0, -1.0]  # turned over about y: right-handed, z against the edge's axis
        frame["x_axis"] = [-1.0, 0.0, 0.0]
        frame["y_axis"] = [0.0, 1.0, 0.0]
        self.assertEqual(check_feet(answers, ctx), [])
        frame["x_axis"] = [1.0, 0.0, 0.0]
        a = 4e-5  # 1 - cos(a) = 8e-10, under 1e-9: the sideways part is what is limited
        frame["z_axis"] = [math.sin(a), 0.0, math.cos(a)]
        failures = check_feet(answers, ctx)
        self.assertEqual(len(failures), 1, failures)
        self.assertIn("parts/Foot Right.mitcad: part 'Foot Right': frame 'foot' is off its hole's axis", failures[0])
        self.assertIn("z axis |z x a| = 4e-05", failures[0])
        frame["z_axis"] = [5e-10, 0.0, 1.0]
        self.assertEqual(check_feet(answers, ctx), [])

    def test_foot_right_without_its_hole_fails(self):
        answers = recorded_mcp()
        key = next(k for k in answers["groups/feet"] if '"edges"' in k)
        for e in answers["groups/feet"][key]["edges"]:
            e["radius"] = 1.7
        self.assertEqual(check_feet(answers),
                         ["groups/feet.mitcad: part 'Foot Right': frame 'foot': no circular edge of radius 1.6 mm "
                          "(its hole)"])


# --- 3.2 the material check ---------------------------------------------------


class Materials(unittest.TestCase):
    def setUp(self):
        group = recorded_mcp()["groups/feet"]
        self.materials, self.appearances = group[MATERIALS], group[APPEARANCES]

    def check(self, part: str, body: dict, materials=None, appearances=None) -> list[str]:
        return part_checks.material_failures("groups/g.mitcad", part, [body], materials or self.materials,
                                             appearances or self.appearances)

    def material(self, mid: str) -> dict:
        return next(m for m in self.materials if m["id"] == mid)

    def appearance(self, aid: str) -> dict:
        return next(a for a in self.appearances if a["id"] == aid)

    def test_a_black_and_an_accent_part_pass(self):
        self.assertEqual(self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0", "material": "petg_black"}), [])
        self.assertEqual(self.check("Foot Left", {"name": "Foot Left", "uid": "F2.b0", "material": "petg_orange",
                                                  "appearance": "petg_orange"}), [])

    def test_the_accent_set_is_the_design_s(self):
        self.assertEqual(part_checks.ACCENT_PARTS, {"Servo Mount", "Femur Support", "Tibia Support", "Foot Left",
                                                    "Foot Right", "Hubcap"})
        self.assertEqual(part_checks.ACCENT_PARTS - REFERENCE_STLS, set())

    def test_a_part_without_a_material_fails_naming_it(self):
        self.assertEqual(self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0"}),
                         ["groups/g.mitcad: part 'Foot Tip': body 'Foot Tip' (F1.b0) has no material; it is PETG Black"])

    def test_an_accent_part_in_black_fails(self):
        self.assertEqual(self.check("Foot Left", {"name": "Foot Left", "uid": "F2.b0", "material": "petg_black"}),
                         ["groups/g.mitcad: part 'Foot Left': body 'Foot Left' (F2.b0) is 'PETG Black', not PETG "
                          "Orange"])

    def test_petg_orange_in_e2551e_fails(self):
        self.appearance("petg_orange")["base_color"] = list(part_checks.hex_colour("#e2551e"))
        self.assertEqual(self.check("Foot Left", {"name": "Foot Left", "uid": "F2.b0", "material": "petg_orange"}),
                         ["groups/g.mitcad: part 'Foot Left': body 'Foot Left' (F2.b0): PETG Orange has colour "
                          "#e2551e, not #e2551d"])

    def test_petg_black_at_1_24_g_cm3_fails(self):
        self.material("petg_black")["density"] = 1.24
        self.assertEqual(self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0", "material": "petg_black"}),
                         ["groups/g.mitcad: part 'Foot Tip': body 'Foot Tip' (F1.b0): PETG Black has density 1.24 "
                          "g/cm³, not 1.27"])

    def test_petg_orange_at_1_24_g_cm3_fails(self):
        self.material("petg_orange")["density"] = 1.24
        self.assertEqual(self.check("Foot Left", {"name": "Foot Left", "uid": "F2.b0", "material": "petg_orange"}),
                         ["groups/g.mitcad: part 'Foot Left': body 'Foot Left' (F2.b0): PETG Orange has density 1.24 "
                          "g/cm³, not 1.27"])

    def test_a_design_that_changes_filament_black_itself_fails(self):
        self.appearance("filament_black")["base_color"] = [0.4, 0.4, 0.4]
        self.assertEqual(self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0", "material": "petg_black"}),
                         ["groups/g.mitcad: part 'Foot Tip': body 'Foot Tip' (F1.b0): PETG Black has colour "
                          "#666666, not #1f2022 (filament_black's)"])

    def test_petg_black_in_another_colour_than_filament_black_s_fails(self):
        self.material("petg_black")["appearance"] = "filament_orange"
        failures = self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0", "material": "petg_black"})
        self.assertEqual(failures, ["groups/g.mitcad: part 'Foot Tip': body 'Foot Tip' (F1.b0): PETG Black has "
                                    "colour #f47b20, not #1f2022 (filament_black's)"])

    def test_a_body_showing_another_appearance_than_its_material_fails(self):
        self.assertEqual(self.check("Foot Tip", {"name": "Foot Tip", "uid": "F1.b0", "material": "petg_black",
                                                 "appearance": "petg_orange"}),
                         ["groups/g.mitcad: part 'Foot Tip': body 'Foot Tip' (F1.b0) shows appearance 'petg_orange', "
                          "not its material's 'filament_black'"])

    def test_a_per_part_design_without_its_material_fails_naming_the_part(self):
        answers = recorded_mcp()
        for body in answers["parts/Foot Right"][BODIES]:
            body.pop("material")
        self.assertEqual(check_feet(answers),
                         ["parts/Foot Right.mitcad: part 'Foot Right': body 'Foot Right' (F4.b0) has no material; it "
                          "is PETG Orange"])

    def test_only_visible_bodies_are_checked_and_a_missing_visible_key_counts_as_visible(self):
        bodies = [{"uid": "F1.b0", "name": "Foot Left (2)", "visible": False},
                  {"uid": "F4.b0", "name": "Foot Right", "material": "petg_orange"}]
        self.assertEqual([b["uid"] for b in part_checks.bodies_by_part(bodies, {}, "Foot Right")["Foot Right"]],
                         ["F4.b0"])
        bodies[1].pop("material")
        by_part = part_checks.bodies_by_part(bodies, {}, "Foot Right")
        self.assertEqual(len(part_checks.material_failures("parts/Foot Right.mitcad", "Foot Right",
                                                           by_part["Foot Right"], self.materials,
                                                           self.appearances)), 1)

    def test_a_part_with_no_visible_body_fails(self):
        self.assertEqual(part_checks.material_failures("groups/g.mitcad", "Foot Tip", [], self.materials,
                                                       self.appearances),
                         ["groups/g.mitcad: part 'Foot Tip' has no visible body"])


class Paths(Temp):
    def test_every_path_the_build_writes_or_clears_lies_inside_build(self):
        paths = build.Paths(self.repo)
        planned = (paths.clear_targets(STLS) + paths.group_paths("feet")
                   + [paths.part(n) for n in STLS] + [paths.stamp])
        for p in planned:
            with self.subTest(path=p):
                self.assertTrue(build.inside_build(paths, p), p)
        for script in build.save_script(paths, mock.Mock(parts=list(STLS))):
            if "path" in script:
                self.assertTrue(build.inside_build(paths, Path(script["path"])))

    def test_clearing_leaves_the_servo_and_the_assembly_in_place(self):
        paths = build.Paths(self.repo)
        parts = self.repo / "build" / "cad" / "parts"
        keep = [parts / "MG996R.mitcad", self.repo / "build" / "cad" / "spooder.mitcad"]
        gone = [parts / "Foot Left.mitcad", parts / "sources.json", paths.model("feet"), paths.replay("feet"),
                paths.group("feet"), paths.finish_copy("feet"), paths.check_copy("feet"), paths.save_copy("feet"),
                paths.frames_copy("feet")]
        for p in keep + gone:
            p.parent.mkdir(parents=True, exist_ok=True)
            p.write_text("x")
        build.clear(paths, STLS)
        for p in keep:
            self.assertTrue(p.is_file(), p)
        for p in gone:
            self.assertFalse(p.exists(), p)

    def test_clearing_refuses_a_path_outside_build(self):
        paths = build.Paths(self.repo)
        with self.assertRaises(build.BuildError):
            build.clear(paths, ["../../../outside"])
        self.assertTrue(self.root.is_dir())



class CoxaComparison(unittest.TestCase):
    """The coxa comparison (comparisons.py) on recorded answers."""

    def setUp(self):
        self.answers = recorded("mcp-coxa-faces.json")
        self.readme = (HERE / SOURCE / "README.md").read_text()
        self.record = (build.REPO / "hardware" / SOURCE / "README.md").read_text()

    def measured(self, answers=None):
        answers = answers or self.answers
        return {p: comparisons.coxa_values(p, answers[p]["faces"]) for p in comparisons.COXA_PARTS}

    def failures(self, readme=None, record=None, measured=None):
        return comparisons.coxa_failures(readme if readme is not None else self.readme,
                                         record if record is not None else self.record,
                                         measured if measured is not None else self.measured(),
                                         "README.md", "record README.md")

    def faces(self, answers, part):
        return answers[part]["faces"]["faces"]

    def test_the_built_design_matches_the_table_the_record_and_the_licence_line(self):
        measured = self.measured()
        self.assertAlmostEqual(measured["Coxa Bearing Connector"]["Insert hole from the coxa axis"][0], 21.5, 9)
        self.assertAlmostEqual(measured["Coxa Bearing Side"]["Side plate width"][0], 48.025, 9)
        self.assertEqual(self.failures(), [])

    def test_a_model_figure_off_the_built_design_fails(self):
        row = "| Ring height | Coxa Horn Connector | 8.05 | 8.050 |  |"
        self.assertIn(row, self.readme)
        failures = self.failures(readme=self.readme.replace(row, row.replace("8.050", "8.070")))
        self.assertTrue(any("Coxa Horn Connector: Ring height is 8.050 mm on the built design, 8.07 in the table"
                            in f for f in failures), failures)

    def test_a_face_moved_on_the_built_design_fails(self):
        answers = copy.deepcopy(self.answers)
        end = max((f for f in self.faces(answers, "Coxa Bearing Side")
                   if f["surface"] == "plane" and f["normal"] == [1.0, 0.0, 0.0]), key=lambda f: f["origin"][0])
        end["origin"][0] += 0.02
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Coxa Bearing Side: Side plate length is 68.270 mm on the built design" in f
                            for f in failures), failures)

    def test_a_moved_insert_hole_fails(self):
        answers = copy.deepcopy(self.answers)
        for f in self.faces(answers, "Coxa Horn Connector"):
            if f["surface"] == "cylinder" and abs(f["axis"][2]) < 1e-9 and f["origin"][0] == 118.0:
                f["origin"][2] += 0.1
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Coxa Horn Connector: Insert hole above the underside is 4.125 mm" in f
                            for f in failures), failures)

    def test_a_recorded_figure_other_than_the_record_fails(self):
        row = "| Insert hole from the coxa axis | Coxa Bearing Connector | 21.5 | 21.500 |  |"
        self.assertIn(row, self.readme)
        failures = self.failures(readme=self.readme.replace(row, row.replace("| 21.5 |", "| 21.6 |")))
        self.assertTrue(any("Coxa Bearing Connector: Insert hole from the coxa axis: recorded 21.6, the record "
                            "says 21.5" in f for f in failures), failures)

    def test_a_reworded_record_fails(self):
        self.assertIn("8.05 mm ring", self.record)
        failures = self.failures(record=self.record.replace("8.05 mm ring", "8.1 mm ring"))
        self.assertTrue(any("no longer says '8.05 mm ring'" in f for f in failures), failures)

    def test_the_disagreement_mark_follows_the_difference(self):
        row = "| Side plate width | Coxa Horn Side | 48 | 48.025 |  |"
        self.assertIn(row, self.readme)
        marked = self.readme.replace(row, row[:-3] + " `disagrees` |")
        failures = self.failures(readme=marked)
        self.assertTrue(any("Coxa Horn Side: Side plate width is 48.025 against 48.0 recorded; the mark is "
                            "'`disagrees`'" in f for f in failures), failures)
        # A built value more than 0.05 mm off the record needs the mark too.
        answers = copy.deepcopy(self.answers)
        bottom = min((f for f in self.faces(answers, "Coxa Horn Side")
                      if f["surface"] == "plane" and f["normal"] == [0.0, -1.0, 0.0]), key=lambda f: f["origin"][1])
        bottom["origin"][1] -= 0.04
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Coxa Horn Side: Side plate width is 48.065 mm on the built design against 48.0 "
                            "recorded; the mark is ''" in f for f in failures), failures)

    def test_a_missing_or_extra_row_fails(self):
        row = "| Hole pair spacing | Coxa Bearing Side | 28.5 | 28.500 |  |\n"
        self.assertIn(row, self.readme)
        failures = self.failures(readme=self.readme.replace(row, ""))
        self.assertIn("README.md: the coxa comparison has no row 'Hole pair spacing' for Coxa Bearing Side", failures)
        extra = self.readme.replace(row, row + "| Ring height | Coxa Bearing Side | 8.05 | 8.050 |  |\n")
        self.assertIn("README.md: the coxa comparison's row 'Ring height' for Coxa Bearing Side is not a compared "
                      "value", self.failures(readme=extra))

    def test_a_second_row_for_a_value_fails(self):
        row = "| Ring height | Coxa Horn Connector | 8.05 | 8.050 |  |\n"
        self.assertIn(row, self.readme)
        failures = self.failures(readme=self.readme.replace(row, row.replace("8.050", "9.000") + row))
        self.assertTrue(any("the coxa comparison has a second row 'Ring height' for Coxa Horn Connector" in f
                            for f in failures), failures)

    def test_a_figure_that_is_not_a_finite_number_fails(self):
        row = "| Side plate length | Coxa Horn Side | 68.25 | 68.250 |  |"
        self.assertIn(row, self.readme)
        failures = self.failures(readme=self.readme.replace(row, row.replace("68.250", "nan")))
        self.assertTrue(any("a coxa comparison row's figures are not finite numbers" in f for f in failures), failures)
        self.assertIn("README.md: the coxa comparison has no row 'Side plate length' for Coxa Horn Side", failures)

    def test_the_licence_line_states_the_authors_awareness(self):
        line = next(ln for ln in self.readme.splitlines() if ln.startswith("- Licence: "))
        failures = self.failures(readme=self.readme.replace(line, line.replace("informal", "formal-ish")))
        self.assertTrue(any("the licence line does not say 'informal'" in f for f in failures), failures)

    def test_a_side_plate_without_its_four_holes_cannot_be_measured(self):
        answers = copy.deepcopy(self.answers)
        faces = self.faces(answers, "Coxa Horn Side")
        hole = next(f for f in faces if f["surface"] == "cylinder" and abs(f["radius"] - 1.6) < 1e-9)
        faces.remove(hole)
        with self.assertRaises(comparisons.Unmeasurable):
            comparisons.coxa_values("Coxa Horn Side", answers["Coxa Horn Side"]["faces"])

    def test_the_build_measures_the_coxa_parts_of_the_group_design(self):
        comps = {f"C{i}": p for i, p in enumerate(comparisons.COXA_PARTS, 1)}
        bodies = [{"uid": self.answers[p]["body"], "name": p, "component": c} for c, p in comps.items()]
        answers = {json.dumps({"query": "bodies"}): bodies}
        for p in comparisons.COXA_PARTS:
            q = {"query": "faces", "body": self.answers[p]["body"], "geometry": True}
            answers[json.dumps(q, sort_keys=True)] = self.answers[p]["faces"]
        group = build.Group("coxa", SOURCE, HERE / SOURCE / "coxa.json", HERE / SOURCE / "finish" / "coxa.json",
                            HERE / SOURCE / "checks" / "coxa.json", list(comparisons.COXA_PARTS))
        paths = build.Paths(build.REPO)
        self.assertEqual(build.comparison_failures(paths, group, FakeDocument(answers), comps), [])
        # A part whose body is gone is named, and its rows are not measured.
        answers[json.dumps({"query": "bodies"})] = [b for b in bodies if b["name"] != "Coxa Bearing Side"]
        failures = build.comparison_failures(paths, group, FakeDocument(answers), comps)
        self.assertIn("groups/coxa.mitcad: Coxa Bearing Side: no body named 'Coxa Bearing Side' to measure", failures)
        self.assertIn("aecert-hexapod-v1/README.md: Coxa Bearing Side: Hole pair spacing: not measured on the built "
                      "design", failures)
        # A refused query is named and does not stop the build.
        del answers[json.dumps({"query": "faces", "body": self.answers["Coxa Horn Side"]["body"], "geometry": True},
                               sort_keys=True)]
        failures = build.comparison_failures(paths, group, FakeDocument(answers), comps)
        self.assertTrue(any(f.startswith("groups/coxa.mitcad: Coxa Horn Side: the coxa comparison cannot be "
                                         "measured: McpError: no recorded answer") for f in failures), failures)
        # A group without a coxa part is not compared.
        other = build.Group("feet", SOURCE, HERE / SOURCE / "feet.json", HERE / SOURCE / "finish" / "feet.json",
                            HERE / SOURCE / "checks" / "feet.json", ["Foot Left"])
        self.assertEqual(build.comparison_failures(paths, other, FakeDocument({}), {}), [])


class FrameComparison(unittest.TestCase):
    """The frame comparison (comparisons.py) on recorded answers."""

    def setUp(self):
        self.answers = recorded("mcp-frame-faces.json")
        self.record = (build.REPO / "hardware" / SOURCE / "README.md").read_text()

    def measured(self, answers=None):
        answers = answers or self.answers
        return {p: comparisons.frame_values(p, answers[p]["faces"]) for p in comparisons.FRAME_PARTS}

    def failures(self, record=None, measured=None):
        return comparisons.frame_failures(record if record is not None else self.record,
                                          measured if measured is not None else self.measured(),
                                          comparisons.FRAME_PARTS, "record README.md")

    def faces(self, answers, part):
        return answers[part]["faces"]["faces"]

    def test_the_built_design_matches_the_record(self):
        measured = self.measured()
        self.assertEqual(len(measured["Frame Bottom"]["Hole pair spacing"]), 6)
        self.assertAlmostEqual(measured["Frame Top"]["Corner hole pairs from the centre"][0], 98.13, 9)
        self.assertAlmostEqual(measured["Bearing Axle Mount"]["Axle off the screw line"][0], 9.9, 9)
        self.assertEqual(self.failures(), [])

    def test_a_moved_mount_hole_fails(self):
        answers = copy.deepcopy(self.answers)
        hole = [f for f in self.faces(answers, "Frame Bottom")
                if abs(f["radius"] - 1.6) < 1e-9 and math.dist(f["origin"][:2], (87.6, 14.25)) < 1e-6]
        self.assertTrue(hole)
        for f in hole:
            f["origin"][1] += 0.1
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Frame Bottom: Hole pair spacing is 28.600 on the built design, 28.5 in the record" in f
                            for f in failures), failures)
        self.assertFalse(any("Frame Top" in f for f in failures), failures)

    def test_a_face_moved_on_the_built_design_fails(self):
        answers = copy.deepcopy(self.answers)
        pad = max((f for f in self.faces(answers, "Servo Mount")
                   if f["surface"] == "plane" and f["normal"] == [0.0, 0.0, 1.0]), key=lambda f: f["origin"][2])
        pad["origin"][2] += 0.02
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Servo Mount: Ear pad height is 5.020 on the built design, 5.0 in the record" in f
                            for f in failures), failures)

    def turn_holes(self, answers, part, centres, about, degrees):
        """Turn the holes at `centres` (all their faces) about `about`."""
        a = math.radians(degrees)
        for f in self.faces(answers, part):
            if abs(f["radius"] - 1.6) < 1e-9 and any(math.dist(f["origin"][:2], c) < 1e-6 for c in centres):
                x, y = f["origin"][0] - about[0], f["origin"][1] - about[1]
                f["origin"][0] = about[0] + x * math.cos(a) - y * math.sin(a)
                f["origin"][1] = about[1] + x * math.sin(a) + y * math.cos(a)

    def corner_pair(self):
        u = (math.cos(math.radians(-56)), math.sin(math.radians(-56)))
        v = (-u[1], u[0])
        return [(98.13 * u[0] + s * v[0], 98.13 * u[1] + s * v[1]) for s in (14.25, -14.25)]

    def test_a_corner_pair_turned_about_the_centre_fails(self):
        answers = copy.deepcopy(self.answers)
        # 0.0058° turns a hole 0.01004 mm at 99.16 mm from the centre: over
        # 0.01 mm (its pair's middle, at 98.13 mm, only 0.00993 mm).
        self.turn_holes(answers, "Frame Top", self.corner_pair(), (0.0, 0.0), 0.0058)
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Frame Top: Corner hole pairs' angle from the x axis is 55.994 on the built design, 56.0 "
                            "in the record" in f for f in failures), failures)
        answers = copy.deepcopy(self.answers)
        self.turn_holes(answers, "Frame Top", self.corner_pair(), (0.0, 0.0), 0.005)
        self.assertEqual(self.failures(measured=self.measured(answers)), [])

    def test_a_middle_pair_turned_about_the_centre_fails_either_way(self):
        # 0.0065° turns a hole 0.01007 mm at 88.75 mm from the centre: over
        # 0.01 mm (its pair's middle, at 87.60 mm, only 0.00994 mm). The pair
        # on +x turned back reads 179.9935, folded through 180 - angle; the
        # pair on -x reads 0.0065.
        for pair, degrees in (([(87.6, 14.25), (87.6, -14.25)], -0.0065), ([(-87.6, 14.25), (-87.6, -14.25)], 0.0065)):
            answers = copy.deepcopy(self.answers)
            self.turn_holes(answers, "Frame Bottom", pair, (0.0, 0.0), degrees)
            failures = self.failures(measured=self.measured(answers))
            self.assertTrue(any("Frame Bottom: Middle hole pairs' angle from the x axis is 0.00" in f and
                                "0.0 in the record" in f for f in failures), failures)
            answers = copy.deepcopy(self.answers)
            self.turn_holes(answers, "Frame Bottom", pair, (0.0, 0.0), degrees * 2 / 3)
            self.assertEqual(self.failures(measured=self.measured(answers)), [])

    def test_a_pair_turned_about_its_middle_fails(self):
        # 0.045° turns a hole 0.0112 mm at 14.25 mm from the pair's middle.
        pair = [(-87.6, 14.25), (-87.6, -14.25)]
        answers = copy.deepcopy(self.answers)
        self.turn_holes(answers, "Frame Bottom", pair, (-87.6, 0.0), 0.045)
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Frame Bottom: Hole pairs' angle to the leg is 90.045 on the built design, 90.0 in the "
                            "record" in f for f in failures), failures)
        answers = copy.deepcopy(self.answers)
        self.turn_holes(answers, "Frame Bottom", pair, (-87.6, 0.0), 0.035)
        self.assertEqual(self.failures(measured=self.measured(answers)), [])

    def test_a_moved_axle_or_end_face_fails(self):
        answers = copy.deepcopy(self.answers)
        for f in self.faces(answers, "Bearing Axle Mount"):
            if f["surface"] == "cylinder" and abs(f["radius"] - 1.6) > 1e-9:
                f["origin"][0] += 0.02
        end = max((f for f in self.faces(answers, "Servo Mount")
                   if f["surface"] == "plane" and f["normal"] == [1.0, 0.0, 0.0]), key=lambda f: f["origin"][0])
        end["origin"][0] += 0.02
        failures = self.failures(measured=self.measured(answers))
        self.assertTrue(any("Bearing Axle Mount: Axle off the screw line is 9.920 on the built design, 9.9 in the "
                            "record" in f for f in failures), failures)
        self.assertTrue(any("Servo Mount: Length is 57.020 on the built design, 57.0 in the record" in f
                            for f in failures), failures)

    def test_a_reworded_record_fails(self):
        for phrase in comparisons.FRAME_RECORD_PHRASES:
            self.assertIn(phrase, self.record)
            failures = self.failures(record=self.record.replace(phrase, phrase.replace(" ", "  ", 1)))
            self.assertTrue(any(f"no longer says {phrase!r}" in f for f in failures), (phrase, failures))

    def test_a_missing_mount_hole_fails(self):
        answers = copy.deepcopy(self.answers)
        for part in ("Frame Top", "Frame Bottom"):
            faces = self.faces(answers, part)
            faces[:] = [f for f in faces if not (abs(f["radius"] - 1.6) < 1e-9
                                                 and math.dist(f["origin"][:2], (87.6, 14.25)) < 1e-6)]
        # Frame Bottom has eleven holes left; on Frame Top a frame screw
        # comes into the twelve and leaves five pairs.
        for part in ("Frame Top", "Frame Bottom"):
            with self.assertRaises(comparisons.Unmeasurable):
                comparisons.frame_values(part, answers[part]["faces"])

    def test_the_build_measures_the_frame_parts_of_the_group_design(self):
        names = ("Hubcap",) + comparisons.FRAME_PARTS
        comps = {f"C{i}": p for i, p in enumerate(names, 1)}
        bodies = [{"uid": self.answers[p]["body"] if p in self.answers else "F2.b0", "name": p, "component": c}
                  for c, p in comps.items()]
        answers = {json.dumps({"query": "bodies"}): bodies}
        for p in comparisons.FRAME_PARTS:
            q = {"query": "faces", "body": self.answers[p]["body"], "geometry": True}
            answers[json.dumps(q, sort_keys=True)] = self.answers[p]["faces"]
        group = build.Group("frame", SOURCE, HERE / SOURCE / "frame.json", HERE / SOURCE / "finish" / "frame.json",
                            HERE / SOURCE / "checks" / "frame.json", list(names))
        paths = build.Paths(build.REPO)
        self.assertEqual(build.comparison_failures(paths, group, FakeDocument(answers), comps), [])
        # A part whose body is gone is named, and its figures are not measured.
        answers[json.dumps({"query": "bodies"})] = [b for b in bodies if b["name"] != "Servo Mount"]
        failures = build.comparison_failures(paths, group, FakeDocument(answers), comps)
        self.assertIn("groups/frame.mitcad: Servo Mount: no body named 'Servo Mount' to measure", failures)
        self.assertIn("hardware/aecert-hexapod-v1/README.md: Servo Mount: Ring height: not measured on the built "
                      "design", failures)
        # A refused query is named and does not stop the build.
        del answers[json.dumps({"query": "faces", "body": self.answers["Frame Top"]["body"], "geometry": True},
                               sort_keys=True)]
        failures = build.comparison_failures(paths, group, FakeDocument(answers), comps)
        self.assertTrue(any(f.startswith("groups/frame.mitcad: Frame Top: the frame comparison cannot be "
                                         "measured: McpError: no recorded answer") for f in failures), failures)


# --- 5.2 the source READMEs ---------------------------------------------------

PARTS_TABLE_HEADER = "| Part | STL | Group script | Material |"
# The parts the one-time porting acceptance found beyond its limits (volume
# 0.1 %, maximum deviation 0.01 mm), from the "Porting record" in the design
# of the OpenSpec change mitcad-reference-parts (moved under
# openspec/changes/archive/ when the change is archived, so copied here
# rather than read), with what the source README must
# state (spec "An exception is documented"): the amount, the feature
# responsible and the reason.
PORTING_EXCEPTIONS = {SOURCE: {"Frame Bottom": ("0.016 mm", "floor hole's corner", "chamfer emulation")}}
PORTING_ENTRY = " against its frozen STEP file:**"


def parts_table_failures(readme: str, source, repo: Path) -> list[str]:
    """What is wrong with the source README's parts for the parts its group
    scripts declare (spec "Documentation of the parametric parts", "A part is
    listed"): each part's one row in a parts table (`PARTS_TABLE_HEADER`)
    with its STL, its group script and its material, and a frame table with
    at least one frame. A row for no declared part, a second row for a part,
    and a parts table with other columns (a STEP or an exception column)
    fail too."""
    failures = []
    rows: dict[str, list[str]] = {}
    in_table = False
    for line in readme.splitlines():
        if line.startswith("| Part |"):
            in_table = line.strip() == PARTS_TABLE_HEADER
            if not in_table:
                failures.append(f"parts table with columns {line.strip()!r}, not {PARTS_TABLE_HEADER!r}")
            continue
        if not line.startswith("|"):
            in_table = False
        elif in_table and not line.startswith("|---"):
            cells = [c.strip() for c in line.strip().strip("|").split("|")]
            if cells[0] in rows:
                failures.append(f"{cells[0]}: more than one row in the parts tables")
            rows.setdefault(cells[0], cells)
    frames, frame_failures = part_checks.parse_frame_table(readme, "README.md")
    failures += frame_failures
    framed = {part for part, _ in frames}
    declared = set()
    for group in source.groups:
        for part in group.parts:
            declared.add(part)
            want = [part, f"`{(source.reference / (part + '.stl')).relative_to(repo)}`", f"`{group.name}.json`",
                    part_checks.expected_material(part)]
            if part not in rows:
                failures.append(f"{part}: no row in a parts table")
            elif rows[part] != want:
                failures.append(f"{part}: row {rows[part]}, expected {want}")
            if part not in framed:
                failures.append(f"{part}: no frame table")
    failures += [f"{part}: a parts table row for a part no group script declares" for part in rows
                 if part not in declared]
    return failures


def porting_exception_failures(readme: str, exceptions: dict[str, tuple[str, ...]]) -> list[str]:
    """Each part beyond the porting acceptance's limits has its explanation in
    the source README, a `- **<part> against its frozen STEP file:**` entry
    stating the amount, the feature and the reason, no other part has such
    an entry, and no part has two."""
    failures = []
    entries: dict[str, str] = {}
    for ln in readme.splitlines():
        if ln.startswith("- **") and PORTING_ENTRY in ln:
            part = ln[4:ln.index(PORTING_ENTRY)]
            if part in entries:
                failures.append(f"{part}: more than one explanation of its porting difference")
            entries.setdefault(part, ln)
    for part, phrases in exceptions.items():
        if part not in entries:
            failures.append(f"{part}: no explanation of its porting difference")
            continue
        failures += [f"{part}: the explanation does not state {p!r}" for p in phrases if p not in entries[part]]
    failures += [f"{part}: an explanation of a porting difference the record does not list" for part in entries
                 if part not in exceptions]
    return failures


class Documentation(unittest.TestCase):
    """Each source README lists every part its group scripts declare, with its
    STL, group script, material and frames, and explains each porting
    difference beyond the acceptance's limits."""

    def setUp(self):
        self.sources, failures = discover(HERE, build.REPO)
        self.assertEqual(failures, [])
        self.source = next(s for s in self.sources if s.name == SOURCE)
        self.readme = README.read_text()

    def test_every_source_readme_lists_every_part_with_its_frames(self):
        self.assertEqual(len(self.source.parts), 19)
        for source in self.sources:
            with self.subTest(source=source.name):
                readme = (source.path / "README.md").read_text()
                self.assertEqual(parts_table_failures(readme, source, build.REPO), [])
                self.assertEqual(porting_exception_failures(readme, PORTING_EXCEPTIONS.get(source.name, {})), [])

    def test_a_missing_or_wrong_row_fails_naming_the_part(self):
        row = "| Hubcap | `hardware/aecert-hexapod-v1/stl/Hubcap.stl` | `frame.json` | PETG Orange |"
        self.assertIn(row, self.readme)
        self.assertEqual(parts_table_failures(self.readme.replace(row + "\n", ""), self.source, build.REPO),
                         ["Hubcap: no row in a parts table"])
        failures = parts_table_failures(self.readme.replace(row, row.replace("PETG Orange", "PETG Black")),
                                        self.source, build.REPO)
        self.assertEqual(len(failures), 1)
        self.assertTrue(failures[0].startswith("Hubcap: row "), failures)
        failures = parts_table_failures(self.readme.replace(row, row.replace("`frame.json`", "`feet.json`")),
                                        self.source, build.REPO)
        self.assertTrue(failures and failures[0].startswith("Hubcap: row "), failures)

    def test_an_extra_or_a_second_row_fails(self):
        row = "| Hubcap | `hardware/aecert-hexapod-v1/stl/Hubcap.stl` | `frame.json` | PETG Orange |"
        wrong = row.replace("PETG Orange", "PETG Black")
        self.assertEqual(parts_table_failures(self.readme.replace(row, wrong + "\n" + row), self.source, build.REPO),
                         ["Hubcap: more than one row in the parts tables",
                          f"Hubcap: row {[c.strip() for c in wrong.strip('|').split('|')]}, expected "
                          f"{[c.strip() for c in row.strip('|').split('|')]}"])
        extra = "| Hubcap Spare | `hardware/aecert-hexapod-v1/stl/Hubcap Spare.stl` | `frame.json` | PETG Orange |"
        self.assertEqual(parts_table_failures(self.readme.replace(row, row + "\n" + extra), self.source, build.REPO),
                         ["Hubcap Spare: a parts table row for a part no group script declares"])

    def test_a_part_without_a_frame_table_fails(self):
        start = self.readme.index("### Hubcap\n")
        end = self.readme.index("### ", start + 4)
        self.assertEqual(parts_table_failures(self.readme[:start] + self.readme[end:], self.source, build.REPO),
                         ["Hubcap: no frame table"])

    def test_a_step_or_exception_column_fails(self):
        old = self.readme.replace(PARTS_TABLE_HEADER, "| Part | STL | Group script | Material | STEP |", 1)
        self.assertTrue(any(f.startswith("parts table with columns") for f in
                            parts_table_failures(old, self.source, build.REPO)))

    def test_a_porting_difference_without_its_explanation_fails(self):
        entry = next(ln for ln in self.readme.splitlines()
                     if ln.startswith("- **Frame Bottom against its frozen STEP file:**"))
        exceptions = PORTING_EXCEPTIONS[SOURCE]
        self.assertEqual(porting_exception_failures(self.readme.replace(entry + "\n", ""), exceptions),
                         ["Frame Bottom: no explanation of its porting difference"])
        self.assertEqual(porting_exception_failures(self.readme.replace(entry, entry.replace("0.016 mm", "0.02 mm")),
                                                    exceptions),
                         ["Frame Bottom: the explanation does not state '0.016 mm'"])
        bare = "- **Frame Bottom against its frozen STEP file:** maximum deviation 0.016 mm."
        self.assertEqual(porting_exception_failures(self.readme.replace(entry, bare), exceptions),
                         ["Frame Bottom: the explanation does not state \"floor hole's corner\"",
                          "Frame Bottom: the explanation does not state 'chamfer emulation'"])
        other = entry.replace("Frame Bottom", "Frame Top", 1)
        self.assertEqual(porting_exception_failures(self.readme.replace(entry, entry + "\n" + other), exceptions),
                         ["Frame Top: an explanation of a porting difference the record does not list"])
        self.assertEqual(porting_exception_failures(self.readme.replace(entry, bare + "\n" + entry), exceptions),
                         ["Frame Bottom: more than one explanation of its porting difference",
                          "Frame Bottom: the explanation does not state \"floor hole's corner\"",
                          "Frame Bottom: the explanation does not state 'chamfer emulation'"])

if __name__ == "__main__":
    unittest.main()

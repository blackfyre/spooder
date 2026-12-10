"""Finding the parts: the script contract (design.md, "The script contract").

A source is a folder beside this file (not a symbolic link) named after a
reference folder, `hardware/<source>/stl/` in the repository, or holding a
`finish/` or a `checks/` folder. Each `<source>/<group>.json` is
a group script, a JSON array of MitCad commands that builds one design; it
has a finish script `<source>/finish/<group>.json` (the materials) and a
check script `<source>/checks/<group>.json` (the parametric checks), and each
finish or check script has its group script. A part is a component that a
group script creates (`create_component`) whose name is a reference STL's
name without `.stl`; every component a group script creates must be one.

Before MitCad runs anything, each group script is refused, naming the script
and the step index, when it holds, at any depth:
- a command other than `GROUP_COMMANDS` (what `export-script` writes);
- a command or a feature type, in any letter case, that reads a file,
  inserts or links a design, pastes, converts a mesh or makes a base feature
  (`REFUSED` and `REFUSED_PREFIXES`, also after a `<namespace>.` prefix such
  as `sketch.import_points`);
- a command that writes a file (every name starting with `save`, `export`
  or `write`, or holding `as_design`), or any file named (`FILE_KEYS`);
- a fixed reference: an origin, a point or a line's start or end written as
  coordinates (numbers or text, in a list or an x/y/z dict), an origin with
  a normal or a direction, any origin in a `frame_override`, a
  `helix` or `fixed_curves` path, or a reference of type `fixed`, outside a
  sketch's own entities, constraints and dimensions (in sketch coordinates,
  held by the sketch's plane), the `placed` of a sketch plane that names its
  face (which follows the face) and expectations.
Each finish script is refused, naming the script and the step index, when it
holds any command other than `FINISH_COMMANDS`, and each check script when it
holds a command that writes a file or names a file. A JSON file that no group
would build (beside build.py, in a folder that is not a source, in a source's
other folders, or named `.JSON`) fails, so no script is passed over. Each script is read
once: the build runs, and stamps, the bytes the scan read.
"""

from __future__ import annotations

import json
import numbers
from dataclasses import dataclass, field
from pathlib import Path

FINISH_DIR = "finish"
CHECKS_DIR = "checks"
# Commands and feature types a group script must not hold (normalised: case
# folded, surrounding blanks and the namespace before the last "." removed).
REFUSED = frozenset({"insert_component", "paste_new", "paste", "base", "derived_part"})
REFUSED_PREFIXES = ("import_", "mesh_", "insert_", "paste_", "link_")
# The only commands a group script may hold, at any depth: what
# `export-script` writes for a part design. Anything else (MitCad has over
# 400 commands, some reading or writing files) fails, naming the command.
GROUP_COMMANDS = frozenset({
    "add_parameter", "add_parameter_group", "set_parameter_group", "order_parameter_group", "set_parameter",
    "create_component", "activate_component", "add_feature", "rename_body", "rename_feature", "group_features",
    "set_marker", "set_body_visible", "suppress_feature", "set_feature_visible", "set_units", "copy_occurrence",
})
# Keys whose text names a file to read or write, refused in group and check
# scripts.
FILE_KEYS = ("path", "file", "filename", "url")
# Commands that write a file, refused in group and check scripts (the build
# writes only under build/, and only through its own steps): every name
# starting with one of these, or holding "as_design".
WRITING_PREFIXES = ("save", "export", "write")
# Folders beside the scripts that are not sources: the wrapper's recorded
# MitCad output.
NOT_SOURCES = frozenset({"testdata", "__pycache__"})
# The keys whose text names a command or a feature type.
COMMAND_KEYS = ("cmd", "type")
# The only commands a finish script may hold.
FINISH_COMMANDS = frozenset({"create_appearance", "create_material", "set_body_material"})
# Steps that are not commands: expectations and comments.
NON_COMMAND_KEYS = frozenset({"expect", "comment"})
# A sketch's own geometry, in sketch coordinates: not a fixed reference.
SKETCH_INTERNALS = frozenset({"entities", "constraints", "dimensions"})
# Subtrees where coordinates are not a reference: expectations, and a face
# sketch's recorded placement on its face (`placed` in a `plane` that names
# a `face`, which follows the face; see `exempt_key`).
NOT_REFERENCES = frozenset({"expect"})
# The axes of a position written as a dict ({"x": 1, "y": 2, "z": 3}).
AXES = frozenset({"x", "y", "z"})


@dataclass
class Group:
    name: str
    source: str
    script: Path
    finish: Path
    checks: Path
    parts: list[str] = field(default_factory=list)
    # Each script's bytes as scanned: the build runs and stamps these, not
    # whatever the committed file holds later.
    texts: dict[str, bytes] = field(default_factory=dict)


@dataclass
class Source:
    name: str
    path: Path
    reference: Path  # the folder of reference STLs
    groups: list[Group] = field(default_factory=list)

    @property
    def parts(self) -> list[str]:
        return [p for g in self.groups for p in g.parts]


def normalise(name: str) -> str:
    return name.strip().casefold().rsplit(".", 1)[-1].strip()


def refused_name(name: str) -> bool:
    """A command or feature type that brings geometry from outside the
    script: an import, an insert, a paste, a mesh or a base feature."""
    whole = name.strip().casefold()
    return any(n in REFUSED or n.startswith(REFUSED_PREFIXES) for n in (whole, normalise(name)))


def writes_file(name: str) -> bool:
    return any(n.startswith(WRITING_PREFIXES) or "as_design" in n for n in (name.strip().casefold(), normalise(name)))


def is_coordinates(value) -> bool:
    """A position written out: two or three numbers, as JSON numbers or as
    text ("1 mm", an expression), in a list or a dict keyed by x, y and z,
    not tied to any geometry."""
    def scalar(c):
        return (isinstance(c, numbers.Real) and not isinstance(c, bool)) or isinstance(c, str)
    if isinstance(value, list):
        return len(value) in (2, 3) and all(scalar(c) for c in value)
    if isinstance(value, dict):
        return 2 <= len(value) <= 3 and set(value) <= AXES and all(scalar(c) for c in value.values())
    return False


def exempt_key(node: dict, key: str, parent_key: str) -> bool:
    """Whether `node[key]` is a subtree whose coordinates are not a
    reference: an expectation, or the recorded placement (`placed`) of a
    sketch plane that names the face it follows."""
    return key in NOT_REFERENCES or (key == "placed" and parent_key == "plane" and "face" in node)


def walk(node, in_sketch: bool = False, parent_key: str = ""):
    """Every dict under `node` with its parent key and whether its
    coordinates are exempt from the fixed-reference rule (a sketch's own
    geometry, a face sketch's `placed`, an expectation)."""
    if isinstance(node, dict):
        yield node, parent_key, in_sketch
        sketch = isinstance(node.get("type"), str) and normalise(node["type"]) == "sketch"
        for key, value in node.items():
            yield from walk(value, in_sketch or (sketch and key in SKETCH_INTERNALS) or exempt_key(node, key, parent_key),
                            key)
    elif isinstance(node, list):
        for value in node:
            yield from walk(value, in_sketch, parent_key)


def commands_and_definitions(node):
    """Every dict under `node` outside expectations, whose answers name
    occurrence paths (`"path": "O1/O3"`), not files."""
    if isinstance(node, dict):
        yield node
        for key, value in node.items():
            if key != "expect":
                yield from commands_and_definitions(value)
    elif isinstance(node, list):
        for value in node:
            yield from commands_and_definitions(value)


def writing_failures(step, label: str) -> list[str]:
    """Commands that write a file, and any file named, at any depth."""
    failures = []
    for node in commands_and_definitions(step):
        if isinstance(node.get("cmd"), str) and writes_file(node["cmd"]):
            failures.append(f"{label}: command {node['cmd']!r} is refused (it writes a file; the build writes only "
                            "under build/)")
        for key in FILE_KEYS:
            if isinstance(node.get(key), str):
                failures.append(f"{label}: {key} {node[key]!r} is refused (a script reads or writes no file)")
    return failures


def node_fixed_failures(node: dict, label: str, parent_key: str = "") -> list[str]:
    """The fixed references one dict holds itself (not its children);
    `parent_key` is the key it sits under."""
    failures = []
    if (is_coordinates(node.get("origin")) or ("origin" in node and ("normal" in node or "direction" in node))
            # Any origin in a frame_override, in any spelling: frames take
            # their origins from geometry (design.md, "Named mount frames").
            or (parent_key == "frame_override" and "origin" in node)):
        failures.append(f"{label}: a fixed plane, axis or frame (an origin written as numbers) is refused; "
                        "place it on the model's faces, origin planes or construction geometry")
    if is_coordinates(node.get("point")):
        failures.append(f"{label}: a fixed point (written as numbers) is refused; place it on the model's "
                        "geometry")
    if is_coordinates(node.get("start")) or is_coordinates(node.get("end")):
        failures.append(f"{label}: a fixed line (start or end written as numbers) is refused; place it on "
                        "the model's geometry")
    for key in ("helix", "fixed_curves"):
        if key in node:
            failures.append(f"{label}: a fixed path ({key}) is refused; place it on the model's geometry")
    if isinstance(node.get("type"), str) and normalise(node["type"]) == "fixed":
        failures.append(f"{label}: a reference of type 'fixed' is refused; place it on the model's geometry")
    return failures


def fixed_reference_failures(tree, label: str) -> list[str]:
    """Every fixed reference under `tree` (a step or a feature's definition),
    outside a sketch's own geometry, a face sketch's `placed` and
    expectations."""
    failures = []
    for node, parent_key, exempt in walk(tree):
        if not exempt:
            failures += node_fixed_failures(node, label, parent_key)
    return failures


def step_failures(step, label: str) -> list[str]:
    """The refused commands and fixed references in one step of a group script."""
    failures = writing_failures(step, label)
    for node, parent_key, exempt in walk(step):
        cmd = node.get("cmd")
        if cmd is not None and not (isinstance(cmd, str) and cmd in GROUP_COMMANDS):
            failures.append(f"{label}: command {cmd!r} is refused in a group script (only "
                            f"{', '.join(sorted(GROUP_COMMANDS))})")
        for key in COMMAND_KEYS:
            value = node.get(key)
            if isinstance(value, str) and refused_name(value):
                failures.append(f"{label}: {key} {value!r} is refused (it imports, inserts, pastes, links, "
                                "converts a mesh or makes a base feature)")
        if not exempt:
            failures += node_fixed_failures(node, label, parent_key)
    return failures


def load_script(path: Path, label: str) -> tuple[list | None, bytes, list[str]]:
    """A script's steps and the bytes they were read from (read once)."""
    try:
        text = path.read_bytes()
        steps = json.loads(text.decode())
    except (OSError, UnicodeDecodeError, json.JSONDecodeError) as e:
        return None, b"", [f"{label}: does not parse as JSON: {e}"]
    if not isinstance(steps, list):
        return None, text, [f"{label}: a script is a JSON array of steps"]
    return steps, text, []


def scan_group(steps: list, label: str) -> tuple[list[str], list[str]]:
    """The component names a group script creates, and its refused steps."""
    failures, components = [], []
    for i, step in enumerate(steps):
        where = f"{label}: step {i}"
        if not isinstance(step, dict):
            failures.append(f"{where}: a step is a JSON object")
            continue
        failures += step_failures(step, where)
        for node, _, _ in walk(step):
            if isinstance(node.get("cmd"), str) and normalise(node["cmd"]) == "create_component":
                name = node.get("name")
                if not isinstance(name, str) or not name.strip():
                    failures.append(f"{where}: create_component without a name")
                else:
                    components.append(name)
    return components, failures


def scan_checks(steps: list, label: str) -> list[str]:
    """The refused steps of a check script: commands that write a file. (A
    check script runs on a copy of the group design, so what it changes
    reaches no output; what it writes would.)"""
    failures = []
    for i, step in enumerate(steps):
        where = f"{label}: step {i}"
        if not isinstance(step, dict):
            failures.append(f"{where}: a step is a JSON object")
            continue
        failures += writing_failures(step, where)
    return failures


def scan_finish(steps: list, label: str) -> list[str]:
    """The refused steps of a finish script: any command but FINISH_COMMANDS,
    at any depth."""
    allowed = ", ".join(sorted(FINISH_COMMANDS))
    failures = []
    for i, step in enumerate(steps):
        where = f"{label}: step {i}"
        if not isinstance(step, dict):
            failures.append(f"{where}: a step is a JSON object")
            continue
        if "cmd" not in step and not (set(step) & NON_COMMAND_KEYS):
            failures.append(f"{where}: neither a command nor an expectation or comment")
            continue
        for node, _, _ in walk(step):
            cmd = node.get("cmd")
            if cmd is not None and (not isinstance(cmd, str) or cmd not in FINISH_COMMANDS):
                failures.append(f"{where}: command {cmd!r} is refused in a finish script (only {allowed})")
    return failures


def reference_folder(path: Path, repo_root: Path) -> Path:
    return repo_root / "hardware" / path.name / "stl"


def is_source(path: Path, repo_root: Path) -> bool:
    """A folder with a `finish/` or a `checks/` folder, or named after a
    reference folder (so its group scripts are never passed over)."""
    return ((path / FINISH_DIR).is_dir() or (path / CHECKS_DIR).is_dir()
            or reference_folder(path, repo_root).is_dir())


def find_sources(root: Path, repo_root: Path) -> list[Path]:
    """The source folders under `root`; a symbolic link is not one (see
    `linked_sources`)."""
    return sorted(p for p in root.iterdir() if p.is_dir() and not p.is_symlink() and is_source(p, repo_root))


def linked_sources(root: Path, repo_root: Path) -> list[Path]:
    """Symbolic links under `root` that would otherwise be sources."""
    return sorted(p for p in root.iterdir() if p.is_symlink() and p.is_dir() and is_source(p, repo_root))


def stl_names(reference: Path) -> set[str]:
    return {p.stem for p in reference.iterdir() if p.is_file() and p.suffix.lower() == ".stl"}


def load_source(path: Path, root: Path, repo_root: Path) -> tuple[Source, list[str]]:
    source = Source(path.name, path, reference_folder(path, repo_root))
    failures = []
    rel = lambda p: str(p.relative_to(root))  # noqa: E731
    if not source.reference.is_dir():
        failures.append(f"{path.name}: no reference folder {source.reference.relative_to(repo_root)} "
                        "(its STLs name the parts)")
        stls = set()
    else:
        stls = stl_names(source.reference)
    scripts = {p.stem: p for p in sorted(path.glob("*.json"))}
    for kind in (FINISH_DIR, CHECKS_DIR):
        for p in sorted((path / kind).glob("*.json")):
            if p.stem not in scripts:
                failures.append(f"{rel(p)}: no group script {p.stem}.json beside {kind}/")
    for name, script in scripts.items():
        group = Group(name, path.name, script, path / FINISH_DIR / script.name, path / CHECKS_DIR / script.name)
        label = rel(script)
        for companion, what in ((group.finish, "finish"), (group.checks, "check")):
            if not companion.is_file():
                failures.append(f"{label}: no {what} script {rel(companion)}")
        steps, group.texts["script"], errs = load_script(script, label)
        failures += errs
        if steps is not None:
            components, errs = scan_group(steps, label)
            failures += errs
            seen = set()
            for c in components:
                if c in seen:
                    failures.append(f"{label}: part {c!r} is created twice")
                    continue
                seen.add(c)
                if c not in stls:
                    failures.append(f"{label}: component {c!r} is named after no STL in "
                                    f"{source.reference.relative_to(repo_root)}")
                else:
                    group.parts.append(c)
            if not components:
                failures.append(f"{label}: its design holds no part (no component named after a reference STL)")
        if group.finish.is_file():
            fsteps, group.texts["finish"], errs = load_script(group.finish, rel(group.finish))
            failures += errs
            if fsteps is not None:
                failures += scan_finish(fsteps, rel(group.finish))
        if group.checks.is_file():
            csteps, group.texts["checks"], errs = load_script(group.checks, rel(group.checks))
            failures += errs
            if csteps is not None:
                failures += scan_checks(csteps, rel(group.checks))
        source.groups.append(group)
    return source, failures


def json_like(path: Path) -> bool:
    return path.is_file() and path.suffix.casefold() == ".json"


def stray_scripts(root: Path, repo_root: Path, sources: list[Path]) -> list[str]:
    """Scripts no group would build: JSON files beside build.py, in a folder
    here that is not a source (dot-folders, `NOT_SOURCES` and symbolic links,
    which fail on their own, aside), in a source's folders other than
    finish/ and checks/, or named `*.json` in another letter case."""
    failures = []
    for f in sorted(p for p in root.iterdir() if json_like(p)):
        failures.append(f"{f.name}: a script beside build.py belongs in a source folder")
    for d in sorted(root.iterdir()):
        if not d.is_dir() or d.name in NOT_SOURCES or (d.name.startswith(".") and d not in sources):
            continue
        if d.is_symlink():
            if not is_source(d, repo_root) and any(json_like(p) for p in d.iterdir()):
                failures.append(f"{d.relative_to(root)}: holds JSON scripts but is a symbolic link, not a source "
                                "folder")
            continue
        found = sorted(p for p in d.rglob("*") if json_like(p))
        if d not in sources:
            if found:
                failures.append(f"{d.relative_to(root)}: holds JSON scripts but is not a source (no reference "
                                f"folder {reference_folder(d, repo_root).relative_to(repo_root)}, finish/ or checks/)")
            continue
        for f in found:
            where = f.parent.relative_to(d)
            if f.suffix != ".json":
                failures.append(f"{f.relative_to(root)}: a script's name ends in .json, in lower case")
            elif str(where) not in (".", FINISH_DIR, CHECKS_DIR):
                failures.append(f"{f.relative_to(root)}: a script lies beside the group scripts or in finish/ or "
                                "checks/, not in another folder")
    return failures


def discover(root: Path, repo_root: Path) -> tuple[list[Source], list[str]]:
    """Every source under `root` with its groups and parts, and every
    contract failure."""
    sources, failures = [], []
    for d in linked_sources(root, repo_root):
        failures.append(f"{d.relative_to(root)}: a source is a folder here, not a symbolic link")
    sources_found = find_sources(root, repo_root)
    failures += stray_scripts(root, repo_root, sources_found)
    for d in sources_found:
        source, errs = load_source(d, root, repo_root)
        sources.append(source)
        failures += errs
    parts: dict[str, Path] = {}
    groups: dict[str, Path] = {}
    for source in sources:
        for g in source.groups:
            label = str(g.script.relative_to(root))
            if g.name in groups:
                # The build writes build/cad/<folder>/<group>.mitcad.
                failures.append(f"{label}: group {g.name!r} is also {groups[g.name].relative_to(root)}")
            else:
                groups[g.name] = g.script
            for p in g.parts:
                if p in parts and parts[p] != g.script:
                    failures.append(f"{label}: part {p!r} is also created in {parts[p].relative_to(root)}")
                else:
                    parts.setdefault(p, g.script)
    return sources, failures

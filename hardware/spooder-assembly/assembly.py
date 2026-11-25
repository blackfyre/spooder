"""Run inside FreeCAD's GUI, off-screen: build Spooder's assembly as a
FreeCAD document, check it, and save it.

    QT_QPA_PLATFORM=offscreen SPOODER_ASSEMBLY_SRC=<this folder> SPOODER_ASSEMBLY_WORK=<work dir> FreeCAD assembly.py

build.py starts it (FreeCAD from PATH or the flatpak). It needs the GUI, not
FreeCADCmd: only the GUI saves the parts' colours (their view providers'
ShapeAppearance) in the document. The inputs come in the environment:

- SPOODER_ASSEMBLY_SRC: this folder (geometry.py and finish.py are imported
  from it, the material cards read from its materials/);
- SPOODER_ASSEMBLY_WORK: the work folder, holding mount.json (the electronics
  mount's parts and their copies, written by build.py) and receiving
  spooder.FCStd and result.json.

Each printed part gets its PETG material card and that card's colour, the
servos their own colour (finish.py). FreeCAD finds material cards only in its
libraries, so the cards' folder is made its custom material folder for this
run, and the preference is put back before the run ends.

Each source part is loaded once into a hidden `Library` group (STEP files
with Part.read, the tibia's STLs as meshes sewn into solids) and placed by
App::Link objects in a tree of App::Part groups: the body, and per leg its
fixed coxa servo and the coxa, femur and tibia groups, each turned about its
joint by an expression reading the `Pose` spreadsheet. Editing a cell there
moves the leg.

The checks: every source part is one valid closed solid, with no placement
of its own (each file's placement is moved into its geometry); the document's
tree, driven by the Pose sheet, puts every part where geometry.py does (to
TREE_TOLERANCE); and in the default pose no two placed parts overlap by more
than OVERLAP_LIMIT, except the expected overlaps (`geometry.EXPECTED_OVERLAPS`,
each with its own bound).
Every printed part must also carry its PETG material and colour, and the
saved view is isometric with the whole robot in frame. Writes the
results as JSON to result.json (the GUI does not print to the terminal);
saves the document only when every check passes, then quits.
"""

import json
import os
import sys
import time
import traceback

import FreeCAD as App  # noqa: F401 - provided by FreeCAD
import Materials
import Mesh
import Part

SRC = os.environ["SPOODER_ASSEMBLY_SRC"]
WORK = os.environ["SPOODER_ASSEMBLY_WORK"]
sys.path.insert(0, SRC)

import finish  # noqa: E402
import geometry as g  # noqa: E402

ROOT = os.path.abspath(os.path.join(SRC, "..", ".."))
STEP_DIR = os.path.join(ROOT, "hardware/parametric-reference-parts/aecert-hexapod-v1/step")
STL_DIR = os.path.join(ROOT, "hardware/aecert-hexapod-v1/stl")
SERVO_STEP = os.path.join(ROOT, "hardware/mg996r/MG996R.step")
OUTPUT = os.path.join(WORK, "spooder.FCStd")
RESULT = os.path.join(WORK, "result.json")
MATERIAL_PREFS = "User parameter:BaseApp/Preferences/Mod/Material/Resources"

# Overlap allowed between two placed parts, mm³: faces that touch leave
# slivers of this order in OpenCascade's booleans; a real clash is far more.
OVERLAP_LIMIT = 1.0
# How far the document's tree may put a part from its checked placement, mm.
TREE_TOLERANCE = 1e-6
# Sewing tolerance for the STL meshes, mm.
SEW_TOLERANCE = 0.05

# Where each source part comes from.
STEP_PARTS = ["Frame Top", "Frame Bottom", "Servo Mount", "Bearing Axle Mount", "Hubcap", "Coxa Horn Connector",
              "Coxa Horn Side", "Coxa Bearing Connector", "Coxa Bearing Side", "Femur Horn Side", "Femur Bearing Side",
              "Femur Support", "Foot Left", "Foot Right", "Foot Shaft", "Foot Tip"]
STL_PARTS = ["Tibia Left", "Tibia Right", "Tibia Support"]



def matrix(m):
    return App.Matrix(*[v for row in m for v in row])


def placement(m):
    return App.Placement(matrix(m))


def name_of(label):
    return "".join(c if c.isalnum() else "_" for c in label)


def load_step(path):
    shape = Part.read(path)
    solids = shape.Solids
    return solids[0] if len(solids) == 1 else Part.makeCompound(solids)


def load_stl(path):
    mesh = Mesh.Mesh(path)
    shell = Part.Shape()
    shell.makeShapeFromMesh(mesh.Topology, SEW_TOLERANCE)
    return Part.makeSolid(shell).removeSplitter()


def solid_report(label, shape):
    solids = shape.Solids
    ok = len(solids) >= 1 and all(s.isClosed() for s in solids) and shape.isValid()
    return {"part": label, "solids": len(solids), "valid": shape.isValid(), "closed": all(s.isClosed() for s in solids),
            "volume": round(shape.Volume, 1), "ok": ok}


def load_materials():
    """finish.MATERIALS' cards, read from materials/ as FreeCAD's custom
    material folder for the moment; the preference is put back after."""
    prefs = App.ParamGet(MATERIAL_PREFS)
    had_use = "UseMaterialsFromCustomDir" in prefs.GetBools()
    old_use = prefs.GetBool("UseMaterialsFromCustomDir", False)
    had_dir = "CustomMaterialsDir" in prefs.GetStrings()
    old_dir = prefs.GetString("CustomMaterialsDir", "")
    manager = Materials.MaterialManager()
    try:
        prefs.SetBool("UseMaterialsFromCustomDir", True)
        prefs.SetString("CustomMaterialsDir", os.path.join(SRC, finish.MATERIAL_DIR))
        manager.refresh()
        return {key: manager.getMaterial(uuid) for key, (_, uuid) in finish.MATERIALS.items()}
    finally:
        if had_use:
            prefs.SetBool("UseMaterialsFromCustomDir", old_use)
        else:
            prefs.RemBool("UseMaterialsFromCustomDir")
        if had_dir:
            prefs.SetString("CustomMaterialsDir", old_dir)
        else:
            prefs.RemString("CustomMaterialsDir")
        manager.refresh()


def in_own_coordinates(shape):
    """The shape with any placement its file gave it (some STEP files store a
    part's position as a placement rather than in its geometry) moved into
    its geometry. An App::Link puts its own placement in place of its
    target's, so a source part with a placement would show displaced by it
    while the checks, which read the shape with its placement, saw it right."""
    if shape.Placement.isIdentity():
        return shape
    m = shape.Placement.toMatrix()
    shape = shape.copy()
    shape.Placement = App.Placement()
    # copy=True rebuilds the geometry transformed; without it OpenCascade
    # keeps the transform as the shape's location, a placement again.
    shape.transformShape(m, True)
    return shape


def card_colour(material):
    """The card's DiffuseColor, '(r, g, b, a)', as a tuple."""
    return tuple(float(v) for v in material.AppearanceProperties["DiffuseColor"].strip("()").split(","))


def appearance(rgba):
    return App.Material(DiffuseColor=tuple(rgba[:3]))


class Builder:
    def __init__(self):
        self.doc = App.newDocument("Spooder")
        self.library = self.doc.addObject("App::DocumentObjectGroup", "Library")
        self.sources = {}  # label -> Part::Feature
        self.placed = []  # (label, source label, global Mat)
        self.world_by_name = {}  # link object name -> global Mat
        self.reports = []
        self.finishes = []
        self.materials = load_materials()

    def source(self, label, shape, finish_key=None, colour=None, accent_key=None):
        """A source part: with finish_key, printed in that PETG (and, with
        accent_key, every solid but the largest in that one); otherwise not
        printed, shown in `colour`."""
        feature = self.doc.addObject("Part::Feature", "Src_" + name_of(label))
        feature.Label = f"{label} (source)"
        feature.Shape = in_own_coordinates(shape)
        if finish_key is not None:
            material = self.materials[finish_key]
            feature.ShapeMaterial = material
            colours = [card_colour(material)] * len(shape.Faces)
            if accent_key is not None and len(shape.Solids) > 1:
                body = max(shape.Solids, key=lambda s: s.Volume)
                accent = card_colour(self.materials[accent_key])
                colours = [colours[0] if any(f.isSame(bf) for bf in body.Faces) else accent for f in shape.Faces]
            if App.GuiUp:
                feature.ViewObject.ShapeAppearance = [appearance(c) for c in colours]
        elif App.GuiUp:
            feature.ViewObject.ShapeAppearance = [appearance(colour)]
        self.finishes.append({"part": label, "printed": finish_key is not None,
                              "material": feature.ShapeMaterial.Name if finish_key is not None else None,
                              "expected": finish.MATERIALS[finish_key][0] if finish_key is not None else None,
                              "coloured": App.GuiUp})
        self.library.addObject(feature)
        feature.Visibility = False
        self.sources[label] = feature
        self.reports.append(solid_report(label, shape))
        return feature

    def group(self, label, parent=None, local=g.IDENTITY):
        part = self.doc.addObject("App::Part", name_of(label))
        part.Label = label
        part.Placement = placement(local)
        if parent is not None:
            parent.addObject(part)
        return part

    def link(self, parent, label, source, local, world):
        obj = self.doc.addObject("App::Link", name_of(label))
        obj.Label = label
        obj.LinkedObject = self.sources[source]
        obj.Placement = placement(local)
        parent.addObject(obj)
        self.placed.append((label, source, world))
        self.world_by_name[obj.Name] = world
        return obj


def build(b):
    for label in STEP_PARTS:
        b.source(label, load_step(os.path.join(STEP_DIR, label + ".step")), finish.PRINTED[label])
    for label in STL_PARTS:
        b.source(label, load_stl(os.path.join(STL_DIR, label + ".stl")), finish.PRINTED[label])
    b.source("MG996R", load_step(SERVO_STEP), colour=finish.SERVO_COLOUR)

    with open(os.path.join(WORK, "mount.json")) as f:
        mount = json.load(f)
    for part in mount["parts"]:
        b.source(part["name"], load_step(part["step"]), finish.MOUNT[part["colour"]],
                 accent_key=finish.COVER_INLAYS if part["name"] == "cover" else None)

    # The pose sheet: a row per leg, the joint angles in degrees.
    sheet = b.doc.addObject("Spreadsheet::Sheet", "Pose")
    # The sheet holds the pose to 0.01°, and the checked placements use the
    # same values.
    coxa0, femur0, tibia0 = (round(v, 2) for v in g.default_pose())
    b.pose = (coxa0, femur0, tibia0)
    for col, title in zip("ABCD", ("leg", "coxa", "femur", "tibia")):
        sheet.set(f"{col}1", title)
    for leg in range(6):
        row = leg + 2
        sheet.set(f"A{row}", f"leg {leg}")
        for col, joint, value in (("B", "coxa", coxa0), ("C", "femur", femur0), ("D", "tibia", tibia0)):
            sheet.set(f"{col}{row}", f"{value:.2f}")
            sheet.setAlias(f"{col}{row}", f"leg{leg}_{joint}")

    robot = b.group("Spooder")
    body = b.group("Body", robot)
    for label in ("Frame Top", "Frame Bottom"):
        b.link(body, label, label, g.IDENTITY, g.IDENTITY)
    electronics = b.group("Electronics Mount", body)
    for part in mount["parts"]:
        for k, m in enumerate(part["placements"]):
            m = tuple(tuple(r) for r in m)
            b.link(electronics, f"{part['name']} {k + 1}" if len(part["placements"]) > 1 else part["name"],
                   part["name"], m, m)

    knee = g.knee_offset()
    for leg in range(6):
        root_m = g.leg_placement(leg)
        root = b.group(f"Leg {leg}", robot, root_m)
        coxa_g = b.group(f"Leg {leg} Coxa", root)
        coxa_g.setExpression("Placement", f"placement(vector(0, 0, 0), rotation(vector(0, 0, 1), Pose.leg{leg}_coxa))")
        femur_g = b.group(f"Leg {leg} Femur", coxa_g)
        femur_g.setExpression("Placement", f"placement(vector({g.HIP_X}, 0, 0), "
                                           f"rotation(vector(0, -1, 0), Pose.leg{leg}_femur))")
        tibia_g = b.group(f"Leg {leg} Tibia", femur_g)
        tibia_g.setExpression("Placement", f"placement(vector({knee[0]}, {knee[1]}, {knee[2]}), "
                                           f"rotation(vector(0, -1, 0), Pose.leg{leg}_tibia))")
        world = g.leg_world(leg, coxa0, femur0, tibia0)
        for gname, grp, parts in (("Fixed", root, g.fixed_parts()), ("Coxa", coxa_g, g.coxa_parts()),
                                  ("Femur", femur_g, g.femur_parts()), ("Tibia", tibia_g, g.tibia_parts())):
            for name, m in parts.items():
                label = f"Leg {leg} {gname} {name}"
                b.link(grp, label, name, m, world[f"{gname}/{name}"])
    b.doc.recompute()


def leg_group(label):
    """'Leg 3 Coxa MG996R' -> ('3', 'Coxa'); None for the body's parts."""
    parts = label.split()
    return (parts[1], parts[2]) if parts[0] == "Leg" else None


def expected_limit(a, b):
    """The bound on an expected overlap between two placed parts, or None."""
    (la, sa, _), (lb, sb, _) = a, b
    ga, gb = leg_group(la), leg_group(lb)
    # Within one group of one leg, or between a leg's part and the body's.
    if ga != gb and (ga is None) == (gb is None):
        return None
    pair = {sa, sb}
    for names, limit in g.EXPECTED_OVERLAPS.items():
        if pair == set(names):
            return limit
    return None


def interference(b):
    shapes = []
    for label, source, m in b.placed:
        s = b.sources[source].Shape.copy()
        s.transformShape(matrix(m))
        shapes.append(s)
    boxes = [s.BoundBox for s in shapes]
    found, expected, failed = [], [], []
    tested = 0
    for i in range(len(shapes)):
        for j in range(i + 1, len(shapes)):
            if not boxes[i].intersect(boxes[j]):
                continue
            tested += 1
            try:
                v = shapes[i].common(shapes[j]).Volume
            except Part.OCCError as e:
                failed.append({"a": b.placed[i][0], "b": b.placed[j][0], "error": str(e)})
                continue
            if v <= OVERLAP_LIMIT:
                continue
            limit = expected_limit(b.placed[i], b.placed[j])
            entry = {"a": b.placed[i][0], "b": b.placed[j][0], "volume": round(v, 1)}
            if limit is not None:
                entry["limit"] = limit
                (expected if v <= limit else found).append(entry)
            else:
                found.append(entry)
    return {"pairs_tested": tested, "overlaps": found, "expected": expected, "boolean_failures": failed}


def tree_deviation(b):
    """The largest distance, over every placed part, between where the
    document's tree (its groups' placements, driven by the Pose sheet) puts
    the part's origin and unit axes and where the checked placement does."""
    worst = 0.0
    for obj in b.doc.Objects:
        if obj.TypeId != "App::Link":
            continue
        pl = obj.Placement
        parent = obj.getParentGeoFeatureGroup()
        while parent is not None:
            pl = parent.Placement.multiply(pl)
            parent = parent.getParentGeoFeatureGroup()
        expected = b.world_by_name[obj.Name]
        got = pl.toMatrix()
        for p in ((0, 0, 0), (1, 0, 0), (0, 1, 0), (0, 0, 1)):
            q = got.multiply(App.Vector(*p))
            r = g.apply(expected, p)
            worst = max(worst, (q - App.Vector(*r)).Length)
    return worst


def set_view(b):
    """The document's saved view: isometric, the whole robot in frame. Needs
    the GUI's 3D view, which only a display gives (build.py runs FreeCAD
    under Xvfb). Also writes preview.png, the same view, to the work folder."""
    import FreeCADGui as Gui  # noqa: PLC0415 - only with the GUI

    gui_doc = Gui.getDocument(b.doc.Name)
    view = gui_doc.activeView() if gui_doc is not None else None
    if view is None or not hasattr(view, "viewIsometric"):
        return {"isometric": False, "reason": "no 3D view (no display)"}
    # Without animation: an animated turn is still under way when the
    # document is saved, and the saved camera is the old one.
    view.setAnimationEnabled(False)
    view.viewIsometric()
    view.fitAll()
    Gui.updateGui()
    preview = os.path.join(WORK, "preview.png")
    view.saveImage(preview, 1600, 1000, "#d0d0d0")
    d = view.getViewDirection()
    # FreeCAD's isometric view looks along (-1, 1, -1) / sqrt(3).
    iso = App.Vector(-1, 1, -1).normalize()
    return {"isometric": (d.normalize() - iso).Length < 1e-6, "direction": [round(c, 4) for c in d], "preview": preview,
            "reason": "the view does not look along (-1, 1, -1)"}


def main():
    t0 = time.time()
    result = {"version": ".".join(App.Version()[:3])}
    try:
        b = Builder()
        build(b)
        result["parts"] = b.reports
        result["placed"] = len(b.placed)
        result["pose"] = dict(zip(("coxa", "femur", "tibia"), b.pose))
        result["tree_deviation"] = tree_deviation(b)
        # The tree check takes each link's placement as the part's, which
        # holds only while every source part has none of its own.
        result["placed_sources"] = [label for label, f in b.sources.items() if not f.Placement.isIdentity()]
        result["interference"] = interference(b)
        result["finishes"] = b.finishes
        result["view"] = set_view(b) if App.GuiUp else {"isometric": False, "reason": "no GUI"}
        bad_parts = [r["part"] for r in b.reports if not r["ok"]]
        bad_finish = [f["part"] for f in b.finishes if not f["coloured"] or f["material"] != f["expected"]]
        inter = result["interference"]
        result["ok"] = (not bad_parts and not bad_finish and not result["placed_sources"] and result["view"]["isometric"] and not inter["overlaps"] and not inter["boolean_failures"]
                        and result["tree_deviation"] <= TREE_TOLERANCE)
        if result["ok"]:
            b.doc.saveAs(OUTPUT)
            result["output"] = OUTPUT
    except Exception:  # noqa: BLE001 - reported in the result
        result["ok"] = False
        result["error"] = traceback.format_exc()
    result["seconds"] = round(time.time() - t0, 1)
    with open(RESULT, "w") as f:
        json.dump(result, f)


main()
# The GUI would stay open: leave at once (this also leaves FreeCAD's saved
# preferences as they were).
os._exit(0)

#!/usr/bin/env python3
"""Turns VEX's official field CAD (STEP) into field-override.bin, the simulator's field: goals, loaders and toggles
(drawn and collided exactly), and every pin and cup where the CAD starts them.

Only needed when VEX updates the field CAD - field-override.bin is checked in. Needs OpenCASCADE's Python binding:
    uv venv -p 3.12 /tmp/occ && VIRTUAL_ENV=/tmp/occ uv pip install cadquery-ocp
    /tmp/occ/bin/python import-field.py "276-9250-000 (2026-04-26).STEP"
The field CAD: https://link.vex.com/docs/26-27/v5rc/field-cad

field-override.bin, little endian. Frame: the official field drawing's, centered: x right (audience view), y away
from the audience, z up, inches, origin on the tiles at the field center.
    "RWFIELD1"
    u32 meshes;  each: str name, u32 vertices, f32 xyz..., u32 triangles, u32 abc...
    u32 bodies;  each: str name, str kind (goal | loader | toggle | pin | cup), f32 x y z qx qy qz qw,
                       u32 parts, each: u32 mesh, str color (#rrggbb), f32 opacity
    str = u16 length + utf-8 bytes
"""
import math
import os
import struct
import sys

from OCP.BRep import BRep_Tool
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_ChildIterator, TDF_Label
from OCP.TDocStd import TDocStd_Document
from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
from OCP.TopExp import TopExp_Explorer
from OCP.TopLoc import TopLoc_Location
from OCP.TopoDS import TopoDS
from OCP.XCAFDoc import XCAFDoc_DocumentTool, XCAFDoc_ShapeTool

MM = 1 / 25.4
FLOOR_Y_MM = -294.0          # The tiles' top, in the CAD (its tape lines lie there)
DEFLECTION_MM = 2.0          # Tessellation: how far a triangle may stray from the real surface
SKIP = ("SBT", "THF", "NNY", "94629", "276-4847", "Tape", "Wall", "276-7596", "276-8354")  # Hardware, plates, tape,
                                                                                            # perimeter (the simulator
                                                                                            # makes its own walls)
COLORS = {"Bright Red": "#d62f2f", "Bright Blue": "#2a6fd6", "Yellow": "#f2c41c", "Neutral": "#f2c41c",
          "Dark Gray": "#2b2f36", "Clear": "#e8eef2", "Red Loader": "#d62f2f", "Blue Loader": "#2a6fd6"}


def name_of(label):
    attribute = TDataStd_Name()
    return attribute.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attribute) else ""


def children(label):
    it = TDF_ChildIterator(label, False)
    out = []
    while it.More():
        out.append(it.Value())
        it.Next()
    return out


def referred(component):
    ref = TDF_Label()
    XCAFDoc_ShapeTool.GetReferredShape_s(component, ref)
    return ref


# CAD (Y up, mm) -> drawing frame (z up, inches): x = x, y = -z, z = y
def to_drawing(p):
    return (p[0] * MM, -p[2] * MM, p[1] * MM)


def triangles_of(shape):
    """The shape's triangles in its own frame (CAD mm)."""
    BRepMesh_IncrementalMesh(shape, DEFLECTION_MM, False, 0.5, True)
    verts, tris = [], []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            trsf = location.Transformation()
            base = len(verts)
            for i in range(1, mesh.NbNodes() + 1):
                p = mesh.Node(i).Transformed(trsf)
                verts.append((p.X(), p.Y(), p.Z()))
            reverse = face.Orientation() == TopAbs_REVERSED
            for i in range(1, mesh.NbTriangles() + 1):
                a, b, c = mesh.Triangle(i).Get()
                tris.append((base + a - 1, base + c - 1, base + b - 1) if reverse else (base + a - 1, base + b - 1, base + c - 1))
        explorer.Next()
    return verts, tris


def color_for(name, kind):
    for key, color in COLORS.items():
        if key in name:
            return color
    return {"goal": "#25282e", "loader": "#9aa0a6", "toggle": "#f2c41c"}.get(kind, "#9aa0a6")


def kind_of(name):
    if name.startswith("276-9250-80x"): return "pin"
    if name.startswith("276-9250-81x"): return "cup"
    if name.startswith("276-9250-840"): return "goal"
    if name.startswith("276-9250-830"): return "loader"
    if name.startswith("276-9250-120"): return "toggle"
    return None


def goal_color(name):
    return "#d62f2f" if "Red" in name else ("#2a6fd6" if "Blue" in name else "#25282e")


def main():
    step, out_path = sys.argv[1], os.path.join(os.path.dirname(os.path.abspath(__file__)), "field-override.bin")
    doc = TDocStd_Document(TCollection_ExtendedString("doc"))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(step) != IFSelect_RetDone:
        sys.exit(f"can't read {step}")
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    field = [l for l in children(tool.Label()) if XCAFDoc_ShapeTool.IsFree_s(l)][0]

    meshes = []          # (name, verts in drawing inches, tris)
    mesh_index = {}      # (prototype name, part name) -> index
    bodies = []
    for component in children(field):
        if not XCAFDoc_ShapeTool.IsComponent_s(component):
            continue
        proto = referred(component)
        name = name_of(proto)
        kind = kind_of(name)
        if kind is None or name.startswith(SKIP):
            continue
        # Pins share their geometry: one prototype for every color combination
        geometry = "pin" if kind == "pin" else ("cup" if kind == "cup" else name.split("_")[0] + ("_" + name.split("_")[1] if kind != "goal" else "_" + ("center" if "Goal 0" in name else "neutral" if "Neutral" in name else "alliance")))
        parts = []
        position = 0
        for sub in children(proto):
            if not XCAFDoc_ShapeTool.IsComponent_s(sub):
                continue
            sub_name = name_of(referred(sub))
            if sub_name.startswith(SKIP):
                continue
            # A pin's two halves are the same part placed twice: tell them apart by place, and color them per pin
            key = (geometry, position if kind == "pin" else sub_name)
            position += 1
            if key not in mesh_index:
                shape = XCAFDoc_ShapeTool.GetShape_s(sub)
                verts, tris = triangles_of(shape)
                mesh_index[key] = len(meshes)
                meshes.append((f"{geometry}:{len(meshes)}", [to_drawing(v) for v in verts], tris))
            color = goal_color(name) if kind == "goal" and "276-9250-003" in sub_name else color_for(sub_name, kind)
            opacity = 0.45 if "Clear" in sub_name else (0.55 if kind == "loader" and "031" not in sub_name else 1.0)
            parts.append((mesh_index[key], color, opacity))
        # The body's pose: the component's placement, in the drawing frame
        trsf = XCAFDoc_ShapeTool.GetLocation_s(component).Transformation()
        t = trsf.TranslationPart()
        q = trsf.GetRotation()
        x, y, z = to_drawing((t.X(), t.Y() - FLOOR_Y_MM, t.Z()))
        # Rotation: conjugate by the axis change (x, y, z) -> (x, -z, y), a +90 degree turn about x
        s = math.sqrt(0.5)
        cx, cy, cz, cw = s, 0.0, 0.0, s
        ax, ay, az, aw = q.X(), q.Y(), q.Z(), q.W()
        def mul(a, b):
            return (a[3] * b[0] + a[0] * b[3] + a[1] * b[2] - a[2] * b[1], a[3] * b[1] - a[0] * b[2] + a[1] * b[3] + a[2] * b[0],
                    a[3] * b[2] + a[0] * b[1] - a[1] * b[0] + a[2] * b[3], a[3] * b[3] - a[0] * b[0] - a[1] * b[1] - a[2] * b[2])
        rq = mul(mul((cx, cy, cz, cw), (ax, ay, az, aw)), (-cx, -cy, -cz, cw))
        bodies.append((name, kind, (x, y, z) + rq, parts))
        print(f"{kind:7s} {name[:40]:40s} at {x:7.2f} {y:7.2f} {z:6.2f}", flush=True)

    with open(out_path, "wb") as f:
        def s(text):
            data = text.encode()
            f.write(struct.pack("<H", len(data)) + data)
        f.write(b"RWFIELD1")
        f.write(struct.pack("<I", len(meshes)))
        for name, verts, tris in meshes:
            s(name)
            f.write(struct.pack("<I", len(verts)))
            f.write(struct.pack(f"<{len(verts) * 3}f", *[c for v in verts for c in v]))
            f.write(struct.pack("<I", len(tris)))
            f.write(struct.pack(f"<{len(tris) * 3}I", *[i for t in tris for i in t]))
        f.write(struct.pack("<I", len(bodies)))
        for name, kind, pose, parts in bodies:
            s(name)
            s(kind)
            f.write(struct.pack("<7f", *pose))
            f.write(struct.pack("<I", len(parts)))
            for mesh, color, opacity in parts:
                f.write(struct.pack("<I", mesh))
                s(color)
                f.write(struct.pack("<f", opacity))
    total = sum(len(t) for _, _, t in meshes)
    print(f"import-field: {len(bodies)} bodies, {len(meshes)} meshes, {total} triangles -> {out_path} "
          f"({os.path.getsize(out_path) / 1e6:.1f} MB)")


if __name__ == "__main__":
    main()

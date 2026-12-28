#!/usr/bin/env python3
"""Maintainer tool: turns the robot's STEP export (Fusion 360, Onshape, Inventor...) into sim/robot.glb, with one node
per simulated body - base (the chassis), mid, front (the lift carriage), arm, claw - the node names robot-body.txt's
cad.body.* settings use. import-cad.py then makes the collision shapes from it, and the replay draws it.

Needs OCP, numpy and fast-simplification (not part of the simulator's build):
    uv venv -p 3.12 /tmp/occ && VIRTUAL_ENV=/tmp/occ uv pip install cadquery-ocp numpy fast-simplification
    /tmp/occ/bin/python sim/import-robot.py ROBOT.step [--parts sim/robot-parts.txt] [--out sim/robot.glb]
                                            [--deflection 1.5] [--angle 0.6] [--keep 0.12] [--min-part 0.12]

robot-parts.txt says which parts of the assembly move with which body ("#" starts a comment):
    <body> = <part>          mid, front, arm or claw: that part and everything under it. Unlisted parts are the base.
                             <part> is its name in the assembly ("Claw:1"), or the end of its path through the
                             assembly ("Arm claw and differential updates:1/Bearing Flat:2") when the name isn't unique
    joint <body> = x y z     where that body turns, in the STEP's millimeters: the body node's origin, which is where
                             import-cad.py and the simulator put its hinge
    hide = <part>            leave it out (field parts in the assembly, stray screws)
--deflection (mm) and --angle (radians) set how finely curved faces are cut into triangles, then each part is
simplified to --keep of its triangles (CAD motors and gears come with tens of thousands): smaller = smaller file.
Parts under --min-part inches are left out of the drawing.
"""
import argparse
import json
import os
import struct
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BODIES = ("base", "mid", "front", "arm", "claw")


def read_parts(path):
    assign, joints, hide = [], {}, []
    for number, raw in enumerate(open(path), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if "=" not in line:
            sys.exit(f"{path}:{number}: expected '<body> = <part>', 'joint <body> = x y z' or 'hide = <part>'")
        key, value = (s.strip() for s in line.split("=", 1))
        words = key.split()
        if words[0] == "joint" and len(words) == 2 and words[1] in BODIES:
            joints[words[1]] = [float(v) for v in value.split()]
        elif key == "hide":
            hide.append(value.split("/"))
        elif key in BODIES:
            assign.append((value.split("/"), key))
        else:
            sys.exit(f"{path}:{number}: unknown '{key}' (bodies: {', '.join(BODIES)})")
    return assign, joints, hide


def step_to_glb(step, out, deflection_mm, angle):
    """OCCT reads the STEP (names, colors, instances), cuts it into triangles and writes a glTF (meters)."""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TDocStd import TDocStd_Document
    from OCP.TCollection import TCollection_ExtendedString, TCollection_AsciiString
    from OCP.XCAFDoc import XCAFDoc_DocumentTool
    from OCP.collections import Sequence_TDF_Label, IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString
    from OCP.IFSelect import IFSelect_RetDone
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.RWGltf import RWGltf_CafWriter
    from OCP.Message import Message_ProgressRange

    doc = TDocStd_Document(TCollection_ExtendedString("robot"))
    reader = STEPCAFControl_Reader()
    reader.SetColorMode(True)
    reader.SetNameMode(True)
    if reader.ReadFile(step) != IFSelect_RetDone:
        sys.exit(f"couldn't read {step}")
    reader.Transfer(doc, Message_ProgressRange())
    shapes = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = Sequence_TDF_Label()
    shapes.GetFreeShapes(roots)
    for i in range(roots.Length()):
        BRepMesh_IncrementalMesh(shapes.GetShape_s(roots.Value(i + 1)), deflection_mm, False, angle, True)
    writer = RWGltf_CafWriter(TCollection_AsciiString(out), True)
    writer.ChangeCoordinateSystemConverter().SetInputLengthUnit(0.001)  # mm -> m, axes as they are
    writer.Perform(doc, IndexedDataMap_TCollection_AsciiString_TCollection_AsciiString(), Message_ProgressRange())


def read_glb(path):
    data = open(path, "rb").read()
    n = struct.unpack_from("<I", data, 12)[0]
    gltf = json.loads(data[20:20 + n])
    off = 20 + n
    blen = struct.unpack_from("<I", data, off)[0]
    return gltf, data[off + 8:off + 8 + blen]


def node_matrix(n):
    if "matrix" in n:
        return np.array(n["matrix"], dtype=np.float64).reshape(4, 4).T
    x, y, z, w = n.get("rotation", [0, 0, 0, 1])
    r = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                  [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                  [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])
    m = np.eye(4)
    m[:3, :3] = r * np.array(n.get("scale", [1, 1, 1]))
    m[:3, 3] = n.get("translation", [0, 0, 0])
    return m


def accessor(gltf, binary, index):
    a = gltf["accessors"][index]
    view = gltf["bufferViews"][a["bufferView"]]
    kind = {5121: np.uint8, 5123: np.uint16, 5125: np.uint32, 5126: np.float32}[a["componentType"]]
    width = {"SCALAR": 1, "VEC3": 3}[a["type"]]
    start = view.get("byteOffset", 0) + a.get("byteOffset", 0)
    values = np.frombuffer(binary, dtype=kind, count=a["count"] * width, offset=start)
    return values.reshape(-1, width) if width > 1 else values


def simplify(pos, tris, keep):
    """Joins the part's faces (they share edges but not vertices) and simplifies it to `keep` of its triangles."""
    import fast_simplification
    if len(tris) <= 300:
        return pos, tris
    key = np.round(pos / 1e-5).astype(np.int64)  # 10 micrometers
    _, first, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    points, t = pos[first], inverse.reshape(-1)[tris]
    t = t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]
    target = max(300, int(len(t) * keep))
    if target < len(t):
        points, t = fast_simplification.simplify(points.astype(np.float64), t.astype(np.int32), target_count=target)
    return points.astype(np.float32), t


def matches(path, spec):
    return len(spec) <= len(path) and path[len(path) - len(spec):] == spec


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("--parts", default=os.path.join(HERE, "robot-parts.txt"))
    ap.add_argument("--out", default=os.path.join(HERE, "robot.glb"))
    ap.add_argument("--deflection", type=float, default=1.5)
    ap.add_argument("--angle", type=float, default=0.6)
    ap.add_argument("--keep", type=float, default=0.12)
    ap.add_argument("--min-part", type=float, default=0.12)
    args = ap.parse_args()
    assign, joints, hide = read_parts(args.parts)

    with tempfile.TemporaryDirectory() as tmp:
        raw = os.path.join(tmp, "raw.glb")
        print(f"Reading {os.path.basename(args.step)} (a big STEP takes a minute or two)...", flush=True)
        step_to_glb(args.step, raw, args.deflection, args.angle)
        gltf, binary = read_glb(raw)

    nodes = gltf["nodes"]
    used = [False] * (len(assign) + len(hide))
    parts = {b: [] for b in BODIES}  # body -> [(mesh, matrix relative to the body's joint)]
    joint_m = {b: np.array(joints.get(b, [0, 0, 0])) / 1000.0 for b in BODIES}
    min_part_m = args.min_part * 0.0254
    small = 0

    def size_of(mesh, m):
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for p in gltf["meshes"][mesh]["primitives"]:
            a = gltf["accessors"][p["attributes"]["POSITION"]]
            corners = np.array([[x, y, z, 1] for x in (a["min"][0], a["max"][0]) for y in (a["min"][1], a["max"][1])
                                for z in (a["min"][2], a["max"][2])])
            w = (m @ corners.T).T[:, :3]
            lo, hi = np.minimum(lo, w.min(0)), np.maximum(hi, w.max(0))
        return (hi - lo).max()

    def walk(index, parent, path, body):
        nonlocal small
        n = nodes[index]
        path = path + [n.get("name", "")]
        for k, spec in enumerate(hide):
            if matches(path, spec):
                used[len(assign) + k] = True
                return
        for k, (spec, b) in enumerate(assign):
            if matches(path, spec):
                used[k] = True
                body = b
        world = parent @ node_matrix(n)
        if "mesh" in n:
            if size_of(n["mesh"], world) < min_part_m:
                small += 1
            else:
                rel = world.copy()
                rel[:3, 3] -= joint_m[body]
                parts[body].append((n["mesh"], rel, n.get("name", "")))
        for c in n.get("children", []):
            walk(c, world, path, body)

    for root in gltf["scenes"][gltf.get("scene", 0)]["nodes"]:
        walk(root, np.eye(4), [], "base")
    for k, ok in enumerate(used):
        if not ok:
            spec = assign[k][0] if k < len(assign) else hide[k - len(assign)]
            sys.exit(f"{args.parts}: no part matches '{'/'.join(spec)}'")

    # The new glTF: a node per body at its joint, the parts under it; meshes repacked without normals (the replay
    # works them out), shared between instances like the CAD's
    out = {"asset": {"version": "2.0", "generator": "pros-sim import-robot.py"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"name": "robot", "children": []}], "meshes": [], "materials": [], "accessors": [],
           "bufferViews": [], "buffers": []}
    blob = bytearray()
    materials, meshes, mesh_triangles = {}, {}, {}

    def add_view(array, target):
        while len(blob) % 4:
            blob.append(0)
        out["bufferViews"].append({"buffer": 0, "byteOffset": len(blob), "byteLength": array.nbytes, "target": target})
        blob.extend(array.tobytes())
        return len(out["bufferViews"]) - 1

    def material(index):
        key = json.dumps(gltf["materials"][index], sort_keys=True) if index is not None else "none"
        if key not in materials:
            m = dict(gltf["materials"][index]) if index is not None else {}
            m.pop("name", None)
            out["materials"].append(m)
            materials[key] = len(out["materials"]) - 1
        return materials[key]

    def mesh(index):
        if index in meshes:
            return meshes[index]
        # OCCT writes a primitive per CAD face: join them by material first
        groups = {}
        for p in gltf["meshes"][index]["primitives"]:
            pos = np.asarray(accessor(gltf, binary, p["attributes"]["POSITION"]), dtype=np.float32)
            tris = np.asarray(accessor(gltf, binary, p["indices"]), dtype=np.int64).reshape(-1, 3)
            g = groups.setdefault(p.get("material"), ([], [], [0]))
            g[0].append(pos)
            g[1].append(tris + g[2][0])
            g[2][0] += len(pos)
        prims = []
        for mat, (positions, triangles_list, _) in groups.items():
            pos, tris = simplify(np.concatenate(positions), np.concatenate(triangles_list), args.keep)
            pos = np.ascontiguousarray(pos, dtype=np.float32)
            idx = np.ascontiguousarray(tris.reshape(-1), dtype=np.uint16 if pos.shape[0] < 65536 else np.uint32)
            mesh_triangles[index] = mesh_triangles.get(index, 0) + len(tris)
            out["accessors"].append({"bufferView": add_view(pos, 34962), "componentType": 5126, "count": int(pos.shape[0]),
                                     "type": "VEC3", "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
            out["accessors"].append({"bufferView": add_view(idx, 34963), "count": int(idx.shape[0]), "type": "SCALAR",
                                     "componentType": 5123 if idx.dtype == np.uint16 else 5125})
            prims.append({"attributes": {"POSITION": len(out["accessors"]) - 2}, "indices": len(out["accessors"]) - 1,
                          "material": material(mat)})
        out["meshes"].append({"primitives": prims})
        meshes[index] = len(out["meshes"]) - 1
        return meshes[index]

    triangles = {}
    for body in BODIES:
        node = {"name": body, "translation": joint_m[body].tolist(), "children": []}
        out["nodes"].append(node)
        out["nodes"][0]["children"].append(len(out["nodes"]) - 1)
        for m, rel, name in parts[body]:
            out["nodes"].append({"name": name, "mesh": mesh(m), "matrix": rel.T.reshape(-1).tolist()})
            node["children"].append(len(out["nodes"]) - 1)
            triangles[body] = triangles.get(body, 0) + mesh_triangles[m]
    while len(blob) % 4:
        blob.append(0)
    out["buffers"].append({"byteLength": len(blob)})
    text = json.dumps(out, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    with open(args.out, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(text) + 8 + len(blob)))
        f.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + blob)
    summary = ", ".join(f"{b} {len(parts[b])} parts / {triangles.get(b, 0) // 1000}k triangles" for b in BODIES)
    print(f"Wrote {args.out}: {os.path.getsize(args.out) / 1e6:.1f} MB - {summary} ({small} small parts left out)")


if __name__ == "__main__":
    main()

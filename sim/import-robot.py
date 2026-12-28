#!/usr/bin/env python3
"""Maintainer tool: turns the robot's STEP export (Fusion 360, Onshape, Inventor...) into sim/robot.glb, with one node
per simulated body - base (the chassis), mid, front (the lift carriage), arm, claw, toggler (the toggle flaps' rotor) -
the node names robot-body.txt's cad.body.* settings use, and a node for each part that moves on its own in the replay
(drive wheels, their rollers, claw jaws, pneumatic cylinders). import-cad.py then makes the collision shapes from it,
and the replay draws it.

Needs OCP, numpy, fast-simplification, scipy and vhacdx (not part of the simulator's build):
    uv venv -p 3.12 /tmp/occ && VIRTUAL_ENV=/tmp/occ uv pip install cadquery-ocp numpy fast-simplification scipy vhacdx
    /tmp/occ/bin/python sim/import-robot.py ROBOT.step [--parts sim/robot-parts.txt] [--out sim/robot.glb]
                                            [--deflection 1.5] [--angle 0.6] [--keep 0.12] [--min-part 0.12]
                                            [--collide-part 0.5] [--cache /tmp/robot-raw.glb]

Each part's mesh over --collide-part inches also gets its collision shape, for import-cad.py: the mesh's extras.hulls,
convex pieces (V-HACD's decomposition, pieces that fill out together merged) in the mesh's own frame, and
extras.hullVolume, theirs together (CAD units^3). A channel's three walls, a jaw's fingers, the intake's two side plates
are each their own pieces: nothing collides with the air inside a channel or between plates.

robot-parts.txt ("#" starts a comment). <part> is a part's name in the assembly ("Claw:1"), or the end of its path
through the assembly ("Arm claw and differential updates:1/Bearing Flat:2") when the name isn't unique. A part goes to
the node of the deepest, then last, line that matches it; unlisted parts are the base. Positions are the STEP's mm.
    <body> = <part>          mid, front, arm, claw, toggler or base: that part and everything under it
    joint <body> = x y z     where that body turns: the body node's origin, where import-cad.py and the simulator put
                             its hinge
    wheel = <part>           a drive wheel: its own node wheel_<l|r><f|r> by where it is (robot-body.txt's cad.forward,
                             cad.up, cad.origin), origin on its axle (the middle of its rollers), axes the robot's
    rollers = <name>         parts whose name starts with this, inside a wheel, are its rollers: nodes
                             roller_<lf|lr|rf|rr>_<k>, k = 1.. around the rim from straight down toward the front (the
                             simulator's numbering), origin at the roller's middle, x the robot's right, y along its
                             axle, z toward the hub
    node <name> <parent> = <part>   a part that moves on its parent (a body or another node): its own node
    at <name> = x y z        that node's origin: where it turns
    point <name> <parent> = x y z   an empty node on <parent>: where a cylinder's rod end is pinned
    screen <point> = w h     the replay draws the brain's screen there (w x h mm), facing the CAD's +x, up its +z
    jaw <name> = degrees     closing the claw turns that node this much about the CAD's up axis
    cylinder <name> = <rod> <point>  a pneumatic cylinder pinned at its origin: the replay aims it at <point> and
                             slides its <rod> node along it to reach the point
    keep <fraction> = <regex>      parts whose path matches are simplified to that fraction of their triangles
                                   (first match; others --keep)
    finish <finish> = <regex>      how the replay draws parts whose path matches (first match; others by name and
                                   color): aluminum, anodized, steel, chrome, bronze, plastic, nylon, rubber, delrin
    plate <name> <parent> <finish> = x|y <at> | y|x <from> <to> | z <from> <to> | thick <mm> | arch <u> <z> <r> ...
                             a flat sheet the CAD lacks (on the robot in the photos), round cutouts eaten from below
    sleeve <name> <parent> <finish> = radius <mm> | x y z | x y z ...   a cable sleeve through those points
    hide = <part>            leave it out (field parts in the assembly, stray screws)
--deflection (mm) and --angle (radians) set how finely curved faces are cut into triangles. Parts under --min-part
inches are left out of the drawing. --cache keeps the cut STEP (it takes minutes) for the next run.
"""
import argparse
import json
import math
import multiprocessing
import os
import re
import shutil
import struct
import sys
import tempfile

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
BODIES = ("base", "mid", "front", "arm", "claw", "toggler")
# Finishes: base color (None: the CAD's), metalness, roughness. Glossy and matte as the real parts are
FINISHES = {
    "aluminum": ([0.78, 0.79, 0.80], 1.0, 0.34),   # bare 6061, a little brushed
    "anodized": (None, 0.0, 0.34),                 # black anodized aluminum: a satin dark coat
    "steel": ([0.56, 0.56, 0.58], 1.0, 0.36),      # zinc-plated screws, nuts, shafts
    "chrome": ([0.86, 0.86, 0.87], 1.0, 0.12),     # polished cylinder rods
    "bronze": (None, 1.0, 0.38),
    "plastic": (None, 0.0, 0.45),                  # molded ABS / nylon: gears, sprockets, motor cases
    "nylon": (None, 0.0, 0.62),                    # black and white spacers, washers
    "rubber": ([0.035, 0.035, 0.038], 0.0, 0.8),   # omni rollers: charcoal anti-static rubber (the photos)
    "delrin": (None, 0.0, 0.4),                    # acetal plates and gussets
    "silver": ([0.70, 0.71, 0.73], 1.0, 0.4),      # bare aluminum even where the CAD colors it black (the photos)
    "polycarbonate": ([0.80, 0.80, 0.78], 0.0, 0.5),   # white polycarbonate sheet, matte
    "darkgear": ([0.035, 0.012, 0.012], 0.0, 0.5),     # drive gears: black with a dark red cast
    "braided": ([0.016, 0.016, 0.018], 0.0, 0.78),     # braided cable sleeve
}


def read_parts(path):
    cfg = {"assign": [], "joints": {}, "hide": [], "keep": [], "finish": [], "wheels": {}, "rollers": None,
           "nodes": {}, "at": {}, "points": {}, "anim": {}, "added": []}
    for number, raw in enumerate(open(path), 1):
        line = raw.split("#", 1)[0].strip()
        if not line:
            continue
        if "=" not in line:
            sys.exit(f"{path}:{number}: expected '<key> = <value>'")
        key, value = (s.strip() for s in line.split("=", 1))
        words = key.split()

        def numbers(n):
            v = [float(x) for x in value.split()]
            if len(v) != n:
                sys.exit(f"{path}:{number}: expected {n} numbers")
            return v
        if words[0] == "joint" and len(words) == 2 and words[1] in BODIES:
            cfg["joints"][words[1]] = numbers(3)
        elif key == "hide":
            cfg["hide"].append(value.split("/"))
        elif key in BODIES:
            cfg["assign"].append((value.split("/"), key))
        elif key == "wheel":
            name = f"wheel{len(cfg['wheels']) + 1}"  # named by where it is once its axle is known
            cfg["wheels"][name] = True
            cfg["assign"].append((value.split("/"), name))
        elif key == "rollers":
            cfg["rollers"] = value
        elif words[0] == "node" and len(words) == 3:
            cfg["nodes"][words[1]] = words[2]
            cfg["assign"].append((value.split("/"), words[1]))
        elif words[0] == "at" and len(words) == 2:
            cfg["at"][words[1]] = numbers(3)
        elif words[0] == "point" and len(words) == 3:
            cfg["points"][words[1]] = (words[2], numbers(3))
        elif words[0] == "screen" and len(words) == 2:
            w, h = numbers(2)
            cfg["anim"][words[1]] = {"kind": "screen", "w": w / 1000, "h": h / 1000}
        elif words[0] == "jaw" and len(words) == 2:
            cfg["anim"][words[1]] = {"kind": "jaw", "close_deg": numbers(1)[0]}
        elif words[0] == "cylinder" and len(words) == 2:
            rod, point = value.split()
            cfg["anim"][words[1]] = {"kind": "cylinder", "rod": rod, "point": point}
        elif words[0] in ("plate", "sleeve") and len(words) == 4 and words[3] in FINISHES:
            fields = [f.split() for f in value.split("|")]
            a = {"kind": words[0], "parent": words[2], "finish": words[3], "arches": [], "points": []}
            for f in fields:
                if words[0] == "plate" and f[0] in "xyz" and len(f) == 2 and "axis" not in a:
                    a["axis"], a["offset"] = f[0], float(f[1])
                elif words[0] == "plate" and f[0] in "xyz" and len(f) == 3:
                    a[f[0]] = (float(f[1]), float(f[2]))
                elif f[0] in ("thick", "radius") and len(f) == 2:
                    a[f[0]] = float(f[1])
                elif f[0] == "arch" and len(f) == 4:
                    a["arches"].append([float(v) for v in f[1:]])
                elif words[0] == "sleeve" and len(f) == 3:
                    a["points"].append([float(v) for v in f])
                else:
                    sys.exit(f"{path}:{number}: can't read '{' '.join(f)}'")
            cfg["added"].append((words[1], a))
        elif words[0] == "keep" and len(words) == 2:
            cfg["keep"].append((re.compile(value), float(words[1])))
        elif words[0] == "finish" and len(words) == 2 and words[1] in FINISHES:
            cfg["finish"].append((re.compile(value), words[1]))
        else:
            sys.exit(f"{path}:{number}: unknown '{key}'")
    known = set(BODIES) | set(cfg["wheels"]) | set(cfg["nodes"])
    for name, parent in list(cfg["nodes"].items()) + [(n, p) for n, (p, _) in cfg["points"].items()]:
        if parent not in known:
            sys.exit(f"{path}: '{name}' is on '{parent}', which is no body, wheel or node")
    for name, a in cfg["added"]:
        if a["parent"] not in known:
            sys.exit(f"{path}: '{name}' is on '{a['parent']}', which is no body, wheel or node")
    for name, a in cfg["anim"].items():
        if name not in cfg["nodes"] and not (a["kind"] == "screen" and name in cfg["points"]):
            sys.exit(f"{path}: '{name}' moves but has no 'node {name} <parent> = <part>' line")
        if a["kind"] == "cylinder" and (a["rod"] not in cfg["nodes"] or a["point"] not in cfg["points"]):
            sys.exit(f"{path}: cylinder '{name}' needs a node '{a['rod']}' and a point '{a['point']}'")
    return cfg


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
    if len(tris) <= 300 or keep >= 1:
        return pos, tris
    points, t = weld(pos, tris)
    target = max(300, int(len(t) * keep))
    if target < len(t):
        points, t = fast_simplification.simplify(points.astype(np.float64), t.astype(np.int32), target_count=target)
    return points.astype(np.float32), t


def weld(pos, tris):
    """The part's faces joined where they share corners (OCCT writes each CAD face with its own vertices)."""
    key = np.round(pos / 1e-5).astype(np.int64)  # 10 micrometers
    _, first, inverse = np.unique(key, axis=0, return_index=True, return_inverse=True)
    t = inverse.reshape(-1)[tris]
    return pos[first].astype(np.float64), t[(t[:, 0] != t[:, 1]) & (t[:, 1] != t[:, 2]) & (t[:, 0] != t[:, 2])]


SHEET_IN = 0.0625  # A part the CAD has as a bare surface (no thickness): a 1/16 in sheet, the robot's polycarbonate
SLIVER_IN = 0.03   # A piece thinner than this (a sliver of a part's edge) gets SHEET_IN thicker: the physics needs an inside
HULL_CORNERS = 32  # Corners a piece keeps at most
MERGE_SLACK = 0.15  # Two pieces whose hull together is at most this much bigger than they are become one


def convex_pieces(job):
    """A part's mesh (CAD meters) as convex pieces: V-HACD's decomposition into 8 (each shrunk onto the part's
    surface; one thinner than SLIVER_IN - a surface the CAD gives no thickness, a sliver - made SHEET_IN thicker),
    then any two whose hull together is at most MERGE_SLACK bigger merged (a channel's wall split at its holes is one
    piece again; its walls stay apart), each cut down to its HULL_CORNERS most spread-out corners.
    -> (pieces as flat corner lists (meters), their volume)"""
    from scipy.spatial import ConvexHull
    from vhacdx import compute_vhacd
    pos, tris = job
    inch = 1 / 0.0254
    faces = np.column_stack((np.full(len(tris), 3), tris)).ravel().astype(np.uint32)
    hulls = []  # (corners, volume), inches
    for points, _ in compute_vhacd(pos * inch, faces, maxConvexHulls=8, resolution=400000,
                                   minimumVolumePercentErrorAllowed=0.5, maxNumVerticesPerCH=24, asyncACD=False):
        middle = points.mean(0)
        thin = np.linalg.svd(points - middle, full_matrices=False)[2][-1]
        if np.ptp((points - middle) @ thin) < SLIVER_IN:
            points = np.concatenate([points + thin * SHEET_IN / 2, points - thin * SHEET_IN / 2])
        hull = ConvexHull(points)
        hulls.append((points[hull.vertices], hull.volume))
    while len(hulls) > 1:
        best = None
        for i in range(len(hulls)):
            for j in range(i + 1, len(hulls)):
                both = np.concatenate([hulls[i][0], hulls[j][0]])
                hull = ConvexHull(both)
                grew = hull.volume / (hulls[i][1] + hulls[j][1]) - 1
                if grew <= MERGE_SLACK and (best is None or grew < best[0]):
                    best = (grew, i, j, (both[hull.vertices], hull.volume))
        if best is None:
            break
        _, i, j, merged = best
        hulls = [h for k, h in enumerate(hulls) if k not in (i, j)] + [merged]
    pieces, volume = [], 0.0
    for corners, v in hulls:
        if len(corners) > HULL_CORNERS:
            # The most spread-out corners: from the one farthest out, each next the farthest from those taken
            taken = [int(np.argmax(((corners - corners.mean(0)) ** 2).sum(1)))]
            gap = ((corners - corners[taken[0]]) ** 2).sum(1)
            while len(taken) < HULL_CORNERS:
                taken.append(int(np.argmax(gap)))
                gap = np.minimum(gap, ((corners - corners[taken[-1]]) ** 2).sum(1))
            corners = corners[taken]
            v = ConvexHull(corners).volume
        pieces.append([round(float(c) / inch, 5) for c in corners.reshape(-1)])
        volume += v / inch ** 3
    return pieces, volume


def robot_axes():
    """The robot's right, forward and up axes and its origin in the CAD (meters), from robot-body.txt's cad.* lines."""
    settings = {}
    for raw in open(os.path.join(HERE, "robot-body.txt")):
        line = raw.split("#", 1)[0]
        if "=" in line:
            k, v = (t.strip() for t in line.split("=", 1))
            settings[k] = v

    def axis(text):
        v = np.zeros(3)
        v["xyz".index(text.lstrip("+-").lower())] = -1.0 if text.startswith("-") else 1.0
        return v
    forward, up = axis(settings.get("cad.forward", "+y")), axis(settings.get("cad.up", "+z"))
    scale = {"m": 1.0, "mm": 0.001, "in": 0.0254}[settings.get("cad.units", "m")]
    origin = np.array([float(v) for v in settings.get("cad.origin", "0 0 0").split()]) * scale
    return np.cross(forward, up), forward, up, origin


def plate_mesh(a):
    """A flat sheet (mm): normal to a["axis"] at a["offset"], spanning the other horizontal axis and z, `thick` thick,
    with round cutouts (arch u z r) eaten into it from below. Returned in meters."""
    axis = "xyz".index(a["axis"])
    u_axis = [k for k in (0, 1) if k != axis][0]
    u0, u1 = a["xyz"[u_axis]]
    z0, z1 = a["z"]
    us = np.unique(np.concatenate([np.linspace(u0, u1, 160)] + [np.clip(np.linspace(c - r, c + r, 40), u0, u1)
                                                                  for c, _, r in a["arches"]]))
    bottom = np.full(len(us), z0)
    for c, zc, r in a["arches"]:
        inside = np.abs(us - c) < r
        bottom[inside] = np.maximum(bottom[inside], zc + np.sqrt(r * r - (us[inside] - c) ** 2))
    pos, tris = [], []
    t = a.get("thick", 1.6)
    for i in range(len(us) - 1):
        if bottom[i] >= z1 or bottom[i + 1] >= z1:
            continue
        base = len(pos)
        for side in (-t / 2, t / 2):  # a box per slice: 8 corners
            for u, zb in ((us[i], bottom[i]), (us[i + 1], bottom[i + 1])):
                for z in (zb, z1):
                    p = [0.0, 0.0, z]
                    p[axis], p[u_axis] = a["offset"] + side, u
                    pos.append(p)
        # corners: side(0/1)*4 + u(0/1)*2 + z(0/1)
        for q in ((0, 2, 3, 1), (4, 5, 7, 6), (0, 1, 5, 4), (2, 6, 7, 3), (0, 4, 6, 2), (1, 3, 7, 5)):
            tris += [[base + q[0], base + q[1], base + q[2]], [base + q[0], base + q[2], base + q[3]]]
    return np.array(pos) / 1000, np.array(tris)


def sleeve_mesh(a):
    """A tube (mm) of `radius` through the points (a Catmull-Rom curve). Returned in meters."""
    p = np.array(a["points"], dtype=np.float64)
    p = np.vstack([2 * p[0] - p[1], p, 2 * p[-1] - p[-2]])
    curve = []
    for i in range(1, len(p) - 2):
        for s in np.linspace(0, 1, 24, endpoint=False):
            p0, p1, p2, p3 = p[i - 1:i + 3]
            curve.append(0.5 * ((2 * p1) + (-p0 + p2) * s + (2 * p0 - 5 * p1 + 4 * p2 - p3) * s * s +
                                (-p0 + 3 * p1 - 3 * p2 + p3) * s ** 3))
    curve.append(p[-2])
    curve = np.array(curve)
    ring, r = 10, a.get("radius", 8)
    pos, tris = [], []
    normal = None
    for i, c in enumerate(curve):
        tangent = curve[min(i + 1, len(curve) - 1)] - curve[max(i - 1, 0)]
        tangent /= np.linalg.norm(tangent)
        if normal is None:
            normal = np.cross(tangent, [0, 0, 1.0]) if abs(tangent[2]) < 0.9 else np.cross(tangent, [1.0, 0, 0])
        normal = normal - tangent * (normal @ tangent)  # carried along the curve without twisting
        normal /= np.linalg.norm(normal)
        binormal = np.cross(tangent, normal)
        for k in range(ring):
            ang = 2 * math.pi * k / ring
            pos.append(c + r * (math.cos(ang) * normal + math.sin(ang) * binormal))
        if i:
            for k in range(ring):
                a0, a1 = (i - 1) * ring + k, (i - 1) * ring + (k + 1) % ring
                tris += [[a0, a1, a1 + ring], [a0, a1 + ring, a0 + ring]]
    return np.array(pos) / 1000, np.array(tris)


def matches(path, spec):
    return len(spec) <= len(path) and path[len(path) - len(spec):] == spec


def translation(p):
    m = np.eye(4)
    m[:3, 3] = p
    return m


def main():
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("step")
    ap.add_argument("--parts", default=os.path.join(HERE, "robot-parts.txt"))
    ap.add_argument("--out", default=os.path.join(HERE, "robot.glb"))
    ap.add_argument("--deflection", type=float, default=1.5)
    ap.add_argument("--angle", type=float, default=0.6)
    ap.add_argument("--keep", type=float, default=0.12)
    ap.add_argument("--min-part", type=float, default=0.12)
    ap.add_argument("--collide-part", type=float, default=0.5)
    ap.add_argument("--cache")
    args = ap.parse_args()
    cfg = read_parts(args.parts)

    if args.cache and os.path.exists(args.cache) and os.path.getmtime(args.cache) > os.path.getmtime(args.step):
        gltf, binary = read_glb(args.cache)
    else:
        with tempfile.TemporaryDirectory() as tmp:
            raw = os.path.join(tmp, "raw.glb")
            print(f"Reading {os.path.basename(args.step)} (a big STEP takes a minute or two)...", flush=True)
            step_to_glb(args.step, raw, args.deflection, args.angle)
            gltf, binary = read_glb(raw)
            if args.cache:
                shutil.copyfile(raw, args.cache)

    nodes = gltf["nodes"]
    assign, hide = cfg["assign"], cfg["hide"]
    used = [False] * (len(assign) + len(hide))
    min_part_m = args.min_part * 0.0254
    small = 0
    instances = []  # (mesh, world matrix, path, node name, roller key)

    def world_points(mesh, m):
        pts = []
        for p in gltf["meshes"][mesh]["primitives"]:
            pos = np.asarray(accessor(gltf, binary, p["attributes"]["POSITION"]), dtype=np.float64)
            pts.append(pos @ m[:3, :3].T + m[:3, 3])
        return np.concatenate(pts)

    def size_of(mesh, m):
        lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
        for p in gltf["meshes"][mesh]["primitives"]:
            a = gltf["accessors"][p["attributes"]["POSITION"]]
            corners = np.array([[x, y, z, 1] for x in (a["min"][0], a["max"][0]) for y in (a["min"][1], a["max"][1])
                                for z in (a["min"][2], a["max"][2])])
            w = (m @ corners.T).T[:, :3]
            lo, hi = np.minimum(lo, w.min(0)), np.maximum(hi, w.max(0))
        return (hi - lo).max()

    def walk(index, parent, path, owner, roller):
        nonlocal small
        n = nodes[index]
        path = path + [n.get("name", "")]
        for k, spec in enumerate(hide):
            if matches(path, spec):
                used[len(assign) + k] = True
                return
        for k, (spec, name) in enumerate(assign):
            if matches(path, spec):
                used[k] = True
                owner, roller = name, None
        if cfg["rollers"] and owner in cfg["wheels"] and roller is None and path[-1].startswith(cfg["rollers"]):
            roller = (owner, tuple(path))
        world = parent @ node_matrix(n)
        if "mesh" in n:
            if size_of(n["mesh"], world) < min_part_m:
                small += 1
            else:
                instances.append((n["mesh"], world, path, owner, roller))
        for c in n.get("children", []):
            walk(c, world, path, owner, roller)

    for root in gltf["scenes"][gltf.get("scene", 0)]["nodes"]:
        walk(root, np.eye(4), [], "base", None)
    for k, ok in enumerate(used):
        if not ok:
            spec = assign[k][0] if k < len(assign) else hide[k - len(assign)]
            sys.exit(f"{args.parts}: no part matches '{'/'.join(spec)}'")

    # Output nodes: name -> parent, frame (CAD meters, rigid), extras
    out_nodes = {}
    for b in BODIES:
        out_nodes[b] = {"parent": None, "frame": translation(np.array(cfg["joints"].get(b, [0, 0, 0])) / 1000)}
    # Wheels: the axle is the middle of the rollers; each roller's frame from where it sits on the rim
    roller_points, roller_node = {}, {}  # roller -> its points (CAD meters), its node's name
    for mesh, world, path, owner, roller in instances:
        if roller:
            roller_points.setdefault(roller, []).append(world_points(mesh, world))
    right, forward, up, origin = robot_axes()
    wheel_name = {}  # wheel1.. -> wheel_lf.. by where its axle is on the robot
    for wheel in cfg["wheels"]:
        mine = [(key, np.concatenate(v)) for key, v in roller_points.items() if key[0] == wheel]
        if not mine:
            sys.exit(f"{args.parts}: wheel '{wheel}' has no rollers (parts named '{cfg['rollers']}...')")
        centers = [(p.min(0) + p.max(0)) / 2 for _, p in mine]
        axle = np.mean(centers, axis=0)
        ring = np.concatenate([p for _, p in mine])
        radial = (ring - axle) - np.outer((ring - axle) @ right, right)
        radius = float(np.sqrt((radial * radial).sum(1)).max())
        at = axle - origin
        name = f"wheel_{'l' if at @ right < 0 else 'r'}{'f' if at @ forward > 0 else 'r'}"
        if name in wheel_name.values():
            sys.exit(f"{args.parts}: two wheels at {name}")
        wheel_name[wheel] = name
        frame = translation(axle)
        frame[:3, 0], frame[:3, 1], frame[:3, 2] = right, forward, up  # x along the axle, as the simulator's wheels
        out_nodes[name] = {"parent": None, "frame": frame, "extras": {"kind": "wheel", "radius": radius}}
        count = len(mine)
        step = 2 * math.pi / count
        taken = set()
        for (key, pts), c in zip(mine, centers):
            r = c - axle
            r -= right * (r @ right)
            phi = math.atan2(r @ forward, -(r @ up)) % (2 * math.pi)  # from straight down, toward the front
            k = int(phi // step) % count + 1  # the simulator puts roller k at k steps from straight down
            if k in taken:
                sys.exit(f"{args.parts}: wheel '{wheel}': two rollers at the same place on the rim")
            taken.add(k)
            out_r = r / np.linalg.norm(r)
            x = right
            y = np.cross(x, out_r)
            frame = np.eye(4)
            frame[:3, 0], frame[:3, 1], frame[:3, 2], frame[:3, 3] = x, y, -out_r, c
            d = pts - c
            along = d @ y
            roller_radius = float(np.sqrt(np.maximum((d * d).sum(1) - along * along, 0)).max())
            name = f"roller_{wheel_name[wheel].split('_', 1)[1]}_{k}"
            out_nodes[name] = {"parent": wheel_name[wheel], "frame": frame, "extras": {"kind": "roller", "radius": roller_radius}}
            roller_node[key] = name
    for name, parent in cfg["nodes"].items():
        at = np.array(cfg["at"].get(name, [0, 0, 0])) / 1000
        out_nodes[name] = {"parent": parent, "frame": translation(at)}
        if name in cfg["anim"]:
            out_nodes[name]["extras"] = dict(cfg["anim"][name])
    for name, (parent, at) in cfg["points"].items():
        out_nodes[name] = {"parent": parent, "frame": translation(np.array(at) / 1000)}
        if name in cfg["anim"]:
            out_nodes[name]["extras"] = dict(cfg["anim"][name])
    for name, n in out_nodes.items():  # nodes before their children
        depth, p = 0, n["parent"]
        while p:
            depth, p = depth + 1, out_nodes[p]["parent"]
        n["depth"] = depth

    # The new glTF: the nodes, the parts under them; meshes repacked without normals (the replay works them out),
    # shared between instances like the CAD's
    out = {"asset": {"version": "2.0", "generator": "pros-sim import-robot.py"}, "scene": 0, "scenes": [{"nodes": [0]}],
           "nodes": [{"name": "robot", "children": []}], "meshes": [], "materials": [], "accessors": [],
           "bufferViews": [], "buffers": []}
    blob = bytearray()
    materials, meshes = {}, {}

    def add_view(array, target):
        while len(blob) % 4:
            blob.append(0)
        out["bufferViews"].append({"buffer": 0, "byteOffset": len(blob), "byteLength": array.nbytes, "target": target})
        blob.extend(array.tobytes())
        return len(out["bufferViews"]) - 1

    def material(index, finish):
        key = (json.dumps(gltf["materials"][index], sort_keys=True) if index is not None else "none", finish)
        if key not in materials:
            m = dict(gltf["materials"][index]) if index is not None else {"doubleSided": True}
            m.pop("name", None)
            if finish:
                color, metal, rough = FINISHES[finish]
                pbr = dict(m.get("pbrMetallicRoughness", {}))
                base = pbr.get("baseColorFactor", [1, 1, 1, 1])
                if finish != "silver" and metal > 0 and max(base[:3]) < 0.06:  # metal the CAD colors black: anodized
                    finish, color, metal, rough = "anodized", *FINISHES["anodized"]
                if color:
                    base = color + [base[3]]
                pbr.update(baseColorFactor=base, metallicFactor=metal, roughnessFactor=rough)
                m["pbrMetallicRoughness"] = pbr
                m["extras"] = {"finish": finish}
            out["materials"].append(m)
            materials[key] = len(out["materials"]) - 1
        return materials[key]

    # Collision pieces for each part's mesh over --collide-part (not the omni rollers: the simulator makes its own)
    def joined_mesh(index):
        pos, tris, base = [], [], 0
        for p in gltf["meshes"][index]["primitives"]:
            pos.append(np.asarray(accessor(gltf, binary, p["attributes"]["POSITION"]), dtype=np.float64))
            tris.append(np.asarray(accessor(gltf, binary, p["indices"]), dtype=np.int64).reshape(-1, 3) + base)
            base += len(pos[-1])
        return weld(np.concatenate(pos), np.concatenate(tris))

    collide = sorted({m for m, world, path, owner, roller in instances
                      if not roller and size_of(m, world) >= args.collide_part * 0.0254})
    print(f"Collision pieces for {len(collide)} part meshes...", flush=True)
    with multiprocessing.Pool() as pool:
        hulls = dict(zip(collide, pool.map(convex_pieces, [joined_mesh(m) for m in collide], chunksize=1)))
    triangles = {}

    def mesh(index, keep, finish):
        if (index, keep, finish) in meshes:
            return meshes[index, keep, finish]
        # OCCT writes a primitive per CAD face: join them by material first
        groups = {}
        for p in gltf["meshes"][index]["primitives"]:
            pos = np.asarray(accessor(gltf, binary, p["attributes"]["POSITION"]), dtype=np.float32)
            tris = np.asarray(accessor(gltf, binary, p["indices"]), dtype=np.int64).reshape(-1, 3)
            g = groups.setdefault(p.get("material"), ([], [], [0]))
            g[0].append(pos)
            g[1].append(tris + g[2][0])
            g[2][0] += len(pos)
        prims, count = [], 0
        for mat, (positions, triangles_list, _) in groups.items():
            pos, tris = simplify(np.concatenate(positions), np.concatenate(triangles_list), keep)
            pos = np.ascontiguousarray(pos, dtype=np.float32)
            idx = np.ascontiguousarray(tris.reshape(-1), dtype=np.uint16 if pos.shape[0] < 65536 else np.uint32)
            count += len(tris)
            out["accessors"].append({"bufferView": add_view(pos, 34962), "componentType": 5126, "count": int(pos.shape[0]),
                                     "type": "VEC3", "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
            out["accessors"].append({"bufferView": add_view(idx, 34963), "count": int(idx.shape[0]), "type": "SCALAR",
                                     "componentType": 5123 if idx.dtype == np.uint16 else 5125})
            prims.append({"attributes": {"POSITION": len(out["accessors"]) - 2}, "indices": len(out["accessors"]) - 1,
                          "material": material(mat, finish)})
        out["meshes"].append({"primitives": prims})
        if index in hulls:
            out["meshes"][-1]["extras"] = {"hulls": hulls[index][0], "hullVolume": hulls[index][1]}
        meshes[index, keep, finish] = (len(out["meshes"]) - 1, count)
        return meshes[index, keep, finish]

    node_index = {}
    for name, n in sorted(out_nodes.items(), key=lambda kv: kv[1]["depth"]):
        parent_frame = out_nodes[n["parent"]]["frame"] if n["parent"] else np.eye(4)
        rel = np.linalg.inv(parent_frame) @ n["frame"]
        node = {"name": name, "matrix": rel.T.reshape(-1).tolist(), "children": []}
        if "extras" in n:
            node["extras"] = n["extras"]
        out["nodes"].append(node)
        node_index[name] = len(out["nodes"]) - 1
        out["nodes"][node_index[n["parent"]] if n["parent"] else 0]["children"].append(node_index[name])

    def top(name):
        while out_nodes[name]["parent"]:
            name = out_nodes[name]["parent"]
        return name

    for m, world, path, owner, roller in instances:
        name = roller_node[roller] if roller else wheel_name.get(owner, owner)
        full = "/".join(path)
        keep = next((k for rx, k in cfg["keep"] if rx.search(full)), args.keep)
        finish = next((f for rx, f in cfg["finish"] if rx.search(full)), None)
        index, count = mesh(m, keep, finish)
        rel = np.linalg.inv(out_nodes[name]["frame"]) @ world
        # The part's name with its assembly's, so the replay can tell what it is ("Component3:1" alone can't)
        label = "/".join(path[-3:])
        out["nodes"].append({"name": label, "mesh": index, "matrix": rel.T.reshape(-1).tolist()})
        out["nodes"][node_index[name]]["children"].append(len(out["nodes"]) - 1)
        triangles[top(name)] = triangles.get(top(name), 0) + count
    # Parts the photos show and the CAD doesn't have
    for name, a in cfg["added"]:
        pos, tris = (plate_mesh if a["kind"] == "plate" else sleeve_mesh)(a)
        frame = out_nodes[a["parent"]]["frame"]
        pos = ((pos - frame[:3, 3]) @ frame[:3, :3]).astype(np.float32)
        idx = np.ascontiguousarray(tris.reshape(-1), dtype=np.uint32)
        out["accessors"].append({"bufferView": add_view(pos, 34962), "componentType": 5126, "count": int(len(pos)),
                                 "type": "VEC3", "min": pos.min(0).tolist(), "max": pos.max(0).tolist()})
        out["accessors"].append({"bufferView": add_view(idx, 34963), "count": int(len(idx)), "type": "SCALAR",
                                 "componentType": 5125})
        out["meshes"].append({"primitives": [{"attributes": {"POSITION": len(out["accessors"]) - 2},
                                              "indices": len(out["accessors"]) - 1, "material": material(None, a["finish"])}]})
        if a["kind"] == "plate":
            pieces, volume = convex_pieces(weld(pos.astype(np.float64), tris.astype(np.int64)))
            out["meshes"][-1]["extras"] = {"hulls": pieces, "hullVolume": volume}
        out["nodes"].append({"name": f"{name} (from the photos)", "mesh": len(out["meshes"]) - 1})
        if a["kind"] == "sleeve":
            out["nodes"][-1]["extras"] = {"kind": "sleeve"}  # soft: import-cad.py leaves it out of the collision shapes
        out["nodes"][node_index[a["parent"]]]["children"].append(len(out["nodes"]) - 1)
        triangles[top(a["parent"])] = triangles.get(top(a["parent"]), 0) + len(tris)
    for n in out["nodes"]:
        if not n.get("children"):
            n.pop("children", None)
    while len(blob) % 4:
        blob.append(0)
    out["buffers"].append({"byteLength": len(blob)})
    text = json.dumps(out, separators=(",", ":")).encode()
    text += b" " * (-len(text) % 4)
    with open(args.out, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 12 + 8 + len(text) + 8 + len(blob)))
        f.write(struct.pack("<II", len(text), 0x4E4F534A) + text)
        f.write(struct.pack("<II", len(blob), 0x004E4942) + blob)
    summary = ", ".join(f"{b} {t // 1000}k" for b, t in sorted(triangles.items()))
    print(f"Wrote {args.out}: {os.path.getsize(args.out) / 1e6:.1f} MB, {sum(triangles.values()) // 1000}k triangles - "
          f"{summary} ({small} small parts left out)")


if __name__ == "__main__":
    main()

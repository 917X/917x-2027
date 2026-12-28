#!/usr/bin/env python3
"""Turns the robot's CAD (a .glb) into the simulator's collision shapes: sim/robot-shapes.txt.

Reads the cad.* settings in sim/robot-body.txt:
  cad.file      the .glb, relative to sim/ (glTF: meters unless cad.units says otherwise)
  cad.forward   the CAD axis that points to the robot's front, e.g. +x
  cad.up        the CAD axis that points up, e.g. +y
  cad.origin    the CAD point at the robot's center, on the floor (CAD units)
  cad.body.<body> = <node>   which CAD node (and everything under it) is each moving body:
                carriage, arm, claw, mid. Everything else is the chassis
  cad.hide      CAD nodes to leave out (placeholders), space separated
  cad.min_part_in   parts smaller than this (largest side, inches) don't collide (screws, nuts)
  toggler.flap_extend_in   the toggler's flaps (parts named "...flap..." in its body) this much longer at their
                outer ends, away from its hinge (the robot's x through its origin), or shorter if negative; the
                viewer draws them so too
Each part collides as its convex pieces (import-robot.py's extras.hulls on its mesh: a channel's walls, a jaw's fingers),
or as one box (its mesh's bounding box, turned with the part) where that's as tight - the pieces fill BOX_FIT of it -
or it has no pieces. Writes, in robot-frame inches (x = right, y = forward, z = up, origin = robot center on the floor):
  cad_to_robot m0 .. m15     column-major 4x4, CAD units -> robot inches
  origin <body> x y z        where each listed body's CAD node sits (joint points)
  box <body> cx cy cz hx hy hz qx qy qz qw
  hull <body> n x1 y1 z1 .. xn yn zn   a convex piece: its corners
Run it again whenever the CAD or the cad.* settings change (run-sim.sh does when the .glb is newer).
"""
import json
import math
import os
import struct
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
INCH = 0.0254
BOX_FIT = 0.8  # A part whose convex pieces fill this much of its box collides as the box


def read_settings(path):
    settings = {}
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if "=" in line:
                key, value = line.split("=", 1)
                settings[key.strip()] = value.strip()
    return settings


def axis(text):
    sign = -1.0 if text.startswith("-") else 1.0
    name = text.lstrip("+-").lower()
    v = [0.0, 0.0, 0.0]
    v["xyz".index(name)] = sign
    return v


def cross(a, b):
    return [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]


def mat_mul(a, b):  # column-major 4x4
    r = [0.0] * 16
    for c in range(4):
        for row in range(4):
            r[c * 4 + row] = sum(a[k * 4 + row] * b[c * 4 + k] for k in range(4))
    return r


def node_matrix(n):
    if "matrix" in n:
        return list(n["matrix"])
    tx, ty, tz = n.get("translation", [0, 0, 0])
    x, y, z, w = n.get("rotation", [0, 0, 0, 1])
    sx, sy, sz = n.get("scale", [1, 1, 1])
    return [(1 - 2 * (y * y + z * z)) * sx, 2 * (x * y + w * z) * sx, 2 * (x * z - w * y) * sx, 0,
            2 * (x * y - w * z) * sy, (1 - 2 * (x * x + z * z)) * sy, 2 * (y * z + w * x) * sy, 0,
            2 * (x * z + w * y) * sz, 2 * (y * z - w * x) * sz, (1 - 2 * (x * x + y * y)) * sz, 0,
            tx, ty, tz, 1]


def transform(m, p):
    return [m[0] * p[0] + m[4] * p[1] + m[8] * p[2] + m[12],
            m[1] * p[0] + m[5] * p[1] + m[9] * p[2] + m[13],
            m[2] * p[0] + m[6] * p[1] + m[10] * p[2] + m[14]]


def quat_from_columns(c0, c1, c2):
    m00, m10, m20 = c0
    m01, m11, m21 = c1
    m02, m12, m22 = c2
    t = m00 + m11 + m22
    if t > 0:
        s = math.sqrt(t + 1.0) * 2
        return [(m21 - m12) / s, (m02 - m20) / s, (m10 - m01) / s, 0.25 * s]
    if m00 > m11 and m00 > m22:
        s = math.sqrt(1.0 + m00 - m11 - m22) * 2
        return [0.25 * s, (m01 + m10) / s, (m02 + m20) / s, (m21 - m12) / s]
    if m11 > m22:
        s = math.sqrt(1.0 + m11 - m00 - m22) * 2
        return [(m01 + m10) / s, 0.25 * s, (m12 + m21) / s, (m02 - m20) / s]
    s = math.sqrt(1.0 + m22 - m00 - m11) * 2
    return [(m02 + m20) / s, (m12 + m21) / s, 0.25 * s, (m10 - m01) / s]


def main():
    settings_path = os.path.join(HERE, "robot-body.txt")
    settings = read_settings(settings_path)
    if "cad.file" not in settings:
        sys.exit("robot-body.txt has no cad.file - nothing to import")
    glb_path = os.path.join(HERE, settings["cad.file"])
    scale = {"m": 1 / INCH, "mm": 0.001 / INCH, "in": 1.0}[settings.get("cad.units", "m")]
    forward = axis(settings.get("cad.forward", "+x"))
    up = axis(settings.get("cad.up", "+y"))
    right = cross(forward, up)
    origin = [float(v) for v in settings.get("cad.origin", "0 0 0").split()]
    bodies = {}  # node name -> body
    for key, value in settings.items():
        if key.startswith("cad.body."):
            bodies[value] = key[len("cad.body."):]
    hide = set(settings.get("cad.hide", "").split())
    min_part = float(settings.get("cad.min_part_in", "0.3"))
    flap_extend = float(settings.get("toggler.flap_extend_in", "0").split()[0])
    origins = {}  # body -> its origin (robot inches)

    with open(glb_path, "rb") as f:
        data = f.read()
    magic, _, _ = struct.unpack_from("<III", data, 0)
    if magic != 0x46546C67:
        sys.exit(f"{glb_path} is not a .glb")
    json_len, _ = struct.unpack_from("<II", data, 12)
    gltf = json.loads(data[20:20 + json_len])
    nodes = gltf["nodes"]

    # CAD (units) -> robot frame (inches): rows are the robot axes in CAD coordinates
    rows = [right, forward, up]
    cad_to_robot = [0.0] * 16
    for c in range(3):
        for r in range(3):
            cad_to_robot[c * 4 + r] = rows[r][c] * scale
    for r in range(3):
        cad_to_robot[12 + r] = -sum(rows[r][k] * origin[k] for k in range(3)) * scale
    cad_to_robot[15] = 1.0

    out = [f"# Made by import-cad.py from {settings['cad.file']} - don't edit, rerun it",
           "cad_to_robot " + " ".join(f"{v:.6g}" for v in cad_to_robot)]
    counts = {}
    hulls = {}  # body -> convex pieces
    skipped = 0
    identity = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1]

    def walk(index, parent, body):
        nonlocal skipped
        n = nodes[index]
        name = n.get("name", "")
        if name in hide:
            return
        if n.get("extras", {}).get("kind") == "sleeve":
            return  # A cable sleeve (import-robot.py): a soft loop, drawn but not collided
        body = bodies.get(name, body)
        world = mat_mul(parent, node_matrix(n))
        robot = mat_mul(cad_to_robot, world)
        if name in bodies:
            o = transform(robot, [0, 0, 0])
            out.append(f"origin {body} {o[0]:.4f} {o[1]:.4f} {o[2]:.4f}")
            origins[body] = o
        if "mesh" in n:
            lo = [1e9] * 3
            hi = [-1e9] * 3
            mesh = gltf["meshes"][n["mesh"]]
            for prim in mesh["primitives"]:
                acc = gltf["accessors"][prim["attributes"]["POSITION"]]
                for k in range(3):
                    lo[k] = min(lo[k], acc["min"][k])
                    hi[k] = max(hi[k], acc["max"][k])
            center_local = [(lo[k] + hi[k]) / 2 for k in range(3)]
            columns = [robot[0:3], robot[4:7], robot[8:11]]
            lengths = [math.sqrt(sum(v * v for v in col)) for col in columns]
            half = [(hi[k] - lo[k]) / 2 * lengths[k] for k in range(3)]
            if max(half) * 2 >= min_part:
                center = transform(robot, center_local)
                units = [[v / lengths[k] for v in columns[k]] if lengths[k] > 0 else [0, 0, 0] for k in range(3)]
                # A mirrored part has a left-handed frame: flip one axis so it's a rotation
                if sum(a * b for a, b in zip(cross(units[0], units[1]), units[2])) < 0:
                    units[2] = [-v for v in units[2]]
                q = quat_from_columns(*units)
                norm = math.sqrt(sum(v * v for v in q))
                q = [v / norm for v in q]
                stretch = None
                if body == "toggler" and flap_extend and "flap" in name.rsplit("/", 1)[-1].lower():
                    # Longer (or shorter) along its length, at the end away from the hinge: as the viewer draws it, the
                    # half of it past its middle moves out
                    k = max(range(3), key=lambda i: half[i])
                    o = origins[body]
                    out_dir = 1 if units[k][1] * (center[1] - o[1]) + units[k][2] * (center[2] - o[2]) > 0 else -1
                    stretch = ([v * out_dir for v in units[k]], list(center))
                    half[k] += flap_extend / 2
                    center = [center[i] + units[k][i] * out_dir * flap_extend / 2 for i in range(3)]
                pieces = mesh.get("extras", {}).get("hulls", [])
                hull_volume = mesh.get("extras", {}).get("hullVolume", 0) * lengths[0] * lengths[1] * lengths[2]
                if pieces and hull_volume < BOX_FIT * 8 * half[0] * half[1] * half[2]:
                    for flat in pieces:
                        corners = []
                        for i in range(0, len(flat), 3):
                            p = transform(robot, flat[i:i + 3])
                            if stretch:
                                out_dir, middle = stretch
                                if sum(out_dir[j] * (p[j] - middle[j]) for j in range(3)) > 0:
                                    p = [p[j] + out_dir[j] * flap_extend for j in range(3)]
                            corners.append(f"{p[0]:.4f} {p[1]:.4f} {p[2]:.4f}")
                        out.append(f"hull {body} {len(corners)} " + " ".join(corners))
                        hulls[body] = hulls.get(body, 0) + 1
                else:
                    h = [max(v, 0.02) for v in half]
                    out.append(f"box {body} {center[0]:.4f} {center[1]:.4f} {center[2]:.4f} {h[0]:.4f} {h[1]:.4f} {h[2]:.4f} "
                               f"{q[0]:.5f} {q[1]:.5f} {q[2]:.5f} {q[3]:.5f}")
                counts[body] = counts.get(body, 0) + 1
            else:
                skipped += 1
        for child in n.get("children", []):
            walk(child, world, body)

    for root in gltf["scenes"][gltf.get("scene", 0)]["nodes"]:
        walk(root, identity, "chassis")

    shapes_path = os.path.join(HERE, "robot-shapes.txt")
    with open(shapes_path, "w") as f:
        f.write("\n".join(out) + "\n")
    summary = ", ".join(f"{body} {n} ({hulls.get(body, 0)} convex pieces)" for body, n in sorted(counts.items()))
    print(f"import-cad: {settings['cad.file']} -> robot-shapes.txt: parts {summary} ({skipped} small parts skipped)")


if __name__ == "__main__":
    main()

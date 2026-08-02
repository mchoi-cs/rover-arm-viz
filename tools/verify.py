"""Assemble the arm_urdf chain via forward kinematics and compare it to the new CAD OBJ."""
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np
import trimesh

URDF = Path("/Users/mike/Desktop/code/rover-folders/rover_workspace/src/arm_urdf/urdf/uorover_ik_urdf.urdf")
MESHES = URDF.parent.parent / "meshes" / "visual"
OBJ = Path("/Users/mike/Desktop/UOR25-RA-0-A-001-Main-win11/UOR25-RA-0-A-001-Main-win11.obj")


def rpy_to_matrix(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp,     cp * sr,                cp * cr],
    ])


def axis_angle_to_matrix(axis, angle):
    axis = np.asarray(axis, float)
    axis = axis / np.linalg.norm(axis)
    x, y, z = axis
    c, s, C = np.cos(angle), np.sin(angle), 1 - np.cos(angle)
    return np.array([
        [x * x * C + c,     x * y * C - z * s, x * z * C + y * s],
        [y * x * C + z * s, y * y * C + c,     y * z * C - x * s],
        [z * x * C + y * s, z * y * C - x * s, z * z * C + c],
    ])


def homog(R, t):
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = t
    return T


def parse_urdf(path):
    root = ET.parse(path).getroot()
    links = {}
    for link in root.findall("link"):
        mesh = link.find("./visual/geometry/mesh")
        links[link.get("name")] = mesh.get("filename").split("/")[-1] if mesh is not None else None

    joints = []
    for j in root.findall("joint"):
        o = j.find("origin")
        xyz = [float(v) for v in (o.get("xyz") or "0 0 0").split()]
        rpy = [float(v) for v in (o.get("rpy") or "0 0 0").split()]
        ax = j.find("axis")
        joints.append({
            "name": j.get("name"),
            "type": j.get("type"),
            "parent": j.find("parent").get("link"),
            "child": j.find("child").get("link"),
            "origin": homog(rpy_to_matrix(*rpy), xyz),
            "axis": [float(v) for v in ax.get("xyz").split()] if ax is not None else None,
        })
    return links, joints


def forward_kinematics(joints, angles=None):
    """World transform per link. `angles` maps joint name -> radians."""
    angles = angles or {}
    world = {joints[0]["parent"]: np.eye(4)}
    for j in joints:
        T = j["origin"]
        if j["axis"] is not None:
            a = angles.get(j["name"], 0.0)
            if a:
                T = T @ homog(axis_angle_to_matrix(j["axis"], a), [0, 0, 0])
        world[j["child"]] = world[j["parent"]] @ T
    return world


def main():
    links, joints = parse_urdf(URDF)
    print(f"URDF: {len(links)} links, {len(joints)} joints")
    for j in joints:
        print(f"  {j['name']:<20} {j['type']:<11} {j['parent']} -> {j['child']}  axis={j['axis']}")

    world = forward_kinematics(joints)

    parts, all_pts = {}, []
    print("\nPer-link meshes (posed at zero):")
    for name, fname in links.items():
        if not fname:
            continue
        m = trimesh.load(MESHES / fname, force="mesh")
        m.apply_transform(world[name])
        parts[name] = m
        all_pts.append(m.vertices)
        lo, hi = m.bounds
        print(f"  {name}  tris={len(m.faces):>7}  "
              f"extent=[{hi[0]-lo[0]:.3f} {hi[1]-lo[1]:.3f} {hi[2]-lo[2]:.3f}] m")

    pts = np.vstack(all_pts)
    lo, hi = pts.min(0), pts.max(0)
    print(f"\nURDF assembled bbox (m): min={np.round(lo,3)} max={np.round(hi,3)}")
    print(f"URDF assembled size (m): {np.round(hi-lo,3)}   total tris={sum(len(m.faces) for m in parts.values())}")

    tip = world["L7"][:3, 3]
    print(f"L7 (tip) origin at zero pose: {np.round(tip,3)} m   reach from base = {np.linalg.norm(tip):.3f} m")

    print("\nLoading CAD OBJ (this takes a moment)...")
    scene = trimesh.load(OBJ, force="mesh", skip_materials=True)
    ov = scene.vertices
    olo, ohi = ov.min(0), ov.max(0)
    print(f"OBJ: verts={len(ov)} tris={len(scene.faces)}")
    print(f"OBJ bbox: min={np.round(olo,3)} max={np.round(ohi,3)}")
    print(f"OBJ size: {np.round(ohi-olo,3)}  (units unknown)")

    urdf_diag = np.linalg.norm(hi - lo)
    obj_diag = np.linalg.norm(ohi - olo)
    print(f"\nDiagonal URDF={urdf_diag:.3f}  OBJ={obj_diag:.3f}  ratio OBJ/URDF={obj_diag/urdf_diag:.4f}")

    np.save("/tmp/armviz/urdf_pts.npy", pts[np.random.choice(len(pts), min(120000, len(pts)), replace=False)])
    np.save("/tmp/armviz/obj_pts.npy", ov[np.random.choice(len(ov), min(120000, len(ov)), replace=False)])
    print("saved point samples")


if __name__ == "__main__":
    main()

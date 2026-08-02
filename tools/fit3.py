"""Register the URDF chain onto the CAD export, then render the overlay.

Base is constrained to level + yaw (the arm base is level in both models), which
removes two ill-conditioned tilt parameters that let earlier fits wander.
Metric is one-sided: URDF surface -> nearest CAD surface. That is the correct
direction, since the CAD contains many parts the URDF never modelled (fasteners,
belts, extrusions, RealSense mount) but every URDF surface should sit on some CAD.
"""
import numpy as np
import trimesh
from scipy.optimize import minimize
from scipy.spatial import cKDTree

from verify import MESHES, OBJ, URDF, forward_kinematics, homog, parse_urdf, rpy_to_matrix

OBJ_TO_URDF = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]], float)


def clean(p):
    p = np.asarray(p, float)
    return p[np.isfinite(p).all(1) & (np.abs(p) < 1e3).all(1)]


def load():
    links, joints = parse_urdf(URDF)
    obj = trimesh.load(OBJ, force="mesh", skip_materials=True)
    v = np.asarray(obj.vertices)
    bad = ~(np.isfinite(v).all(1) & (np.abs(v) < 1e3).all(1))
    if bad.any():
        print(f"  OBJ has {bad.sum()} bad vertices — dropped")
        obj.update_vertices(~bad)
    pts, _ = trimesh.sample.sample_surface(obj, 200000)
    pts = (OBJ_TO_URDF @ clean(pts).T).T

    local = {}
    for name, fname in links.items():
        if fname:
            m = trimesh.load(MESHES / fname, force="mesh")
            s, _ = trimesh.sample.sample_surface(m, 1200)
            local[name] = clean(s)
    return links, joints, local, pts


def make_cost(local, joints, names, tree):
    def per_link(x):
        base = homog(rpy_to_matrix(0.0, 0.0, x[3]), x[0:3])
        world = forward_kinematics(joints, dict(zip(names, x[4:])))
        out = {}
        for n, p in local.items():
            T = base @ world[n]
            q = (T[:3, :3] @ p.T).T + T[:3, 3]
            out[n] = tree.query(q, workers=-1)[0]
        return out

    def cost(x):
        d = np.concatenate(list(per_link(x).values()))
        return np.sqrt((d ** 2).mean())

    return cost, per_link


def main():
    print("Loading...")
    links, joints, local, opts = load()
    tree = cKDTree(opts)
    names = [j["name"] for j in joints if j["axis"] is not None]
    cost, per_link = make_cost(local, joints, names, tree)

    best = None
    for yaw in np.deg2rad([0, 45, 90, 135, 180, 225, 270, 315]):
        for q3 in np.deg2rad([0, 60, 120, 180, 240, 300]):
            x0 = np.zeros(4 + len(names))
            x0[2] = 0.0
            x0[3] = yaw
            x0[6] = q3
            c = cost(x0)
            if best is None or c < best[0]:
                best = (c, x0.copy())
    print(f"best seed RMS: {best[0]*1000:.1f} mm")

    x = best[1]
    for it in range(4):
        res = minimize(cost, x, method="Powell",
                       options={"maxiter": 4000, "xtol": 1e-4, "ftol": 1e-5})
        x = res.x
        print(f"  Powell pass {it+1}: RMS {res.fun*1000:.2f} mm")

    print("\nURDF root placement inside the CAD frame:")
    print(f"  translation (m): {np.round(x[0:3], 4)}")
    print(f"  yaw (deg):       {np.rad2deg(x[3]):.2f}")
    print("\nJoint angles that reproduce the CAD pose:")
    for n, a in zip(names, x[4:]):
        print(f"  {n}: {np.rad2deg(np.arctan2(np.sin(a), np.cos(a))):+8.2f} deg")

    d = per_link(x)
    allq = np.concatenate(list(d.values()))
    print(f"\nOverall: median={np.median(allq)*1000:.2f} mm  RMS={np.sqrt((allq**2).mean())*1000:.2f} mm")
    print("\nPer-link agreement (mm):")
    for n in sorted(d):
        v = d[n] * 1000
        verdict = ("matches CAD" if np.median(v) < 5 else
                   "close" if np.median(v) < 15 else "DIFFERS from CAD")
        print(f"  {n}  median={np.median(v):>7.2f}  mean={v.mean():>7.2f}  "
              f"p90={np.percentile(v,90):>7.2f}   {verdict}")

    base = homog(rpy_to_matrix(0, 0, x[3]), x[0:3])
    world = forward_kinematics(joints, dict(zip(names, x[4:])))
    posed = {}
    for n, p in local.items():
        m = trimesh.load(MESHES / links[n], force="mesh")
        s, _ = trimesh.sample.sample_surface(m, 18000)
        T = base @ world[n]
        posed[n] = (T[:3, :3] @ clean(s).T).T + T[:3, 3]
    np.savez("/tmp/armviz/overlay_posed.npz", **posed)
    np.save("/tmp/armviz/overlay_obj.npy",
            opts[np.random.default_rng(0).choice(len(opts), 130000, replace=False)])
    np.save("/tmp/armviz/fit3_x.npy", x)
    print("\nsaved overlay clouds")


if __name__ == "__main__":
    main()

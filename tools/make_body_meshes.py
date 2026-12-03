"""Generate hendbot v2 body meshes: futuristic hull + lidar base. Usage: python3 make_body_meshes.py <out_dir>"""
import sys, numpy as np, trimesh
from shapely.geometry import box as sbox

def chaikin(pts, n=3):
    for _ in range(n):
        out = []
        for i in range(len(pts)):
            p, q = np.array(pts[i]), np.array(pts[(i + 1) % len(pts)])
            out += [0.75 * p + 0.25 * q, 0.25 * p + 0.75 * q]
        pts = out
    return np.array(pts)

def section(wb, zb, wf, zf, wt, zt):
    half = [(0, zb), (wb, zb), (wb, zf), (wf, zf), (wf, zf + 0.014), (wt + 0.02, zt - 0.012), (wt, zt), (0, zt)]
    right = half[1:-1]
    left = [(-y, z) for (y, z) in reversed(right)]
    ring = [(0, zb)] + right + [(0, zt)] + left
    return chaikin(ring, 3)

def loft(stations):
    rings = [np.c_[np.full(len(s[1]), s[0]), s[1]] for s in stations]
    n = len(rings[0]); V = np.vstack(rings); F = []
    for k in range(len(rings) - 1):
        a, b = k * n, (k + 1) * n
        for i in range(n):
            j = (i + 1) % n
            F += [[a + i, b + i, b + j], [a + i, b + j, a + j]]
    for k, flip in [(0, True), (len(rings) - 1, False)]:
        c = len(V); V = np.vstack([V, rings[k].mean(0)])
        for i in range(n):
            j = (i + 1) % n
            f = [c, k * n + j, k * n + i]
            F.append(f if flip else f[::-1])
    m = trimesh.Trimesh(V, F, process=True)
    m.fix_normals()
    return m

out = sys.argv[1]
#        x      wb     zb     wf     zf     wt     zt
table = [(-0.240, 0.090, 0.040, 0.160, 0.090, 0.100, 0.100),
         (-0.222, 0.110, 0.005, 0.195, 0.090, 0.145, 0.128),
         (-0.180, 0.115, -0.020, 0.203, 0.090, 0.160, 0.145),
         ( 0.070, 0.115, -0.020, 0.203, 0.090, 0.160, 0.145),
         ( 0.165, 0.115, -0.010, 0.203, 0.090, 0.148, 0.122),
         ( 0.222, 0.110, 0.010, 0.195, 0.090, 0.128, 0.100),
         ( 0.245, 0.090, 0.040, 0.160, 0.090, 0.098, 0.092)]
hull = loft([(x, section(*p)) for (x, *p) in table])
hull.export(f"{out}/hull.stl")

# lidar base: rounded rectangle 97 x 70 mm, 33 mm tall (A1-style)
base = sbox(-0.0485, -0.035, 0.0485, 0.035).buffer(-0.010).buffer(0.010, 24)
lb = trimesh.creation.extrude_polygon(base, 0.033)
lb.export(f"{out}/lidar_base.stl")
for n, m in [("hull", hull), ("lidar_base", lb)]:
    print(n, "watertight", m.is_watertight, "extents", np.round(m.extents, 3))

# two-tone: top shell = part of the hull above z=0.118, lifted slightly so it sits on top as a separate color
top = hull.slice_plane(plane_origin=[0, 0, 0.118], plane_normal=[0, 0, 1], cap=True)
top.apply_scale([1.0, 1.0, 1.0]); top.apply_translation([0, 0, 0.0015])
top.export(f"{out}/hull_top.stl")
print("hull_top watertight", top.is_watertight, "extents", np.round(top.extents, 3))

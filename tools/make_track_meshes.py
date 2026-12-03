import sys, numpy as np, trimesh
from shapely.geometry import Point, box
from shapely.ops import unary_union
from shapely import affinity

def belt(c1, r1, c2, r2, t=0.012, cleat_h=0.010, cleat_w=0.012, pitch=0.032, width=0.07):
    """Track belt loop around two pulleys (x-z plane), extruded along y. Returns trimesh."""
    inner = unary_union([Point(c1, 0).buffer(r1, 128), Point(c2, 0).buffer(r2, 128)]).convex_hull
    outer = unary_union([Point(c1, 0).buffer(r1 + t, 128), Point(c2, 0).buffer(r2 + t, 128)]).convex_hull
    ring = outer.exterior
    n = int(ring.length // pitch)
    cleats = []
    for i in range(n):
        d = i * ring.length / n
        p = ring.interpolate(d); q = ring.interpolate((d + 0.002) % ring.length)
        tx, tz = q.x - p.x, q.y - p.y
        ang = np.degrees(np.arctan2(tz, tx))
        c = box(-cleat_w / 2, -0.002, cleat_w / 2, cleat_h)   # tangent along x, normal +z(outward guess)
        c = affinity.rotate(c, ang, origin=(0, 0))
        c = affinity.translate(c, p.x, p.y)
        # make sure cleat points outward: if its centroid is inside outer hull, flip it
        if outer.contains(c.centroid):
            c = affinity.rotate(c, 180, origin=(p.x, p.y))
        cleats.append(c)
    shape = unary_union([outer.difference(inner)] + cleats)
    m = trimesh.creation.extrude_polygon(shape, width)
    m.apply_translation([0, 0, -width / 2])
    # polygon is in (x, z) as (x, y); extrusion along z -> rotate so extrusion is along y
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    return m

out = sys.argv[1]
L = 0.36; R = 0.065
main = belt(-L / 2, R, L / 2, R, width=0.07)
main.export(f"{out}/track_main.stl")
FL = 0.22; FR = 0.065; fr = 0.035
flip = belt(0.0, FR, FL, fr, width=0.05)
flip.export(f"{out}/track_flipper.stl")
for n, m in [("main", main), ("flipper", flip)]:
    print(n, "watertight", m.is_watertight, "extents", np.round(m.extents, 3), "faces", len(m.faces))

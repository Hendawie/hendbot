"""Bake each link's simple parts (boxes, cylinders, STL meshes + colors) into ONE colored .dae per link.

Why: a single .dae per link carries its own colors, so RViz and Gazebo both show them reliably.

Usage (from the package root, e.g. ~/hendbot_ws/src/hendbot):
    xacro description/hendbot_v2.urdf.xacro baked:=false > /tmp/parts.urdf
    python3 tools/bake_dae.py /tmp/parts.urdf . meshes/v2
"""
import sys, os
import numpy as np
import trimesh
import xml.etree.ElementTree as ET


def rpy_matrix(r, p, y):
    return trimesh.transformations.euler_matrix(r, p, y, "sxyz")


def origin_matrix(el):
    T = np.eye(4)
    o = el.find("origin")
    if o is not None:
        xyz = [float(v) for v in o.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in o.get("rpy", "0 0 0").split()]
        T = rpy_matrix(*rpy)
        T[:3, 3] = xyz
    return T


def write_dae(parts, path):
    """parts: list of (trimesh.Trimesh, (r,g,b,a), name). Writes a Z-up, meter-unit COLLADA file."""
    fx = lambda a: " ".join(f"{v:.6g}" for v in np.asarray(a).ravel())
    eff, mat, geo, nodes = [], [], [], []
    for i, (m, c, name) in enumerate(parts):
        m = m.copy()
        m.merge_vertices()
        tri = m.faces
        vn = m.face_normals
        # one normal per face, repeated for its 3 corners
        idx = np.zeros((len(tri), 6), dtype=int)
        idx[:, 0::2] = tri
        idx[:, 1::2] = np.arange(len(tri))[:, None]
        r, g, b, a = c
        eff.append(f'''<effect id="e{i}"><profile_COMMON><technique sid="common"><phong>
<ambient><color>{r*0.4:.4f} {g*0.4:.4f} {b*0.4:.4f} 1</color></ambient>
<diffuse><color>{r:.4f} {g:.4f} {b:.4f} {a:.4f}</color></diffuse>
<specular><color>0.25 0.25 0.25 1</color></specular><shininess><float>24</float></shininess>
</phong></technique></profile_COMMON></effect>''')
        mat.append(f'<material id="m{i}" name="{name}"><instance_effect url="#e{i}"/></material>')
        geo.append(f'''<geometry id="g{i}" name="{name}"><mesh>
<source id="g{i}p"><float_array id="g{i}pa" count="{m.vertices.size}">{fx(m.vertices)}</float_array>
<technique_common><accessor source="#g{i}pa" count="{len(m.vertices)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<source id="g{i}n"><float_array id="g{i}na" count="{vn.size}">{fx(vn)}</float_array>
<technique_common><accessor source="#g{i}na" count="{len(vn)}" stride="3"><param name="X" type="float"/><param name="Y" type="float"/><param name="Z" type="float"/></accessor></technique_common></source>
<vertices id="g{i}v"><input semantic="POSITION" source="#g{i}p"/></vertices>
<triangles material="mat{i}" count="{len(tri)}"><input semantic="VERTEX" source="#g{i}v" offset="0"/><input semantic="NORMAL" source="#g{i}n" offset="1"/>
<p>{" ".join(map(str, idx.ravel()))}</p></triangles></mesh></geometry>''')
        nodes.append(f'''<node id="n{i}" name="{name}"><instance_geometry url="#g{i}"><bind_material><technique_common>
<instance_material symbol="mat{i}" target="#m{i}"/></technique_common></bind_material></instance_geometry></node>''')
    doc = f'''<?xml version="1.0" encoding="utf-8"?>
<COLLADA xmlns="http://www.collada.org/2005/11/COLLADASchema" version="1.4.1">
<asset><unit name="meter" meter="1"/><up_axis>Z_UP</up_axis></asset>
<library_effects>{"".join(eff)}</library_effects>
<library_materials>{"".join(mat)}</library_materials>
<library_geometries>{"".join(geo)}</library_geometries>
<library_visual_scenes><visual_scene id="Scene" name="Scene">{"".join(nodes)}</visual_scene></library_visual_scenes>
<scene><instance_visual_scene url="#Scene"/></scene>
</COLLADA>'''
    with open(path, "w") as f:
        f.write(doc)


def main(urdf_path, pkg_root, out_dir):
    root = ET.parse(urdf_path).getroot()
    colors = {m.get("name"): [float(v) for v in m.find("color").get("rgba").split()]
              for m in root.findall("material") if m.find("color") is not None}
    for link in root.findall("link"):
        parts = []
        for k, v in enumerate(link.findall("visual")):
            g = v.find("geometry")
            if g.find("box") is not None:
                m = trimesh.creation.box([float(x) for x in g.find("box").get("size").split()])
            elif g.find("cylinder") is not None:
                c = g.find("cylinder")
                m = trimesh.creation.cylinder(float(c.get("radius")), float(c.get("length")), sections=48)
            elif g.find("sphere") is not None:
                m = trimesh.creation.icosphere(radius=float(g.find("sphere").get("radius")))
            elif g.find("mesh") is not None:
                fn = g.find("mesh").get("filename").replace("package://hendbot", pkg_root)
                m = trimesh.load(fn, force="mesh")
            else:
                continue
            m.apply_transform(origin_matrix(v))
            me = v.find("material")
            col = None
            if me is not None:
                ce = me.find("color")
                col = [float(x) for x in ce.get("rgba").split()] if ce is not None else colors.get(me.get("name"))
            parts.append((m, col or [0.6, 0.6, 0.6, 1], (me.get("name") if me is not None else "part") + f"_{k}"))
        if parts:
            write_dae(parts, os.path.join(out_dir, link.get("name") + ".dae"))
            print("baked", link.get("name"), len(parts), "parts")


if __name__ == "__main__":
    main(*sys.argv[1:4])

"""glTF/OBJ export (Y up, +Z forward, +X left, metres, origin on the ground at the wheelbase centre) and a preview."""
from __future__ import annotations
import json
import numpy as np
import trimesh
from trimesh.visual import TextureVisuals
from trimesh.visual.material import PBRMaterial
from .analyze import Vehicle
from .build import Part

COLORS = {
    "paint": (0.62, 0.08, 0.08, 1.0), "underbody": (0.08, 0.08, 0.09, 1.0), "glass": (0.35, 0.5, 0.6, 0.55),
    "tire": (0.04, 0.04, 0.04, 1.0), "rim": (0.7, 0.7, 0.72, 1.0), "mirror": (0.15, 0.15, 0.16, 1.0),
    "headlight_lens": (0.95, 0.95, 0.85, 1.0), "taillight_lens": (0.75, 0.05, 0.05, 1.0),
    "indicator_lens": (1.0, 0.6, 0.05, 1.0), "bumper": (0.12, 0.12, 0.13, 1.0), "grille": (0.05, 0.05, 0.06, 1.0),
}
METALLIC = {"rim": 0.9, "paint": 0.3}


def _material(name):
    c = COLORS.get(name, (0.5, 0.5, 0.5, 1.0))
    return PBRMaterial(name=name, baseColorFactor=[int(255 * x) for x in c], metallicFactor=METALLIC.get(name, 0.0),
                       roughnessFactor=0.15 if name == "glass" else 0.6,
                       alphaMode="BLEND" if c[3] < 1 else "OPAQUE")


def _to_gltf(p):
    """internal (x fwd, y left, z up) mm  ->  glTF (x left, y up, z fwd) m"""
    p = np.asarray(p, float)
    return np.stack([p[..., 1], p[..., 2], p[..., 0]], -1) / 1000.0


def _with_uv(mesh: trimesh.Trimesh, material: str, scale=1.0):
    """Flat shaded + per-face box-projected UVs (vertices are split so every face keeps its own UV island)."""
    V = mesh.vertices[mesh.faces].reshape(-1, 3)
    F = np.arange(len(V)).reshape(-1, 3)
    n = np.abs(mesh.face_normals)
    ax = n.argmax(1)
    uv = np.zeros((len(V), 2))
    pick = {0: (1, 2), 1: (0, 2), 2: (0, 1)}      # in glTF space: drop the dominant axis
    for k, (a, b) in pick.items():
        sel = np.repeat(ax == k, 3)
        uv[sel] = V[sel][:, [a, b]] * scale
    out = trimesh.Trimesh(V, F, process=False)
    out.visual = TextureVisuals(uv=uv, material=_material(material))
    return out


def export(v: Vehicle, body, body_fm, parts: list[Part], out_prefix: str, obj: bool = False):
    xa = [w["x"] for w in v.wheels]
    origin = np.array([(min(xa) + max(xa)) / 2 if xa else v.length / 2, 0.0, 0.0])   # wheelbase centre on the ground
    scene = trimesh.Scene()
    report = {"dimensions_mm": dict(length=v.length, width=v.width, height=float(v.z_top.max())), "parts": {}}

    def add(name, mesh, mat, parent=None, offset=(0, 0, 0), extras=None):
        g = mesh.copy()
        g.vertices = _to_gltf(g.vertices)
        scale_uv = 1.0
        wt = bool(mesh.is_watertight and mesh.is_winding_consistent)
        g = _with_uv(g, mat, scale_uv)
        T = np.eye(4); T[:3, 3] = _to_gltf(np.asarray(offset))
        scene.add_geometry(g, node_name=name, geom_name=name + "_geo", parent_node_name=parent, transform=T,
                           metadata=extras or {})
        report["parts"][name] = dict(triangles=int(len(mesh.faces)), closed=wt, material=mat)

    # ---- body: one closed shell, split in material groups (three nodes sharing the origin)
    b = body.copy(); b.apply_translation(-origin)
    names = {0: ("body_underbody", "underbody"), 1: ("body", "paint"), 2: ("body_glass", "glass")}
    closed = bool(b.is_watertight and b.is_winding_consistent and b.volume > 0)
    for k, (node, mat) in names.items():
        sel = body_fm == k
        if sel.any():
            sub = trimesh.Trimesh(b.vertices, b.faces[sel], process=False)
            sub.remove_unreferenced_vertices()
            add(node, sub, mat)
            report["parts"][node]["closed"] = "part of the closed body shell"
    report["body_closed_watertight"] = closed
    report["body_triangles"] = int(len(b.faces))
    zmin = b.bounds[0][2]
    floor_faces = np.isclose(b.vertices[b.faces][:, :, 2], zmin).all(1)
    report["body_floor_triangles"] = int(floor_faces.sum())
    report["body_bottom_flat"] = bool(floor_faces.any() and np.allclose(b.vertices[b.faces[floor_faces]][:, :, 2], zmin))

    for p in parts:
        piv = np.array(p.pivot) - origin
        par = next((q for q in parts if q.name == p.parent), None)
        off = piv - (np.array(par.pivot) - origin) if par else piv
        mesh = p.mesh
        if len(mesh.faces) == 0:                      # empty transform node (suspension)
            T = np.eye(4); T[:3, 3] = _to_gltf(off)
            scene.graph.update(frame_to=p.name, frame_from=p.parent or scene.graph.base_frame, matrix=T,
                               extras=p.extras)
            report["parts"][p.name] = dict(empty_node=True, **{k: p.extras[k] for k in ("kind", "travel_mm") if k in p.extras})
            continue
        add(p.name, mesh, p.material, p.parent, off, p.extras)

    scene.export(out_prefix + ".glb")
    json.dump(report, open(out_prefix + "_report.json", "w"), indent=2)
    # merged OBJ for DCC tools (no hierarchy)
    if obj:
        scene.dump(concatenate=True).export(out_prefix + ".obj")
    return report, scene

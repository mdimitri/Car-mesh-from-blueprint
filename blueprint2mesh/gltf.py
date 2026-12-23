"""GLB writer: one node per part, one primitive per material, crease-aware normals, box-projected UVs.
Axes: +Y up, +Z forward, +X left, metres; origin on the ground at the wheelbase centre."""
from __future__ import annotations
import json, struct
import numpy as np

MATERIALS = {  # base colour, metallic, roughness, emissive
    "paint": ((.62, .05, .045), .25, .35, None), "glass": ((.035, .05, .06), .1, .08, None),
    "trim": ((.02, .02, .022), 0, .6, None), "underbody": ((.018, .018, .018), 0, .95, None),
    "bumper": ((.055, .055, .06), 0, .55, None), "grille": ((.012, .012, .013), 0, .7, None),
    "slat": ((.10, .10, .105), .1, .5, None), "plate": ((.85, .85, .82), 0, .5, None),
    "tire": ((.022, .022, .024), 0, .9, None), "rim": ((.55, .56, .58), .8, .35, None),
    "rim_dark": ((.05, .05, .055), .5, .5, None), "mirror": ((.6, .65, .7), 1, .05, None),
    "white": ((.86, .87, .87), 0, .45, (0, 0, 0)), "red": ((.62, .02, .02), 0, .45, (0, 0, 0)),          # markings: crosses, stripes, letters
    "headlight_lens": ((.88, .9, .86), 0, .12, (0, 0, 0)), "taillight_lens": ((.6, .01, .015), 0, .2, (0, 0, 0)),
    "paint2": ((.75, .73, .66), .1, .45, None), "canopy": ((.55, .10, .12), 0, .8, None),
    "beacon": ((.02, .10, .8), 0, .15, (0, 0, 0)), "wood": ((.30, .17, .08), 0, .8, None), "soft": ((.035, .035, .04), 0, .9, None), "canvas": ((.16, .18, .10), 0, .95, None),
    "silver": ((.56, .57, .6), .75, .32, None), "whitewall": ((.8, .79, .74), 0, .8, None),
    "chrome": ((.7, .71, .73), 1, .22, None),
    "lens": ((.93, .96, 1.0, .16), 0, .04, None), "reflector": ((.62, .63, .65), .9, .25, None),
    "indicator_lens": ((.95, .33, .02), 0, .2, (0, 0, 0)), "reverse_lens": ((.8, .8, .78), 0, .2, (0, 0, 0)),
}


def corners(p, crease=32.0):
    """Per-corner positions and normals; edges sharper than `crease` degrees stay hard, and so do material borders."""
    T = p.V[p.F]
    n = np.cross(T[:, 1] - T[:, 0], T[:, 2] - T[:, 0])
    ln = np.linalg.norm(n, axis=1); u = n / np.maximum(ln, 1e-9)[:, None]
    at = {}
    for f, tri in enumerate(p.F):
        for i in tri: at.setdefault(int(i), []).append(f)
    c = np.cos(np.radians(crease)); N = np.zeros_like(T)
    for f, tri in enumerate(p.F):
        for k, i in enumerate(tri):
            fs = np.array([g for g in at[int(i)] if p.mat[g] == p.mat[f]])
            m = n[fs[u[fs] @ u[f] >= c]].sum(0)
            N[f, k] = m / max(np.linalg.norm(m), 1e-9)
    return T, N, u


def _axes(a):
    return np.stack([a[..., 1], a[..., 2], a[..., 0]], -1)


def write_glb(parts, path, extras=None, paint=None):
    buf = bytearray(); views, acc, meshes, nodes, mats = [], [], [], [], []
    mid = {}
    def add(a, target, typ, mm=False):
        while len(buf) % 4: buf.append(0)
        views.append(dict(buffer=0, byteOffset=len(buf), byteLength=a.nbytes, target=target)); buf.extend(a.tobytes())
        d = dict(bufferView=len(views) - 1, componentType=5126 if a.dtype == np.float32 else 5125 if a.dtype == np.uint32 else 5123, count=len(a), type=typ)
        if mm: d.update(min=a.min(0).tolist(), max=a.max(0).tolist())
        acc.append(d); return len(acc) - 1
    index = {p.name: i for i, p in enumerate(parts)}
    for p in parts:
        T, N, u = corners(p)
        if getattr(p, "N", None) is not None: N = p.N                      # normals taken from the true surface
        prims = []
        for m in dict.fromkeys(p.mat):
            if m not in mid:
                col, me, ro, em = MATERIALS[m]
                if m == "paint" and paint: col = paint
                mats.append(dict(name=m, pbrMetallicRoughness=dict(baseColorFactor=[*col, 1][:4], metallicFactor=me, roughnessFactor=ro)))
                if len(col) == 4: mats[-1]["alphaMode"] = "BLEND"
                mid[m] = len(mats) - 1
            sel = np.array([x == m for x in p.mat])
            pos = _axes(T[sel].reshape(-1, 3) - p.pivot) / 1000; nor = _axes(N[sel].reshape(-1, 3))
            ax = np.repeat(np.abs(u[sel]).argmax(1), 3); w = T[sel].reshape(-1, 3) / 1000
            uv = np.where((ax == 0)[:, None], w[:, [1, 2]], np.where((ax == 1)[:, None], w[:, [0, 2]], w[:, [0, 1]])) * [1, -1]
            if m == "plate" and p.extras.get("kind") == "plate":              # a plate texture fills the plate and reads left to right from outside
                lo, hi = w.min(0), w.max(0); f = (w - lo) / np.maximum(hi - lo, 1e-6); uv = np.c_[f[:, 1] if p.extras["end"] == "front" else 1 - f[:, 1], 1 - f[:, 2]]
            row = np.round(np.c_[pos, nor, uv], 5).astype(np.float32)
            q, inv = np.unique(row, axis=0, return_inverse=True)
            prims.append(dict(attributes=dict(POSITION=add(q[:, :3].copy(), 34962, "VEC3", True), NORMAL=add(q[:, 3:6].copy(), 34962, "VEC3"),
                              TEXCOORD_0=add(q[:, 6:].copy(), 34962, "VEC2")), indices=add(inv.reshape(-1).astype(np.uint16 if len(q) < 65536 else np.uint32), 34963, "SCALAR"), material=mid[m]))
        meshes.append(dict(name=f"m{len(meshes)}", primitives=prims))        # neutral: loaders name sub-meshes after it
        base = parts[index[p.parent]].pivot if p.parent else (0, 0, 0)
        nodes.append(dict(name=p.name, mesh=len(meshes) - 1, translation=[round(float(x), 6) for x in _axes(np.subtract(p.pivot, base)) / 1000]))
        ex = {k: v for k, v in p.extras.items() if v is not None}
        if ex: nodes[-1]["extras"] = ex
    for i, p in enumerate(parts):
        if p.parent: nodes[index[p.parent]].setdefault("children", []).append(i)
    g = dict(asset=dict(version="2.0", generator="blueprint2mesh"), scene=0, scenes=[dict(nodes=[i for i, p in enumerate(parts) if not p.parent])],
             nodes=nodes, meshes=meshes, materials=mats, accessors=acc, bufferViews=views, buffers=[dict(byteLength=len(buf))])
    if extras: g["asset"]["extras"] = extras
    js = json.dumps(g).encode(); js += b" " * (-len(js) % 4); buf += b"\0" * (-len(buf) % 4)
    with open(path, "wb") as f:
        f.write(struct.pack("<III", 0x46546C67, 2, 28 + len(js) + len(buf)))
        f.write(struct.pack("<II", len(js), 0x4E4F534A) + js + struct.pack("<II", len(buf), 0x004E4942) + buf)

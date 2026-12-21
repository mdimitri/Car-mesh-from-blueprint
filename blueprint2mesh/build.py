"""Mesh generation: a low-poly lofted body plus separate wheel / lamp / mirror parts."""
from __future__ import annotations
from dataclasses import dataclass, field
import numpy as np
import trimesh
from .analyze import Vehicle

RING = 12  # vertices per cross-section


@dataclass
class Part:
    name: str
    mesh: trimesh.Trimesh
    material: str | list          # one material name, or a list of names indexed by `face_material`
    face_material: np.ndarray | None = None
    pivot: tuple = (0.0, 0.0, 0.0)   # node origin (mm); geometry is stored relative to it
    parent: str | None = None
    extras: dict = field(default_factory=dict)


def _rdp(y: np.ndarray, x: np.ndarray, tol: float) -> set[int]:
    keep = {0, len(y) - 1}
    stack = [(0, len(y) - 1)]
    while stack:
        a, b = stack.pop()
        if b <= a + 1:
            continue
        t = (x[a + 1:b] - x[a]) / (x[b] - x[a])
        err = np.abs(y[a + 1:b] - (y[a] + t * (y[b] - y[a])))
        i = int(err.argmax())
        if err[i] > tol:
            k = a + 1 + i
            keep.add(k); stack += [(a, k), (k, b)]
    return keep


def _body_range(v: Vehicle):
    """The body proper ends where the roofline rises above the bumper tops; the bumpers stick out beyond it."""
    hi = np.where(v.z_top > 0.42 * v.height)[0]
    if len(hi) == 0:
        return 0.0, v.length
    return float(v.xs[hi[0]]), float(v.xs[hi[-1]])


def _stations(v: Vehicle, tol_z: float, tol_w: float) -> np.ndarray:
    xa, xb = _body_range(v)
    idx = _rdp(v.z_top, v.xs, tol_z) | _rdp(v.half_w, v.xs, tol_w)
    xs = [xa, xb] + [float(v.xs[i]) for i in idx]
    for w in v.wheels:                                  # stations that describe the wheel-arch cut-outs
        ra = w["r_arch"]
        xs += [w["x"] + k * ra for k in (-1, -0.92, -0.8, -0.66, -0.5, -0.33, -0.17, 0, 0.17, 0.33, 0.5, 0.66, 0.8, 0.92, 1)]
    for p0, p1 in _merge(v.pillars):
        xs += [p0, p1]
    xs = sorted(x for x in xs if xa <= x <= xb)
    out = [xs[0]]
    for x in xs[1:]:
        if x - out[-1] > 35:
            out.append(x)
    if xb - out[-1] < 45:
        out[-1] = xb
    return np.array(out)


def _merge(ranges, gap=100):
    out = []
    for a, b in sorted(ranges):
        if out and a - out[-1][1] < gap:
            out[-1] = (out[-1][0], max(out[-1][1], b))
        else:
            out.append((a, b))
    return out


def _arch_lift(v: Vehicle, x: float) -> float:
    z = 0.0
    for w in v.wheels:
        dx = x - w["x"]
        ra = w["r"] * 1.08
        if abs(dx) < ra:
            z = max(z, w["z"] + np.sqrt(ra * ra - dx * dx))
    return z


def _section(v: Vehicle, x: float):
    """Cross-section parameters at station x: roof z, half width, arch-lifted side z, shoulder z, cabin factor, roof taper."""
    H, zf = v.height, v.z_floor
    zt = max(float(np.interp(x, v.xs, v.z_top)), zf + 0.14 * H)
    hw = max(float(np.interp(x, v.xs, v.half_w)), 0.25 * v.width / 2)
    xa, xb = _body_range(v)
    e = min(x - xa, xb - x)
    if e < 120:                                    # fenders wrap round the corners: full width right up to the end faces
        hw = max(hw, (0.88 + 0.12 * e / 120) * v.width / 2)
    z2 = max(zf + 0.05 * H, _arch_lift(v, x))
    zs = min(v.z_belt, zt - 0.06 * H)
    zs = max(zs, z2 + 0.04 * H)
    zs = min(zs, zt - 0.03 * H)
    f = float(np.clip((zt - zs) / max(v.z_top.max() - v.z_belt, 1.0), 0.0, 1.0)) if zt > v.z_belt else 0.0
    if v.profile_z is not None:
        pf = lambda z: float(np.interp(z, v.profile_z, v.profile_w))
        c = float(np.clip(pf(zt - 0.025 * H) / max(pf(zs), 1e-3), 0.5, 1.0)) if f > 0 else 0.96
    else:
        c = 1 - f * (1 - v.roof_ratio) if f > 0 else 0.93
    return zt, hw, z2, zs, f, c


def build_body(v: Vehicle):
    H = v.height
    xs = _stations(v, tol_z=0.012 * H, tol_w=0.008 * v.width)
    zf = v.z_floor
    ztm = v.z_top.max()
    rings, f_cab = [], []
    for x in xs:
        zt, hw, z2, zs, f, c = _section(v, x)
        half = [(0, zf), (0.74 * hw, zf), (hw, z2), (hw, zs), (hw * c, zt - 0.025 * H), (hw * c * 0.55, zt), (0, zt)]
        pts = half + [(-y, z) for y, z in half[5:0:-1]]          # right side up, then left side back down
        rings.append(pts); f_cab.append(f)
    n = len(xs)
    V = np.array([[x, y, z] for x, ring in zip(xs, rings) for (y, z) in ring])
    faces, fmat, uvs = [], [], []
    for i in range(n - 1):
        for j in range(RING):
            a, b = i * RING + j, i * RING + (j + 1) % RING
            c, d = (i + 1) * RING + (j + 1) % RING, (i + 1) * RING + j
            faces += [(a, b, c), (a, c, d)]
            mat = 1
            if j in (0, 1, RING - 2, RING - 1):
                mat = 0                                              # underbody + sills
            xm = 0.5 * (xs[i] + xs[i + 1])
            on_pillar = any(p0 - 5 <= xm <= p1 + 5 for p0, p1 in _merge(v.pillars))
            seg_side = j in (3, 8) and min(f_cab[i], f_cab[i + 1]) > 0.1 and not on_pillar
            slope = abs(np.interp(xs[i + 1], v.xs, v.z_top) - np.interp(xs[i], v.xs, v.z_top)) / max(xs[i + 1] - xs[i], 1)
            top_glass = j in (4, 5, 6, 7) and slope > 0.3 and max(f_cab[i], f_cab[i + 1]) > 0.3 and zt_ok(v, xs[i])
            fmat += [mat, mat]
    # end caps (fan around the centroid keeps them planar and watertight)
    for i, flip in ((0, True), (n - 1, False)):
        ci = len(V)
        V = np.vstack([V, V[i * RING:(i + 1) * RING].mean(0)])
        for j in range(RING):
            a, b = i * RING + j, i * RING + (j + 1) % RING
            faces.append((a, ci, b) if flip else (a, b, ci)); fmat.append(1)
    mesh = trimesh.Trimesh(V, np.array(faces), process=False)
    trimesh.repair.fix_normals(mesh)
    # fix_normals can reorder nothing but may flip faces; re-derive materials by face centroid is unnecessary
    v.stations = xs
    return mesh, np.array(fmat), xs


def zt_ok(v, x):
    return np.interp(x, v.xs, v.z_top) > v.z_belt * 0.92


def box(size, center=(0, 0, 0), taper=0.0, outward=1):
    """Closed hexahedron; `taper` pulls the outward x face in (wedge-shaped lamps)."""
    m = trimesh.creation.box(extents=size)
    V = m.vertices.copy()
    if taper:
        face = V[:, 0] * outward > 0
        V[face, 1] *= 1 - taper
        V[face, 2] *= 1 - taper
    return trimesh.Trimesh(V + np.array(center), m.faces, process=False)


def cylinder_y(r, w, seg=16):
    m = trimesh.creation.cylinder(radius=r, height=w, sections=seg)
    m.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    return m


def build_parts(v: Vehicle, body: trimesh.Trimesh):
    parts = []
    L, H = v.length, v.height
    xa, xb = _body_range(v)
    hw = lambda x: float(np.interp(x, v.xs, v.half_w))
    zf = v.z_floor
    # ---- wheels: node origin = wheel centre, axle along the car's y axis (glTF X); rim is a child
    for w in v.wheels:
        for side, sy in (("L", 1), ("R", -1)):
            tag = f"{'F' if w['front'] else 'R'}{side}"
            y = sy * (hw(w["x"]) - 0.5 * w["w"] + 6)
            hub = (w["x"], y, w["z"])
            tire = cylinder_y(w["r"], w["w"], 20)
            rim = cylinder_y(w["r"] * 0.62, w["w"] * 1.04, 10)
            tire.apply_translation(hub); rim.apply_translation(hub)   # build_parts re-centres on the pivot below
            parts.append(Part(f"wheel_{tag}", tire, "tire", pivot=hub,
                              extras=dict(kind="wheel", radius_mm=w["r"], width_mm=w["w"], spin_axis_gltf=[1, 0, 0],
                                          steerable=bool(w["front"]),
                                          suspension_travel_mm=[-0.35 * w["r"], 0.25 * w["r"]], suspension_axis=[0, 0, 1])))
            parts.append(Part(f"rim_{tag}", rim, "rim", pivot=hub, parent=f"wheel_{tag}"))
    # ---- lamps (separate closed shells, slightly embedded in the end faces)
    zt0, zt1 = float(np.interp(xa, v.xs, v.z_top)), float(np.interp(xb, v.xs, v.z_top))
    for end, x, zt, sgn in (("front", xb, zt1, 1), ("rear", xa, zt0, -1)):
        face_h = max(zt, zf + 0.25 * H) - zf
        w_end = hw(xb - 60 if end == "front" else xa + 60)
        zc = zf + 0.62 * face_h
        d = 70.0
        cx = x - sgn * (d / 2 - 20)               # 20 mm proud of the body
        det = v.lamps.get(end) or []
        if det:                                      # lamp found in the drawing
            yf, lz, lwf, lh = det[0]
            ly, lw_, lh_, lzc = yf * w_end, lwf * w_end, min(lh, 0.35 * face_h), lz
        else:
            ly, lw_, lh_, lzc = (0.52 if end == "front" else 0.62) * w_end, 0.28 * w_end, 0.2 * face_h, zc
        for side, sy in (("L", 1), ("R", -1)):
            if end == "front":
                lamp = box((d, lw_, lh_), (cx, sy * ly, lzc), 0.15, sgn)
                tw = 0.45 * lw_
                turn = box((d * 0.9, tw, 0.5 * lh_), (cx, sy * (ly + lw_ / 2 + tw / 2 + 8), lzc - 0.1 * lh_), 0.1, sgn)
                parts.append(Part(f"light_head_{side}", lamp, "headlight_lens"))
            else:
                lamp = box((d, lw_, lh_), (cx, sy * ly, lzc), 0.15, sgn)
                turn = box((d * 0.9, 0.7 * lw_, 0.6 * lh_), (cx, sy * ly, lzc - 0.5 * lh_ - 0.35 * lh_ - 6), 0.1, sgn)
                parts.append(Part(f"light_tail_{side}", lamp, "taillight_lens"))
            parts.append(Part(f"light_turn_{'F' if end == 'front' else 'R'}{side}", turn, "indicator_lens"))
        # bumper: a separate closed shell proud of the end face
        bw = 2 * w_end * 0.97
        bz0, bz1 = 0.25 * H, 0.35 * H
        if end == 'front':
            gw = max(2 * (ly - lw_ / 2) - 12, 0.2 * w_end)
            parts.append(Part('grille', box((46, gw, lh_ * 0.9), (x - 3, 0, lzc)), 'grille'))
        depth = abs((L if end == "front" else 0.0) - x) + 70
        end_x = L if end == "front" else 0.0
        parts.append(Part(f"bumper_{end}", box((depth, bw, bz1 - bz0), (end_x - sgn * depth / 2, 0, (bz0 + bz1) / 2)), "bumper"))
    # mirrors sit at the base of the A-pillar
    zmax = v.z_top.max()
    thr = v.z_belt + 0.3 * (zmax - v.z_belt)
    cand = v.xs[v.z_top >= thr]
    x_ws = float(cand.max()) if len(cand) else 0.7 * L
    for side, sy in (("L", 1), ("R", -1)):
        z_m = v.z_belt + 0.22 * (zmax - v.z_belt)
        y_edge = hw(x_ws)
        housing = box((95, 55, 130), (x_ws - 20, sy * (y_edge + 120), z_m), taper=0.25)
        stalk = box((40, 120, 24), (x_ws - 5, sy * (y_edge + 40), z_m - 40))
        m = trimesh.util.concatenate([housing, stalk])
        hinge = (x_ws - 5, sy * y_edge, z_m - 40)                    # where the stalk meets the body
        parts.append(Part(f"mirror_{side}", m, "mirror", pivot=hinge, extras=dict(kind="mirror", fold_axis=[0, 0, 1])))
    parts += build_glass(v)
    for p in parts:
        if len(p.mesh.faces):
            trimesh.repair.fix_normals(p.mesh)
            # store geometry relative to its node pivot
            p.mesh.apply_translation(-np.array(p.pivot))
    return parts


# ---------------------------------------------------------------- glass panes
def _wall_y(v, x, z):
    """Wall half-width at (x, z) exactly as the lofted body has it: station profiles blended linearly in x."""
    st = v.stations
    i = int(np.clip(np.searchsorted(st, x) - 1, 0, len(st) - 2))
    t_x = float(np.clip((x - st[i]) / max(st[i + 1] - st[i], 1e-6), 0, 1))
    ys = []
    for xi in (st[i], st[i + 1]):
        zt, hw, z2, zs, f, c = _section(v, xi)
        top = zt - 0.025 * v.height
        t = float(np.clip((z - zs) / max(top - zs, 1.0), 0, 1))
        ys.append(hw * (1 - t * (1 - c)))
    return (1 - t_x) * ys[0] + t_x * ys[1]


def _roof_z(v, x, y):
    """Body surface height on the roof/bonnet at lateral position y (crown is flat, then drops to the roof edge)."""
    st = v.stations
    i = int(np.clip(np.searchsorted(st, x) - 1, 0, len(st) - 2))
    t_x = float(np.clip((x - st[i]) / max(st[i + 1] - st[i], 1e-6), 0, 1))
    zs_ = []
    for xi in (st[i], st[i + 1]):
        zt, hw, z2, zs, f, c = _section(v, xi)
        y0, y1 = 0.55 * c * hw, c * hw
        k = float(np.clip((abs(y) - y0) / max(y1 - y0, 1.0), 0, 1))
        zs_.append(zt - k * 0.025 * v.height)
    return (1 - t_x) * zs_[0] + t_x * zs_[1]


def _prism(outer, inner):
    """Closed prism from two matching (n,3) rings (convex or concave polygons, triangulated by earcut)."""
    import mapbox_earcut as ec
    n = len(outer)
    P = np.vstack([outer, inner])
    # triangulate in the plane that best fits the polygon (drop the axis with the least spread)
    ax = int(np.argmin(np.ptp(outer, 0)))
    uv = np.delete(outer, ax, 1).astype(np.float64)
    tri = ec.triangulate_float64(uv, np.array([n], dtype=np.uint32)).reshape(-1, 3)
    faces = [t for t in tri] + [t[::-1] + n for t in tri]
    for i in range(n):
        j = (i + 1) % n
        faces += [(i, j, j + n), (i, j + n, i + n)]
    m = trimesh.Trimesh(P, np.array(faces), process=False)
    trimesh.repair.fix_normals(m)
    return m


def build_glass(v: Vehicle):
    parts, H = [], v.height
    for k, poly in enumerate(v.windows):
        for side, sy in (("L", 1), ("R", -1)):
            poly = [(x, min(z, _section(v, x)[0] - 0.035 * H)) for x, z in poly]
            out = np.array([[x, sy * (_wall_y(v, x, z) + 4), z] for x, z in poly])
            inn = np.array([[x, sy * (_wall_y(v, x, z) - 30), z] for x, z in poly])
            parts.append(Part(f"glass_side_{side}{k}", _prism(out, inn), "glass"))
    zmax = float(v.z_top.max())
    for end, sgn in (("front", 1), ("rear", -1)):
        # base of the glass: where the slope leaves the bonnet / tailgate; top: just under the roof edge
        dense = np.linspace(0, v.length, 800)           # the *built* roofline (station polyline), not the raw silhouette
        zbody = np.interp(dense, v.stations, [_section(v, x)[0] for x in v.stations])
        xs_ = dense if end == "rear" else dense[::-1]
        zs_ = zbody if end == "rear" else zbody[::-1]
        zt_ = zmax - 0.05 * H
        step = 12                                       # ~ 12 samples = 50 mm: the glass starts where the slope turns steep
        grad = (zs_[step:] - zs_[:-step]) / (np.abs(xs_[step:] - xs_[:-step]) + 1e-9)
        s0 = int(0.04 * len(grad))                      # ignore the nose / tail faces themselves
        thr = next((t for t in (0.7, 0.5) if (grad[s0:] > t).any() and s0 + int(np.argmax(grad[s0:] > t)) < len(zs_) * 0.4), None)
        if thr is None:
            continue
        i0 = s0 + int(np.argmax(grad[s0:] > thr))
        i0 = min(i0 + step // 2, len(zs_) - 1)
        zb = float(zs_[i0]) + 0.02 * H
        i0, i1 = int(np.argmax(zs_ >= zb)), int(np.argmax(zs_ >= zt_))
        if i1 <= i0:
            continue
        rows = []
        for zk in np.linspace(zb, zt_, 7):                       # follow the built roofline row by row
            j = min(int(np.argmax(zs_ >= zk)), len(zs_) - 1)
            xk = float(xs_[j])
            j2 = min(j + 6, len(zs_) - 1); j1 = max(j - 6, 0)
            sl = (zs_[j2] - zs_[j1]) / (xs_[j2] - xs_[j1] + 1e-9)
            nk = np.array([-sl, 0, 1.0]); nk /= np.linalg.norm(nk)
            zt_k, hw_k, _, _, _, c_k = _section(v, xk)
            yh = min(hw_k * _roof_scale(v, zk) - 95, 0.8 * c_k * hw_k)
            rows.append((xk, yh, zk, nk))
        pts, nrm = [], []
        for xk, yh, zk, nk in rows:                              # up the left edge ...
            pts.append((xk, -yh, min(zk, _roof_z(v, xk, 0.0)))); nrm.append(nk)
        for xk, yh, zk, nk in rows[::-1]:                        # ... and back down the right edge
            pts.append((xk, yh, min(zk, _roof_z(v, xk, 0.0)))); nrm.append(nk)
        pts, nrm = np.array(pts), np.array(nrm)
        out = pts + nrm * 8
        inn = pts - nrm * 40
        parts.append(Part("windshield" if end == "front" else "rear_glass", _prism(out, inn), "glass"))
    return parts


def _roof_scale(v, z):
    if v.profile_z is None:
        return v.roof_ratio
    return float(np.interp(z, v.profile_z, v.profile_w))

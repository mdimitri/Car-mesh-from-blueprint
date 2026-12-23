"""Parts that are not cut from the skin: wheels, mirrors, separate bumpers."""
import numpy as np, manifold3d as m3, shapely, shapely.affinity
from shapely.geometry import Point, Polygon
from shapely.geometry.polygon import orient
from skimage.measure import marching_cubes
from .surface import smax
from .mesh import facen, normals, reduce
M3 = m3.Manifold


def round_off(p, n=2, keep=48):
    """rounds the bends of a drawn outline; corners sharper than `keep` degrees stay"""
    p = [tuple(map(float, q)) for q in p]
    for _ in range(n):
        o = []
        for i, b in enumerate(p):
            a, c = np.array(p[i - 1]), np.array(p[(i + 1) % len(p)]); b = np.array(b); u, v = b - a, c - b; t = np.degrees(np.arccos(np.clip(u @ v / max(np.linalg.norm(u) * np.linalg.norm(v), 1e-9), -1, 1)))
            o += [tuple(b)] if t > keep or t < 3 else [tuple(b - u * .25), tuple(b + v * .25)]
        p = o
    return Polygon(p).buffer(0)


def mc(f, X, Y, Z, h):
    V, T, _, _ = marching_cubes(np.pad(f, 1, constant_values=9.), 0); V = (V - 1) * h + [X[0], Y[0], Z[0]]; mk = lambda T: M3(m3.Mesh(V.astype(np.float32), T.astype(np.uint32))); M = mk(T); return M if M.volume() > 0 else mk(T[:, ::-1])


def pdist(o, y, z): p = shapely.points(y, z); return shapely.distance(p, o.exterior) * np.where(shapely.contains(o, p), -1, 1)


_G = [(78.6, 88.6), (79, 101), (81.5, 104), (88, 103.6), (94, 101.8), (98.6, 99.2), (99.8, 95.8), (98, 91.6), (93.6, 88.8), (86, 88)]
def mirror(q, skin):
    """housing from the outline in the front view: y0..y1, z0..z1, depth x0..x1; `skin(x, z)` gives the half width of the body there"""
    y0, y1 = q["housing_v"]; z1, z0 = [-k for k in q["housing_y"]]; z0, z1 = min(z0, z1), max(z0, z1); x0, x1 = q["x"]; d = np.clip(x1 - x0, 9, 22); xm = (x0 + x1) / 2; x0, x1 = xm - d / 2, xm + d / 2
    P = np.array(_G); P = np.c_[y0 + (P[:, 0] - 78.6) / 21.2 * (y1 - y0), z0 + (P[:, 1] - 88) / 16 * (z1 - z0)]
    k = 1 if q.get("round", .55) < .5 else 2; o = round_off(P, k, 200) if q.get("round", .55) >= .2 else shapely.box(y0, z0, y1, z1).buffer(-1.8).buffer(1.8, quad_segs=3); o = shapely.affinity.scale(Point((y0 + y1) / 2, (z0 + z1) / 2).buffer(1, quad_segs=6), (y1 - y0) / 2, (z1 - z0) / 2) if q.get("round", .55) > 1 else o; s = .22; r = min(y1 - y0, z1 - z0); sw = lambda x, y: x - s * (y - y0) * min(1, 16 / max(y1 - y0, 1))
    def fld(x, y, z): xs = sw(x, y); u = np.clip((x1 - 2.5 - xs) / d, 0, None); return smax(smax(pdist(o, y, z) + .3 * r * u ** 2.2, (x0 - xs) * .8, 3.), xs - x1, 2.)
    h = .6; X, Y, Z = np.arange(x0 - 3, x1 + 12, h), np.arange(y0 - 3, y1 + 3, h), np.arange(z0 - 3, z1 + 3, h); x, y, z = np.meshgrid(X, Y, Z, indexing="ij"); B = mc(fld(x, y, z), X, Y, Z, h); dd = np.broadcast_to(pdist(o, *np.meshgrid(Y, Z, indexing="ij"))[None], x.shape); xs = sw(x, y)
    g = mc(np.maximum(dd + 1.6, np.maximum(x1 - 1.3 - xs, xs - x1 - 2)), X, Y, Z, h); gl = mc(np.maximum(dd + 1.7, np.maximum(x1 - 1.7 - xs, xs - x1 + .7)), X, Y, Z, h)
    bx, bz = q["base"][0], -q["base"][1]; bz = min(bz + 1, z0 + 4); yb = skin(bx, bz) - 2.5; a = np.array([bx, yb, bz]); b = np.array([xm + 1, y0 + 3, z0 + .28 * (z1 - z0)]); L = np.array([min(4.5, d * .4), 0, 1.7])
    c = [a + L * [i, 0, j] * [1.3, 0, 1.2] for i in (-1, 1) for j in (-1, 1)] + [b + L * [i, 0, j] for i in (-1, 1) for j in (-1, 1)]; arm = M3.hull_points(np.array(c, np.float32)); zc = z0 + .22 * (z1 - z0)
    if q.get("arm"):                                                    # a round housing on a slim rod, as traced
        A = np.array(q["arm"], float); arm = M3()
        for a, b in zip(A, A[1:]): arm += M3.hull_points(np.array([k + .75 * np.array([np.cos(w) * np.cos(v), np.sin(w) * np.cos(v), np.sin(v)]) for k in (a, b) for w in np.arange(6) * np.pi / 3 for v in (-.6, .6)], np.float32))
        return [("mirror_", arm - B, "chrome", dict(parent="door_F")), ("housing_mirror_", B - g, q["mat"], dict(parent="mirror_", fld=fld)), ("glass_mirror_", gl, "mirror", dict(parent="mirror_"))]
    lo = (B - g).trim_by_plane((0, 0, -1), -zc); hi = (B - g).trim_by_plane((0, 0, 1), zc)
    return [("mirror_", lo + arm, "trim", dict(parent="door_F", fld=fld)), ("housing_mirror_", hi, q["mat"] if q.get("mat") in ("trim", "chrome") else "paint", dict(parent="mirror_", fld=fld)), ("glass_mirror_", gl, "mirror", dict(parent="mirror_"))]


def bumper(b, sg, r=2.6):
    """a bar that follows the path [v, x] drawn from above, outer face on the path, height from b['y']"""
    z0, z1 = sorted(-k for k in b["y"]); p = np.array(b["path"], float); p = p[np.argsort(p[:, 0], kind="stable")] if False else p; d = b["depth"] + 3; ln = shapely.LineString([(x, v) for v, x in p]); x_, v_ = p[:, 1], p[:, 0]
    q = Polygon([(x, v) for v, x in p] + [(x + sg * d * (1 - .0), max(v - d * .9, 0)) for v, x in p[::-1]] + [(p[0, 1] + sg * d, -9), (p[0, 1], -9)]).buffer(0); q = max(getattr(q, "geoms", [q]), key=lambda k: k.area); q = q.buffer(1.5).buffer(-1.5); zm, hh = (z0 + z1) / 2, (z1 - z0) / 2; r = min(r, hh * .8)
    def fld(x, y, z): return smax(pdist(q, x, y), np.abs(z - zm) - hh, 2 * r)
    h = .8; X, Y, Z = np.arange(q.bounds[0] - 2, q.bounds[2] + 2, h), np.arange(-4, q.bounds[3] + 2, h), np.arange(z0 - 2, z1 + 2, h); gx, gy = np.meshgrid(X, Y, indexing="ij"); D = pdist(q, gx, gy)
    return mc(smax(D[:, :, None], (np.abs(Z - zm) - hh)[None, None], 2 * r), X, Y, Z, h), fld


def bar(b, sg, tol):
    """the same bumper with as few corners as the lower levels need"""
    z0, z1 = sorted(-k for k in b["y"]); p = shapely.LineString([(x, v) for v, x in b["path"]]).simplify(tol); p = np.array(p.coords); p = np.vstack([[p[0, 0], -4.], p if p[0, 1] > .5 else p[1:]]); d = 5.; c = min(1.6, .25 * (z1 - z0)); V, F = [], []
    t = np.gradient(p, axis=0); a = p[1:] - p[:-1]; a /= np.linalg.norm(a, axis=1)[:, None] + 1e-9; t = np.vstack([a[:1], a[:-1] + a[1:], a[-1:]]); t /= np.linalg.norm(t, axis=1)[:, None] + 1e-9; n = np.c_[t[:, 1], -t[:, 0]] * sg
    for q, m in zip(p, n):
        for o, z in ((d, z0), (c, z0), (0, z0 + c), (0, z1 - c), (c, z1), (d, z1)): V.append([*(q + m * o), z])
    k = 6; m = len(p)
    for i in range(m - 1):
        for j in range(k): a, b_, c_, e = i * k + j, i * k + (j + 1) % k, (i + 1) * k + (j + 1) % k, (i + 1) * k + j; F += [(a, b_, c_), (a, c_, e)]
    F += [(0, j + 1, j) for j in range(1, k - 1)] + [((m - 1) * k, (m - 1) * k + j, (m - 1) * k + j + 1) for j in range(1, k - 1)]; V, F = np.array(V, np.float32), np.array(F, np.uint32); M = M3(m3.Mesh(V, F)); return M if M.volume() > 0 else M3(m3.Mesh(V, F[:, ::-1]))


# ---------------------------------------------------------------- wheels
def rev(p, seg): return m3.CrossSection([np.array(orient(Polygon(p)).exterior.coords)[:-1]]).revolve(seg).rotate((-90, 0, 0))
def ex(q, a, b): return m3.CrossSection([np.array(orient(q).exterior.coords)[:-1]]).extrude(b - a).translate((0, 0, a)).transform(np.array([[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]], float))
def openings(r, k):
    """outline of one opening (about straight up) and how many there are; k = 0: pressed steel wheel"""
    if not k: a = 2 * np.pi / 10; return [(.74 * r * np.sin(s), .74 * r * np.cos(s)) for s in (-.3 * a, 0, .3 * a)] + [(.86 * r * np.sin(s), .86 * r * np.cos(s)) for s in (.3 * a, 0, -.3 * a)], 10
    a = np.pi / k; w = .85 * r / k ** .8 / 2; ri, ro = r * (.30 if k < 8 else .34), .90 * r
    if ri * np.sin(a) - w / np.cos(a) * .9 < .4: ri = min((.4 + w) / np.sin(a), .5 * r)
    edge = lambda q: np.arcsin(np.clip((q * np.sin(a) - w) / q, .02, .99)) if False else max(a - np.arcsin(min(w / q, .95)), .03)
    o = [(q * np.sin(e * edge(q)), q * np.cos(e * edge(q))) for q, e in ((ri, -1), (.5 * (ri + ro), -1), (.92 * ro, -1), (ro, -.8), (1.01 * ro, 0), (ro, .8), (.92 * ro, 1), (.5 * (ri + ro), 1), (ri, 1), (.96 * ri, 0))]
    return o, k


def wheel(R, r, w, k, seg, total=None, white=None, slots=None, star=None, hub=None, double=None):
    """tyre radius R, rim radius r, width w, k spokes; V (cm, about the hub, outside = +y), T, N, materials"""
    h = w / 2; o, n = openings(r, k)
    if double:                                                          # broad spokes, each with a long slot down its middle: (half slot width, slot from, slot to) as shares of the rim radius, first spoke at the top
        t = np.pi / n; o = [((x * np.cos(t) + y * np.sin(t)) * r, (y * np.cos(t) - x * np.sin(t)) * r) for x, y in ((.05, .4), (.22, .58), (.385, .76), (.37, .82), (0, .905), (-.37, .82), (-.385, .76), (-.22, .58), (-.05, .4))]
    mesh = [[(x * r, y * r) for x, y in q] for q in slots.get("mesh", [])] if isinstance(slots, dict) and not total and total != 0 else []      # crossed spokes: several openings per step, full level only
    if isinstance(slots, dict): n, o, slots = slots["n"], [(x * r, y * r) for x, y in slots["p"]], None      # swirl spokes: one opening as traced, 9 points as shares of the rim radius
    if slots: n, a, b, c = slots[:4]; c = np.radians(c) * np.linspace(-1, 1, 7) + np.radians(slots[4] if len(slots) > 4 else 0); o = [(a * r * np.sin(q), a * r * np.cos(q)) for q in c] + [(b * r * np.sin(q), b * r * np.cos(q)) for q in c[::-1]]      # few long slots round the cap
    tr = [(r + .5, -h * .93), (r + 1.6, -h), (R - 2.8, -h * .98), (R - .8, -h * .86), (R, -h * .62), (R, h * .62), (R - .8, h * .86), (R - 2.8, h * .98), (r + 1.6, h), (r + .5, h * .93)]
    if white: j = len(tr) - 2; tr = [*tr[:j], (white, h * .995), *tr[j:]]
    out = []
    if total == 0:
        import triangle
        a = np.arange(seg) * 2 * np.pi / seg; prof = [(r - .6, -h * .94), (R - .5, -h * .91), (R, h * .82), (white or R - 3.9, h * .98), (r - .2, h * .88)]; V = np.array([(q * np.cos(t), y, q * np.sin(t)) for t in a for q, y in prof]); m = len(prof); F = []
        for i in range(seg):
            for j in range(m): p, q, s, u = i * m + j, i * m + (j + 1) % m, ((i + 1) % seg) * m + (j + 1) % m, ((i + 1) % seg) * m + j; F += [(p, q, s), (p, s, u)]
        out.append((V, np.array(F), ["tire"] * len(F))); ring = [(r * np.cos(t), r * np.sin(t)) for t in a]; H = []; pts = list(ring); sg = [(i, (i + 1) % seg) for i in range(seg)]; n_ = min(n, 12)
        ho = [o[i] for i in ((0, 2, 3, 5, 6, 8) if k and k < 8 else (0, 3, 5, 8))] if k else ([o[0], o[-1], o[7], o[6]] if slots else [o[0], o[5], o[3], o[2]])
        for q in range(n):
            c, s = np.cos(q * 2 * np.pi / n), np.sin(q * 2 * np.pi / n); e = [(x * c * .985 - y * s * .985, x * s * .985 + y * c * .985) for x, y in ho]; H.append(Polygon(e)); b = len(pts); pts += e; sg += [(b + i, b + (i + 1) % len(e)) for i in range(len(e))]
        t = triangle.triangulate(dict(vertices=np.array(pts), segments=np.array(sg)), "pQ"); P = t["vertices"]; T = t["triangles"]; K = len(P); q = np.hypot(*P.T); y = h * .74 + .11 * h * (q / r) ** 2 if k else h * .62 + .25 * h * (q / r) ** 4 + .25 * h * (q < .5 * r)
        W = np.vstack([np.c_[P[:, 0], y, P[:, 1]], np.c_[P[:seg, 0], np.full(seg, h * .35), P[:seg, 1]], [[0, h * .35, 0]]]); G, M = [], []
        for q in T: G.append(tuple(q[::-1])); M.append("rim_dark" if any(e.contains(Point(P[q].mean(0))) for e in H) else "rim")
        for i in range(seg): j = (i + 1) % seg; G += [(i, j, K + j), (i, K + j, K + i), (K + i, K + j, K + seg)]; M += ["rim", "rim", "underbody"]
        out.append((W, np.array(G), M))
        if hub: q = rev([tuple(p) for p in hub["hub"]], 8).simplify(.8).to_mesh(); out.append((q.vert_properties[:, :3].astype(float), q.tri_verts.astype(int), ["rim"] * len(q.tri_verts)))
    else:
        if total: tr = [tr[0], (R - 2.6, -h * .99), (R, -h * .66), (R, h * .66), (R - 2.6, h * .99), *([(white, h * .995)] if white else []), tr[-1]]
        S = min(seg, 24) if total else seg; fa = [(0, .37 * h), (r - .5, .39 * h), (r - .5, .86 * h), (r - 1.4, .88 * h), (r * .8, .84 * h), (r * .37, .68 * h), (r * .24, .64 * h), (r * .17, .66 * h), (r * .16, .71 * h), (0, .73 * h)] if k else [(0, .25 * h), (r - .5, .3 * h), (r - .5, .86 * h), (r - 1.2, .86 * h), (r * .9, .62 * h), (r * .7, .5 * h), (r * .55, .62 * h), (r * .5, .8 * h), (r * .3, .9 * h), (0, .93 * h)]
        hole = round_off(o, 1, 80).simplify(.02 if not total else .35); face = rev(fa, S)
        flat = total and slots and n > 14                               # too many narrow slots to cut at this level: laid on as flat dark pieces
        for hole in [round_off(q, 1, 80).simplify(.02) for q in mesh] or [hole]:
            for i in range(0 if flat else n): face -= ex(hole, 0, 2 * h).rotate((0, 360 / n * i, 0))
        if double and (not total or total > 400):
            a, b, c = (q * r for q in double); g = Polygon([(-a, b), (a, b), (a, c), (-a, c)]).buffer(.3, quad_segs=1)
            for i in range(n): face -= ex(g, 0, 2 * h).rotate((0, 360 / n * i, 0))
        if not total and k:
            for i in range(5): a = np.pi / 5 * (2 * i + 1); face -= ex(Point(.255 * r * np.sin(a), .255 * r * np.cos(a)).buffer(.7, quad_segs=2), .55 * h, 2 * h)
        ps = [(rev(tr, S), "tire"), (rev([(r - .8, -h * .91), (r + .55, -h * .92), (r + .55, h * .94), (r, h * .97), (r - .8, h * .88)], S), "rim"), (face, "rim"), (rev([(0, .13 * h), (r * .74, .13 * h), (r * .74, .28 * h), (0, .28 * h)], max(8, S * 3 // 4)), "rim_dark"), (rev([(0, -.8 * h), (r - .7, -.8 * h), (r - .7, -.27 * h), (0, -.27 * h)], S), "underbody")]
        share = [.26, .14, .48, .05, .07]
        if star:                                                        # a three-pointed star in a ring, `star` = outer radius
            f = lambda q: float(np.interp(q, [k[0] for k in fa[::-1]], [k[1] for k in fa[::-1]])); y0, y1 = f(star) - .3, max(f(0), f(star)) + .25; a = np.pi / 2 + np.arange(6) * np.pi / 3
            g = Polygon([(q * np.cos(b), q * np.sin(b)) for b, q in zip(a, [star - .3, star * .17] * 3)]); ps.append((rev([(star - .75, y0), (star, y0), (star, y1), (star - .75, y1)], S) + ex(g, y0, y1), "rim_dark")); share.append(0)
        if hub:                                                         # a hub standing out of the rim, and wheel nuts
            M = rev([tuple(p) for p in hub["hub"]], 8 if total else 24); n_, R_n, r_n, y0, y1 = hub.get("nuts", (0, 0, 0, 0, 0))
            for i in range(n_ if not total or total > 400 else 0): a = 2 * np.pi * i / n_; M += ex(Point(R_n * np.sin(a), R_n * np.cos(a)).buffer(r_n, quad_segs=1 if total else 2), y0, y1)
            ps.append((M, "rim")); share.append(0)
        for (M, mat), s in zip(ps, share):
            a = M.simplify(.05 if not total or mat == "tire" else .12).to_mesh(); V, T = a.vert_properties[:, :3].astype(float), a.tri_verts.astype(int)
            if total: V, T = (V, T) if mat == "tire" else reduce(V, T, max(16, int(s * total)), False) if s else (V, T)
            out.append((V, T, [mat] * len(T)))
        if flat:
            y_ = lambda q: float(np.interp(q, [k[0] for k in fa[2:]][::-1], [k[1] for k in fa[2:]][::-1])) + .2; V, T = [], []
            for i in range(n):
                c, s = np.cos(2 * np.pi * i / n), np.sin(2 * np.pi * i / n); b = len(V); V += [(x * c - z * s, y_(np.hypot(x, z)), x * s + z * c) for x, z in (o[0], o[6], o[7], o[13])]; T += [(b, b + 1, b + 2), (b, b + 2, b + 3)]
            out.append((np.array(V), np.array(T), ["rim_dark"] * len(T)))
    R_, off = [], 0
    for V, T, M in out:
        v = np.einsum("ij,ij->i", V[T[:, 0]], np.cross(V[T[:, 1]], V[T[:, 2]])).sum(); T = T if v > 0 else T[:, ::-1]; R_.append((V, T + off, normals(V, T, crease=.86 if total != 0 else .8), M)); off += len(V)
    V, T, N, M = np.vstack([q[0] for q in R_]), np.vstack([q[1] for q in R_]), np.concatenate([q[2] for q in R_]), np.array(sum([list(q[3]) for q in R_], []), object); n = facen(V, T); n /= np.linalg.norm(n, axis=1)[:, None] + 1e-9; y = V[T][:, :, 1].mean(1); q = np.hypot(V[T][:, :, 0], V[T][:, :, 2]).mean(1)
    k = (M == "tire") & ~((q < r + 1.2) & (n[:, 1] > -.5) & (y < .8 * h) & (np.abs(n[:, 1]) < .5)) | np.isin(M, ("rim", "rim_dark")) & (n[:, 1] > -.5) & ~((q > r - .3) & (n[:, 1] < .3)) & (y > -.2 * h) | (M == "underbody") & (n[:, 1] < -.5)      # what the tyre and the wheel hide is left out
    if white: M[(M == "tire") & (np.hypot(V[T][:, :, 0], V[T][:, :, 2]).max(1) < white + .4) & (y > .5 * h) & (n[:, 1] > .3)] = "whitewall"
    u, i = np.unique(T[k], return_inverse=True); return V[u], i.reshape(-1, 3), N[k], M[k].tolist()

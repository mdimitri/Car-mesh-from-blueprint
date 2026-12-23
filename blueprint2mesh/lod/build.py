"""Any vehicle, four levels of detail, from its trace and drawing (see RECIPE.md).

python -m blueprint2mesh.lod.build traces.json <drawings folder> <output folder> name [name ...] [max ultra high medium]"""
from __future__ import annotations
import re, sys, time
import numpy as np, manifold3d as m3, shapely, shapely.affinity
from scipy.interpolate import CubicSpline
from scipy.ndimage import gaussian_filter1d
from skimage.measure import marching_cubes
from shapely.geometry import LineString, Point, Polygon, box
from shapely.geometry.polygon import orient
from shapely.ops import unary_union
from ..cage import Part, check, light_info
from ..gltf import write_glb
from . import mesh as K
from .attach import attach
from .frames import frame, loops
from .bits import bar, bumper, mirror, round_off, wheel
from .solid import Solids
from .surface import Grid2, Surface, big, sdf, smax, step
M3 = m3.Manifold
LEVELS = dict(max=dict(outl=.03, tol=.012, ang=(8, 6, 5), total=49000, wheel=2750, seg=44, snap=.25, near=.5), ultra=dict(outl=.22, tol=.03, ang=(9,), total=19600, wheel=850, seg=24, snap=.25, near=1.),
              high=dict(outl=.35, tol=.03, ang=(16,), total=10350, wheel=0, seg=16, snap=.5, near=3.), medium=dict(outl=.8, tol=.08, ang=(), total=4900, wheel=0, seg=14, snap=1.6, near=3.))
AX = {"side": [[1, 0, 0, 0], [0, 0, 1, 0], [0, 1, 0, 0]], "front": [[0, 0, 1, 0], [1, 0, 0, 0], [0, 1, 0, 0]], "top": [[1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 1, 0]]}
SKIN = ("body", "hood", "hatch", "trunk", "door_F", "door_R")
box3 = lambda x0, x1, y0, y1, z0, z1: M3.cube((max(x1 - x0, .01), max(y1 - y0, .01), max(z1 - z0, .01))).translate((x0, y0, z0))
poly_ = lambda p: big(Polygon(p).buffer(0))
parts_ = lambda q: [k for k in getattr(q, "geoms", [q]) if k.geom_type == "Polygon" and k.area > .5]


def main(M): d = M.decompose(); return max(d, key=lambda q: q.volume()) if len(d) > 1 else M


def round_line(p):
    """an even curve through the points of a traced line; bends sharper than 35 degrees stay"""
    p = np.array(p, float); ring = np.allclose(p[0], p[-1]); d = p[1:] - p[:-1]; a = np.degrees(np.arctan2(d[:, 1], d[:, 0])); t = np.abs((np.diff(a) + 180) % 360 - 180); cut = [0, *[i + 1 for i in np.where(t > 35)[0]], len(p) - 1]; o = [p[0]]
    for i, j in zip(cut, cut[1:]):
        q = p[i:j + 1]
        if len(q) > 2: s = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; q = CubicSpline(s, q, bc_type="periodic" if ring and j - i == len(p) - 1 else "natural")(np.linspace(0, s[-1], max(int(s[-1] / 2.5), 8 if not ring else 32)))
        o += list(q[1:])
    return LineString(o)


def leaning(p):
    """tall lamp that follows the slope of the pillar: its middle moves sideways from bottom to top"""
    a, z0, b, z1 = p.bounds; h = z1 - z0
    if h < 26: return False
    c = [p.intersection(LineString([(-99, z), (999, z)])).bounds for z in (z0 + .12 * h, z1 - .12 * h)]
    return all(len(q) == 4 for q in c) and min(abs(c[0][k] - c[1][k]) for k in (0, 2)) > .1 * h


class Vehicle:
    def __init__(s, t, g, low=False):
        s.t, s.low = t, low; s.S = S = Surface(t, g, simple=low); s.spec = S.spec; s.f = S.f; s.so = Solids(S); s.x0 = s.spec["scale"]["x0"]; s.xe = S.cab or S.L; s._in = {}; s.raw = None; s.P = []

    # ------------------------------------------------ solids and prisms
    def In(s, d):
        """the body with its skin moved inwards by d"""
        d = round(d, 3)
        if d not in s._in:
            if s.raw is None:
                m = s.so(0.).simplify(.14 if s.low else .02).to_mesh(); V, T = m.vert_properties[:, :3].astype(float), m.tri_verts.astype(int)
                if s.low: T = K.flip(V, T, s.f)
                s.raw = V, T, K.grad(s.f, V)
            V, T, G = s.raw; M = M3(m3.Mesh((V - G * d).astype(np.float32), T.astype(np.uint32))) if d <= 3.5 else s.so(d)
            s._in[d] = M.trim_by_plane((0, 1, 0), -2.5).trim_by_plane((0, 0, 1), s.S.floor + min(max(d, 0), 1) * .3)
        return s._in[d]
    def shell(s, a, b): return s.In(a) - s.In(b)
    def pr(s, q, view, a, b, g=0):
        """prism of a drawn outline from a to b along the direction of view, grown by g"""
        q = q.simplify(s.outl); q = q.buffer(g, join_style="mitre", mitre_limit=2) if g else q; out = M3()
        for k in parts_(q): k = orient(k); out += m3.CrossSection([np.array(r.coords)[:-1] for r in [k.exterior, *k.interiors]]).extrude(b - a).translate((0, 0, a)).transform(np.array(AX[view], float))
        return out
    def add(s, n, M, mat, side="both", crease=False, **k):
        M = M.trim_by_plane((0, 1, 0), 0) if not M.is_empty() else M
        if not M.is_empty() and M.volume() > .3: s.P.append(dict(n=n, M=M, mat=mat, crease=crease, **k))
    half = lambda s, x, z: float(np.asarray(s.S.half(np.float64(x), np.float64(z))))

    # ------------------------------------------------ lamps
    def lamps(s):
        """every lamp as outline in the end view and, when it runs round the corner, in the side view"""
        t, W, Z = s.t, s.S.W, lambda ps: [(v, -y) for v, y in ps]; out = []; seen = set(); L = s.xe
        for q in s.spec["lamps"]:
            tag, end = q["tag"], q["end"]; first = (tag, end) not in seen; seen.add((tag, end)); kp, ks = {"light_head": ("Hp", "Hs"), "light_tail": ("Rp", "Rs"), "light_turn_F": ("Tp", "Ts"), "light_fog": ("", "Fs")}.get(tag, ("", "")); fr = end == "front"
            if tag == "light_turn_F" and t.get("bl"): continue          # indicators in the bumper
            if first and q["mat"] == "reverse_lens" and tag == "light_tail": seen.discard((tag, end)); first = False
            side = None; z0, z1 = sorted(-k for k in q["y"]) if q.get("y") else (0, 0)
            if first and t.get(kp): p = poly_(t[kp])
            elif q.get("shape") == "round": p = Point(q["center"][0], -q["center"][1]).buffer(q["r"], quad_segs=10)
            elif q.get("shape") == "poly": p = poly_(Z(q["points"]))
            elif q.get("contour") and len(q["contour"]) > 1: p = poly_([*Z(q["contour"]), (q["v"][0], z1 if q["contour"][-1][1] < q["contour"][0][1] else z0), (q["v"][0], z0 if q["contour"][-1][1] < q["contour"][0][1] else z1)]).convex_hull
            elif q.get("wrap"):
                if q.get("inner_y"): a, b = sorted(-k for k in q["inner_y"]); p = poly_([(q["v"][0], a), (W + 2, z0), (W + 2, z1), (q["v"][0], b)])
                else: p = box(min(q["v"]), z0, W + 2, z1)
                if q["v"][0] > W - 3: p = box(W - 9, z0, W + 2, z1)
            else: p = box(min(q["v"]), z0, max(q["v"]), z1)
            if first and t.get(ks): side = poly_(t[ks])
            elif q.get("wrap"): a, b = q["wrap"]; e = -9 if fr else L + 9; w0, w1 = sorted(-k for k in q.get("wrap_y", q["y"])); side = poly_([(e, w0), (a, w0), (b, w1), (e, w1)])
            if p.area < 3: continue
            if side is not None: p, side = s.corner(p, side, fr)
            out.append(dict(p=p, s=side, end=end, mat=q["mat"], tag=tag, cells=q.get("cells", []) + ([dict(where="between", at=t["rb"], mat="reverse_lens", tag="light_tail")] if first and tag == "light_tail" and t.get("rb") else []) + ([dict(where="corner", at=t["rc"], mat="reverse_lens", tag="light_tail")] if first and tag == "light_tail" and t.get("rc") else []), spots=q.get("spots", []), round=q.get("shape") == "round"))
        return out
    def reach_in(s, p, q, fr):
        """moves the side outline of a lamp further round the body where the corner is rounder than drawn and would leave only part of the end outline"""
        z0, z1 = max(p.bounds[1], q.bounds[1]), min(p.bounds[3], q.bounds[3]); need = []; sg = 1 if fr else -1; far = 70 if fr else s.xe - 70
        for z in np.linspace(z0, z1, 7)[1:-1]:
            a, b = (k.intersection(LineString([(-99, z), (999, z)])).bounds for k in (p, q))
            if len(a) < 4 or len(b) < 4: continue
            v = a[0] + .85 * (min(a[2], s.half(far, z)) - a[0]); d = 0.; e = b[2] if fr else b[0]
            while d < 20 and (s.half(e + sg * d, z) < v or float(s.f(*np.array([[e + sg * d], [min(v, a[0] + .5 * (a[2] - a[0]))], [z]], float))[0]) > .3): d += .5
            need.append(d)
        d = float(np.percentile(need, 70)) if need else 0.
        return shapely.affinity.translate(q, sg * d) if d > 1 else q
    def beyond(s, p, q, fr):
        """how much a lamp opened at the corner would grow past its outer edge in the end view, as a share of its width"""
        a = b = 0.
        for z in np.linspace(p.bounds[1], p.bounds[3], 13)[1:-1]:
            u, v = (k.intersection(LineString([(-99, z), (999, z)])).bounds for k in (p, q))
            if len(u) == 4 and len(v) == 4: a += max(0., s.half(v[2] if fr else v[0], z) - u[2]); b += u[2] - u[0]
        return a / max(b, 1.)
    def corner(s, p, q, fr):
        """opens both outlines at the corner of the body, so that together they give one lamp running round it: the end view keeps its inner edge, the side view its far edge"""
        a, b = p.bounds, q.bounds; k = (a[3] - a[1]) / max(b[3] - b[1], .1)
        if .6 < k < 1.7: q = shapely.affinity.translate(shapely.affinity.scale(q, 1, k), 0, (a[1] + a[3] - b[1] - b[3]) / 2)     # a lamp has the same height in both views
        out = lambda g, d: unary_union([g, *[poly_([u, v, (v[0] + d, v[1]), (u[0] + d, u[1])]) for u, v in zip(g.exterior.coords[:-1], g.exterior.coords[1:]) if abs(u[1] - v[1]) > .05]])
        if not s.t.get("asd"): q = s.reach_in(p, q, fr)             # asd: the lamp ends exactly where the side view draws it
        return big(out(big(p), 3. if s.beyond(p, q, fr) > .42 else 30)), big(out(big(q), -30 if fr else 30))      # a lamp drawn clear of the corner keeps its outer edge
    def lamp_cut(s, q, g=0.):
        fr = q["end"] == "front"; L = s.xe; reach = 75 if fr else 70; p = round_off(list(q["p"].exterior.coords)[:-1], 0 if q["round"] else 1) if not q.get("rd") else q["p"]
        if s.low and s.disc(q): (x0, y0, x1, y1) = q["p"].bounds; A = shapely.affinity; p = A.scale(A.rotate(Point(0, 0).buffer(1, quad_segs=2 if s.outl > .5 else 3), 22.5 if s.outl > .5 else 15), (x1 - x0) / 1.92, (y1 - y0) / 1.92, origin=(0, 0)); p = A.translate(p, (x0 + x1) / 2, (y0 + y1) / 2)
        c = s.pr(p, "front", -20 if fr else L - reach, reach if fr else L + 20, g)
        c = c ^ s.pr(round_off(list(q["s"].exterior.coords)[:-1], 1), "side", .25 * s.S.W, 200, g) if q["s"] is not None else c
        for b in q.get("no", []): c -= b
        if q.get("xl"): c = c ^ box3(-60, q["xl"] + g, -9, 300, 0, 400) if fr else c ^ box3(q["xl"] - g, L + 60, -9, 300, 0, 400)
        return c
    def disc(s, q):
        """a round lamp; at the lower levels it becomes an even polygon"""
        x0, y0, x1, y1 = q["p"].bounds; w, h = x1 - x0, y1 - y0; return q["s"] is None and x0 > 0 and abs(w - h) < .12 * w and abs(q["p"].area / (w * h) - np.pi / 4) < .035
    def islands(s, q):
        """small patches a lamp leaves elsewhere on the skin, where its two outlines meet by chance"""
        d = (s.lamp_cut(q) ^ s.shell(-.3, 2.)).trim_by_plane((0, 1, 0), 0).decompose(); v = [k.volume() for k in d]; q["no"] = []
        if not d: return
        xs = [k.bounding_box() for k in d]; fr = q["end"] == "front"; x0 = min(x[0] for x in xs) if fr else max(x[3] for x in xs)
        if q["s"] is None: q["xl"] = x0 + 22 if fr else x0 - 22              # a lamp drawn in the end view only does not run back along the side
        for x, a in zip(xs, v):
            if a < .3 * max(v) or (q["s"] is None and (x[0] - x0 > 30 if fr else x0 - x[3] > 30)): q["no"].append(box3(x[0] - 1, x[3] + 1, x[1] - 1, x[4] + 1, x[2] - 1, x[5] + 1))

    # ------------------------------------------------ carving
    def carve(s, outl):
        s.outl, s.P = outl, []; s.up = 1.4 if outl < .5 else 2.; S, sp, t, low, L, W, H = s.S, s.spec, s.t, s.low, s.xe, s.S.W, s.S.H; B = s.In(0.); O = sp["outline"]; at = {d["n"]: d for d in O if "n" in d}; cx = lambda n: at[n]["c"][0]; ex = lambda n: at[n]["e"][0]
        low_cut = M3.batch_boolean([s.pr(poly_(q), "side", -4, 250) for q in t["cut"]], m3.OpType.Add) if t.get("cut") else M3(); B -= low_cut     # what hangs lower in the smooth body than in the drawing
        for i, a in enumerate(sp["arches"]):
            r = (a["a"] + a["b"]) / 2; o = (t.get("ap") or {}).get(str(i))     # an arch that is not round, outline from the side view
            B -= s.pr(round_off(o, 0 if low else 1, 80), "side", a["depth_v"], W + 40) if o else M3.cylinder(90, r, r, 64 if not low else 24).rotate((90, 0, 0)).translate((a["axle"][0], a["depth_v"] + 90, -a["axle"][1]))
        s.pits = [(poly_(q["top"]), q["z"], q.get("m", "trim")) for q in t.get("pit") or []]      # an open cockpit: hollowed out from above inside a drawn outline, down to z
        for p, z, _ in s.pits: B -= s.pr(p, "top", z, 999)
        lay = (lambda a, b, c, d: s.shell(c, d)) if low else (lambda a, b, c, d: s.shell(a, b)); pock = s.In(3.5); deep = s.In(4.4); deeper = s.In(5.2); s.dark = []; s.LP = Ls = s.lamps(); cuts = []
        # ---- lamps
        for i, q in enumerate(Ls):
            n0 = len(s.P)
            s.islands(q); C = s.lamp_cut(q); q["C"] = C; cuts.append(s.lamp_cut(q, .25)); fr = q["end"] == "front"; n = {"light_head": "F", "light_tail": "R"}.get(q["tag"], q["tag"][6:]) + (str(i) if any(k["tag"] == q["tag"] for k in Ls[:i]) else "")
            inner = s.lamp_cut(q, -.5); s.add("cover_" + n + "_", s.lamp_cut(q, -.12) ^ lay(.1, .5, -2.5, -2.05), "lens", parent="body"); s.add("cluster_" + n + "_", s.lamp_cut(q, -.2) ^ lay(2.7, 3.4, -.35, .5), "trim" if fr else "reflector", parent="body")
            if not low and fr: s.add("reflector_" + n + "_", inner ^ s.shell(1.85, 2.6), "reflector", parent="body")
            rest = inner; body = lay(1., 1.7, -1.95, -.1)
            for c in sorted(q["cells"], key=lambda c: -9999 if c["where"] == "corner" else 0 if c["where"] in ("outer", "inner", "between") else -c["at"] if c["where"] == "below" else c["at"]):   # from the ends of the lamp inwards
                if c["where"] == "between":                             # a pale band across a red lamp
                    a_, b_ = c["at"]; s.add(f"reverse_lamp_{i}_", rest ^ body ^ box3(-99, 9999, -9, 400, a_ + .5, b_ - .5), c["mat"], light=1); rest = rest - box3(-99, 9999, -9, 400, a_ - .5, b_ + .5); continue
                if c["where"] == "corner": v_, z_ = c["at"]; k = box3(-99, 9999, -9, v_ - .4, z_ + .5, 999); s.add(f"reverse_lamp_{i}_", rest ^ body ^ k, c["mat"], light=1); rest = rest - box3(-99, 9999, -9, v_ + .4, z_ - .5, 999); continue      # the inner upper cell
                at_ = c["at"]; z = -at_; far = 400
                f = {"below": box3(-99, 9999, -9, far, 0, z - .5), "above": box3(-99, 9999, -9, far, z + .5, 999), "outer": box3(-99, 9999, abs(at_) + .5, far, 0, 999), "inner": box3(-99, 9999, -9, abs(at_) - .5, 0, 999)}[c["where"]]; g = {"below": box3(-99, 9999, -9, far, z + .5, 999), "above": box3(-99, 9999, -9, far, 0, z - .5), "outer": box3(-99, 9999, -9, abs(at_) - .5, 0, 999), "inner": box3(-99, 9999, abs(at_) + .5, far, 0, 999)}[c["where"]]
                piece = rest ^ f ^ body
                if piece.volume() > .5 and (rest ^ g ^ body).volume() > .5: s.add(c["tag"] + ("" if c["tag"][-2:] in ("_F", "_R") else "_") if c["tag"] != "light_tail" else f"reverse_lamp_{i}_", piece, c["mat"], light=1); rest = rest ^ g
            tag = q["tag"]; nm = tag if tag[-2:] in ("_F", "_R") else tag + "_"
            if q["mat"] == "reverse_lens": nm = f"reverse_lamp_{i}_"
            elif any(d["n"] == nm for d in s.P): nm = tag + f"{i}_"
            s.add(nm, rest ^ body, q["mat"], light=1)
            if low and s.disc(q):
                for d in s.P[n0:]: d["disc"] = 1
            if not low:
                B -= C - pock
                for v, y, r, *k in q["spots"]:                         # round reflectors as drawn: a flat bright ring under the glass
                    c = Point(v, -y); s.add(f"ring_{n}{round(v)}{round(-y)}_", s.pr(c.buffer(r, quad_segs=8).difference(c.buffer(r * .86, quad_segs=8)), "front", -20 if fr else L - 70, 75 if fr else L + 20) ^ inner ^ s.shell(.75, 1.05), "chrome", parent="body")
        allcut = M3.batch_boolean(cuts, m3.OpType.Add) if cuts else M3(); s.allcut = allcut
        # ---- grilles and openings in nose and tail
        shp = [dict(p=poly_([(v, -y) for v, y in q["points"]]), end=q["end"], mat=q["mat"], sl=q.get("slats")) for q in sp["shapes"] if len(q["points"]) > 2] + [dict(p=box(q["v"][0], -q["y"][1], q["v"][1], -q["y"][0]), end=q["end"], mat=q["mat"], sl=None) for q in sp["panels"]]
        if sp.get("grille"): shp.append(s.grille(sp["grille"]))
        zone = {"front": (-20, 60), "rear": (L - 60, L + 20)}
        for i, q in enumerate(k for k in shp if k):
            p = q["p"]; a, b = zone[q["end"]]; mat = q["mat"]
            if low and mat == "chrome" and p.area < 90: continue        # a badge has no room for its shape in the lower levels
            if p.bounds[0] < 1.: p = unary_union([p, box(-4, p.bounds[1], p.bounds[0] + .5, p.bounds[3]).intersection(poly_([(-4, y) for y in (p.bounds[1], p.bounds[3])] + [(9, p.bounds[3]), (9, p.bounds[1])]))]) if p.bounds[0] > -1 else p
            p = round_off(list(big(p).exterior.coords)[:-1], 1); C = s.pr(p, "front", a, b) - allcut
            if mat in ("grille", "trim", "slat") and not low:
                B -= C - pock; s.dark.append((q["end"], p.buffer(.2))); z0, z1 = p.bounds[1], p.bounds[3]; k = q["sl"]
                fill = []
                if k and k[0] == "h": n = int(k[1:]); fill = [box3(-20, L + 20, -4, W, z - .45, z + .45) for z in np.linspace(z0, z1, n + 2)[1:-1]]
                elif k and k[0] == "v": n = int(k[1:]); w = p.bounds[2] - max(p.bounds[0], 0); fill = [box3(-20, L + 20, v - .35, v + .35, 0, 999) for v in max(p.bounds[0], 0) + np.linspace(0, w, n + 2)[1:-1]]
                if fill: s.add(f"slats_{i}_", M3.batch_boolean(fill, m3.OpType.Add) ^ (s.pr(p, "front", a, b, -.05) - allcut) ^ s.shell(.5, 3.7), "slat", parent="body")
                s.add(f"frame_{i}_", ((s.pr(p, "front", a, b, -.03) - s.pr(p, "front", a, b, -.75)) - allcut) ^ s.shell(-.15, 1.4), "chrome" if t.get("chrome") else "trim", parent="body") if q["end"] == "front" and p.area > 120 else None
            else: s.add(f"grille_{i}_", s.pr(p, "front", a, b, -.05) - allcut if False else C ^ s.shell(-1.2 if low else -1. if mat == "chrome" else -.5, .4), mat if mat != "slat" else "grille", parent="body")
        # ---- hood, lid, doors
        G = .2; pan = {}
        def panel(n, cutter):
            nonlocal B
            a = (B ^ cutter(-G)) - deep
            if a.is_empty() or a.volume() < 300: return
            pan[n] = main(a); B = B - (cutter(G) - deeper)
        hd = sp.get("hood")
        cen = lambda n0, n1: [(d["c"], d["e"]) for d in O[[k.get("n") for k in O].index(n0):[k.get("n") for k in O].index(n1) + 1]]
        curve = lambda c, e, hw, x=0: [(c + (e - c) * min(v / hw, 1.1) ** 2 + x, v) for v in np.linspace(0, 1.1 * hw, 9)]           # a line across the car, bowed in the top view
        xr, xc = (at["hood_rear"] if "hood_rear" in at else at["cowl"]), at["cowl"]; ws = sp["windscreen"]; hwc = s.half(xc["e"][0], -xc["e"][1])
        if hd and "hood_front" in at:
            sd = [(v, -y) for v, y in (hd.get("side") or [])]; zf = -hd.get("front", at["hood_front"]["c"][1]); h0, h1 = hd["half"]; rear = curve(xc["c"][0], xc["e"][0], hwc, -3.6)
            fp = [(-4, zf), (max(sd[0][0] - 6, 5) if sd else h0 - 4, zf), *sd, (sd[-1][0] + 1.5 if sd else h1, H + 60), (-4, H + 60)] if sd else [(-4, zf), (h0, zf), (h1, H + 60), (-4, H + 60)]
            fp = round_off(fp, 1, 70); xf = -12.; tp = poly_([(xf, -4), *[(x, v) for x, v in curve(xf, xf, W + 9)], *rear[::-1], (rear[0][0], -4)])
            hs = [poly_(q) for q in t.get("hs", [])]
            hr = t.get("hrl") if outl > .5 and t.get("hrl") else t.get("hr")      # `hrl`: a plainer rear edge for MEDIUM
            if hr: tp = poly_([(xf, -4), (xf, W + 9), *hr[::-1], (hr[0][0], -4)])      # rear edge traced from the top view; `hs` is taken off in the side view
            if t.get("hp"): fp = poly_(t["hp"])                           # a hood that wraps round the wings, outline in the front view
            if hs: panel("hood", lambda g: (s.pr(fp, "front", -20, xc["e"][0] + 60, g) ^ s.pr(tp, "top", 0, H + 60, g)) - M3.batch_boolean([s.pr(q, "side", 47.2, 250, -g) for q in hs], m3.OpType.Add) - allcut)
            else: panel("hood", lambda g: (s.pr(fp, "front", -20, xc["e"][0] + 60, g) ^ s.pr(tp, "top", 0, H + 60, g)) - allcut)
        hat = sp.get("hatch"); rg = sp.get("rear_glass")
        if hat and hat.get("from") in at:
            n = hat["from"]; zl = -at["tail_bottom"]["c"][1] if "tail_bottom" in at else .4 * H; zl = t.get("lz") or zl; zt = -at["tail_top"]["e"][1]; zr = -at["tail_ridge"]["c"][1]; nw = hat["narrow"]; ed = [(-d["e"][1], s.half(d["e"][0], -d["e"][1])) for d in O[[k.get("n") for k in O].index(n):[k.get("n") for k in O].index("tail_top") + 1]]
            lin = np.polyfit(*zip(*ed), 1) if len(ed) > 1 and np.ptp([q[0] for q in ed]) > 8 else (0., np.mean([q[1] for q in ed])); wtop = lambda z: float(np.polyval(lin, z)) - hat["inset"] * .55; sd = hat.get("side"); lo = sd[1] if sd else nw; up = sd[0] if sd else nw; zz = -sd[2] if sd else zl + 6; lamp_top = max([q["p"].bounds[3] for q in Ls if q["end"] == "rear" and q["p"].bounds[1] < zt] or [zr]); lamp_top = min(max(lamp_top + 1, zz + 2), max(zt, zz + 3))
            if zl > lamp_top - 2 and not sd: lo = up = max(min(wtop(zz), s.half(at["tail_top"]["e"][0] - 6, zz) - 4), 20)      # the lid ends above the lamps
            c0, e0 = at[n]["c"][0], at[n]["e"][0]; c0 = hat.get("x0", c0); hi = H + 5; j = [k.get("n") for k in O].index(n); q = O[min(j + 3, len(O) - 1)]["c"]
            if n == "roof_rear" and abs(e0 - c0) * (q[1] - at[n]["c"][1]) > 35 * max(q[0] - at[n]["c"][0], .5): hi = min(-at[n]["c"][1], -at[n]["e"][1]) - 2.5; c0 = e0 = min(c0, e0) - 6      # an upright tail: the upper edge of the lid lies at one height, not in one plan line
            rp = [(-4, zl), (lo, zl), (max(lo, up) if up >= lo else lo, zl + 3), (up, zz), (up, lamp_top - .5)] + [(max(wtop(z), 20), z) for z in np.linspace(lamp_top + .5, max(hi, lamp_top + 1), 12)] + [(-4, max(hi, lamp_top + 1))]; rp = poly_(rp).simplify(.2)
            for q in s.LP:
                if q["end"] == "rear" and q["tag"] == "light_tail" and (leaning(q["p"]) or q["s"] is not None and leaning(q["s"])): rp = big(rp.difference(unary_union([q["p"].buffer(.8), box(q["p"].bounds[2] - 1, q["p"].bounds[1], W + 30, q["p"].bounds[3])])))
            if t.get("lp"): rp = poly_([(-4, t["lp"][0][1]), *t["lp"], (-4, t["lp"][-1][1])])      # the edge of the lid as traced in the rear view
            if t.get("lb"): w_, z0_, z1_ = t["lb"]; rp = box(-4, z0_, w_, z1_)      # a square door in the tail, as drawn
            rp = round_off(rp.exterior.coords[:-1], 1, 60)
            dx = 1.5 if n == "roof_rear" else 3.; tp = curve(c0, e0, s.half(e0, -at[n]["e"][1]), dx); tp = poly_([*tp, (L + 40, tp[-1][1]), (L + 40, -4), (tp[0][0], -4)])
            if t.get("lx"): q = t["lx"] if isinstance(t["lx"], list) else [[t["lx"], 0]]; tp = poly_([(q[0][0], -4), *q, (q[-1][0], W + 40), (L + 40, W + 40), (L + 40, -4)])      # upper edge of the lid: straight across at one x, or a curve [[x, half width], ...] from the centre outwards
            if t.get("twin"): rp = big(rp.difference(box(-9, -9, .22, 999)))      # two doors in the tail, parted on the centre line
            zc = -at[n]["e"][1]; ztop = 999 if n == "roof_rear" else 999
            panel(hat["name"], lambda g: (s.pr(rp, "front", c0 - 30, L + 40, g) ^ s.pr(tp, "top", 0, ztop, g)) - allcut)
        dp = {d["name"]: poly_([(x, -y) for x, y in d["outline"]]) for d in sp.get("doors", [])}
        for n, q in (t.get("do") or {}).items(): dp[n] = poly_(q)      # door outline as traced
        ar_ = unary_union([poly_(o).buffer(1.6) if (o := (t.get("ap") or {}).get(str(i))) else Point(a["axle"][0], -a["axle"][1]).buffer(a["b"] + 2.6, quad_segs=16) for i, a in enumerate(sp["arches"])])
        for n, q in dp.items():                                         # no notches from the way the outline was put together
            k = q.buffer(9, join_style="mitre", mitre_limit=1.4).buffer(-9, join_style="mitre", mitre_limit=1.4).union(q).difference(unary_union([e.buffer(.6) for m, e in dp.items() if m != n] + [ar_])); k = big(k); k = big(k.intersection(big(k.buffer(-4)).buffer(6.5))) if k.area > 900 else k; dp[n] = big(big(k).buffer(-1.6).buffer(3.2, quad_segs=5).buffer(-1.6))
        for n, q in dp.items(): panel(n, lambda g: s.pr(q, "side", .35 * W, 250, g))
        # ---- panes
        def pane(host, cutter, name, seal=.8, hw=None):
            nonlocal B
            par = host if host in pan else "body"; seal = min(seal, 0.) if outl < .5 else seal      # behind a frame the glass reaches to its edge, also where the skin is almost level
            if outl < .5:                                               # a raised frame, one bead round the whole pane; its outer edge lies on the drawn outline
                drawn = cutter; cutter = lambda g: drawn(g - .45 * t.get("fr", (2.4, .85))[0])
                e = loops(cutter(0) ^ s.shell(0, 1.), s.f)
                if e: s.P.append(dict(n="seal_" + name, mat=t.get("fm", "trim"), crease=False, parent=par, loops=e, cen=any(not c for _, c in e)))
            if low and outl < .5: s.add("glass_" + name, cutter(-.1) ^ s.shell(-.35, .9), "glass", parent=par); c = cutter(-.2) - s.In(2.2)      # lies inside the frame
            elif low: s.add("glass_" + name, cutter(.1) ^ s.shell(-s.up, .5), "glass", parent=par); c = cutter(-3.) - s.In(2.2)
            else: s.add("glass_" + name, cutter(-seal - .02) ^ s.shell(.4, 1.3), "glass", parent=par); c = cutter(0) - (deeper if len(sp.get("side_glass", [])) > 5 and outl > .1 else s.In(t.get("wd", 2.2)))
            if outl > .5 and len(sp.get("side_glass", [])) + len(t.get("gr", [])) > 5: return      # a bus with many windows: at the lowest level the panes lie on a closed skin
            if host in pan: pan[host] = pan[host] - c
            else: B = B - c
        def end_pane(zt, zb, ht, hb, xa, xb, drop=(1.5, 1.5), rad=3.2): p = [(-9, zb), *[(hb * k, zb - drop[1] * k * k) for k in (0, .25, .5, .75)], (hb, zb - drop[1]), (ht, zt - drop[0]), *[(ht * k, zt - drop[0] * k * k) for k in (.75, .5, .25, 0)], (-9, zt)]; p = [*p, (-40, zt), (-40, zb)] if rad > 6 else p; q = big(poly_(p).buffer(-rad).buffer(rad, quad_segs=5 if rad < 5 or low else 9)); q = unary_union([q, box(-9, q.bounds[1] + .01, 6, q.bounds[3] - .01).intersection(poly_(p))]); return lambda g: s.pr(big(q), "front", xa, xb, g)
        zt = -ws["top"]; zc = -xc["c"][1] + .6; zb = zc if -9 < -ws["bottom"] - zc < (11 if "hood_rear" in at else 9) else -ws["bottom"]; dr = float(np.clip(zb + xc["e"][1] - 3.5, .5, 9)); ln = cen("cowl", "roof_front"); ze = [-e[1] for _, e in ln]; xe_ = [e[0] for _, e in ln]; hw = lambda z: s.half(np.interp(z, ze, xe_), z) if ze[-1] > ze[0] else W * .75
        top_h, bot_h = hw(zt) - max(ws["inset"][0], 3.5) * .75, hw(zb - dr) - max(ws["inset"][1], 3.5) * .75; s.WS = None; zb_w = zb
        if t.get("wx"): dr = max(.5, t["wx"] if t["wx"] > 1 else 0); top_h, bot_h = t["ws"][:2]  ; zb = zb_w = -ws["bottom"]                    # the traced half widths and heights as they are
        if zt - zb > 8 and not t.get("nows"):
            xb = max(at["roof_front"]["c"][0], at["roof_front"]["e"][0]) + 25; wr = t.get("wr", (3.2, 3.2)); s.WS = end_pane(zt, zb, top_h, bot_h, xc["c"][0] - 40, xb, (1.5, dr), wr[0]); rf = at["roof_front"]["c"]
            if "hood_rear" in at and not t.get("wr") and xc["c"][1] - rf[1] < 2.2 * (rf[0] - xc["c"][0]):      # a sloping windscreen starts at the line drawn from above
                w0 = end_pane(zt, zb, top_h, bot_h + 1., xc["c"][0] - 40, xb, (1.5, dr + 14), wr[0]); cl = curve(xc["c"][0], xc["e"][0], hwc, .8); cl = poly_([*cl, (cl[-1][0], W + 40), (L, W + 40), (L, -9), (cl[0][0], -9)]); s.WS = lambda g: w0(g) ^ s.pr(cl, "top", 0, H + 60, g); zb_w = zb + 25
            if t.get("wc"): w2 = s.WS; cw = poly_([(-90, -9), *[(x, y) for x, y in ([t["wc"][0][0], -9], *t["wc"])], (t["wc"][-1][0], W + 60), (-90, W + 60)]); s.WS = lambda g: w2(g) - s.pr(cw, "top", 0, H + 60, -g if g else 0)      # lower edge as drawn from above
            if t.get("wp"): w1 = s.WS; s.WS = lambda g: w1(g) - box3(-99, 999, -9, t["wp"] - g, 0, 999)      # a post in the middle
            pane(None, s.WS, "windscreen", 1.3)
        if rg: n = hat["name"] if hat else None; zt, zb = -rg["top"], -rg["bottom"]; rl = cen("roof_rear", "glass_base" if "glass_base" in at else "tail_top"); re_ = sorted((-e[1], s.half(e[0], -e[1])) for _, e in rl); rw = lambda z: float(np.interp(z, *zip(*re_))) - (4.5 if low else 3.); rg = rg if t.get("twin") else dict(rg, half=[min(rg["half"][0], rw(zt)), min(rg["half"][1], rw(zb))]); q = end_pane(zt, zb, rg["half"][0], rg["half"][1], at["roof_rear"]["c"][0] - 25, L + 30, rad=t.get("wr", (3.2, 3.2))[1]); wb = t.get("wb"); q0 = q; cb = poly_([(L + 90, -9), *[(x, y) for x, y in ([wb[0][0], -9], *wb)], (wb[-1][0], W + 60), (L + 90, W + 60)]) if wb else None; q = (lambda g: q0(g) - s.pr(cb, "top", 0, H + 60, -g if g else 0)) if wb else q; q1 = q; q = (lambda g: q1(g) - box3(-99, 9999, -9, t["twin"] - g, 0, 999)) if t.get("twin") else q; pane(n if n == "hatch" and n in pan and (pan[n] ^ q(0) ^ s.shell(0, 1)).volume() > .5 * (q(0) ^ s.shell(0, 1)).volume() else None, q, "rear", t.get("rsl", 1.1))
        for i, q in enumerate(sp.get("side_glass", [])):
            p = poly_([(x, -y) for x, y in q["outline"]]); p = big(p.buffer(-1.6).buffer(1.6, quad_segs=4)) if p.area > 150 else p; host = next((n for n, d in dp.items() if n in pan and d.intersection(p).area > .6 * p.area), None); nm = {0: "F", 1: "R", 2: "Q"}.get(i, f"Q{i}")
            if host: p = big(p.intersection(dp[host].buffer(-1.6)))
            pane(host, lambda g: s.pr(p, "side", .3 * W, 250, g), nm)
        for i, (a, b) in enumerate(t.get("gc", [])):                    # a window running round the rear corner: outline in the side view and in the rear view, both open at the corner
            a, b = (big(poly_(k).buffer(-1.6).buffer(1.6, quad_segs=4)) for k in (a, b)); a = poly_([*a.exterior.coords[:-1]]).union(box(a.bounds[2] - 3, a.bounds[1], L + 40, a.bounds[3])); b = b.union(box(b.bounds[2] - 3, b.bounds[1], W + 40, b.bounds[3])); pane(None, lambda g: s.pr(a, "side", .3 * W, 250, g) ^ s.pr(b, "front", L - 60, L + 40, g), f"corner{i}")
        for i, q in enumerate(t.get("gr", [])):                         # windows in the slope of the roof, drawn in the side view
            if isinstance(q, dict): x0, x1, v0, v1 = q["t"]; r_ = q.get("r", 4.5); p = box(x0, v0, x1, v1).buffer(-r_).buffer(r_, quad_segs=3 if low else 6); pane(None, lambda g: s.pr(p, "top", .6 * H, H + 40, g), f"roof{i}"); continue      # drawn from above
            p = big(poly_(q).buffer(-1.4).buffer(1.4, quad_segs=3)); pane(None, lambda g: s.pr(p, "side", .3 * W, 250, g), f"roof{i}")
        # ---- strip between hood and windscreen
        if s.WS and hd and "hood_rear" in at and not s.S.cab and not t.get("nocowl"):
            zz = zb_w; q = poly_([*curve(xc["c"][0], xc["e"][0], hwc, -3.2), *curve(xc["c"][0] + (1.5 if zb_w > zb else 14), xc["e"][0] + (1.5 if zb_w > zb else 10), hwc)[::-1]]).intersection(box(-99, 0, 9999, max(bot_h, 20))); q = unary_union([q, box(q.bounds[0] + .2, -4, q.bounds[0] + 6, .1)]); C = (s.pr(q, "top", 0, zz + 8) - s.WS(-.3)) ^ box3(-99, 9999, -4, 200, 0, zz + 1.5)
            if (C ^ s.shell(0, 1)).volume() > 40:
                s.add("cowl", (s.pr(q, "top", 0, zz + 8, -.1) - s.WS(.1)) ^ box3(-99, 9999, -4, 200, 0, zz + 1.3) ^ s.shell(-.9 if low else .25, 1.6), "trim", parent="body")
                if not low: B -= C - s.In(1.7)
        # ---- things standing on the skin
        strip = [Polygon([(r["front"][0][0], -r["front"][0][1]), (r["rear"][0][0], -r["rear"][0][1]), (r["rear"][1][0], -r["rear"][1][1]), (r["front"][1][0], -r["front"][1][1])]).buffer(0) for r in sp.get("rub_strips", [])]
        for i, q in enumerate(t.get("lines", [])):                      # bright lines and rings lying on nose, tail, side or roof: a path and its width
            v = q.get("v", "front"); p = [tuple(k) for k in q["l"]]; p = LineString(p) if low or len(p) < 3 else round_line(p)
            if q.get("lod") == ("hi" if low else "lo") or q.get("lod") == "high" and outl > .5 or q.get("lod") == "low" and outl <= .5 or q.get("lod") == "max" and outl > .1: continue
            if low and q["w"] < 1.5 or outl > .5 and p.coords[0] == p.coords[-1] and Polygon(p).area < 450: continue      # no rings round the lamps at the lowest level
            C = s.pr(p.buffer(q["w"] / 2, cap_style="flat" if p.coords[0] != p.coords[-1] else "round", quad_segs=2 if low else 4), v if v in ("side", "top") else "front", *{"front": zone["front"], "rear": zone["rear"], "side": (.3 * W, 250), "top": (q.get("z0", .6 * H), H + 40)}[v]); o = q.get("o", .7)
            s.add(f"line_{i}_", C ^ s.shell(-max(o, 1. if low else 0), .25), q.get("m", "chrome"), parent=q.get("on", "body"), long=not low and p.coords[0] == p.coords[-1] and Polygon(p).area > 120)
        holes = [s.pr(q["p"], "front", *zone[q["end"]]) for q in shp if q and q["mat"] in ("grille", "slat")]; low_cut = low_cut + M3.batch_boolean(holes, m3.OpType.Add) if holes else low_cut      # what is cut out of the body is cut out of its covers too
        bands = [(q["p"], dict(out=q.get("o", 1.4), mat=q.get("m", "trim"), gap=.05, v=q.get("v"), whole=q.get("whole"))) for q in t.get("bd", [])]      # wheel-arch flares and sills in another colour, outlines from the side view
        for i, (q, r) in enumerate([*zip(strip, sp.get("rub_strips", [])), *[(round_off(p, 0 if low else 2, 60), r) for p, r in bands]]):
            for a in sp["arches"] if r.get("v") != "top" else (): q = q.difference(Point(a["axle"][0], -a["axle"][1]).buffer(a["b"] + r.get("gap", 2), quad_segs=24 if not low else 10))
            if "gap" not in r: q = q.difference(unary_union([poly_(p) for p, _ in bands])) if bands else q
            if q.is_empty: continue
            if r.get("v") == "top": s.add(f"roof_panel_{i}_", s.pr(unary_union([q, box(q.bounds[0], -4, q.bounds[2], 1)]) if q.bounds[1] < 1 else q, "top", .6 * H, H + 40) ^ s.shell(-r["out"], .3), r["mat"], parent="body"); continue      # a panel lying on the roof, outline from the top view
            o = max(r.get("out", 1.2), 1.3 if low and r.get("v") == "round" else 1. if low else .5) if r.get("out", 1.2) >= .3 or r.get("v") else s.up + .4 if low else r["out"]      # a thin cover over the glass, which stands out at the lower levels
            if r.get("whole"): s.add(f"rub_strip_{i}b_", s.pr(q, "side", -4, 250) ^ s.shell(-o, .3), r.get("mat", "trim"), parent="body", long=True); continue      # a gutter: runs over the doors in one piece
            for n, d in [*dp.items(), ("body", None)]:
                k = q.intersection(d.buffer(-.5)) if d is not None else q.difference(unary_union([e.buffer(.5) for e in dp.values()]) if dp else Point(0, 0))
                if not k.is_empty and k.area > 4: s.add(f"{'flare' if q.area > 900 and r.get('v') is None else 'rub_strip'}_{i}{n[-1] if n != 'body' else 'b'}_", (s.pr(k, "side", -4 if r.get("v") == "round" else .4 * W, 250) ^ s.shell(-o, .3)) - allcut - low_cut, r.get("mat", "trim"), parent=n if n in pan else "body", crease=False, long=r.get("v") == "round")
        for x0, x1, z0, z1 in [] if low else t.get("cup", []):          # hollow behind a door handle
            par = next((n for n, d in dp.items() if n in pan and d.contains(Point((x0 + x1) / 2, (z0 + z1) / 2))), None)
            if par: c = box(x0, z0, x1, z1).buffer(-2).buffer(2, quad_segs=4); pan[par] -= s.pr(c, "side", .3 * W, 250) - s.In(1.6); s.add(f"trim_cup_{int(x0)}_", s.pr(c.buffer(-.3), "side", .3 * W, 250) ^ s.shell(1.1, 1.7), "paint", parent=par)
        for i, h in enumerate(sp.get("handles", [])):
            (xa, xb), (ya, yb) = h["x"], sorted(-y for y in h["y"]); m, r = (ya + yb) / 2, max(min((yb - ya) / 2, 2.6), 1.2); c = LineString([(xa + r, m), (xb - r, m)]).buffer(r, quad_segs=4) if xb - xa > 2 * r else box(xa, ya, xb, yb); par = next((n for n, d in dp.items() if n in pan and d.contains(Point((xa + xb) / 2, m))), None)
            if par is None: continue
            feet = c.intersection(box(xa, 0, xa + 3.5, 999).union(box(xb - 3.5, 0, xb, 999))); s.add(f"handle_{'FRQS'[min(i, 3)]}", (s.pr(c, "side", .3 * W, 250) ^ s.shell(-2.2, -1.1)) + (s.pr(feet, "side", .3 * W, 250) ^ s.shell(-1.2, .3)), t.get("hm") or h.get("mat", "trim"), parent=par)
            if not low: pan[par] -= s.pr(LineString([(xa + 4, m - .6), (xb - 4, m - .6)]).buffer(r * 1.05, quad_segs=5), "side", .3 * W, 250) - s.In(1.5) if xb - xa > 10 else M3()
        rp_ = sp.get("repeater")
        if rp_: (xa, xb), (ya, yb) = rp_["x"], sorted(-y for y in rp_["y"]); s.add("light_turn_side_", s.pr(box(xa, ya, xb, yb).buffer(-.5).buffer(.5, quad_segs=3), "side", .4 * W, 250) ^ s.shell(-.9, .3), "indicator_lens", light=1)
        # ---- separate bumpers, plates
        bp = {}
        for e, sg in (("front", 1), ("rear", -1)):
            b = sp.get("bumper_" + e)
            if b and t.get({"front": "pF", "rear": "pR"}[e]): b = dict(b, path=t[{"front": "pF", "rear": "pR"}[e]])      # path traced from the top view, [v, x]
            if b and len(b["path"]) > 2:
                if b.get("mat") == "chrome":                            # thin bright bars reach only a little way round the corner
                    e0 = b["path"][0][1]; b = dict(b, path=[p for p in b["path"] if abs(p[1] - e0) < t.get("bw", 24)])
                M, fl = bumper(b, sg) if not low else (bar(b, sg, .5 if outl < .5 else 1.2), None); caps = t.get({"front": "bcF", "rear": "bcR"}[e], []); s.add("bumper_" + e, M - M3.batch_boolean([box3(-60, L + 60, k[0], k[1], k[2], k[3]) for k in caps if k[1] > W], m3.OpType.Add) if caps else M, b.get("mat", "bumper"), parent="body", fld=fl, crease=low)
                for v0_, v1_, z0_, z1_, m_ in caps:      # rubber caps and strips on the bumper
                    s.add(f"bumper_{e}_{round(v0_)}{m_}_", (M + M.translate((-.6 * sg, 0, 0)) + M.translate((0, .5, 0))) ^ box3(-60, L + 60, v0_, v1_, z0_, z1_), m_, parent="body", crease=True)
                if e == "front" and t.get("bl"): v0_, v1_, z0_, z1_ = t["bl"]; s.add("light_turn_F", (M.translate((-.5, 0, 0)) - M) ^ box3(-60, 60, v0_, v1_, z0_, z1_), "indicator_lens", light=1, crease=True)
                bp[e] = (b, sorted(-k for k in b["y"]))
        for e, sg in (("front", -1), ("rear", 1)):
            q = sp.get(e + "_plate")
            if not q or any(o["n"] == "plate_" + e for o in t.get("so") or []): continue      # a plate given as a piece of its own takes its place
            za, zb_ = sorted(-y for y in q["y"]); hv = q["v"]; X = np.arange(-15, 90, .25) if e == "front" else np.arange(L + 15, L - 90, -.25)
            def edge(z):
                r = []
                for v in (0, hv * .5, hv):
                    i = np.where(s.f(X, 0 * X + v, 0 * X + z) < 0)[0]; r.append(X[i[0]] if len(i) else np.nan)
                    if e in bp and bp[e][1][0] < z < bp[e][1][1]: pth = np.array(bp[e][0]["path"], float); r.append(float(np.interp(v, *pth[np.argsort(pth[:, 0])].T)))
                return np.nanmin(r) if sg < 0 else np.nanmax(r)
            zs_ = np.linspace(za, zb_, 5); xs_ = np.array([edge(z) for z in zs_])
            if np.isnan(xs_).any(): continue
            k = 0. if e in bp and bp[e][1][0] - 1 < zb_ and za < bp[e][1][1] + 1 else np.clip(np.polyfit(zs_, xs_, 1)[0], -.7, .7); c = (np.min if sg < 0 else np.max)(xs_ - k * zs_); o = 1. if not low else 2.2; a, b = sorted((c + sg * (.15 if not low else 1.2), c + sg * o)); P = np.array([[x + k * z, y, z] for x in (a, b) for y in (-2, hv) for z in (za, zb_)]); s.add("plate_" + e, M3.hull_points(P.astype(np.float32)), "plate", parent="body", kind="plate", end=e, crease=True)
        for mt in dict.fromkeys(q.get("m", "paint2") for q in t.get("tt", [])):      # second colour or another material: everything inside these outlines becomes parts of its own, with a clean edge
            tone = M3()
            for q in t["tt"]:
                if q.get("m", "paint2") == mt: tone += s.pr(poly_(q["p"]), q.get("v", "side"), *(q["x"] if "x" in q else (-9, 400) if q.get("v", "side") == "side" else (-20, 70) if q["v"] == "front" else (60, 400) if q["v"] == "top" else (L - 70, L + 20)))
            for n, M in [*pan.items(), ("body", B)]:
                a = M ^ tone
                if (a ^ s.shell(0, .5)).volume() < 20: continue
                if (M ^ s.shell(0, .5)).volume() - (a ^ s.shell(0, .5)).volume() < 20: a = M if n != "body" else a
                s.add("upper_" + n + ("" if mt == "paint2" else "_" + mt), a, "skin", parent=n, tone=mt, g=.5)
                if n == "body": B = B - tone
                else: pan[n] = M - tone
        for n, M in pan.items(): s.add(n, M, "skin", parent=None)
        if sp.get("soft"):                                              # folding top: a part of its own, so that its edge is a clean line
            x0, x1, z = sp["soft"]; R = box3(x0, x1, -9, 400, -z, 999); s.add("soft_top", B ^ R, "skin", parent="body"); B -= box3(x0 - .25, x1 + .25, -9, 400, -z - .25, 999)
        s.add("body", s.bed(B), "body"); s.pan = pan
        for q in t.get("so", []):                                       # flat-sided pieces standing on their own: load beds, mudguards, square bumpers, lamps in them
            if q.get("lod") == ("hi" if low else "lo") or q.get("lod") == "high" and outl > .5 or q.get("lod") == "low" and outl <= .5: continue      # `high`: down to HIGH only, `low`: MEDIUM only; `max` and `ultra`: that level only
            if q.get("lod") == "max" and outl > .1 or q.get("lod") == "ultra" and (low or outl < .1) or q.get("lod") == "highonly" and (not low or outl > .5): continue
            if "wing" in q:
                M, fld = s.wing(q["wing"]); M = s.cut_to(M, q); s.add(q["n"] + "_", M, q.get("m", "paint"), parent=q.get("p", "body"), solid=1, fld=fld, nt=q.get("nt", dict(max=2600, ultra=900, high=430, medium=200))); continue
            M = s.solid(q); s.add(q["n"] + "_", M, q.get("m", "paint"), parent=q.get("p", "body"), crease=True, solid=1, whole=q.get("whole", 0), mid=q.get("mid", 1), at_v=q.get("at_v", 0), **({"nt": q["nt"]} if q.get("nt") else {}), **({"one": q["one"]} if q.get("one") else {}), **({"light": 1} if q["n"].startswith("light_") else {}), **({"kind": "plate", "end": q["end"]} if q["n"].startswith("plate") else {}))
        mi = sp.get("mirror")
        if mi:
            for n, M, mat, k in mirror(mi, s.half):
                if k.get("parent") == "door_F" and "door_F" not in pan: k["parent"] = "body"
                s.add(n, M, mat, **k)
        return s
    def solid(s, q):
        """a block from its drawn outlines: where the prisms of its views meet; `hull` wraps several blocks, `add` and `no` join and take away more, `rev` turns an outline of [radius, length] round an axis, `tilt` raises its far end by degrees, `sv` makes it wider or narrower"""
        M = None; b = q.get("box")
        if "hull" in q: M = M3.batch_hull([s.solid(k) for k in q["hull"]])
        if "pts" in q: M = M3.hull_points(np.array(q["pts"], np.float32))      # the body wrapped round loose points [x, v, z]
        if "rev" in q: r = [(max(a, 0), b_) for a, b_ in q["rev"]]; n = q.get("seg", 40) if not s.low else q.get("low", (12, 8))[0 if s.outl < .5 else 1]; M = m3.CrossSection([np.array(orient(Polygon(r)).exterior.coords)[:-1]]).revolve(n).rotate((0, 0, 180 / n)); M = (M.rotate((0, 90, 0)) if q.get("ax", "x") == "x" else M.rotate((-90, 0, 0)) if q["ax"] == "y" else M).rotate((0, -q.get("tilt", 0), 0)).scale((1, q.get("sv", 1), 1)).translate(q["at"])
        for v, far in (("side", (-9, 300)), ("front", (-90, 1600)), ("top", (-90, 400))):
            if v in q: k = s.pr(Polygon(q[v]).buffer(0), v, *(q["y"] if v == "side" and "y" in q else far)); M = k if M is None else M ^ k
        if b: k = box3(*b); M = k if M is None else M ^ k
        if q.get("skin") is not None: M = M ^ s.In(-q["skin"])          # ends on the skin of the car, standing out by this much
        return s.cut_to(M, q)
    def cut_to(s, M, q):
        for k in q.get("add", []): M += s.solid(k)
        for k in q.get("no", []): M -= s.solid(k)
        return M
    def wing(s, q):
        """a mudguard standing free of the body: `side` its outline from the side, `plan` [[x, half width]], `wide` [[z, half width]], `inner` [[x, half width]] where it starts inside the body, `k` how round the outer edge is, `rise` [v0, v1, cm] by which it climbs towards the body"""
        p = np.array(q["side"], float); (x0, z0), (x1, z1) = p.min(0), p.max(0); pl, wd, inn = (np.array(q[n], float) for n in ("plan", "wide", "inner")); k = q.get("k", 14.); v0, v1, up = q.get("rise", (0, 1, 0)); W = pl[:, 1].max(); o = (x0 - 30, z0 - 30)
        d = Grid2(sdf(poly_(p), *o, 1., int(x1 - x0 + 60), int(z1 - z0 + 60), 1.), o, 1.); xs = np.arange(x0 - 30, x1 + 30, 1.); zs = np.arange(z0 - 30, z1 + 40, 1.); ea = lambda t, r: gaussian_filter1d(np.interp(t, r[:, 0], r[:, 1]), 2.); px, wz = ea(xs, pl), ea(zs, wd); gx = np.sqrt(1 + np.gradient(px) ** 2)
        f = lambda x, y, z: smax(d(x, z - up * (1 - step(np.abs(y), v0, v1))), smax(np.abs(y) - np.interp(z, zs, wz), (np.abs(y) - np.interp(x, xs, px)) / np.interp(x, xs, gx), 4.), k)
        h = np.array([1.5, 1.1, 1.2]); A = [np.arange(a, b, c) for a, b, c in zip((x0 - 3, inn[:, 1].min() - 4, z0 - 3), (x1 + 3, W + 3, z1 + up + 3), h)]; V, T, _, _ = marching_cubes(np.pad(f(*np.meshgrid(*A, indexing="ij")), 1, constant_values=9.), 0); V = (V - 1) * h + [a[0] for a in A]
        for _ in range(2): a = f(*V.T); g = np.stack([f(*(V + e).T) - f(*(V - e).T) for e in np.eye(3) * .2], 1) / .4; w = a[:, None] * g / np.maximum((g * g).sum(1), .2)[:, None]; V = V - w * np.minimum(1, .6 / np.maximum(np.linalg.norm(w, axis=1)[:, None], 1e-9))
        mk = lambda T: M3(m3.Mesh(V.astype(np.float32), T.astype(np.uint32))); M = mk(T); M = (M if M.volume() > 0 else mk(T[:, ::-1])).simplify(.03)
        return M ^ s.pr(poly_([*inn.tolist(), [inn[-1, 0], W + 9], [inn[0, 0], W + 9]]), "top", -90, 400), f
    def grille(s, q):
        """the plain grille of the short trace: half width, height, slats or bars"""
        z0, z1 = sorted(-y for y in q["y"]); v = max(q.get("panel_v", 0), q["v"]); v2 = max(q.get("panel_v", 0), q.get("v2", q["v"])); n, m = len(q.get("slats") or []), len(q.get("bars") or []); return dict(p=poly_([(0, z0), (v2, z0), (v, z1), (0, z1)]), end="front", mat="grille", sl=f"h{n}" if n else f"v{max(m - 1, 1)}" if m else None)
    def bed(s, B):
        """open load bed or folded top: hollowed out from above"""
        b = s.spec.get("bed")
        if not b: return B
        O = s.spec["outline"]; at = {d["n"]: d for d in O if "n" in d}; f, e = at.get(b.get("from", "glass_base")), at.get(b.get("to", "tail_top"))
        if not f or not e: return B
        w = b["wall"]; x0, x1 = max(f["c"][0], f["e"][0]) + w, e["c"][0] - w; x1 = b.get("end", x1) if not isinstance(b.get("end"), str) else x1; zt = -min(f["e"][1], e["e"][1]); hv = min(s.half(x, zt - 3) for x in np.linspace(x0, x1, 5)) - w; s.bedbox = (x0, x1, hv, zt - b["depth"] / 10); cut = box3(x0, x1, -4, hv, zt - b["depth"] / 10, 999)
        if not s.S.open:                                                # wheel boxes: the arches stay covered inside the bed
            for a in s.spec["arches"]: r = (a["a"] + a["b"]) / 2 + 2.5; cut -= M3.cylinder(90, r, r, 32).rotate((90, 0, 0)).translate((a["axle"][0], a["depth_v"] + 87.5, -a["axle"][1]))
        B = B - cut
        if s.S.open:                                                    # open car: nothing but pillars and header stands behind the windscreen
            a, r = at["cowl"]["e"], at["roof_front"]["e"]; za, zr = -a[1] + 2, -r[1] - 4.5; k = (r[0] - a[0]) / (-r[1] + a[1]); xs = lambda z: a[0] + 11 + (z + a[1]) * k
            zb = max(za, zt + 1); B = B - s.pr(poly_([(xs(zb), zb), (xs(zr), zr), (r[0] + 5, zr), (r[0] + 5, 999), (x0 + 30, 999), (x0 + 30, zb)]), "side", -4, 999, 0)
        return B

    # ------------------------------------------------ paint
    def outer(s, V, T):
        f = s.f(*V.T)[T]; n = K.unit(K.facen(V, T)); g = K.unit(K.grad(s.f, V)[T].sum(1)); d = (n * g).sum(1); return (f.mean(1) > -1.9) & (f.min(1) > -2.6) & (d > .5) if s.low else (f.min(1) > -1.) & (d > .45)
    def paint(s, V, T, body):
        O = s.outer(V, T); C = V[T].mean(1); f = s.f(*C.T); n = K.unit(K.facen(V, T)); m = np.where(O, "paint", "underbody").astype(object); m[(n[:, 2] < -.9) & (C[:, 2] < s.S.floor + 2)] = "underbody"
        sf = s.spec.get("soft")
        if sf: m[O & (C[:, 0] > sf[0]) & (C[:, 0] < sf[1]) & (C[:, 2] > -sf[2])] = "soft"
        if body:
            if s.max: m[~O & (f > -.7) & (C[:, 2] > s.S.floor + 1.5) & (n[:, 2] > -.5)] = "paint"
            if s.spec.get("bed") and hasattr(s, "bedbox"): a, b, h, z = s.bedbox; m[(C[:, 0] > a + .3) & (C[:, 0] < b - .3) & (C[:, 1] < h - .3) & (C[:, 2] > z + .3) & (f < -4)] = "trim"; m[(C[:, 0] > a - .5) & (C[:, 0] < b + .5) & (C[:, 1] < h + .5) & (C[:, 2] > z - .5) & (np.abs(n[:, 2]) < .3) | (np.abs(C[:, 2] - z) < .3) & (C[:, 1] < h + .5) & (C[:, 0] > a) & (C[:, 0] < b)] = "trim"
        for p, z, mt in s.pits: k = ~O & (C[:, 2] > z - .3); k[k] = shapely.contains_xy(p.buffer(.35), C[k][:, 0], C[k][:, 1]); m[k] = mt
        for e, p in s.dark:                                             # the floor of an opening, also of one that lies in the hood or lid
            k = ~O & ((C[:, 0] < 60) if e == "front" else (C[:, 0] > s.xe - 60))
            if not body: k &= (f > -4.) & ((n * K.grad(s.f, C)).sum(1) > -.2)
            k[k] = shapely.contains_xy(p, C[k][:, 1], C[k][:, 2]); m[k] = "grille"
        d = (n * K.unit(K.grad(s.f, C))).sum(1); face = ~O & (f > -4.) & (d > .3)
        if not s.low and face.any():                                    # what shows through the lamp glass beside the cluster: the wall and floor of the lamp's pocket are bright, only the steep rim stays dark
            for q in s.LP:
                k = face & ((C[:, 0] < 75) if q["end"] == "front" else (C[:, 0] > s.xe - 70)); k[k] = shapely.contains_xy(q["p"].buffer(.3), C[k][:, 1], C[k][:, 2])
                if q["s"] is not None: k[k] = shapely.contains_xy(q["s"].buffer(.3), C[k][:, 0], C[k][:, 2])
                m[k] = "reflector" if q["end"] == "front" else q["mat"]
        return m.tolist()

    # ------------------------------------------------ triangles
    def piece(s, d, n, lv):
        """one part with about n triangles (its half): V, T, normals, materials, cut on the centre line"""
        if "loops" in d:
            if s.name not in d: d[s.name] = frame(d["loops"], s.f, s.name, s.t.get("fr", (2.4, .85))); d["ok"] = True
            V, T, N = d[s.name]; return V, T, N, [d["mat"]] * len(T), d["cen"]
        k = "full" + ("L" if s.low else "")
        if k not in d:
            d[k] = K.simple_half(d["M"], lv["tol"] if d["mat"] in ("skin", "body") else .04)
        V, T, cen = d[k]; sk = d["mat"] in ("skin", "body"); f = s.f
        n = int(n) if n else len(T); lean = 1.
        if sk:
            grow = {3: .66, 1: .84, 4: .75, 6: .75, 0: 1.}.get(len(lv["ang"]), .75) if not s.low else {1: .85, 0: 1.}[len(lv["ang"])]
            w = np.where(np.abs(f(*V.T)) < .6, 1., .15 if s.low else .4)
            if s.low:                                                   # the edge of a panel counts most, so that the gaps stay narrow
                on = np.abs(f(*V.T)) < .15; cut = np.abs((K.unit(K.facen(V, T))[:, None] * K.grad(f, V)[T]).sum(2)).max(1) < .6; r = np.zeros(len(V), bool); r[np.unique(T[cut])] = True; w = np.where(on & r, 1., np.where(on, s.wskin, .06))
            kp = lambda p: p[np.abs(f(*p.T)) < (4. if s.low else 1.)]
            m = max(int(n * grow), 24); V, T = K.reduce(V, T, m, cen, w, .25, .6) if s.max else K.best(V, T, m, cen, w, .25, kp, *(((.35, .7), (1.,)) if not s.low else ((.1, .2, .4, .6, .8), (.93, 1.), .15)))
            a = f(*V.T); i = np.where(np.abs(a) < (1.5 if s.low else .6))[0]; q = V[i]
            for _ in range(2): g = np.stack([f(*(q + e).T) - f(*(q - e).T) for e in np.eye(3) * .2], 1) / .4; q = q - f(*q.T)[:, None] * g / np.maximum((g * g).sum(1), .2)[:, None]
            q = V[i] + np.clip(q - V[i], -lv["snap"], lv["snap"]); q[V[i][:, 1] == 0, 1] = 0; z = V[i][:, 2] < s.S.floor + .1; q[z, 2] = V[i][z, 2]; V = V.copy(); V[i] = q; T = K.flip(V, T, f)
            for a in lv["ang"]: V, T = K.split(V, T, f, a, 2., n - len(T)); T = K.flip(V, T, f)
        elif n < len(T) and not (s.low and d["n"].startswith("bumper")):
            for tol in (.12, .2, .3) if s.low else ():
                v, t_, c_ = K.simple_half(d["M"], tol)
                if len(t_) < 4: break
                V, T, cen = v, t_, c_
                if len(T) <= 1.1 * n: break
            if len(T) > 1.1 * n: V, T = K.best(V, T, n, cen, None, .4, lambda p: p, (.1, .2, .35, .6), (.93, 1.), .3) if s.low and d["n"].startswith(("glass", "grille", "rub", "line")) else K.reduce(V, T, n, cen, None, .4, .35)
        if len(T) > 1.5 * n + 20 and not d['n'].startswith('bumper'):                                       # a shape the reduction gives back unchanged: thin it out evenly instead
            for tol in (.1, .2, .4, .7, 1.1, 1.7, 2.5) if sk else (.1, .2, .4, .6, .9, *((1.3, 1.7) if d["n"].startswith("roof_panel") else ())):
                v, t_, c_ = K.simple_half(d["M"], tol)
                if len(t_) < 4: break
                V, T, cen = v, t_, c_
                if len(T) <= 1.25 * n: break
        if cen: V, T = K.unchord(V, T)
        fl = d.get("fld"); N = K.normals(V, T, fl or f, cos=2 if d["crease"] else .7 if fl else .5 if not s.max else .8, near=lv["near"]); m = s.paint(V, T, d["mat"] == "body") if sk else [d["mat"]] * len(T); m = [d["tone"] if q == "paint" else q for q in m] if d.get("tone") else m; r = K.rim_of(T); d["ok"] = r is not None and (not len(r) or bool((V[np.unique(r), 1] == 0).all())) and K.volume(V, T) > 0
        if s.low and d["n"].startswith(("glass_F", "glass_R", "glass_Q")):           # the narrow rim of a flat pane shades like the pane, else it mirrors the sky as a white stripe
            G = K.grad(f, V)[T]; e = np.abs((K.unit(K.facen(V, T))[:, None] * G).sum(2)).max(1) < .5; N[e] = G[e]
        return (V, *s.visible(d, V, T, N, m, sk), cen)
    def visible(s, d, V, T, N, m, sk):
        """only what can be seen from outside: no black inside, no backs of plates; the back faces are drawn black instead"""
        m = np.asarray(m, object); u = K.unit(K.facen(V, T)); z = V[T][:, :, 2].max(1)
        if sk: keep = (m != "underbody") | (u[:, 2] < -.9) & (z < max(s.S.floor + 1, s.t.get("fl") or 0))
        if sk and s.t.get("cut"):                                       # the faces left where the lower edge was cut to the drawing close the car from below
            C = V[T].mean(1); e = unary_union([poly_(q).boundary for q in s.t["cut"]]); keep |= (m == "underbody") & (shapely.distance(e, shapely.points(C[:, 0], C[:, 2])) < .8)
        elif d.get("fld") or d["crease"] or d["n"].startswith("handle"): keep = np.ones(len(T), bool)
        else: keep = (u * K.grad(s.f, V[T].mean(1))).sum(1) > -.5
        if keep.sum() < 2: keep[:] = True
        return T[keep], N[keep], m[keep].tolist()
    CAP = dict(cover=20, cluster=22, reflector=14, light=14, reverse=10, seal=0, glass_mirror=12, glass_windscreen=100, glass_rear=70, glass=20, slats=0, frame=0, grille=22, cowl=26, rub=14, flare=30, roof=30, handle=12, mirror=20, housing=34, bumper=70, plate=8)
    def budget(s, d, lv, name):
        """most triangles (one half) for a part that is not painted skin"""
        if d.get("nt"): return d["nt"][name]
        if d.get("solid"): return None
        if d.get("disc") and name in ("medium", "high"): return 30 if name == "medium" else 46      # an even polygon needs all its corners
        n = d["n"]; k = n if n.startswith(("glass_windscreen", "glass_rear", "glass_mirror")) else n.split("_")[0]; k = k.rstrip("_"); c = s.CAP.get(k, 20)
        if name == "medium": return c or 12
        if name == "high" and n.startswith(("light_tail", "cluster_R", "cover_R")): return 44         # wraps round the corner: with fewer the inside pokes through
        if name == "high": return (int(c * (1.9 if k in ("cover", "cluster", "light", "reverse", "housing", "mirror", "bumper") else 1.4)) or 20)
        big_ = {"glass_windscreen": 200, "glass_rear": 160, "glass": 90, "seal": 170, "housing": 330, "mirror": 110, "glass_mirror": 60, "bumper": 700, "cover": 170, "cluster": 150, "reflector": 130, "light": 150, "slats": 260, "frame": 170, "cowl": 130, "handle": 110, "rub": 60, "ring": 60, "grille": 100, "roof": 260, "flare": 260}.get(k, 90)
        big_ *= 2.6 if d.get("long") else 1; return big_ * 1.6 if name == "max" else int(big_ * .62)

    def level(s, name, extra=None):
        lv = dict(LEVELS[name], total=s.t["med_total"]) if name == "medium" and s.t.get("med_total") else LEVELS[name]; s.max = name == "max"; s.name = name; s.wskin = .3; extra = extra or []; tot = sum(len(p.F) for p in extra); lim = .3 * lv["total"]
        for p in extra if tot > lim else []:                           # truck bodies and racks: fewer triangles at the lower levels
            if len(p.F) > 40 and len(set(p.mat)) == 1:
                v, i = np.unique(np.round(p.V / 10, 3), axis=0, return_inverse=True); v, f = K.reduce(v, i.reshape(-1)[np.asarray(p.F)], max(24, len(p.F) * lim / tot), False, None, .12, .4)
                if len(f) < len(p.F): p.V, p.F, p.mat = v * 10, f, [p.mat[0]] * len(f)
        nw = 2 * len(s.spec["arches"]) + sum(2 for a in s.spec.get("axles", [])); wh = s.wheels(lv, name, 4 / max(nw, 4)); fixed = sum(len(p.F) for p in wh) + sum(len(p.F) for p in extra)
        small = [d for d in s.P if d["mat"] not in ("skin", "body")]; skin = [d for d in s.P if d["mat"] in ("skin", "body")]; R = {}
        if fixed > .55 * lv["total"]: fixed = min(fixed, .7 * lv["total"])
        for d in small: R[d["n"]] = s.piece(d, s.budget(d, lv, name), lv)
        used = 2 * sum(len(r[1]) for r in R.values()); room = (lv["total"] - fixed - used) / 2
        if room < .3 * lv["total"] / 2:                                 # too much spent on small parts
            q = max((lv["total"] - fixed) * .62 / max(used, 1), .3); keep = lambda d: d.get("solid") and (d.get("whole") or len(R[d["n"]][1]) <= 60); kept = 2 * sum(len(R[d["n"]][1]) for d in small if keep(d)); q = max(((lv["total"] - fixed) * .62 - kept) / max(used - kept, 1), .3); R = {d["n"]: R[d["n"]] if keep(d) else s.piece(d, max(6, len(R[d["n"]][1]) * (1. if not s.low and d["n"].startswith("glass_") else q)), lv) for d in small}; room = (lv["total"] - fixed - 2 * sum(len(r[1]) for r in R.values())) / 2
        room = max(room, .22 * lv["total"] / 2); w = {}
        G = dict(body=.53, hood=.06, hatch=.11, trunk=.08, door_F=.16, door_R=.14) if s.low else dict(body=.62, hood=.05, hatch=.09, trunk=.06, door_F=.13, door_R=.12)
        for d in skin: s.piece_full(d, lv); w[d["n"]] = G.get(d["n"].replace("upper_", ""), .1) * (.6 if any(q["n"] == "upper_" + d["n"] for q in skin) else ((1.4 if s.low else 2.) if d["tone"] == "bumper" else .8 if s.low else .5) if d.get("tone") else 1.)
        tot = sum(w.values()); share = {n: room * v / tot for n, v in w.items()}
        for d in skin: q = d.get("q", {}).get(name, .8); R[d["n"]] = s.piece(d, share[d["n"]] / q, lv)
        ask = {"body": share["body"] / .8}
        for _ in range(3):                                              # the body takes up what is over or missing
            now = 2 * sum(len(r[1]) for r in R.values()) + fixed; miss = (lv["total"] - now) / 2
            if abs(miss) < .01 * lv["total"]: break
            b = next(d for d in skin if d["n"] == "body"); n0 = len(R["body"][1]); ask["body"] = max(ask["body"] * (n0 + miss) / max(n0, 1), .4 * ask["body"]); R["body"] = s.piece(b, ask["body"], lv)
        sum_ = lambda: 2 * sum(len(r[1]) for r in R.values()) + sum(len(p.F) for p in wh) + sum(len(p.F) for p in extra)
        if sum_() > 1.03 * lv["total"]:                                 # still over: part by part, biggest first; the step that comes nearest is kept
            best = (sum_() - lv["total"], dict(R))
            for _ in range(3):
                for d in sorted(s.P, key=lambda d: -len(R[d["n"]][1])):
                    n0 = len(R[d["n"]][1]); q = lv["total"] / sum_()
                    if n0 < 17 or q > .99 or d.get("solid") and n0 <= 60: continue
                    r = s.piece(d, max(12, n0 * max(q, .75) / (.86 if d in skin else 1.)), lv)
                    if not 0 < len(r[1]) < n0: continue
                    R[d["n"]] = r; e = abs(sum_() - lv["total"])
                    if e < best[0]: best = (e, dict(R))
            R = best[1]
        now = 2 * sum(len(r[1]) for r in R.values()) + fixed
        if not s.low and now < .955 * lv["total"]:                      # room left: finer curves on hood, doors and lid, then the body
            k = (lv["total"] - now) / 2; fine = dict(lv, ang=(*lv["ang"], 4, 3, 2.2, 1.6))
            for d in sorted(skin, key=lambda d: d["n"] == "body"):
                n0 = len(R[d["n"]][1]); r = s.piece(d, (n0 + k * (.12 if d["n"] != "body" else 1.)) / .8, fine); k -= len(r[1]) - n0; R[d["n"]] = r
        return s.parts(R) + s.screens() + wh + extra
    def screens(s):
        """one upright plate on the centre line behind each pair of wheel arches: without it one looks through both arches to the other side"""
        if s.S.cab or s.spec.get("axles"): return []
        V, T = [], []
        for i, a in enumerate(s.spec["arches"]):
            ap = (s.t.get("ap") or {}).get(str(i))                      # a traced arch may reach higher than the round one
            if any(Polygon(q).buffer(0).contains(Point(a["axle"][0], -a["axle"][1] + a["b"])) for q in s.t.get("cut") or []): continue      # no body here
            x, z = a["axle"][0], -a["axle"][1]; r_ = max(a["a"], a["b"]) + 6; x0, x1 = max(x - r_, 16), min(x + r_, s.xe - 22); z0, z1 = max(s.S.floor + 1, s.t.get("scz") or 0), max([z + a["b"], *(q[1] for q in ap or [])]) + 1; k = len(V)
            cut = [Polygon(q).buffer(0) for q in s.t.get("cut") or []]                                    # the plate stays out of what is cut off below the bumpers
            while x0 < x - .7 * a["a"] and any(q.contains(Point(x0, z0)) for q in cut): x0 += 1
            while x1 > x + .7 * a["a"] and any(q.contains(Point(x1, z0)) for q in cut): x1 -= 1
            V += [(x0, 0, z0), (x1, 0, z0), (x1, 0, z1), (x0, 0, z1)]; T += [(k, k + 1, k + 2), (k, k + 2, k + 3)]
        if len(V) == 8 and V[0][0] < V[4][0]:                            # both plates meet under the cabin: otherwise the door gaps of the other side show as light lines in the arches
            xm = (V[1][0] + V[4][0]) / 2
            for j, x in ((1, xm), (2, xm), (4, xm), (7, xm)): V[j] = (x, *V[j][1:])
        if len(V) == 8:                                                  # and one across the car: from a front arch one looks out at the rear arch on the other side
            x = (V[0][0] + V[1][0] + V[4][0] + V[5][0]) / 4; y, z0, z1 = s.half(x, V[0][2] + 6) - 6, V[0][2], max(V[2][2], V[6][2]); k = len(V)
            V += [(x, -y, z0), (x, y, z0), (x, y, z1), (x, -y, z1)]; T += [(k, k + 1, k + 2), (k, k + 2, k + 3)]
        V = s.mm(np.array(V, float)); T = np.array(T); p = Part("inner_screen", V, T, ["underbody"] * len(T), tuple(V.mean(0)), "body"); p.N = np.repeat(K.unit(K.facen(V, T))[:, None], 3, 1); p.ok = True; return [p]
    def piece_full(s, d, lv):
        k = "full" + ("L" if s.low else "")
        if k not in d: d[k] = K.simple_half(d["M"], lv["tol"])

    # ------------------------------------------------ parts in the GLB frame
    def mm(s, V): return np.c_[(s.x0 - V[:, 0]) * 10, V[:, 1] * 10, V[:, 2] * 10]
    def parts(s, R):
        out = []; info = {d["n"]: d for d in s.P}
        def mk(n, V, T, N, m, par, d):
            V = s.mm(V + [0, d.get("at_v", 0), 0]); p = Part(n, V, T, list(m), tuple(V.mean(0)), par); p.N = N; p.ok = d["ok"]; out.append(p)
            if d.get("light"): p.extras = light_info(n, V, None)
            if d.get("kind") == "plate": p.extras = dict(kind="plate", end=d["end"], width=round(float(np.ptp(V[:, 1])) / 1000, 3), height=round(float(np.ptp(V[:, 2])) / 1000, 3))
        solo = {n for n, r in R.items() if r[4]}
        for n, (V, T, N, m, cen) in R.items():
            u_, i_ = np.unique(T, return_inverse=True); V, T = V[u_], i_.reshape(-1, 3); d = info[n]; n1 = N * [-1, 1, 1]; par = d.get("parent")
            if cen:
                k = len(V); VV = np.vstack([V, V * [1, -1, 1]]); i = np.arange(k); mir = np.where(V[:, 1] == 0, i, i + k); TT = np.vstack([T[:, ::-1], mir[T]]); NN = np.concatenate([n1[:, ::-1], n1 * [1, -1, 1]]); c = V[T][:, :, 1] == 0
                for A, w in ((NN[:len(T)], c[:, ::-1]), (NN[len(T):], c)): A[w, 1] = 0; A[w] = K.unit(A[w])
                u, iv = np.unique(TT, return_inverse=True); mk(n.rstrip("_"), VV[u], iv.reshape(-1, 3), NN, m + m, par if par in solo or par is None else None, d)
            else:
                q = lambda x: par if par is None or par in solo else par + x
                d.get("one") == "R" or mk(n + "L", V, T[:, ::-1], n1[:, ::-1], m, q("L"), d); d.get("one") == "L" or mk(n + "R", V * [1, -1, 1], T, n1 * [1, -1, 1], m, q("R"), d)
        if s.t.get("twin"):
            for p in out: p.name = {"hatchL": "hatch_L", "hatchR": "hatch_R"}.get(p.name, p.name); p.parent = {"hatchL": "hatch_L", "hatchR": "hatch_R"}.get(p.parent, p.parent)
            if s.t.get("twv"): s.shift_twin(out, *s.t["twv"])
        names = {p.name for p in out}
        for p in out:
            V = p.V; sg = 1 if V[:, 1].mean() > 0 else -1; p.parent = p.parent if p.parent in names else "body" if p.name != "body" and p.parent else None
            if p.name.startswith("door_"): k = V[:, 0] > V[:, 0].max() - 60; p.pivot = (V[:, 0].max(), sg * np.abs(V[k, 1]).max(), V[:, 2].min() + 200); p.extras = dict(kind="door", hinge_axis=[0, 1, 0], open_angle=-65 if sg > 0 else 65)
            if p.name == "hood": p.pivot = (V[:, 0].min(), 0, V[V[:, 0] < V[:, 0].min() + 30][:, 2].max()); p.extras = dict(kind="hood", hinge_axis=[1, 0, 0], open_angle=-50)
            if p.name in ("hatch", "trunk"): p.pivot = (V[V[:, 2] > V[:, 2].max() - 15][:, 0].max(), 0, V[:, 2].max()); p.extras = dict(kind=p.name, hinge_axis=[1, 0, 0], open_angle=75 if p.name == "hatch" else 70)
            if p.name == "hatch" and s.t.get("sh"): k = V[:, 1] * s.t["sh"] > np.abs(V[:, 1]).max() - 30; p.pivot = (V[k][:, 0].min(), s.t["sh"] * np.abs(V[:, 1]).max(), V[:, 2].mean()); p.extras = dict(kind="door", hinge_axis=[0, 1, 0], open_angle=-95 * s.t["sh"])      # a back door hinged at the side
            if p.name in ("hatch_L", "hatch_R"): k = np.abs(V[:, 1]) > np.abs(V[:, 1]).max() - 30; p.pivot = (V[k][:, 0].min(), sg * np.abs(V[:, 1]).max(), V[:, 2].mean()); p.extras = dict(kind="door", hinge_axis=[0, 1, 0], open_angle=-95 * sg)
            if p.name == "tailgate": p.pivot = (V[:, 0].min(), 0, V[:, 2].min()); p.extras = dict(kind="tailgate", hinge_axis=[1, 0, 0], open_angle=-90)
            if p.name == "body": p.pivot = (0, 0, 0)
            if p.name.startswith("mirror_"): p.pivot = (V[:, 0].mean(), sg * np.abs(V[:, 1]).min(), V[:, 2].mean()); p.extras = dict(kind="mirror", hinge_axis=[0, 1, 0])
        return out
    def shift_twin(s, out, to, edge):
        """two tail doors of unequal width: the parting line moves from the centre to `to` cm (plus: the car's left); from `edge` cm outwards nothing moves"""
        to, edge = to * 10, edge * 10; own = [p for p in out if p.name.startswith(("hatch_", "glass_rear", "frame_rear")) or (p.parent or "").startswith("hatch_") and p.name.startswith(("line_", "frame", "glass", "seal"))]
        R = np.vstack([p.V for p in own if p.name.startswith("hatch_")]); R = R[R[:, 0] < R[:, 0].min() + 150]; y, z = np.abs(R[:, 1]) / 1000, R[:, 2] / 1000; hull = lambda y, z: np.stack([np.ones_like(y), y ** 2, y ** 4, y ** 6], -1)
        c = np.linalg.lstsq(np.hstack([hull(y, z), z[:, None], z[:, None] ** 2, z[:, None] ** 3]), R[:, 0], rcond=None)[0][:4]      # how the tail curves across
        for p in own:
            left = p.name.endswith("L") or (not p.name.endswith("R") and p.V[:, 1].mean() > 0); y = p.V[:, 1].copy(); w = np.where(np.abs(y) < edge, to + y * ((edge - to) if left else (edge + to)) / edge, y)
            p.V[:, 0] += (hull(np.abs(w) / 1000, 0) - hull(np.abs(y) / 1000, 0)) @ c; p.V[:, 1] = w; p.pivot = tuple(p.V.mean(0))
    def wheels(s, lv, name, k):
        w = s.spec["wheel"]; out = []; todo = [(a["end"], a["axle"][0], w["track_v"][0 if a["end"] == "F" else 1], w["radius"], w["rim"], w["width"], w.get("spokes", 0), a["end"] == "F", int(a["end"] == "R" and len(s.spec["arches"]) == 2 and bool(s.t.get("dual")))) for a in s.spec["arches"]] + [(a["n"], a["x"], a["v"], a["r"], a["rim"], a["w"], a.get("k", 0), a.get("steer"), a.get("dual")) for a in s.spec.get("axles", [])]; made = {}
        for n, x, v, r, rim, wd, sp, st, dual in todo:
            key = (r, rim, wd, sp, dual)
            if key not in made:
                tot = None if name == "max" and k > .9 else int(lv["wheel"] * k) if lv["wheel"] else 0; made[key] = wheel(r, rim, wd, min(sp or 0, 14), lv["seg"] if name != "medium" or len(todo) < 4 and not s.t.get("wh_seg") else s.t.get("wh_seg", 12), tot, s.t.get("wh_w"), s.t.get("wh_s"), s.t.get("wh_e") if name in ("max", "ultra") else None, s.t.get("wh_b"), s.t.get("wh_d"))
                if dual and name != "max":                                        # behind the outer wheel only the tread and the inner wall of the second tyre are seen
                    V, T, N, m = made[key]; n_ = lv["seg"]; a = np.arange(n_) / n_ * 2 * np.pi; ring = lambda k, y: np.c_[k * r * np.sin(a), np.full(n_, y), k * r * np.cos(a)]; y0, y1 = -wd / 2 - 3 - wd, -wd / 2 - 3; Q = np.vstack([ring(1, y1), ring(1, y0), ring(.45, y0)]); i = np.arange(n_); j = (i + 1) % n_
                    U = np.vstack([np.c_[i, j, i + n_], np.c_[j, j + n_, i + n_], np.c_[i + n_, j + n_, i + 2 * n_], np.c_[j + n_, j + 2 * n_, i + 2 * n_]]); R_ = np.c_[np.sin(a), 0 * a, np.cos(a)]; M_ = np.vstack([R_, R_, 0 * R_ - [0, 1, 0]]); M2 = M_[U].copy(); M2[2 * n_:] = [0, -1, 0]
                    if (np.cross(Q[U[0, 1]] - Q[U[0, 0]], Q[U[0, 2]] - Q[U[0, 0]]) * M2[0, 0]).sum() < 0: U = U[:, ::-1]; M2 = M2[:, ::-1]
                    made[key] = np.vstack([V, Q]), np.vstack([T, U + len(V)]), np.concatenate([N, M2]), list(m) + [m[int(np.argmax(np.hypot(V[T][:, :, 0], V[T][:, :, 2]).max(1)))]] * len(U)
                elif dual: V, T, N, m = made[key]; made[key] = np.vstack([V, V - [0, wd + 3, 0]]), np.vstack([T, T + len(V)]), np.concatenate([N, N]), m + m
            V, T, N, m = made[key]
            for sg, sd in ((1, "L"), (-1, "R")):
                hub = np.array([(s.x0 - x) * 10, sg * v * 10, r * 10]); VV = V * [-10, 10 * sg, 10] + hub; NN = N * [-1, sg, 1]; TT = T[:, ::-1] if sg > 0 else T; NN = NN[:, ::-1] if sg > 0 else NN
                p = Part(f"wheel_{n}{sd}", VV, TT, list(m), tuple(hub), None, dict(kind="wheel", radius=round(r / 100, 4), width=round(wd / 100, 4), spin_axis=[1, 0, 0], steer_axis=[0, 1, 0] if st else None, suspension_axis=[0, 1, 0], suspension_travel=[-.08, .06])); p.N = NN; out.append(p)
        return out


STD = re.compile(r"^(body|hood$|hatch|trunk|door_[FR][LR]|glass|light_(head|tail|turn_[FR]|fog|turn_side)|cover_|cluster_|reflector|wheel_|mirror_|plate_|bumper_|rub_strip|handle_|trim_|bed|grille|cell)")
def coarse(spec):
    """truck blocks for the lower levels: roller shutters with few slats, turned bodies with few sides"""
    spec = {**spec, "tubes": [{**q, "seg": min(q.get("seg", 6), 5)} for q in spec.get("tubes", [])]}; kit = []
    for q in spec.get("kit", []):
        q = dict(q)
        if "sh" in q: m = isinstance(q["sh"][0], list); q["sh"] = [[*k[:4], 2] for k in (q["sh"] if m else [q["sh"]])]
        if "sr" in q: q["sr"] = [*q["sr"][:4], 2]
        if "a" in q: q["seg"] = min(q.get("seg", 12), 8)
        kit.append(q)
    return {**spec, "kit": kit} if kit else spec


def extras(spec, S):
    """racks, spoilers, bars, truck bodies: the blocks of the older builder"""
    kinds = ("roof_rail", "tubes", "extrusions", "boxes", "kit", "hood_vent", "hood_vents")
    if not any(spec.get(k) for k in kinds): return []
    from ..cage import build
    kit = {q.get("n") for q in spec.get("kit", [])}; kitl = tuple(f"{a}_{q['n']}_" for q in spec.get("kit", []) if "at" in q for a in ("cluster", "cover")); own = {q.get("name") for k in ("tubes", "extrusions", "boxes") for q in spec.get(k, [])}
    out = []; spec = {**spec, "axles": []}
    try: ps = build(spec)
    except Exception:                                                   # only the blocks are needed here
        bare = {k: [] if isinstance(q, list) else q for k, q in spec.items() if k not in ("hood", "hatch")} | {k: spec[k] for k in ("outline", "arches", "body_width_by_height", "plan_half_width", "crease", *kinds) if k in spec}
        try: ps = build(bare)
        except Exception:                                               # a bonnet much narrower than the cab: a body of even width will do to hang the blocks on
            W = max(q[1] for q in spec["plan_half_width"]); ps = build(bare | dict(plan_half_width=[[q[0], W] for q in spec["plan_half_width"]]))
    for p in ps:
        b = p.name[:-2] if p.name[-2:] in ("_L", "_R") else p.name
        if b.startswith('seat'): p.mat = ['soft'] * len(p.F)
        if b in kit or p.name in kit or b in own or p.name in own or p.name.startswith(kitl) or not STD.match(p.name) or (kitl and p.name.startswith("light_") and spec.get("axles")): out.append(p)
    return out


def finish(parts, extra_names=()):
    """drops duplicates and checks that every part is closed"""
    bad = []; seen = set(); out = []
    for p in sorted(parts, key=lambda p: p.name != "body"):
        if p.name in seen: p.name += "_x"
        seen.add(p.name); out.append(p)
        if hasattr(p, "ok"): bad += [] if p.ok else [p.name]
        elif not p.name.startswith("wheel"): c = check(p); bad += [] if c["closed"] and c["outward"] else [p.name]
    names = {p.name for p in out}
    for p in out:
        if p.parent and p.parent not in names: p.parent = None
    on = attach([(p.name, p.V, p.F, p.parent) for p in out])
    for p in out: p.parent = on.get(p.name, p.parent)
    return out, bad


def build(t, g, levels=("max", "ultra", "high", "medium")):
    """level -> (parts, names of parts that are not closed); also the paint of the car"""
    out = {}; ex = None
    fine_dv = any(q.get("lod") == "max" for q in t.get("dv") or []); lean = {**t, "dv": [q for q in t.get("dv") or [] if q.get("lod") != "max"]} if fine_dv else t      # folds only MAX has the triangles for
    for pair, low in ((("max",), False), (("ultra",), False), (("high", "medium"), True)) if fine_dv else ((("max", "ultra"), False), (("high", "medium"), True)):
        todo = [l for l in pair if l in levels]
        if not todo: continue
        tv = t if "max" in pair else lean
        if low and any(q.get("lod") == "hi" for q in tv.get("dv") or []): tv = {**tv, "dv": [q for q in tv["dv"] if q.get("lod") != "hi"]}      # 'hi': MAX and ULTRA only
        v = Vehicle(tv, g, low)
        ex = extras(coarse(v.spec) if low else v.spec, v.S)
        fine = tuple(q["n"] for q in t.get("tu") or [] if q.get("lod") == "high") or ("-",); finest = tuple(q["n"] for q in t.get("tu") or [] if q.get("lod") == "hi") or ("-",); plain = tuple(q["n"] for q in t.get("tu") or [] if q.get("lod") == "low") or ("-",)      # plain: simple copies for MEDIUM only
        for l in todo:
            v.carve(LEVELS[l]["outl"]); out[l] = finish(v.level(l, [Part(p.name, p.V, p.F, p.mat, p.pivot, p.parent, dict(p.extras or {})) for p in ex if (l == "medium" if p.name.startswith(plain) else not (l == "medium" and p.name.startswith(fine) or low and p.name.startswith(finest)))]))
    return out, v.spec.get("paint")

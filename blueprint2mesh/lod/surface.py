"""The true surface of a vehicle: one smooth function made from the measured drawing and its trace.

cm; x back from the nose, y half width, z up. Surface.f(x, y, z) is roughly the distance to the skin, negative inside."""
from __future__ import annotations
import numpy as np, shapely
from scipy.ndimage import gaussian_filter, gaussian_filter1d, map_coordinates, spline_filter
from scipy.sparse import diags
from scipy.sparse.linalg import spsolve
from shapely.geometry import Polygon
from ..measure import straighten, measure, bulge
from ..trace import build_spec, tidy


def step(x, a, b): t = np.clip((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t)
def smax(a, b, k): h = np.maximum(k - np.abs(a - b), 0) / k; return np.maximum(a, b) + h * h * k / 4


def resample(p, h=1.0):
    p = np.asarray(p, float); d = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]; keep = np.r_[True, np.diff(d) > 1e-6]; p, d = p[keep], d[keep]
    n = max(int(round(d[-1] / h)), 2); s = np.linspace(0, d[-1], n + 1); return np.c_[np.interp(s, d, p[:, 0]), np.interp(s, d, p[:, 1])]


def fair(p, lam=60., corner=32., span=6, h=1.0, marks=None, long=None, soft=14.):
    """An even curve through noisy points, open. Bends sharper than `corner` degrees within `span` cm stay bends, rounded over about 2 cm; with `marks`
    only near those points. `long` = (first, last mark, stiffness): between these marks the line is a long panel and is made much more even."""
    p = resample(p, h); n = len(p); k = int(span / h)
    if n < 2 * k + 3: return p
    q = gaussian_filter1d(p, 1.2, axis=0, mode="nearest"); a = q[k:-k] - q[:-2 * k]; b = q[2 * k:] - q[k:-k]
    ang = np.zeros(n); ang[k:-k] = np.degrees(np.abs(np.arctan2(a[:, 0] * b[:, 1] - a[:, 1] * b[:, 0], (a * b).sum(1)))); pen = np.full(n - 2, float(lam)); at = lambda m: int(np.linalg.norm(p - m, axis=1).argmin())
    if long is not None: i, j = at(long[0]), at(long[1]); r = np.arange(1, n - 1); pen = np.where((r > i) & (r < j), long[2], pen)
    near = np.ones(n, bool) if marks is None else np.min([np.linalg.norm(p - m, axis=1) for m in marks], axis=0) < 10
    for i in np.where((ang > corner) & near)[0]:
        if ang[i] >= ang[max(i - k, 0):i + k + 1].max() - 1e-9: r = np.abs(np.arange(1, n - 1) - i); pen = np.minimum(pen, .5 + pen * np.clip((r - 2) / soft, 0, 1) ** 3)
    D = diags([np.ones(n - 2), -2 * np.ones(n - 2), np.ones(n - 2)], [0, 1, 2], shape=(n - 2, n)); w = np.ones(n); w[[0, -1]] = 1e4
    A = (diags(w) + D.T @ diags(pen) @ D).tocsc(); return np.c_[spsolve(A, w * p[:, 0]), spsolve(A, w * p[:, 1])]


class Grid2:
    """A smooth function on a 2D grid, cubic lookup."""
    def __init__(s, v, o, h): s.c = spline_filter(v.astype(float), 3).astype(np.float32); s.o, s.h, s.n = o, h, v.shape
    def __call__(s, a, b): return map_coordinates(s.c, [np.clip((a - s.o[0]) / s.h, 0, s.n[0] - 1), np.clip((b - s.o[1]) / s.h, 0, s.n[1] - 1)], order=3, prefilter=False, mode="nearest")


def sdf(poly, ox, oy, h, nx, ny, blur=.7):
    g = np.stack(np.meshgrid(ox + h * np.arange(nx), oy + h * np.arange(ny), indexing="ij"), -1).reshape(-1, 2); p = shapely.points(g); shapely.prepare(poly)
    d = shapely.distance(p, poly.exterior) * np.where(shapely.contains(poly, p), -1, 1); d = d.reshape(nx, ny); return gaussian_filter(d, blur / h, mode="nearest") if blur else d


def big(q): return max(getattr(q, "geoms", [q]), key=lambda k: k.area)


class Surface:
    def __init__(s, t, g, simple=False):
        s.t = t; s.spec = S = build_spec(t, g); s.simple = simple; t = tidy(t); st = s.st = straighten(g, t); m = s.m = measure(st, t)
        for x0, z0, x1, z1 in t.get('top', []): k = (m['xs'] >= x0) & (m['xs'] <= x1); m['top'] = np.where(k, np.interp(m['xs'], [x0, x1], [z0, z1]), m['top'])
        for key, line in (('nz', 'nose'), ('tz', 'tail')):                # traced end lines count here too, without handles and plates
            if t.get(key): p = np.array(sorted([z, x] for x, z in t[key]), float); zs = m['zs']; m[line] = np.where((zs >= p[0, 0]) & (zs <= p[-1, 0]), np.interp(zs, p[:, 0], p[:, 1]), m[line])
        s.L, s.H, s.W, s.floor = t["L"], st["H"], m["W"], -S["floor"]; L, H, W = s.L, s.H, s.W; s.cab = t.get("cab")
        O = S["outline"]; s.names = {d["n"]: i for i, d in enumerate(O) if "n" in d}; C = np.array([d["c"] for d in O], float) * [1, -1]; E = np.array([d["e"] for d in O], float) * [1, -1]; s.C, s.E = C, E
        # ---- centre line: the drawn outline where it agrees with the traced one, evened out
        s.centre = s._centre(C); low = lambda p: np.vstack([p[:1] - [0, 14], p, p[-1:] - [0, 14]]); c = low(s.centre); s.Pc = big(Polygon(c).buffer(0))
        e = fair(E, 60., 18., 6, long=(E[s.names['hood_front']], E[s.names['tail_top']], t.get('lame', 1500.))); s.Pe = big(Polygon(low(e)).buffer(0)); s.edge = e
        h = 1.; s.g0 = (-24., -6.); nx, nz = int(L + 60), int(H + 34)
        s.dc = Grid2(sdf(s.Pc, *s.g0, h, nx, nz), s.g0, h); s.de = Grid2(sdf(s.Pe, *s.g0, h, nx, nz, 1.), s.g0, h)
        # ---- widths
        zw, w = m["zw"].astype(float), m["w"].astype(float); w = np.minimum(w, W); belt = s.belt = t["E"][1][1]; ztop = t.get("wt") or min(q[1] for q in t["E"][2:4]) - 5
        k = zw <= max(ztop, belt + 12); z_, w_ = zw[k], w[k]; j = z_ > z_[-1] - 18; sl = np.polyfit(z_[j], w_[j], 1)[0]; zz = np.arange(-6, H + 40, 1.); ww = np.interp(zz, z_, w_); up = zz > z_[-1]; ww[up] = w_[-1] + min(sl, -.12) * (zz[up] - z_[-1]); ww[zz < z_[0]] = w_[0]
        c = fair(np.c_[zz, np.maximum(ww, 8)], 500. if not t.get("raw") else 20., 22., 7); s.wz = c; s.sz = lambda z: W - np.interp(z, c[:, 0], c[:, 1])
        s.plan = s._plan(); xs = np.arange(-24, L + 40, 1.); pl = np.interp(xs, m["xs"], m["plan"]); pl = fair(np.c_[xs, pl], 200., 40., 8); s.pw = lambda x: np.interp(x, pl[:, 0], pl[:, 1])
        P = s.plan; gx, gy = int(L + 60), int(W + 30); d = sdf(P, -24, 0, 1., gx, gy, 0.); ax, ay = np.gradient(gaussian_filter(d, 4)); n = np.hypot(ax, ay) + 1e-6
        s.p0 = Grid2(gaussian_filter(d, .8), (-24., 0.), 1.); s.ws = Grid2(gaussian_filter(step(ay / n, .15, .8), 3), (-24., 0.), 1.)
        # ---- the crease the greenhouse stands on follows the window line
        cr = t.get("cr"); gl = [min(q[1] for q in w) for w in t.get("g", [])]; xsill = []
        for w in t.get("g", []):
            q = np.array(w, float); lo = q[q[:, 1] < q[:, 1].min() + 9]; xsill += lo.tolist()
        q = np.array(sorted(xsill)) if len(xsill) > 1 else np.array([[0, belt], [L, belt]]); a = np.clip(np.polyfit(q[:, 0], q[:, 1], 1)[0], -.03, .06) if np.ptp(q[:, 0]) > 40 else 0.; a = t.get("shf", a); xm = q[:, 0].mean(); s.shift = lambda x: a * np.clip(x - xm, -150, 170)
        s.kr = t.get("kr", 5.); s.kn = t.get("kn", 4.); s.pow = t.get("cp", 2.4); s.arches = S["arches"]
        E_, C_ = s.t["E"], t["C"]; s.open = None
        if t.get("bed") and E_[3][0] - E_[2][0] < 30 and not t.get("g"):
            i, j = s.names["cowl"], s.names["roof_front"]; s.open = ((E[i][0] - C[i][0], E[i][1] + 2), (E[j][0] - C[j][0], E[j][1])); s.odz = max(C[j][1] - E[j][1], 0) * .7
        s.box = (-4., L + 5., min(s.floor, 40) - 4, H + 5)

    def _centre(s, C):
        """nose bottom -> nose -> hood -> roof -> tail -> rear bottom"""
        t, m, L = s.t, s.m, s.L; i, j = s.names["hood_front"], s.names["tail_top"]; ref = resample(C, 1.); a0 = np.linalg.norm(ref - C[i], axis=1).argmin(); a1 = np.linalg.norm(ref - C[j], axis=1).argmin()
        xs, top, zs, nose, tail = m["xs"].astype(float), m["top"], m["zs"].astype(float), m["nose"], m["tail"]; q = ref.copy(); lim = t.get('lim', 2.6)
        if not s.cab:
            k = np.arange(len(q)); mid = (k > a0) & (k < a1); z = np.interp(q[:, 0], xs, top); steep = np.abs(np.gradient(q[:, 1])) > .8; ok = mid & ~steep & (np.abs(z - q[:, 1]) < lim); q[ok, 1] = z[ok]
            for line, sel in ((nose, k <= a0), (tail, (k >= a1))):
                x = np.interp(q[:, 1], zs, line); ok = sel & (np.abs(x - q[:, 0]) < lim) & (np.abs(np.gradient(ref[:, 1])) > .5) & (q[:, 1] > .3 * s.H * 0 + s.floor + 6); q[ok, 0] = x[ok]
        if t.get('ct'):                                                 # stepped nose or tail: the centre line is the traced lines themselves, end to end
            tp = [r[:2] for r in t['top']] + [t['top'][-1][2:]]; p = np.array(t['nl'] + t['nz'][::-1][1:] + tp[1:] + t['tz'][1:] + t['tl'][::-1][1:], float); q = resample(p, 1.)
            a0 = np.linalg.norm(q - C[i], axis=1).argmin(); a1 = np.linalg.norm(q - C[j], axis=1).argmin()
        mk = [C[v] for n, v in s.names.items()]; return fair(q, t.get('lam', 110.), 18., 6, marks=mk + [q[k_] for k_ in range(len(q)) if k_ < a0 or k_ > a1][::3], long=(C[i], C[j], t.get('lamr', 9000.)), soft=t.get('crn', 14.))

    def _plan(s):
        """outline from above; the ends come from the top view when there is one"""
        t, m, L, W = s.t, s.m, s.L, s.W
        if t.get('pp'): q = fair(np.array(t['pp'], float), 12., 50., 6); q[:, 1] = np.maximum(q[:, 1], 0); return big(Polygon(np.vstack([q, q[::-1] * [1, -1]])).buffer(0))      # plan outline as traced
        xs = m["xs"].astype(float); p = m["plan"].astype(float).copy(); pm = p.max()
        O = s.spec["outline"]; i = s.names; f = (O[i["nose_bottom"]:i["hood_front"]]); r = O[i["tail_top"] + 1:]
        bf = float(np.median([d["e"][0] - d["c"][0] for d in f])) if f else 12.; br = float(np.median([d["c"][0] - d["e"][0] for d in r])) if r else 10.; ends = {}
        if "top" in s.st and not t.get("p") and not s.cab:
            q = s.st["top"][1] > 127; k = np.clip(xs * 2 + 20, 0, q.shape[1] - 1).astype(int); c = q.shape[0] // 2; col = q[:, k]
            a = (~col[c:]).argmax(0) / 2; b = (~col[:c][::-1]).argmax(0) / 2; raw = np.where((a > 0) & (b > 0), np.minimum(a, b), np.maximum(a, b)); raw = raw * W / max(np.percentile(raw, 92), 1)
            for n, sl, sg in (("f", slice(0, 60), 1), ("r", slice(None, -61, -1), -1)):
                v = raw[sl].copy(); v = np.maximum.accumulate(np.minimum(v, W)); tgt = p[sl]
                if v[25] > .72 * W and v[2] > .15 * W and v[45] > .85 * W: ends[n] = bulge(np.arange(len(v), dtype=float), v)
        pts = [(0., 0.)]
        def side(e, back, bw):
            x = np.arange(60.)
            if e in ends: v = ends[e]
            else:
                w1 = p[::-1][:60] if back else p[:60]; u = np.clip(x / max(bw * 1.25, 6), 0, 1); v = np.maximum(w1, w1[int(min(bw, 50))] * 1) * (1 - (1 - u) ** 2.6) ** (1 / 2.6)
            return v
        a, b = side("f", 0, bf), side("r", 1, br); full = p.copy(); n = min(60, len(full) // 3); full[:n] = np.minimum(np.where(np.arange(n) < n - 12, a[:n], np.maximum(a[:n], 0) * .5 + full[:n] * .5), pm); full[-n:] = np.minimum(np.where(np.arange(n) < n - 12, b[:n], b[:n] * .5 + full[::-1][:n] * .5), pm)[::-1]
        full = np.maximum(full, 0); mid = slice(n, -n); y = full
        poly = np.vstack([[0, 0], np.c_[xs, y], [xs[-1], 0]]); q = fair(poly, 40., 50., 6); q[:, 1] = np.maximum(q[:, 1], 0); return big(Polygon(np.vstack([q, q[::-1] * [1, -1]])).buffer(0))

    def arch_dist(s, x, z):
        """distance to the traced arch openings in the side view, from a table"""
        if not hasattr(s, '_ad'):
            import shapely
            gx, gz = np.meshgrid(np.arange(-10, s.L + 11.), np.arange(-10, 140.), indexing='ij'); s._ad = np.min([shapely.distance(Polygon(p).buffer(0), shapely.points(gx, gz)) for p in s.t['ap'].values()], axis=0)
        x, z = np.broadcast_arrays(np.asarray(x, float), np.asarray(z, float)); return map_coordinates(s._ad, [x.ravel() + 10, z.ravel() + 10], order=1, mode='nearest').reshape(x.shape)
    def half(s, x, z): return s.pw(x) - s.sz(z - s.shift(x) * step(z, .45 * s.belt, .8 * s.belt))

    def f(s, x, y, z):
        y = np.abs(y); zz = z - s.shift(x) * step(z, .45 * s.belt, .8 * s.belt); sd = s.sz(zz); hw = np.maximum(s.pw(x) - sd, 12.); u = np.clip(y / hw, 0, 1.12) ** (s.pow if not s.t.get('cpf') else s.t['cpf'][0] + (s.pow - s.t['cpf'][0]) * step(x, *s.t['cpf'][1:]))
        a = s.dc(x, z); prof = a + (s.de(x, z) - a) * u
        if s.open:                                                      # a bare windscreen frame is too thin to blend two outlines: the centre outline is moved to the edge instead
            (x0, z0), (x1, z1) = s.open; q = np.clip((z - z0) / (z1 - z0), 0, 1); m = u; hi = s.dc(x - (x0 + (x1 - x0) * q) * m, z + s.odz * m); w = step(z, z0 - 4, z0 + 8); prof = prof * (1 - w) + hi * w
        for q in s.t.get('dv', []):                                     # shallow recesses with soft edges in the hood ('top': x0, x1, half width) or the tail ('rear': z0, z1, half width)
            if q.get('lod') == 'hi' and s.simple: continue
            if 'wing' in q: w_ = np.interp(x, *zip(*q['wing'])); e = max(q.get('e', 2.), 5. if s.simple else 0); prof = prof + (s.de(x, z) - prof) * step(y, w_ - e, w_) * (1 - step(x, q['wing'][-1][0], q['wing'][-1][0] + 4)); continue     # wings lying lower than the hood: outside this line, [[x, half width], ..], the skin follows its edge
            a0, a1, h = q['b']; k = x if q.get('v', 'top') == 'top' else z; h = (np.interp(k, *zip(*h)) if isinstance(h[0], (list, tuple)) else np.interp(k, [a0, a1], h)) if isinstance(h, list) else h; e = max(q.get('e', 2.5), 5. if s.simple else 0); m = step(k, a0, a0 + e) * (1 - step(k, a1 - q.get('ee', e), a1)) * (1 - step(y, h - e, h)); m = m * (z > .5 * s.belt) * (x < .5 * s.L) if q.get('v', 'top') == 'top' else m * (x > .7 * s.L); prof = prof + q.get('d', 1.) * m
        off = 0 * sd if s.t.get('ts') else sd * s.ws(x, y)
        if s.t.get('fla') and s.t.get('ap'):                             # flared arches: the skin steps out by the first number round the traced openings, flat up to the second, gone at the third
            a_, b_, c_ = s.t['fla']; off = off - a_ * (1 - step(s.arch_dist(x, z), b_, c_)) * step(z, s.floor + 1, s.floor + 9)
        for i, q in enumerate(s.arches):
            if str(i) in (s.t.get('ap') or {}): continue                # an arch in a shape of its own has no round lip
            r = np.hypot(x - q["axle"][0], z + q["axle"][1]); b = q["b"]; lip = max(q["flare"], 0) * .5
            if lip: off = off - (0 if s.simple else lip) * (1 - step(r, b + 2.2, b + 5.)) * step(z, 14, 30) - (.8 if s.simple else .5) * lip * (1 - step(r, b + 4, b + 17)) * step(z, 30, 46)
        for q in s.t.get('fo', []):                                     # a fold pressed into the side: above the drawn line the panel steps in by d and comes back out over h
            p = q['l']; k = z - np.interp(x, [a for a, _ in p], [b for _, b in p]); on = step(x, p[0][0], p[0][0] + 8) * (1 - step(x, p[-1][0] - q.get('t', 4.), p[-1][0]))
            off = off + q.get('d', .9) * step(k, 0, q.get('w', 1.6)) * (1 - step(k, q.get('w', 1.6) + 1, q.get('h', 16.))) * on
        for q in [] if s.simple else s.t.get('ds', []):                 # a field pressed into the side panel: b = x0, x1, z0, z1, depth d, width e of its sloping edge
            x0, x1, z0, z1 = q['b']; e = q.get('e', 3.); off = off + q.get('d', 1.) * step(x, x0, x0 + e) * (1 - step(x, x1 - e, x1)) * step(z, z0, z0 + e) * (1 - step(z, z1 - e, z1))
        for x0, x1, p in s.t.get('tp', []):                             # the lower body draws in towards the end of the car: from x0 (nothing) to x1 (all), inset by height
            off = off + np.interp(z, [a for a, _ in p], [b for _, b in p]) * (step(x, x0, x1) if x1 > x0 else 1 - step(x, x1, x0))
        side = s.p0(x, y + sd if s.t.get('ts') else y) + off            # ts: the outline from above slides inwards with height, so that upright corners lean in with the sides
        return smax(side, prof, s.kn + (s.kr - s.kn) * step(z, .8 * s.belt, s.belt + 15))

"""Short trace (centimetres, see traces/README.md) + measured silhouettes -> full landmark spec for cage.py."""
from __future__ import annotations
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import unary_union
from .autotrace import json_safe
from .measure import bulge, measure, med, simplify, straighten


def _items(q, end, mat, tag):
    if isinstance(q, dict):
        d = dict(end=end, shape="poly", points=[[v, -z] for v, z in q["p"]], y=[-max(z for _, z in q["p"]), -min(z for _, z in q["p"])], v=[0, 0])
    elif len(q) == 3: d = dict(end=end, shape="round", center=[q[0], -q[1]], r=q[2], y=[-q[1] - q[2], -q[1] + q[2]], v=[0, 0])
    elif len(q) == 4: d = dict(end=end, v=[q[0], q[1]], y=[-q[2], -q[3]])
    elif len(q) == 5: d = dict(end=end, v=[q[0], q[0]], y=[-q[1], -q[2]], wrap=[q[3], q[4]])
    else: d = dict(end=end, v=[q[0], q[1]], inner_y=[-q[2], -q[3]], y=[-q[4], -q[5]], wrap=[q[6], q[7]], **(dict(wrap_y=[-q[8], -q[9]]) if len(q) > 8 else {}))
    return dict(d, mat=mat, tag=tag)


def lamp_area(lamps, end):
    """The lamps of one end as one area in the front or rear view (v, y)."""
    out = []
    for q in lamps:
        if q["end"] != end: continue
        if q.get("shape") == "round": out.append(Point(q["center"]).buffer(q["r"]))
        elif q.get("shape") == "poly": out.append(Polygon(q["points"]).buffer(0))
        elif q.get("contour") and len(q["contour"]) > 2: out.append(Polygon([*q["contour"], (q["v"][0], q["y"][0]), (q["v"][0], q["y"][1])]).convex_hull)
    return unary_union(out)


def nudged(t: dict, d: float) -> dict:
    """The same car with its lamp and grille outlines moved up by d cm."""
    if not d: return t
    up = lambda ps: [[v, z + d] for v, z in ps]; q = dict(t)
    for k in ("Hp", "Rp", "Tp", "Hs", "Rs", "Ts", "Fs"):
        if q.get(k): q[k] = up(q[k])
    if q.get("Fp"): q["Fp"] = [up(o) for o in q["Fp"]]
    for k in ("Go", "Ro"):
        if q.get(k): q[k] = [{**o, "p": up(o["p"])} for o in q[k]]
    return q


def with_turn(t: dict) -> dict:
    """Give the outer end of the head lamp to the turn signal, for cars where the drawn one is too small to survive or was not drawn."""
    q = dict(t); P = q.get("Hp")
    if P:
        a, b = min(z for _, z in P), max(z for _, z in P); lim = round(a + .24 * (b - a), 1); q["ht"] = ["below", lim]
        q["Hr"] = [[v, max(z, lim + .8 * r), .8 * r] for v, z, r in (c for c in q.get("Hr", []) if len(c) < 4)]
    elif q.get("H") and len(q["H"][0]) == 3: h = q["H"][0]; q["T"] = [[h[0] - 4, h[0] + 4, h[1] - h[2] - 2, h[1] - h[2] - 6]]
    return q


def build_closed(t: dict, g):
    s, ps = _build_closed(t, g); names = {p.name for p in ps}
    if "light_head_L" in names and not any(n.startswith("light_turn_F") for n in names):
        s2, p2 = _build_closed(with_turn(t), g)
        from .cage import check
        if any(p.name.startswith("light_turn_F") for p in p2) and all(check(p)["closed"] for p in p2): return s2, p2
    return s, ps


def _build_closed(t: dict, g):
    """Spec and parts. A few plan stations can land so close to a panel edge that the sheet tears there; a slightly coarser plan outline or outlines moved by a few millimetres avoid that."""
    from .cage import build, check
    best = err = None
    for tol, d in ((t.get("pt", .6), 0), (1.0, 0), (.6, .7), (.6, -.7), (1.4, 0), (1.0, .5), (.8, 0), (1.9, 0), (.4, 0), (1.0, -1.0), (1.4, 1.0), (.6, -2.2), (1.0, -3.5)):
        try: s = build_spec({**nudged(t, d), "pt": tol}, g); ps = build(s)
        except Exception as e: err = err or e; continue
        bad = sum(not (check(p)["closed"] and check(p)["outward"]) for p in ps)
        if best is None or bad < best[0]: best = (bad, s, ps)
        if not bad: break
    if best is None: raise err
    return best[1], best[2]


def tidy(t: dict) -> dict:
    """Keep the side windows below the edge of the roof and the head lamps below the edge of the hood: a pane or lens that touches the edge bends it."""
    q = dict(t); E = t["E"]; xs, zs = [p[0] for p in E], [p[1] for p in E]
    if not t.get("noT"):
        lim = lambda x: float(np.interp(x, xs, zs)) - 2.2
        q["g"] = [[[x, round(min(z, max(lim(x), E[1][1] + 6)), 1)] if E[1][0] < x < E[-2][0] else [x, z] for x, z in w] for w in t.get("g", [])]
        if t.get("Hp") and not t.get("Hs"): q["Hp"] = [[v, min(z, E[0][1] - 2)] for v, z in t["Hp"]]
    return q


def _lamp_side(points, ring, corner, top, arches, front, want=None):
    """The part of a lamp drawn in the side view that lies behind the body corner: ([upper, lower] height at the corner, outline from the lower to the upper point)."""
    big = lambda q: max(getattr(q, "geoms", [q]), key=lambda k: k.area)
    room = ring.difference(top.buffer(1.6)); lim = -max(p[1] for p in corner.coords), -min(p[1] for p in corner.coords)
    for a in arches: c = a["axle"]; room = room.difference(Point(c).buffer(a["b"] + a["flare"] + 1.5, 24))
    q = big(Polygon([(x, -z) for x, z in points]).buffer(0).intersection(room))
    if q.is_empty or q.area < 8: return None
    if want:                                                          # as tall at the corner as in the front or rear view: fill the wedge between the corner and a slanted front edge
        x0, y0, x1, y1 = q.bounds; rows = [q]
        for y in np.arange(max(want[0] - 1.5, y0 + .1), min(want[1] + 1.5, y1), 1.):
            r = q.intersection(LineString([(x0 - 1, y + .5), (x1 + 1, y + .5)])); c = corner.intersection(LineString([(-99, y + .5), (9999, y + .5)]))
            if r.is_empty or c.is_empty: continue
            a, b = (c.bounds[0] - 1, r.bounds[0] + .2) if front else (r.bounds[2] - .2, c.bounds[2] + 1)
            if -1 < b - a < 16: rows.append(Polygon([(a, y - .02), (b, y - .02), (b, y + 1.02), (a, y + 1.02)]))
        q = big(unary_union(rows).buffer(3).buffer(-3).simplify(.7).intersection(room))
    if q.distance(corner) > .05 or q.intersection(corner.buffer(.05)).bounds[3] - q.intersection(corner.buffer(.05)).bounds[1] < 3:     # the lamp ends just behind the corner: lead it up to it
        x0, y0, x1, y1 = q.bounds; e = q.intersection(Polygon([(x0 - 1, -999), (x0 + 3.5, -999), (x0 + 3.5, 0), (x0 - 1, 0)] if front else [(x1 - 3.5, -999), (x1 + 1, -999), (x1 + 1, 0), (x1 - 3.5, 0)])).bounds
        ya, yb = max(e[1], -lim[1] + 2), e[3]
        if yb - ya < 4: m = max((ya + yb) / 2, -lim[1] + 4); ya, yb = m - 2, m + 2
        q = big(unary_union([q, Polygon([(x0 - 60, ya), (x0 + 3, ya), (x0 + 3, yb), (x0 - 60, yb)] if front else [(x1 - 3, ya), (x1 + 60, ya), (x1 + 60, yb), (x1 - 3, yb)])]).buffer(.05).intersection(ring))
    p = [tuple(k) for k in list(q.exterior.coords)[:-1]]; on = [corner.distance(Point(k)) < .06 for k in p]
    if sum(on) < 2: return None
    ys = [k[1] for k, i in zip(p, on) if i]; ya, yb = min(ys), max(ys); n = len(p)
    ib = next(i for i in range(n) if on[i] and p[i][1] == yb); best = []
    for sg in (1, -1):                                                # walk from the lower point round the back to the upper one
        w = []; i = ib + sg
        while not (on[i % n] and p[i % n][1] == ya) and len(w) < n: w.append(p[i % n]); i += sg
        w = [k for k in w if corner.distance(Point(k)) > 1.2]
        if len(w) > 1 and Polygon([corner.interpolate(corner.project(Point(p[ib]))).coords[0], *w]).buffer(0).area >= (Polygon([p[ib], *best]).buffer(0).area if len(best) > 1 else -1): best = w
    if len(best) < 2: return None
    path = [best[0]]
    for k in best[1:]:
        if np.hypot(k[0] - path[-1][0], k[1] - path[-1][1]) > 1.2: path.append(k)
    return [ya, yb], [list(k) for k in path]


def build_spec(t: dict, g) -> dict:
    t = tidy(t)
    st = straighten(g, t); m = measure(st, t); L, H, W = t["L"], st["H"], m["W"]
    xs, top = m["xs"].astype(float), m["top"]
    if t.get("top"):                                                  # corrections of the roof line, e.g. to leave out a roof rack
        for x0, z0, x1, z1 in t["top"]:
            k = (xs >= x0) & (xs <= x1); top[k] = np.interp(xs[k], [x0, x1], [z0, z1])
    if t.get("chk"):                                                  # frames, aerials and dimension lines in the roof line: keep to the traced points
        cx = [q[0] if isinstance(q, list) else q for q in t["C"]]; ref = np.interp(xs, cx, [z for _, z in t["E"]]); d = top - ref; k = (xs >= cx[0]) & (xs <= cx[-1])
        ex = [x for x, _ in t["E"]]; edge = np.interp(xs, ex, [z for _, z in t["E"]]) - .6 * np.maximum(ex[0] - xs, 0) - .6 * np.maximum(xs - ex[-1], 0)      # the drawn line may run as low as the side edge at the same place
        bad = k & ((top < np.minimum(ref, edge) - 4) | (d > 15)); good = k & ~bad; fill = np.full(len(xs), 3.)
        if good.sum() > 8: fill = np.clip(np.interp(xs, xs[good], d[good]), 1, 7)
        top[bad] = (ref + fill)[bad]
        if t.get("sm"):                                               # a roof line too broken to follow: an even curve over the traced points
            q = np.clip((xs - cx[2]) / max(cx[3] - cx[2], 1), 0, 1); top[k] = (ref + 2.5 + 14 * q * (1 - q))[k]
    T = lambda x: float(np.interp(x, xs, top))
    wh = [tuple(w) for w in t.get("wh", st["wheels"])]; axles, x_mid = wh, (wh[0][0] + wh[-1][0]) / 2; cab = t.get("cab")
    if cab:                                                           # a truck: the shell ends behind the cab, everything else comes from K
        k = xs <= cab; xs, top, m["plan"] = xs[k], top[k], m["plan"][k]; m["xs"] = xs; m["tail"] = np.full_like(m["tail"], cab); wh = wh[:1]
    (x1, r1), (x2, r2) = wh[0], wh[-1]
    floor = t.get("f", round(.68 * r1)); sill = t.get("s", floor + 1.6)
    ar = t.get("ar", [r1 + 4.5, r2 + 4.5]); ar = ar if isinstance(ar, list) else [ar, ar]; fl = t.get("fl", 1.6)
    ab = lambda a: a if isinstance(a, list) else [a - (.0 if fl < 2 else 1), a]
    arches = [dict(axle=[x, -r], a=ab(a)[0], b=ab(a)[1], flare=fl, depth_v=0, end=e) for (x, r), a, e in ((wh[0], ar[0], "F"), (wh[-1], ar[1], "R"))]
    if cab: arches = arches[:1]
    ar = [ab(a)[0] * (1 - min(max(floor - r, 0) / ab(a)[1], .9) ** 2) ** .5 for a, r in zip(ar, (r1, r2))]      # half opening at the floor
    if len(wh) > 2: arches.insert(1, dict(arches[1], axle=[wh[1][0], -wh[1][1]], end="M"))
    # ---- outline: E = where the side turns into hood, glass and roof; C = centre line
    E, Cz = [np.array(p, float) for p in t["E"]], [q[1] if isinstance(q, list) else None for q in t["C"]]; C = [q[0] if isinstance(q, list) else q for q in t["C"]]; sedan = len(E) == 6
    if not t.get("noT") and not t.get("soft") and C[3] - C[2] > 40:   # a roof has no dents: noise and shut lines in the drawn line do not count
        k = (xs >= C[2]) & (xs <= C[3]); top[k] = np.minimum(bulge(xs[k], med(top[k], 9)), top[k] + 12)
    if not t.get("noT"):                                              # the edge of the roof lies below its crown
        for i in (2, 3): E[i][1] = min(E[i][1], max((T(E[i][0]) if Cz[i] is None else Cz[i]) - 3.5, E[1][1] + 8))
        if not cab and not t.get("soft"):                             # the centre of the roof ends where the drawn line is still as high as its edge
            while Cz[2] is None and T(C[2]) < E[2][1] and C[2] < E[2][0] - 1: C[2] += 1
            while Cz[3] is None and T(C[3]) < E[3][1] + .5 and C[3] > E[3][0] + 1: C[3] -= 1
    if t.get("Hs") and not cab and not t.get("eh"):                                       # the edge of the hood runs over the top of the lamp drawn in the side view
        for _ in range(2):
            q = [(x, z + 2.4 - np.interp(x, [E[0][0], E[1][0]], [E[0][1], E[1][1]]), (x - E[0][0]) / (E[1][0] - E[0][0])) for x, z in t["Hs"] if E[0][0] - 4 < x < E[1][0]]; q = [k for k in q if k[1] > 0]
            if not q: break
            x, up_, f_ = max(q, key=lambda k: k[1]); f_ = min(max(f_, 0), .9)
            for i, g_ in ((0, 1 - f_), (1, f_)): E[i][1] = max(E[i][1], min(E[i][1] + up_ * g_ / (f_ ** 2 + (1 - f_) ** 2), T(E[i][0]) - 1.2))
    names = ["hood_front", "cowl", "roof_front", "roof_rear"] + (["glass_base"] if sedan else []) + ["tail_top"]
    pl = m["plan"]; pm = pl.max()
    if not cab and len(wh) > 1:                                       # a badly measured top view must not leave the wheels outside the body
        a, b, r = wh[0][0], wh[-1][0], wh[0][1]; pl = m["plan"] = np.maximum(pl, pm * np.interp(xs, [xs[0], a - r, a, b, b + r, xs[-1]], [.7, .92, .945, .945, .92, .7]))
    bow = lambda s: next((i for i in range(5, 60) if s[i] >= t.get("bk", .86) * pm), 25)
    bf, br = t.get("bow", [bow(pl), bow(pl[::-1])])
    zs, nose, tail = m["zs"].astype(float), m["nose"], m["tail"]
    def wraps(keys):
        out = []
        for k in keys:
            for q in t.get(k, []):
                if not isinstance(q, dict) and len(q) in (5, 8, 10): out += {5: q[1:3], 8: q[4:6], 10: q[8:10]}[len(q)]
        return sorted({float(z) for z in out})
    def face(line, zt, back):
        """Stations on the nose or tail from height zt down to the floor."""
        k = (zs <= zt - 2) & (zs >= floor + 2); z, x = zs[k], line[k].copy()
        near = z < .30 * H                                            # tyres and spoilers under the floor do not count
        x = np.maximum.accumulate(x[::-1])[::-1] * 0 + x
        p = simplify(np.c_[z, x], .9 if len(z) > 20 else .6); out = [p[0], p[-1]]
        lv = sorted({*p[:, 0].round(1), *np.linspace(z[0], z[-1], 5).round(1)}); keep = [lv[0]]
        for q in lv[1:]:
            if q - keep[-1] > 3.2: keep.append(q)
        sill_ = sill; fix = [z for z in wraps(("R", "RT", "RR") if back else ("H", "T", "FG")) if sill + 2.2 < z < zt - 1]
        keep = sorted([sill, *fix] + [q for q in keep if q > sill + 2.2 and all(abs(q - z) > 2.2 for z in fix)])
        return [(q, float(np.interp(q, zs, line))) for q in keep[::-1]]
    if not t.get("noT"):                                              # below the bumpers the body slopes in gently; exhausts, dimension lines and gaps do not count
        low = int(np.searchsorted(zs, .34 * H))
        for line, sg, key in ((nose, 1, "nz"), (tail, -1, "tz")):
            if t.get(key) or cab: continue
            far = (line[low:low + int(.2 * H)] * sg).min()
            for i in range(low - 1, -1, -1): line[i] = sg * np.clip(sg * line[i], max(far - 1, sg * line[i + 1] - .15), sg * line[i + 1] + .6)
    if t.get("nz"): p = np.array(sorted([z, x] for x, z in t["nz"]), float); k = (zs >= p[0, 0]) & (zs <= p[-1, 0]); nose[k] = np.interp(zs[k], p[:, 0], p[:, 1]); k = zs < p[0, 0]; nose[k] = p[0, 1] + .4 * (p[0, 0] - zs[k])
    if t.get("tz"): p = np.array(sorted([z, x] for x, z in t["tz"]), float); k = (zs >= p[0, 0]) & (zs <= p[-1, 0]); tail[k] = np.interp(zs[k], p[:, 0], p[:, 1]); k = zs < p[0, 0]; tail[k] = p[0, 1] - .4 * (p[0, 0] - zs[k])
    if "bow" not in t:                                                # the corner of nose and tail meets the traced edge of hood and lid
        bf = float(np.clip(E[0][0] - np.interp(E[0][1] - 4, zs, nose), 7, bf)); br = float(np.clip(np.interp(E[-1][1] - 4, zs, tail) - E[-1][0], 6, br))
    if not t.get("noT") and not cab and Cz[0] is None:                # the side end of the hood edge lies behind the nose line, never ahead of it
        E[0][0] = max(E[0][0], min(float(np.interp(E[0][1], zs, nose)) + 5, E[1][0] - 30, x1 - 20))
    skin = {}
    for key, line, sg in (("BF", nose, 1), ("BR", tail, -1)):          # the body runs straight behind a separate bumper
        skin[key] = line.copy()
        if t.get(key):
            a, b = t[key][:2]; k = (zs >= b - 1.5) & (zs <= a + 1.5); hi, lo = np.interp([a + 3, b - 3], zs, line); out = (np.min if sg > 0 else np.max)(line[k]) + sg * 2.5
            v = np.interp(zs[k], [b - 1.5, a + 1.5], [lo, hi]); line[k] = np.maximum(v, out) if sg > 0 else np.minimum(v, out)
            if "lip" in t: j = zs < b - 1.5; line[j] = np.maximum(line[j], out) if sg > 0 else np.minimum(line[j], out)      # the body below stays behind the bumper
    o = []; add = lambda e, c, n=None: o.append({"e": [round(e[0], 2), round(-e[1], 2)], "c": [round(c[0], 2), round(-c[1], 2)], **({"n": n} if n else {})})
    lim_f = x1 - ar[0] - fl - 2.5; lim_r = x2 + ar[1] + fl + 2.5
    over = lambda z, i: 2.2 * np.maximum(np.asarray(z, float) - (r1 + arches[0]["b"] if i else r2 + arches[-1]["b"]) - 5, 0)      # above the wheel arch the corner may lie further back
    k = zs < E[0][1] + 4; nose[k] = np.minimum(nose[k], lim_f - 6 + over(zs[k], 1)); k = zs < E[-1][1] + 4; tail[k] = np.maximum(tail[k], lim_r + 6 - over(zs[k], 0))
    F = face(nose, min(E[0][1], T(C[0]) if Cz[0] is None else Cz[0]) , False)[::-1]
    fold = False
    if not cab and Cz[0] is None and (not t.get("noT") and E[0][0] > 45 or "lip" in t):      # no fold where a long, flat nose line runs on under the front edge of the hood
        hf = max(C[0], min(float(np.interp(T(C[0]), zs, nose)), E[0][0] - 1.5)); fold = F[-1][1] > hf - .8; F = [(z, min(x, hf - .8 - .25 * max(E[0][1] - z, 0))) if z > .55 * E[0][1] else (z, x) for z, x in F]
    ff = F[0]; add((min(ff[1] + bf + 2, lim_f), floor), (ff[1] + 2, floor), "nose_bottom")
    for i, (z, x) in enumerate(F): add((min(x + bf, lim_f + float(over(z, 1)), max(E[0][0] - .5 - .25 * (E[0][1] - z), x + 1) if fold else max(E[0][0] - .5, x + 1) if t.get("Hs") else 999), z), (x, z), "grille_top" if i == len(F) - 1 else "grille_bottom" if i == 1 else None)
    steps = {"cowl": 4, "roof_front": 3, "roof_rear": 6, "glass_base": 3, "tail_top": 3 if sedan else 4}
    prev = None
    for k, n in enumerate(names):
        e, c = E[k], np.array([C[k], T(C[k]) if Cz[k] is None else Cz[k]])
        if n == "tail_top" and c[1] < e[1] - 1: c = np.array([float(np.interp(e[1] + 1.5, zs, tail)), e[1] + 1.5])
        if n == "tail_top" and "lip" in t and Cz[k] is None and not cab:      # the edge of the lid stands at most this far behind the tail below it
            c[0] = min(c[0], max(float(np.interp(c[1] - 4, zs, tail)) + t["lip"], e[0] + 2))
        if n == "hood_front" and c[1] < e[1] - 3: c = np.array([float(np.interp(e[1] + 1, zs, nose)), e[1] + 1.])
        if n == "hood_front" and Cz[k] is None and not cab:           # the front edge of the hood lies on the drawn nose line, not over it
            c[0] = max(c[0], min(float(np.interp(c[1], zs, nose)), e[0] - 1.5))
        steep = prev is not None and n in ("tail_top", "roof_front") and abs(e[1] - prev[0][1]) > 1.7 * abs(e[0] - prev[0][0])
        if steep:                                                     # an upright windscreen or tail: follow the outline by height, not by length
            (e0, c0) = prev; line = tail if n == "tail_top" else nose; X = lambda z: float(np.interp(z, zs, line)); q = max(2, int(abs(e[1] - e0[1]) // 14))
            if n == "tail_top": c = np.array([X(e[1] + 1.5), e[1] + 1.5])
            for i in range(1, q):
                f = i / q; z = c0[1] + f * (c[1] - c0[1]); xl = c0[0] + f * (c[0] - c0[0]); d = float(np.clip(X(z) - xl, -9, 9))
                add((e0[0] + f * (e[0] - e0[0]) + .8 * d, e0[1] + f * (e[1] - e0[1])), (xl + d, z), None)
        elif prev is not None:
            (e0, c0) = prev; q = min(steps[n], max(int(np.hypot(*(c - c0)) // 7), 2 if n == 'cowl' and not t.get('nohood') else 1))
            for i in range(1, q):
                f = i / q; cx = c0[0] + f * (c[0] - c0[0]); zc = c0[1] + f * (c[1] - c0[1]); dz = 0 if Cz[k] is not None else T(cx) - zc
                ex = e0[0] + f * (e[0] - e0[0]); ez = e0[1] + f * (e[1] - e0[1]); ez = ez if t.get("er") else ez + dz * (.9 if n != "roof_front" else .8) if t.get("noT") or cab or t.get("soft") and n != "tail_top" else min(ez + dz * (.9 if n != "roof_front" else .8), max(T(ex) - (2.5 if n == "roof_rear" else .8), ez - 4))
                if n == "roof_rear" and t.get("em"): ez = float(np.interp(ex, *zip(e0, *t["em"], e)))      # edge of the roof with traced points between front and rear
                add((ex, ez), (cx, zc + dz), "hood_rear" if n == "cowl" and i == q - 1 else None)
        add(e, c, n); prev = (e, c)
    if "lip" in t and prev is not None:                               # the tail starts right under the edge of the lid
        c = prev[1]; k = (zs > c[1] - 14) & (zs < c[1] + 1); tail[k] = np.maximum(tail[k], c[0] - t["lip"] - .25 * (c[1] - zs[k]))
    R = face(tail, min(E[-1][1], T(C[-1])), True)
    lz = t.get("lz", None)
    if lz: R = [q for q in R if abs(q[0] - lz) > 2.5] + [(lz, float(np.interp(lz, zs, tail)))]; R.sort(key=lambda q: -q[0])
    low = min(range(len(R)), key=lambda i: abs(R[i][0] - (lz or .42 * H)))
    low = max(low, 1)
    for i, (z, x) in enumerate(R): add((max(x - br, lim_r - (float(over(z, 0)) if t.get("ov") else 0)), z), (x, z), "tail_ridge" if i == 0 else "tail_bottom" if i == low else None)
    add((max(R[-1][1] - br - 2, lim_r), floor), (R[-1][1] - 2, floor), "rear_bottom")
    for key, b, lim in (("nl", bf, lim_f), ("tl", -br, lim_r)):        # what lies below the bumper as traced in the side view, from the floor upwards
        if t.get(key):
            q = t[key]; fr = key == "nl"; keep = [d for d in o if not ((d["c"][0] < x1) if fr else (d["c"][0] > x2) and o.index(d) > len(o) / 2) or -d["c"][1] > q[-1][1] + 1.5]; o, rest = [], keep
            for x, z in q: add(((min if fr else max)(x + b, lim), z), (x, z))
            o[0]["n"] = "nose_bottom" if fr else "rear_bottom"; new = o; b_ = "grille_bottom" if fr else "tail_bottom"; new[-1].update({} if any(d.get("n") == b_ for d in rest) else {"n": b_}); o = new + rest if fr else rest + new[::-1]
    P = {d["n"]: d for d in o if "n" in d}; mid = (x1 + x2) / 2
    if "grille_bottom" not in P: raise ValueError("the nose is too low: check E, C and nz")
    def clear(q):
        """A lamp that runs round the corner has to end behind the corner."""
        if q.get("wrap") and not q.get("side"):
            y = q.get("wrap_y", q["y"]); names_ = [d.get("n") for d in o]; o_ = o[:names_.index("hood_front")] if q["end"] == "front" else o[names_.index("tail_top") + 1:]      # only the nose or tail itself, not the side line above it
            xs_ = [d["e"][0] for d in o_ if y[0] - 3 < d["e"][1] < y[1] + 3]
            if xs_: q["wrap"] = [max(k, max(xs_) + 3) if q["end"] == "front" else min(k, min(xs_) - 3) for k in q["wrap"]]
        return q
    ring = Polygon([d["e"] for d in o]).buffer(0)
    # ---- widths
    w = simplify(np.c_[m["zw"], m["w"]], .55); w = w[(w[:, 0] >= floor - 3)]
    width = [[-float(z), float(v)] for z, v in w[::-1]]; width.append([-float(floor) + 1, width[-1][1]])
    p = simplify(np.c_[xs, pl], t.get("pt", .6)); plan = [[float(a), float(b)] for a, b in p]
    depth_v = W - t.get("tw", 21) - 7
    for a in arches: a["depth_v"] = depth_v
    # ---- side: glass, doors, grid
    frame = ring.buffer(-t.get("tm", 1.5) - 1.3, join_style="mitre"); glass = []
    for q in t.get("g", []):                                          # keep panes and their trim clear of the roof edge
        q = Polygon([(x, -z) for x, z in q]).intersection(frame); q = max(getattr(q, "geoms", [q]), key=lambda k: k.area).simplify(.5)
        glass.append({"outline": [list(k) for k in list(q.exterior.coords)[:-1]]})
    holes = [Point(a["axle"]).buffer(1, 24) for a in arches]
    from shapely.affinity import scale as sc
    holes = [sc(h, a["b"] + fl + 1.2, a["b"] + fl + 1.2) for h, a in zip(holes, arches)]
    d, doors = t.get("d", []), []; pair = lambda q: q if isinstance(q, list) else [q, q]
    belt = max([min(z for _, z in q) for q in t.get("g", [])[:1]] or [E[1][1]])
    room = ring.buffer(-1.6)
    for k in range(len(d) - 1):
        (a0, a1), (b0, b1) = pair(d[k]), pair(d[k + 1]); a0, a1, b0, b1 = a0 + .4, a1 + .4, b0 - .4, b1 - .4; zb = t.get("dz", sill + 1.5)
        mine = [Polygon(q["outline"]) for q in glass]; mine = [q for q in mine if min(a0, a1) - 6 < q.centroid.x < max(b0, b1) + 4]
        body = Polygon([(a0, -belt), (b0, -belt), (b0, -belt * .9), (b1, -zb), (a1, -zb), (a0, -belt * .85)])
        head = [unary_union([q.buffer(3.2, join_style="mitre", mitre_limit=1.5) for q in mine]).convex_hull] if mine else []
        cut = unary_union([body, *head]).buffer(1.5, join_style="mitre").buffer(-1.5, join_style="mitre")
        lim = Polygon([(a0 if k else a0 - 40, -999), (b0 if k + 2 < len(d) else b0 + 40, -999), (b0 if k + 2 < len(d) else b0 + 40, -belt), (b0, -belt), (b1, 0), (a1, 0), (a0, -belt), (a0 if k else a0 - 40, -belt)]) if False else None
        if k: cut = cut.difference(doors[-1][1].buffer(.8))
        for h in holes: cut = cut.difference(h)
        cut = cut.intersection(room)
        cut = max(getattr(cut, "geoms", [cut]), key=lambda q: q.area).simplify(.35)
        doors.append((t.get("dn", ["door_F", "door_R", None])[k], cut))
    doors = [q for q in doors if q[0]]
    grid = []
    x_a, x_b = ring.bounds[0] - 1, ring.bounds[2] + 1
    for y, _ in width[1:-1]: grid.append([[x_a, y], [x_b, y]])
    for x, _ in plan:
        if ring.bounds[0] + 4 < x < ring.bounds[2] - 4: grid.append([[x, -H], [x, -floor - 1.5]])
    lens = {"H": ("front", "headlight_lens", "light_head"), "T": ("front", "indicator_lens", "light_turn_F"), "R": ("rear", "taillight_lens", "light_tail"),
            "RT": ("rear", "indicator_lens", "light_turn_R"), "RR": ("rear", "reverse_lens", "light_tail"), "FG": ("front", "headlight_lens", "light_fog")}
    half = lambda x, z: float(np.interp(-z, [q[0] for q in width], [q[1] for q in width]) + np.interp(x, p[:, 0], p[:, 1]) - pm)
    lamps = [clear(_items(q, *lens[k])) for k in lens for q in t.get(k, [])]
    for q in t.get("Fp", []):                                         # fog lamps with a drawn outline
        lim = [half(d["e"][0], d["e"][1]) for d in o[:len(o) // 2] if min(z for _, z in q) - 3 < -d["e"][1] < max(z for _, z in q) + 3]; sh = min(max(max(v for v, _ in q) - min(lim or [W]) + 1.5, 0), 14) if not t.get("Fs") else 0      # it stays on the nose
        q = [[v - sh, -z] for v, z in q]; lamps.append(dict(end="front", mat=lens["FG"][1], tag=lens["FG"][2], shape="poly", points=q, y=[min(k[1] for k in q), max(k[1] for k in q)], v=[0, 0]))
    for q in lamps:                                                   # a round lamp stays on the nose too
        if q.get("shape") == "round" and q["end"] == "front":
            c = q["center"]; lim = [half(d["e"][0], d["e"][1]) for d in o[:len(o) // 2] if abs(c[1] - d["e"][1]) < q["r"] + 3]
            if lim and not t.get("noT"): c[0] = max(min(c[0], min(lim) - q["r"] - 1), c[0] - 14)
    for q in t.get("H2", []): lamps.append(dict(end="front", mat=lens["H"][1], tag=lens["H"][2], shape="poly", points=[[v, -z] for v, z in q], y=[-max(z for _, z in q), -min(z for _, z in q)], v=[0, 0]))      # a second head lamp beside the main one
    names_ = [d.get("n") for d in o]; line = [d["e"] for d in o]
    i_h, i_t = names_.index("hood_front"), names_.index("tail_top" if sedan or t.get("bed") else "roof_rear")
    for key, tgt, ends in (("Hs", "light_head", line[:i_h + 1]), ("Ts", "light_turn_F", line[:i_h + 1]), ("Fs", "light_fog", line[:i_h + 1]), ("Rs", "light_tail", line[i_t:])):
        first = next((q for q in lamps if q["tag"] == tgt), None)
        if first is None or not t.get(key): continue
        want = None; fp = t.get({"Hs": "Hp", "Rs": "Rp", "Ts": "Tp"}.get(key)) or (t.get("Fp") or [None])[0]
        if fp:
            fp = Polygon([(v, -z) for v, z in fp]).buffer(0); lim = min([half(*e) for e in ends if fp.bounds[1] - 2 < e[1] < fp.bounds[3] + 2] or [W - 6]); k = min(lim - 3, fp.bounds[2] - 2)
            if k > fp.bounds[0]: k = fp.intersection(LineString([(k, -999), (k, 0)])).bounds; want = (k[1], k[3]) if len(k) == 4 and k[1] == k[1] else None
        side = _lamp_side(t[key], ring, LineString(ends), LineString(line[i_h:i_t + 1]), arches, key != "Rs", want)
        if not side: continue
        if key == "Fs" and first.get("points"): t = {**t, "_fog": [[v, -y] for v, y in first["points"]]}
        for n in ("center", "r", "shape", "points", "inner_y", "wrap_y"): first.pop(n, None)
        first.update(y=side[0], side=side[1], wrap=[side[1][0][0], side[1][-1][0]]); first.setdefault("v", [.6 * W, .6 * W]); first["v"] = first["v"] if max(first["v"]) > 1 else [.6 * W, .6 * W]
    for key, cir, tgt in (("Hp", "Hr", "light_head"), ("Rp", "Rr", "light_tail"), ("Tp", "", "light_turn_F"), ("_fog", "", "light_fog")):       # the lamp as it is drawn in the front or rear view
        first = next((q for q in lamps if q["tag"] == tgt), None)
        if first is None: continue
        if t.get(cir): first["spots"] = [[q[0], -q[1], q[2], q[3] if len(q) > 3 else ""] for q in t[cir]]
        if not t.get(key): continue
        pg = Polygon([(v, -z) for v, z in t[key]]).buffer(0)
        if not first.get("wrap"):
            for n in ("center", "r", "inner_y"): first.pop(n, None)
            q = list(pg.exterior.coords)[:-1]; first.update(shape="poly", points=[list(k) for k in q], y=[pg.bounds[1], pg.bounds[3]], v=[0, 0]); continue
        front = first["end"] == "front"; ed = [half(d["e"][0], d["e"][1]) for d in o if (d["e"][0] < mid) == front and pg.bounds[1] - 2 < d["e"][1] < pg.bounds[3] + 2] or [W - 6]
        vc = min(pg.bounds[2] - 2.5, max(min(ed) - 2, pg.bounds[0] + 5)); cut = pg.intersection(Polygon([(-99, -400), (vc, -400), (vc, 99), (-99, 99)])); cut = max(getattr(cut, "geoms", [cut]), key=lambda k: k.area)
        q = [tuple(k) for k in list(cut.exterior.coords)[:-1]]; on = sorted((k for k in q if abs(k[0] - vc) < 1e-6), key=lambda k: k[1]); a, b = on[0], on[-1]
        if first.get("side"): a, b = (vc, first["y"][0]), (vc, first["y"][1])
        if b[1] - a[1] < 3: a, b = (vc, (a[1] + b[1]) / 2 - 1.5), (vc, (a[1] + b[1]) / 2 + 1.5)
        i = q.index(on[-1]); q = q[i:] + q[:i]; j = q.index(on[0]); path = q[1:j] if j > 1 else q[:0:-1][:len(q) - j - 1]
        if len(path) < 2 and len(q) - j - 1 > len(path): path = q[:j:-1]
        if first.get("side") and len(path) > 1:                       # both views agree on the corner; towards it the outline runs into the heights of the side view
            vs, ys = [k[0] for k in path], [k[1] for k in path]; wd = .35 * max(vc - min(vs), 1); lo_, hi_ = min(*ys, a[1]), max(*ys, b[1])
            if front: lo_ = max(lo_, -E[0][1] + 1.5)
            f_ = lambda v: min(max((vc - v) / wd, 0), 1); path = [(v, min(max(y, a[1] + f_(v) * (lo_ - a[1])), b[1] + f_(v) * (hi_ - b[1]))) for v, y in path if v < vc - .8]
        dx = first["wrap"]; first.update(y=[a[1], b[1]], v=[vc, vc], wrap=dx, contour=[[v, y] for v, y in path]); first.pop("inner_y", None); first.pop("wrap_y", None); clear(first)
    for key, k, tgt in (("ht", "T", "light_head"), ("rt", "RT", "light_tail"), ("rr", "RR", "light_tail")):
        if t.get(key):
            wh_, at, *exact = t[key]; first = next(q for q in lamps if q["tag"] == tgt)
            if wh_ == "outer":                                        # stay clear of the body corner
                y = first.get("inner_y", first["y"]); lim = min([half(d["e"][0], d["e"][1]) for d in o if (d["e"][0] < mid) == (first["end"] == "front") and y[0] - 4 < d["e"][1] < y[1] + 4] or [W])
                at = at if exact else min(at, lim - 4)
            first.setdefault("cells", []).append(dict(where=wh_, at=at if wh_ in ("outer", "inner") else -at, mat=lens[k][1], tag=lens[k][2]))
    cr = t.get("cr"); zt = P["grille_top"]["e"]; tt = P["tail_ridge"]["e"]
    crease = [zt, *[[x, -z] for x, z in cr], tt] if cr else [[E[1][0] - 20, -E[1][1] + 9], [E[1][0] + 30, -E[1][1] + 8], [tt[0] - 25, tt[1] + 2]]
    # ---- glass front and rear, hood, lids
    czf, czb = T(C[2]), T(C[1])
    ws = t.get("ws") or [None, None, czf - 2.5, czb + 3]
    if czf - 1.2 < ws[2] < czf + 5 and not t.get("cab"): ws = [*ws[:2], czf - 1.2, *ws[3:]]     # the pane ends where the roof begins to bend
    eT, eB = half(*E[2]), half(*E[1])
    spec = dict(_comment="Built from traces/; units are centimetres, y = minus height.", scale=dict(x0=x_mid, ground=0, sx=10, sy=10, sz=10), floor=-floor, sill=-sill,
        body_width_by_height=width, plan_half_width=plan, bow_power=t.get("bp", 3), outline=o, crease=crease, side_lines=grid + [[[x, -z] for x, z in l] for l in t.get("ln", [])], arches=arches,
        arch_steps=14, wheel=dict(radius=(r1 + r2) / 2, width=t.get("tw", 21), track_v=t["tr"] if isinstance(t.get("tr"), list) else [t.get("tr", W - t.get("tw", 21) / 2 - 2.5)] * 2, rim=t.get("ri", .66) * r1, spokes=t.get("k", 0), seg=26),
        doors=[dict(name=n, outline=[list(q) for q in list(c.exterior.coords)[:-1]]) for n, c in doors], side_glass=glass, trim_width=t.get("tm", 1.5),
        windscreen=dict(top=-ws[2], bottom=-ws[3], inset=[max(eB - ws[1], 2.2) if ws[1] else 6, max(eT - ws[0], 2.2) if ws[0] else 4.5]))
    if not t.get("nohood"):
        hh = t.get("hh", [.8, .84]); hh = [q * W if q < 2 else q for q in hh]; spec["hood"] = dict(half=hh, to="hood_rear")
        if t.get("HL"): spec["hood"].update(front=-t["HL"][0], side=[[v, -z] for v, z in t["HL"][1]])
    rg = t.get("rg")
    if rg: spec["rear_glass"] = dict(top=-rg[2], bottom=-rg[3], half=[rg[0], rg[1]])
    inner = [q["v"][0] if q.get("shape") != "poly" else min(v for v, _ in q["points"]) for q in lamps if q["end"] == "rear" and q.get("shape") != "round"]
    if t.get("lid", 1):
        nar = t.get("ld", min(inner or [.8 * W]) - 1.5); s0 = t.get("ls") or ("glass_base" if sedan and not t.get("lift") else "roof_rear")
        spec["hatch"] = dict(name="hatch" if s0 == "roof_rear" else "trunk", to="tail_bottom", inset=t.get("li", 6), narrow_from=t.get("nf", "tail_ridge"), narrow=nar, **{"from": s0})
    if t.get("bed"): spec["bed"] = dict(wall=t["bed"][0], depth=t["bed"][1] * 10, **(dict(end=t["bed"][2]) if len(t["bed"]) > 2 else {}))
    if t.get("TL") and "hatch" in spec: spec["hatch"]["side"] = [t["TL"][0], t["TL"][1], -t["TL"][2]]
    if t.get("lx") and "hatch" in spec: spec["hatch"]["x0"] = t["lx"][0][0] if isinstance(t["lx"], list) else t["lx"]
    if t.get("soft"): spec["soft"] = [E[2][0] + 1, E[4 if sedan else -1][0] + 6, -(t["soft"] if t["soft"] > 1 else belt + 4)]
    G = t.get("G"); spec["lamps"] = lamps
    if G:
        vt, vb, a, b = G if len(G) == 4 else (G[0], G[0], G[1], G[2]); sty = t.get("Gs", "h4"); n = int(sty[1:] or 4)
        spec["grille"] = dict(v=vt, v2=vb, y=[-a, -b], slats=[-(a + (b - a) * (i + .5) / n) for i in range(n)] if sty[0] == "h" else [], bars=[vt * i / n for i in range(n)] if sty[0] == "v" else [])
        if t.get("Gp"): spec["grille"]["panel_v"] = t["Gp"]
        if t.get("Gv"): spec["grille"]["v"] = spec["grille"]["v2"] = t["Gv"]; spec["grille"].setdefault("panel_v", vt)
    pan = lambda q, end: dict(end=end, y=[-q[2], -q[3]], v=[q[0], q[1]], mat=q[4] if len(q) > 4 else "grille")
    spec["panels"] = [pan(q, "front") for q in t.get("P", [])] + [pan(q, "rear") for q in t.get("PR", [])]
    spec["shapes"] = [dict(end=e, points=[[v, -z] for v, z in q["p"]], mat=q.get("m", "grille"), slats=q.get("s")) for key, e in (("Go", "front"), ("Ro", "rear")) for q in t.get(key, [])]
    # ---- bumpers follow the body
    for key, name, line, sg in (("BF", "bumper_front", skin["BF"], 1), ("BR", "bumper_rear", skin["BR"], -1)):
        if not t.get(key): continue
        a, b = t[key][:2]; z = (a + b) / 2; k = (zs >= b) & (zs <= a); xc = float((np.min if sg > 0 else np.max)(line[k])); bw = bf if sg > 0 else br
        xe = min(xc + bw, lim_f - 1) if sg > 0 else max(xc - bw, lim_r + 1); ve = half(xe, z)
        path = [[v, xc + (xe - xc) * f ** 3] for f, v in ((f, f * (ve + 2)) for f in (0, .4, .7, .85, .95, 1))]
        if len(t[key]) > 3: path = [[v, x - sg * t[key][3]] for v, x in path]
        end = lim_f + 1 if sg > 0 else lim_r - 1
        for f in (.12, .3, .55, .8, 1):
            x = xe + f * (end - xe)
            if abs(end - xe) > 6: path.append([max(max(half(x, q) for q in (a, z, b)) + 2.6 + (t[key][4] if len(t[key]) > 4 else 0), path[-1][0] + .05), x])
        spec[name] = dict(y=[-a, -b], path=path, depth=6, mat={"c": "chrome", "p": "paint"}.get(t[key][2] if len(t[key]) > 2 else "", "bumper"))
    zp = t.get("pf", 42); hw = t.get("ph", 10.5) / 2; pv = t.get("pw", 26)
    ext = lambda key: t[key][3] if t.get(key) and len(t[key]) > 3 else 0      # a bumper that stands further out than drawn
    if zp: spec["front_plate"] = dict(v=pv, y=[-zp - hw, -zp + hw], x=min(float(np.min(skin["BF"][(zs > zp - 5) & (zs < zp + 5)])), *(float(np.interp(q, [z for z, _ in F], [x for _, x in F])) for q in (zp - 5, zp, zp + 5))) - (1.2 if t.get("BF") and t["BF"][1] - 5 < zp < t["BF"][0] + 5 else .8) - ext("BF") - (1.6 if any(min(z for _, z in q["p"]) < zp + 4 and max(z for _, z in q["p"]) > zp - 4 and min(v for v, _ in q["p"]) < pv for q in t.get("Go", [])) else 0))
    zp = t.get("pr", 70)
    if zp: spec["rear_plate"] = dict(v=pv, y=[-zp - hw, -zp + hw])
    if t.get("rs"):
        a, b, h = t["rs"][:3]; za = x1 + ar[0] + fl + 2; zb = cab or x2 - ar[1] - fl - 2; f = lambda z, x, s: s * float(np.sqrt(max((ar[0] + fl) ** 2 - (z - r1) ** 2, 0)))
        xa, xb = x1 + f(a, 0, 1) + 2, cab - 4 if cab else x2 - f(b, 0, 1) - 2
        spec["rub_strips"] = []
        for q in (t["rs"], t.get("rs2")):                             # one strip, and a dark sill when there is a second
            if not q: continue
            a, b, h = q[:3]; xa = x1 + f(a, 0, 1) + 2; xb = cab - 4 if cab else x2 - f(b, 0, 1) - 2
            spec["rub_strips"].append(dict(front=[[xa, -a - h / 2], [xa, -a + h / 2]], rear=[[xb, -b - h / 2], [xb, -b + h / 2]], mat=q[3] if len(q) > 3 else "trim", out=1.2))
    if doors:
        hz = t.get("hd", belt - 11); hs = []
        for i, (n, c) in enumerate(doors[:2] if hz != [] else []):      # an empty list: the handles are traced as bands
            if isinstance(hz, list): x, z = hz[i] if i < len(hz) else (pair(d[i + 1])[0] - 12, hz[-1][1])
            else: x, z = pair(d[i + 1])[0] - 12, hz
            hs.append(dict(x=[x - 8, x + 8], y=[-z - 1.8, -z + 1.8], mat=t.get("hm", "trim")))
        spec["handles"] = hs
    gx = min(x for x, _ in t["g"][0]) if t.get("g") else E[1][0] + 10
    mi = t.get("mi", [gx + 9, belt + 9]); mv = t.get("mv", [W + 3, W + 20]); mh = t.get("mh", 6.5)
    if mi: spec["mirror"] = dict(base=[mi[0], -t.get("mz", belt + .5)], arm_v=0, housing_v=mv, housing_y=[-mi[1] - mh, -mi[1] + mh], x=[mi[0] - t.get("mx", [5, 6])[0], mi[0] + t.get("mx", [5, 6])[1]], mat=t.get("mm", "paint"), round=t.get("mo", .55), arm=t.get("ma"))
    if t.get("rl"):
        q = t["rl"]; x0, x_1 = (q if isinstance(q, list) else (C[2] + 24, min(C[3] - 8, E[3][0] - 6))); n = np.linspace(x0, x_1, 6)
        i0, i1 = (next(i for i, k in enumerate(o) if k.get("n") == n) for n in ("cowl", "tail_top")); ez = lambda x: float(np.interp(x, [k["e"][0] for k in o[i0:i1 + 1]], [-k["e"][1] for k in o[i0:i1 + 1]])); v = lambda x: half(x, ez(x)) - 5
        fit = np.polyfit(n, [.22 * T(x) + .78 * ez(x) for x in n], 2); Z = lambda x: float(np.polyval(fit, x))      # the rail lies on the edge of the roof
        spec["roof_rail"] = dict(v=[[x0, x_1], [v(x0), v(x_1)]], h=2.4, mat=t.get("rm", "trim"), line=[[x0 - 4, -Z(x0) + 2.5]] + [[float(x), -Z(x) - 3.2] for x in n] + [[x_1 + 4, -Z(x_1) + 2.5]])
    if t.get("rp"): x, z = t["rp"]; spec["repeater"] = dict(x=[x - 2.5, x + 2.5], y=[-z - 1.4, -z + 1.4])
    ex = []
    if t.get("sp"): ex.append(dict(name="spoiler", v=t.get("spv", .62 * W), steps=4, droop=1.5, sweep=-4, mat=t.get("spm", "paint"), parent=spec.get("hatch", {}).get("name"), section=[[x, -z] for x, z in t["sp"]]))
    for q in t.get("ex", []): ex.append(dict(name=q["n"], v=q["v"], steps=q.get("st", 1), mat=q.get("m", "paint"), section=[[x, -z] for x, z in q["s"]]))
    spec["extrusions"] = ex
    def skin_line(q, line, bw, sg):
        """Raised trim lying on the nose or tail, drawn in the front or rear view."""
        out = []
        for a, b in zip(q["p"], q["p"][1:]):
            for f in np.arange(0, 1, max(8 / max(np.hypot(b[0] - a[0], b[1] - a[1]), 8), .1)): out.append([a[0] + f * (b[0] - a[0]), a[1] + f * (b[1] - a[1])])
        out.append(q["p"][-1]); r = q.get("r", .8)
        return dict(name=q["n"], r=r * 10, mat=q.get("m", "chrome"), both=q.get("both", 1),
                    path=[[float(np.interp(z, zs, line)) + sg * (bw * min(abs(v) / half(L / 2, z), 1) ** t.get("bp", 3) - q.get("o", .3 * r)), v, -z] for v, z in out])
    spec["tubes"] = [dict(name=q["n"], r=q["r"] * 10, mat=q.get("m", "trim"), both=q.get("both", 1), seg=q.get("seg", 6), dome=q.get("e", 0), path=[[x, v, -z] for x, v, z in q["p"]]) for q in t.get("tu", [])] + [skin_line(q, nose, bf, 1) for q in t.get("FL", [])] + [skin_line(q, tail, br, -1) for q in t.get("RL", [])]
    spec["boxes"] = [dict(name=q["n"], mat=q.get("m", "paint"), taper=q.get("t", 1), box=[*q["b"][:4], -q["b"][5], -q["b"][4]]) for q in t.get("bx", [])]
    spec["kit"] = t.get("K", [])
    if cab:
        n = len(axles); names = ["F", "R"] if n == 2 else ["F", "M", "R"] if n == 3 else ["F", "F2", "M", "R"]; dual = t.get("dual", [0] + [1] * (n - 1)); tw = t.get("tw", 28); tv = t.get("tv", W - 2)
        spec["axles"] = [dict(n=names[i], x=x, r=r, rim=t.get("ri", .56) * r, w=tw, v=tv - tw / 2, dual=dual[i], k=t.get("k", 0), steer=names[i] == "F2") for i, (x, r) in enumerate(axles) if i]
    s = st["side"][2]; k = s["k"]
    spec["_side"] = dict(k=k, x0=s["x0"], w=s["w"], gy=s["gy"], flip=s["flip"])
    return json_safe(spec)


def convert(image, trace: dict, out) -> list:
    """Drawing + trace -> .glb. Returns the names of parts that are not closed (nothing is written then)."""
    import os
    from .cage import build, check
    from .gltf import write_glb
    from .measure import read
    from .naming import describe
    spec = build_spec(trace, read(image, trace.get("inv", 0))); parts = build(spec)
    bad = [p.name for p in parts if not (check(p)["closed"] and check(p)["outward"])]
    if not bad: write_glb(parts, out, extras=describe(os.path.splitext(os.path.basename(out))[0]), paint=trace.get("col"))
    return bad

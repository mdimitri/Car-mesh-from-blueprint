"""Closed building blocks for trucks: cargo bodies, tanks, frames, mudguards, extra axles.
All numbers are centimetres: x from the nose, z above the ground, v from the centre line (positive = left)."""
from __future__ import annotations
import numpy as np
from shapely.geometry import Polygon
from .cage import Part, _cdt, _ccw, hexa, merge, orient, wheel

EPS = 1e-3


def prism(pts, place, a, b, ea=1.0, eb=1.0, to=None):
    """Polygon `pts` pulled from station a to b; `ea`, `eb` scale it about its centre at either end, `to` is a different outline at b."""
    P = Polygon(pts); to = to or pts
    if not P.exterior.is_ccw: pts, to = pts[::-1], to[::-1]; P = Polygon(pts)
    pts = [tuple(map(float, p)) for p in pts]; n = len(pts); at = {(round(x, 4), round(y, 4)): i for i, (x, y) in enumerate(pts)}
    if len(at) < n: raise ValueError("a corner is repeated")
    c = np.array([(P.bounds[0] + P.bounds[2]) / 2, (P.bounds[1] + P.bounds[3]) / 2])
    V = [place(*(c + (np.array(p, float) - c) * e), s) for s, e, q in ((a, ea, pts), (b, eb, to)) for p in q]; F = []
    for t in _cdt(P):
        t = t if _ccw(t) else t[::-1]; i = [at[(round(x, 4), round(y, 4))] for x, y in t]
        F += [i[::-1], [n + k for k in i]]
    for i in range(n): j = (i + 1) % n; F += [(i, j, n + j), (i, n + j, n + i)]
    return orient(np.array(V, float), np.array(F))


def lathe(p, q, prof, seg, sq=1.0):
    """Profile [[distance along the axis p -> q (0..1), radius]] turned round that axis; `sq` squeezes it sideways."""
    p, q = np.array(p, float), np.array(q, float); d = q - p; n = d / np.linalg.norm(d)
    a = np.cross(n, [0, 1., 0]) if abs(n[1]) < .9 else np.array([1., 0, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
    V, rows, F = [], [], []
    prof = ([[prof[0][0], 0]] if prof[0][1] > 0 else []) + list(prof) + ([[prof[-1][0], 0]] if prof[-1][1] > 0 else [])
    for t, r in prof:
        if r == 0: rows.append([len(V)] * seg); V.append(p + d * t); continue
        rows.append(list(range(len(V), len(V) + seg))); V += [p + d * t + r * (a * np.cos(h) + b * np.sin(h) * sq) for h in (np.arange(seg) + .5) * 2 * np.pi / seg]
    for r0, r1 in zip(rows, rows[1:]):
        for i in range(seg):
            j = (i + 1) % seg
            F += [t for t in ((r0[i], r1[i], r1[j]), (r0[i], r1[j], r0[j])) if len(set(t)) == 3]
    return orient(np.array(V), np.array(F))


def fender(x, z, r, t, a0, a1, n):
    """Mudguard in the side view: a band of thickness t round a wheel, from angle a0 to a1 (0 = to the rear, 90 = up)."""
    h = np.radians(np.linspace(a0, a1, n + 1))
    return [[x + r * np.cos(k), z + r * np.sin(k)] for k in h] + [[x + (r + t) * np.cos(k), z + (r + t) * np.sin(k)] for k in h[::-1]]


def solids(q, mm):
    """One block of the trace -> closed solids in millimetres for both sides."""
    out = []; sides = lambda v: (1, -1) if min(v) > 0 and not q.get("one") else (1,); m = q.get("m", "paint")
    if "sh" in q:                                                    # roller shutters [x0, x1, z0, z1, slats] standing on the side at half width v, or on the tail
        for x0, x1, z0, z1, n in q["sh"] if isinstance(q["sh"][0], list) else [q["sh"]]:
            z = np.linspace(z0, z1, n + 1); v = q["v"]
            c = [[v - .5, z0]] + [p for a, b in zip(z, z[1:]) for p in ([v + 2.4, a + .01], [v + .4, b])] + [[v - .5, z1]]
            for g in (1, -1): out.append((g, *prism([[g * a, b] for a, b in c], lambda v, z, x: mm(x, v, -z), x0, x1)))
    elif "sr" in q:                                                  # the same across the tail: [v0, v1, z0, z1, slats] at x
        v0, v1, z0, z1, n = q["sr"]; z = np.linspace(z0, z1, n + 1); x = q["x"]
        c = [[x - .5, z0]] + [p for a, b in zip(z, z[1:]) for p in ([x + 2.4, a + .01], [x + .4, b])] + [[x - .5, z1]]
        out.append((1, *prism(c, lambda x, z, v: mm(x, v, -z), v0, v1)))
    elif "s" in q or "fe" in q:                                        # side view outline(s), pulled across the width
        for s in [fender(*q["fe"])] if "fe" in q else q["s"] if isinstance(q["s"][0][0], list) else [q["s"]]:
            v0, v1 = q["v"]
            for g in sides(q["v"]): out.append((g, *prism(s, lambda x, z, v: mm(x, v, -z), g * v0, g * v1, *q.get("e", (1, 1))[::1])))
    elif "c" in q:                                                   # front view outline, pulled along the length; [half outline] is mirrored
        c = q["c"]
        if q.get("half", 1): c = [p for p in c] + [[-v, z] for v, z in c[::-1] if v > 0]
        c2 = q.get("c2"); c2 = c2 and [p for p in c2] + [[-v, z] for v, z in c2[::-1] if v > 0]
        x = q["x"]; out += [(1, *prism(c, lambda v, z, x: mm(x, v, -z), x0, x1, *q.get("e", (1, 1)), c2)) for x0, x1 in (x if isinstance(x[0], list) else [x])]
        if not q.get("half", 1) and min(v for v, _ in c) > 0: out.append((-1, *prism([[-v, z] for v, z in c], lambda v, z, x: mm(x, v, -z), x[0], x[1], *q.get("e", (1, 1)))))
    elif "a" in q:                                                   # turned body between two points [x, v, z]
        for g in (1, -1) if q["a"][1] > 0 and q.get("both", 1) else (1,):
            f = lambda p: mm(p[0], g * p[1], -p[2]); out.append((g, *lathe(f(q["a"]), f(q["b"]), [[t, r * 10] for t, r in q["p"]], q.get("seg", 12), q.get("sq", 1))))
    elif "b" in q:                                                   # blocks [x0, x1, v0, v1, z0, z1]
        for b in q["b"] if isinstance(q["b"][0], list) else [q["b"]]:
            for g in sides(b[2:4]): out.append((g, *hexa(mm(b[1], g * b[2], -b[4]), mm(b[0], g * b[3], -b[5]), q.get("t", 1.0))))
    return [(g, V, F, [m] * len(F)) for g, V, F in out]


def lamp(q, mm):
    """Two-layer lamp on a flat face: dark housing, coloured cells, clear cover. `at` = [x, v0, v1, z0, z1], `cells` split it from the inside out."""
    x, v0, v1, z0, z1 = q["at"]; d = q.get("d", 1); n = len(q["cells"]); out = {}
    for g, sd in ((1, "L"), (-1, "R")):
        blk = lambda a, b, va, vb, za, zb: hexa(mm(a, g * va, -za), mm(b, g * vb, -zb))
        out[f"cluster_{q['n']}_{sd}"] = [(*blk(x - 3 * d, x + 1.2 * d, v0 - .6, v1 + .6, z0 - .6, z1 + .6), ["trim"] * 12)]
        for i, k in enumerate(q["cells"]):
            a, b = v0 + (v1 - v0) * i / n + .3, v0 + (v1 - v0) * (i + 1) / n - .3
            nm = {"head": "light_head", "tail": "light_tail", "turn": f"light_turn_{'F' if d < 0 else 'R'}", "rev": "light_tail"}[k]
            nm += sd if nm[-2:] in ("_F", "_R") else "_" + sd
            mat = {"head": "headlight_lens", "tail": "taillight_lens", "turn": "indicator_lens", "rev": "reverse_lens"}[k]
            out.setdefault(nm, []).append((*blk(x + 1.4 * d, x + 2.4 * d, a, b, z0 + .3, z1 - .3), [mat] * 12))
        out[f"cover_{q['n']}_{sd}"] = [(*blk(x + 2.8 * d, x + 3.4 * d, v0, v1, z0, z1), ["lens"] * 12)]
    return out


def add_kit(parts, spec, mm):
    groups = {}
    for q in spec.get("kit", []):
        if "at" in q:
            for k, v in lamp(q, mm).items(): groups.setdefault(k, []).extend(v)
        else: groups.setdefault(q["n"], []).extend(s[1:] for s in solids(q, mm))
    for a in spec.get("axles", []):
        V, F, M = wheel(a["r"] * 10, a["rim"] * 10, a["w"] * 10, seg=a.get("seg", 26), spokes=a.get("k", 0)); one = (V, F, M)
        if a.get("dual"): one = merge((V, F, M), (V - [0, a["w"] * 10 + 30, 0], F, M))
        for g, sd in ((1, "L"), (-1, "R")):
            V, F, M = one
            if g < 0: V = V * [1, -1, 1]; F = F[:, ::-1]
            hub = mm(a["x"], g * a["v"], -a["r"])
            parts.append(Part(f"wheel_{a['n']}{sd}", V + hub, F, M, tuple(hub), extras=dict(kind="wheel", radius=round(a["r"] / 100, 4), width=round(a["w"] / 100, 4), spin_axis=[1, 0, 0],
                         steer_axis=[0, 1, 0] if a.get("steer") else None, suspension_axis=[0, 1, 0], suspension_travel=[-0.08, 0.06])))
    light = lambda n: dict(kind="light") if n.startswith("light") else {}
    have = {p.name: i for i, p in enumerate(parts)}
    for n, s in groups.items():
        V, F, M = merge(*s)
        if n in have:
            p = parts[have[n]]; V, F, M = merge((p.V, p.F, p.mat), (V, F, M)); parts[have[n]] = Part(n, V, F, M, p.pivot, p.parent, p.extras)
        else: parts.append(Part(n, V, F, M, tuple(V.mean(0)), None, light(n)))
    return parts

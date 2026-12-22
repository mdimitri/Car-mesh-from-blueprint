"""Vehicle mesher that cuts the body along the lines of the drawing.

The body is two sheets sewn together along the car's outline: a side sheet (the side view, pushed out to the
body width) and a centre strip that runs nose -> hood -> glass -> roof -> tail between the left and right outlines.
Windows, doors, lamps, grille and arches are cut into the sheets as constraint lines, so they land where they are drawn
and no polygon is spent anywhere else. Internal units: mm, x forward, y left, z up, z = 0 on the ground.
"""
from __future__ import annotations
from dataclasses import dataclass, field
import numpy as np
import shapely
import shapely.prepared
from shapely.geometry import LineString, Point, Polygon
from shapely.ops import polygonize, unary_union

GRID = 1e-3


@dataclass
class Part:
    name: str
    V: np.ndarray
    F: np.ndarray
    mat: list
    pivot: tuple = (0.0, 0.0, 0.0)
    parent: str | None = None
    extras: dict = field(default_factory=dict)


class Builder:
    """Indexed mesh with position welding."""
    def __init__(self):
        self.V, self.F, self.mat, self.tag, self.key = [], [], [], [], {}

    def v(self, p):
        k = [int(np.floor(c / 0.2)) for c in p]                      # weld within 0.1 mm, across cell borders
        for d in np.ndindex(3, 3, 3):
            i = self.key.get((k[0] + d[0] - 1, k[1] + d[1] - 1, k[2] + d[2] - 1))
            if i is not None and np.abs(self.V[i] - p).max() < 0.1:
                return i
        self.key[tuple(k)] = len(self.V)
        self.V.append(np.asarray(p, float))
        return len(self.V) - 1

    def tri(self, a, b, c, mat, tag=None):
        if len({a, b, c}) == 3:
            self.F.append((a, b, c)); self.mat.append(mat); self.tag.append(tag)


def _cdt(poly: Polygon):
    return [np.array(t.exterior.coords)[:3] for t in shapely.constrained_delaunay_triangles(poly).geoms]


def _ccw(t):
    a, b, c = t
    return (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]) > 0


def _sheet(domain: Polygon, lines, regions):
    """Triangulate `domain` so that all `lines` and region borders are edges. Yields (triangle, material, tag);
    `regions` = [(polygon, material or None, tag or None)], later entries win."""
    geo = [domain.exterior] + [LineString(l) for l in lines] + [r[0].exterior for r in regions]
    net = shapely.union_all([shapely.set_precision(g, GRID) for g in geo], grid_size=GRID)
    dom = domain.buffer(0.01)
    for face in polygonize(net):
        c = face.representative_point()
        if not dom.contains(c):
            continue
        mat, tag = "paint", None
        for poly, m, t in regions:
            if poly.contains(c):
                mat, tag = m or mat, t or tag
        for t in _cdt(face):
            yield (t if _ccw(t) else t[::-1]), mat, tag


def _rounded(x0, x1, y0, y1, r):
    k = 0.3 * r
    return [(x0 + r, y0), (x1 - r, y0), (x1 - k, y0 + k), (x1, y0 + r), (x1, y1 - r), (x1 - k, y1 - k), (x1 - r, y1),
            (x0 + r, y1), (x0 + k, y1 - k), (x0, y1 - r), (x0, y0 + r), (x0 + k, y0 + k)]


def _lamps(s):
    """All lamps cut into the shell: dicts with end, y, v, mat, tag and optionally wrap (round the corner), shape or cells."""
    if "lamps" in s:
        return s["lamps"]
    lens = {"turn": "indicator_lens", "tail": "taillight_lens", "reverse": "reverse_lens"}
    return [dict(s["headlamp"], end="front", mat="headlight_lens", tag="light_head")] + [
        dict(end="rear", y=t["y"], v=t["v"], mat=lens[t["kind"]], tag="light_turn_R" if t["kind"] == "turn" else "light_tail") for t in s["tail_lamps"]]


def _cell(q):
    """The material name carries which lamp a face belongs to until the clusters are built."""
    return f"cell:{q['tag']}:{q['mat']}"


def _keep_in(poly, room):
    """Trim a region that would touch the outline between stations: a node there would leave the mesh open."""
    if room.contains(poly.buffer(-1e-6)):
        return poly
    q = poly.intersection(room)
    q = [g for g in getattr(q, "geoms", [q]) if g.geom_type == "Polygon" and g.area > 1]
    return max(q, key=lambda g: g.area) if q else None


class Cage:
    def __init__(self, spec: dict):
        spec = dict(spec, lamps=_lamps(spec))
        ol = self._cut_outline(spec["outline"], spec["sill"])
        lines = [list(l) for l in [spec["crease"], *spec.get("side_lines", [])]]
        for l in lines:                                              # lines and lamps that reach the outline need a station there
            for p in (l[0], l[-1]):
                if LineString([o["e"] for o in ol]).distance(Point(p)) < 3:
                    ol = self._cut_outline(ol, p[1], self._end(ol, p[0]))
        for q in spec["lamps"]:
            if q.get("wrap"):
                for y in [*q["y"], *(c["at"] for c in q.get("cells", []) if c["where"] != "outer")]: ol = self._cut_outline(ol, y, q["end"])
        for l in lines:
            for k in (0, -1):
                j = min(range(len(ol)), key=lambda i: np.hypot(*np.subtract(ol[i]["e"], l[k])))
                if np.hypot(*np.subtract(ol[j]["e"], l[k])) < 4: l[k] = ol[j]["e"]
        def snap(y, end):                                            # a height next to an existing station moves onto it
            k = min((o["e"][1] for o in (ol[:len(ol) // 2] if end == "front" else ol[len(ol) // 2:])), key=lambda e: abs(e - y)); return k if abs(k - y) < 1.3 else y
        for q in spec["lamps"]:
            if q.get("wrap"):
                if q.get("inner_y", q["y"]) == q["y"]: q["inner_y"] = q["y"] = [snap(y, q["end"]) for y in q["y"]]
                q["cells"] = [c if c["where"] == "outer" else dict(c, at=snap(c["at"], q["end"])) for c in q.get("cells", [])]
        self.s = dict(spec, outline=ol, side_lines=lines)
        spec = self.s
        sc = spec["scale"]
        self.sx, self.sy, self.sz, self.x0, self.gnd = sc["sx"], sc["sy"], sc["sz"], sc["x0"], sc["ground"]
        self.E = np.array([o["e"] for o in spec["outline"]], float)
        self.C = np.array([o["c"] for o in spec["outline"]], float)
        self.idx = {o["n"]: i for i, o in enumerate(spec["outline"]) if "n" in o}
        self.ye = np.array([self.half(*p) for p in self.E])
        d = np.linalg.norm(np.diff(self.C, axis=0), axis=1)
        self.U = np.r_[0, np.cumsum(d)]
        new = []                                                     # where a lamp meets the outline between two stations, both sheets need the point
        for q in spec["lamps"]:
            if not q.get("wrap"): continue
            for p in np.array(self.lamp_side(q).exterior.coords)[:-1]:
                if np.hypot(*(self.E - p).T).min() < .02: continue
                for i, (a, b) in enumerate(zip(self.E[:-1], self.E[1:])):
                    t = float((p - a) @ (b - a) / max((b - a) @ (b - a), 1e-9))
                    if 0 < t < 1 and np.hypot(*(a + t * (b - a) - p)) < .02: new.append((i + t, i, t)); break
        if new:
            out = []; ol = spec["outline"]
            for i, a in enumerate(ol):
                out.append(a); last = 0
                for _, j, t in sorted(new):
                    if j != i or t - last < 1e-3: continue
                    b = ol[i + 1]; last = t; out.append({k: [a[k][0] + t * (b[k][0] - a[k][0]), a[k][1] + t * (b[k][1] - a[k][1])] for k in "ec"})
            self.__init__(dict(spec, outline=out))

    def lamp_side(self, q):
        """The part of a lamp that runs round the corner, in the side view."""
        e = [tuple(self.E[i]) for i in self.rows(q["end"], q["y"])]; wy = q.get("wrap_y", q["y"])
        poly = Polygon(e + ([tuple(p) for p in q["side"]] if q.get("side") else [(q["wrap"][1], wy[1]), (q["wrap"][0], wy[0])])).buffer(0); full = Polygon([tuple(p) for p in self.E]).buffer(0)
        poly = poly.intersection(full); poly = max(getattr(poly, "geoms", [poly]), key=lambda k: k.area)
        return poly if poly.area > 1 and hasattr(poly, "exterior") else Polygon()   # the lamp ends before the corner

    @staticmethod
    def _end(ol, x):
        return "front" if x < .5 * (ol[0]["e"][0] + ol[-1]["e"][0]) else "rear"

    @staticmethod
    def _cut_outline(ol, y, end=None):
        """Add stations where height y meets the outline, so both sheets share those points."""
        n = [o.get("n") for o in ol]; f, r = n.index("roof_front"), n.index("roof_rear")
        out = [ol[0]]
        for i, (a, b) in enumerate(zip(ol, ol[1:])):
            (ya, yb) = a["e"][1], b["e"][1]
            if (end is None or (i < f) == (end == "front") and (i < f or i >= r)) and min(ya, yb) + 1 < y < max(ya, yb) - 1:
                t = (y - ya) / (yb - ya)
                mix = lambda k: [round(a[k][0] + t * (b[k][0] - a[k][0]), 3), round(a[k][1] + t * (b[k][1] - a[k][1]), 3)]
                out.append({"e": mix("e"), "c": mix("c")})
            out.append(b)
        return out

    def rows(self, end, y):
        """Outline stations between two heights on the nose or the tail, top one first."""
        lo, hi = (0, self.idx["roof_front"]) if end == "front" else (self.idx["roof_rear"], len(self.E) - 1)
        near = lambda h: min(range(lo, hi + 1), key=lambda i: abs(self.E[i, 1] - h))
        i, j = near(y[0]), near(y[1])
        return list(range(i, j + (1 if j > i else -1), 1 if j > i else -1))

    def _band(self, poly, c, axis, u=None):
        """The part of a lamp above or below a height (axis 1: side view, axis 0: strip coordinate `u`)."""
        big = 1e4; h = c["at"] if u is None else u
        up = (c["where"] == "above") == (u is None or c["sign"] < 0)
        lo, hi = (-big, h) if up else (h, big)
        box = Polygon([(-big, lo), (big, lo), (big, hi), (-big, hi)]) if axis else Polygon([(lo, -big), (hi, -big), (hi, big), (lo, big)])
        g = poly.intersection(box); g = max(getattr(g, "geoms", [g]), key=lambda k: k.area)
        return g if g.geom_type == "Polygon" and g.area > 1 else None

    # ---- drawing -> space
    def half(self, x, y):
        w = np.array(self.s["body_width_by_height"], float); p = np.array(self.s["plan_half_width"], float)
        return float(np.interp(y, w[:, 0], w[:, 1]) + np.interp(x, p[:, 0], p[:, 1]) - p[:, 1].max())

    def mm(self, x, v, y):
        return np.array([(self.x0 - x) * self.sx, v * self.sy, (self.gnd - y) * self.sz])

    def lift(self, u, v):
        """Point of the centre strip -> image-space (x, v, y)."""
        i = int(np.clip(np.searchsorted(self.U, u, side="right") - 1, 0, len(self.U) - 2))
        t = (u - self.U[i]) / (self.U[i + 1] - self.U[i])
        e = (1 - t) * self.E[i] + t * self.E[i + 1]
        c = (1 - t) * self.C[i] + t * self.C[i + 1]
        w = (1 - t) * self.ye[i] + t * self.ye[i + 1]
        p = c + (e - c) * min(abs(v) / w, 1.0) ** self.s.get("bow_power", 2)
        return p[0], v, p[1]

    def u_at(self, a, b, y):
        """Strip coordinate where the centre line passes height y between stations a and b."""
        i, j = self.idx[a], self.idx[b]
        ys = self.C[i:j + 1, 1]; us = self.U[i:j + 1]
        o = np.argsort(ys)
        return float(np.interp(y, ys[o], us[o]))

    def u_view(self, end, v, y):
        """Strip coordinate of the point drawn at (v, y) in the front or rear view."""
        i, j = (0, self.idx["cowl"]) if end == "front" else (self.idx["roof_rear"], len(self.U) - 1)
        us = np.linspace(self.U[i], self.U[j], 160); ys = np.array([self.lift(a, v)[2] for a in us])
        k = int(np.argmin(np.abs(ys - y))) if end == "rear" else int(np.argmax(ys <= y)) if (ys <= y).any() else len(us) - 1
        return float(us[k])

    def width_at(self, u):
        return float(np.interp(u, self.U, self.ye))

    # ---- sheets (left half only; mirrored afterwards)
    def _arc(self, a, grow=0.0, n=None):
        cx, cy = a["axle"]; n = n or self.s.get("arch_steps", 8)
        low = np.arcsin(np.clip((cy - self.s["floor"]) / (a["b"] + grow), 0, .9)); th = np.linspace(low, np.pi - low, n + 1)
        p = np.c_[cx + (a["a"] + grow) * np.cos(th), cy - (a["b"] + grow) * np.sin(th)]
        p[[0, -1], 1] = self.s["floor"]
        return [tuple(q) for q in np.round(p, 3)]                    # rear foot -> front foot

    def half_body(self):
        s, B = self.s, Builder()
        fl = s["floor"]
        arches = sorted(s["arches"], key=lambda a: -a["axle"][0])    # rear arch first
        ring = [tuple(p) for p in self.E]                            # nose bottom ... rear bottom
        for a in arches:
            ring += self._arc(a)
        dom = Polygon(ring)
        room = Polygon([tuple(p) for p in self.E]).buffer(-0.6)
        lines = []
        for l in s["side_lines"]:
            g = LineString(l)
            if not Polygon(self.E).buffer(1e-3).contains(g) or LineString(self.E).intersection(g).length > .01:
                g = g.intersection(room); g = max(getattr(g, "geoms", [g]), key=lambda q: q.length)
            if g.length > 1: lines.append(list(g.coords))
        lines += [[(self.E[:, 0].min() - 9, s["sill"]), (self.E[:, 0].max() + 9, s["sill"])]]
        lines = [g for l in lines for g in self._clip(l, dom)]
        lines.append(list(LineString(s["belt"]).coords)) if s.get("belt") else None
        reg = []
        flares, tw = [], s.get("trim_width", 2.5)
        for a in arches:
            lines += self._clip(self._arc(a, a["flare"]), dom)
            flares += [tuple(p) for p in self._arc(a)]
        for d in s.get("doors", []):
            reg.append((Polygon(d["outline"]), None, d["name"]))
        for q in s["lamps"]:
            if q.get("wrap"):                                        # the part of a lamp that runs round the corner
                poly = self.lamp_side(q)
                reg.append((poly, _cell(q), "lamp_" + q["end"][0].upper()))
                for c in q.get("cells", []):
                    part = poly if c["where"] == "outer" else self._band(poly, c, 1)
                    if part is not None: reg.append((part, _cell(c), "lamp_" + q["end"][0].upper()))
        recess = []
        for g in s["side_glass"]:
            inner = Polygon(g["outline"])
            outer = inner.buffer(tw, join_style="mitre", mitre_limit=1.6)
            reg += [(outer, "trim", None), (inner, "glass", None)]
            recess += list(inner.exterior.coords)
        reg = [r for r in [(q, m, t) if t and t.startswith("lamp") else (_keep_in(q, room), m, t) for q, m, t in reg] if r[0] is not None]
        lips = [LineString(self._arc(a)) for a in arches]            # every point of the arch line stands out, also where other lines meet it
        up = {self._k(p): 2.5 for p in flares}
        up.update({self._k(p): -1.5 for p in recess})
        panes = shapely.prepared.prep(unary_union([Polygon(g["outline"]) for g in s["side_glass"]]).buffer(.05)) if s["side_glass"] else None
        sink = -1.5 if self.sy > 3 else -15 / self.sy
        for k in list(up): up[k] = up[k] if up[k] > 0 else sink

        def side(p):
            return self.mm(p[0], self.half(*p) + up.get(self._k(p), sink if panes and panes.contains(Point(p)) else 2.5 if any(l.distance(Point(p)) < .02 for l in lips) else 0.0), p[1])

        nodes, ax = {}, sorted(a["axle"][0] for a in arches)          # the dark sill only runs between the wheels
        for t, m, tag in _sheet(dom, lines, reg):
            nodes.update({self._k(p): tuple(p) for p in t})
            if t[:, 1].mean() > s["sill"] and m == "paint" and ax[0] < t[:, 0].mean() < ax[-1]:
                m = "underbody"
            B.tri(*[B.v(side(p)) for p in t[::-1]], m, tag)          # image x runs backwards and y down

        def refine(line):
            """The polyline with every sheet node that lies on it."""
            L = LineString(line)
            near = [p for p in nodes.values() if L.distance(Point(p)) < 5e-3]
            return sorted(near, key=lambda p: L.project(Point(p)))

        # ---- wheel wells
        wells = []
        for a in arches:
            arc = refine(self._arc(a))
            out = [B.v(side(p)) for p in arc]
            inn = [B.v(self.mm(p[0], a["depth_v"], p[1])) for p in arc]
            for i in range(len(arc) - 1):
                B.tri(out[i], inn[i + 1], inn[i], "underbody"); B.tri(out[i], out[i + 1], inn[i + 1], "underbody")
            for t in _cdt(Polygon(arc)):
                t = t[::-1] if _ccw(t) else t
                B.tri(*[B.v(self.mm(p[0], a["depth_v"], p[1])) for p in t], "underbody")
            wells.append((arc, a["depth_v"]))

        # ---- centre strip
        U, n = self.U, len(self.U)
        dom = Polygon([(u, w) for u, w in zip(U, self.ye)] + [(U[-1], 0), (U[0], 0)])
        lines = [[(U[i], 0), (U[i], self.ye[i])] for i in range(1, n - 1)]
        lane = lambda a, b, k: lines.append([(U[i], k * self.ye[i]) for i in range(self.idx[a], self.idx[b] + 1)])
        lane("cowl", "tail_top", 0.55)
        lane("nose_bottom", "grille_bottom", 0.6)
        lane("tail_bottom", "rear_bottom", 0.55)
        if s.get("bow_power", 2) > 2:                                # tighter corners need one more line to turn on
            lane("nose_bottom", "hood_front", 0.84); lane("tail_top", "rear_bottom", 0.84)
        reg, dent = [], {}

        def pane(pts, mat, tag=None, trim=True, sink=1.5):
            inner = Polygon(pts)
            if trim:
                full = Polygon(pts + [(u, -v) for u, v in pts[::-1]])  # buffer the mirrored whole so v = 0 stays open
                reg.append((full.buffer(tw, join_style="mitre", mitre_limit=1.6).intersection(dom), "trim", None))
            reg.append((inner, mat, tag))
            for p in pts:
                if p[1] > 0:
                    dent[self._k(p)] = sink

        ws = s["windscreen"]
        ub, ut = self.u_at("cowl", "roof_front", ws["bottom"]), self.u_at("cowl", "roof_front", ws["top"])
        pane([(ub, 0), (ub, self.width_at(ub) - ws["inset"][0]), (ut, self.width_at(ut) - ws["inset"][1]), (ut, 0)], "glass")
        lid = None
        if s.get("hatch"):
            h = s["hatch"]; lid = h.get("name", "hatch")
            i0, i1 = self.idx[h.get("from", "roof_rear")], self.idx[h.get("to", "tail_ridge")]
            low = self.idx[h["narrow_from"]] if "narrow_from" in h else 999; ua = U[i0] + 2
            if "x0" in h: ua = float(np.interp(h["x0"], self.C[i0:i1 + 1, 0], U[i0:i1 + 1])); i0 = int(np.searchsorted(U, ua, side="right")) - 1
            nar = h.get("narrow"); cor = [(U[i1], nar if i1 >= low else self.ye[i1] - h["inset"])]
            if "side" in h:                                          # lower corner as drawn in the rear view
                v0, v1, y0 = h["side"]; nar = max(nar, v0); u0 = min(max(self.u_at("tail_ridge", "tail_bottom", y0), U[low] + 1 if low < 999 else 0), U[i1] - 6); cor = [(u0, v0), (U[i1] - 3.5, v1), (U[i1], v1 - 3.5)]
            reg.append((Polygon([(ua, 0)] + [(ua, self.width_at(ua) - h["inset"])]
                                + [(U[i], nar if i >= low else self.ye[i] - h["inset"]) for i in range(i0 + 1, i1) if U[i] < cor[0][0] - .5] + cor + [(U[i1], 0)]).buffer(0), None, lid))
        if s.get("rear_glass"):
            rg = s["rear_glass"]; base = "glass_base" if "glass_base" in self.idx else "tail_top"
            a, b = self.u_at("roof_rear", base, rg["top"]), self.u_at("roof_rear", base, rg["bottom"])
            w0, w1, c = rg["half"][0], rg["half"][1], 5
            pane([(a, 0), (a, w0 - c), (a + c, w0), (b - c, w1), (b, w1 - c), (b, 0)], "glass", lid if lid and a > U[self.idx[s["hatch"].get("from", "roof_rear")]] else None)
        if s.get("bed"):
            b = s["bed"]; i0, i1 = self.idx[b.get("from", "glass_base")], self.idx[b.get("to", "tail_top")]
            if "end" in b:                                           # an open cockpit that stops before the tail
                ue = float(np.interp(b["end"], self.C[i0:i1 + 1, 0], U[i0:i1 + 1])); u_ = [U[i0] + b["wall"], *[u for u in U[i0 + 1:i1] if U[i0] + b["wall"] + 2 < u < ue - 2], ue]
                reg.append((Polygon([(u_[0], 0)] + [(u, self.width_at(u) - b["wall"]) for u in u_] + [(ue, 0)]), "trim", "bed"))
            else: reg.append((Polygon([(U[i0] + b["wall"], 0)] + [(min(max(U[i], U[i0] + b["wall"]), U[i1] - b["wall"]), self.ye[i] - b["wall"]) for i in range(i0, i1 + 1)] + [(U[i1] - b["wall"], 0)]), "trim", "bed"))
        hd = s["hood"]["half"] if s.get("hood") else None
        if hd:
            i0, i1 = self.idx["hood_front"], self.idx[s["hood"].get("to", "cowl")]
            if s["hood"].get("side"):                                # shut line as drawn in the front view, down to the grille and the lamps
                sd, yf, ue = s["hood"]["side"], s["hood"]["front"], U[self.idx["cowl"]] - 4.5
                pts = [(self.u_view("front", k * sd[0][0], yf), k * sd[0][0]) for k in (0, .5, 1)]
                for v, y in sd:
                    u = max(self.u_view("front", v, y), pts[-1][0] + .5)
                    if u < ue - 3: pts.append((u, min(v, self.width_at(u) - 3)))
                pts += [(ue, min(sd[-1][0], self.width_at(ue) - 3)), (ue, 0)]
                q = Polygon(pts).buffer(0); reg.append((max(getattr(q, "geoms", [q]), key=lambda k: k.area), None, "hood"))
            else: reg.append((Polygon([(U[i0], 0)] + [(U[i], hd[0]) for i in range(i0, i1)] + [(U[i1] - 2, hd[1]), (U[i1] - 2, 0)]),
                        None, "hood"))
        at = {"front": lambda y: self.u_at("nose_bottom", "hood_front", y), "rear": lambda y: self.u_at("tail_top", "rear_bottom", y)}
        g = s.get("grille")
        for q in [*([] if not g else [dict(end="front", y=g["y"], v=[0, g.get("panel_v", g["v"] + 1)], v2=[0, g.get("panel_v", g.get("v2", g["v"]) + 1)], mat="grille")]), *s.get("panels", [])]:
            u, (a0, a1), (b0, b1) = at[q["end"]], q["v"], q.get("v2", q["v"])
            reg.append((Polygon([(u(q["y"][0]), a0), (u(q["y"][0]), a1), (u(q["y"][1]), b1), (u(q["y"][1]), b0)]), q["mat"], None))
        for q in s.get("shapes", []):                                    # openings with a drawn outline, in front/rear view coordinates
            poly = Polygon([(self.u_view(q["end"], v, y), v) for v, y in q["points"]]).buffer(0); poly = max(getattr(poly, "geoms", [poly]), key=lambda k: k.area)
            reg.append((poly, q["mat"], None))
        for q in s["lamps"]:
            u = at[q["end"]]; yi = q.get("inner_y", q["y"])
            if q.get("wrap"):
                r = self.rows(q["end"], q["y"])
                iu = (lambda k: U[r[k]]) if yi == q["y"] else (lambda k: u(yi[k]))
                if q.get("contour"): shape = [(U[i], self.ye[i]) for i in r] + [(k, min(v, self.width_at(k) - 1)) for k, v in ((self.u_view(q["end"], v, y), v) for v, y in q["contour"])]
                else: shape = [(U[i], self.ye[i]) for i in r] + [(iu(-1), q["v"][-1]), (iu(0), q["v"][0])]
            elif q.get("shape") == "round":
                cv, cu, rr = q["center"][0], u(q["center"][1]), q["r"]
                shape = [(cu + rr * np.cos(t), cv + rr * np.sin(t)) for t in np.arange(16) * np.pi / 8]
            elif q.get("shape") == "poly":                           # any outline, in front/rear view coordinates
                shape = [(self.u_view(q["end"], v, y), v) for v, y in q["points"]]
            else:
                y0, y1 = sorted((u(q["y"][0]), u(q["y"][1])))
                shape = _rounded(y0, y1, *q["v"], 5) if q.get("shape") == "rounded" else [(y0, q["v"][0]), (y1, q["v"][0]), (y1, q["v"][1]), (y0, q["v"][1])]
            shape = Polygon(shape).buffer(0); shape = max(getattr(shape, "geoms", [shape]), key=lambda k: k.area)
            if not q.get("wrap"): shape = _keep_in(shape, Polygon([(a, w - .6) for a, w in zip(U, self.ye)] + [(U[-1], 0), (U[0], 0)]))
            if shape is None: continue
            tag = "lamp_" + q["end"][0].upper(); reg.append((shape, _cell(q), tag))
            for c in q.get("cells", []):
                if c["where"] == "outer":
                    part = shape.intersection(Polygon([(-1e4, c["at"]), (1e4, c["at"]), (1e4, 1e4), (-1e4, 1e4)])); part = max(getattr(part, "geoms", [part]), key=lambda k: k.area)
                else:
                    if q.get("wrap"):
                        lo, hi = (0, self.idx["roof_front"]) if q["end"] == "front" else (self.idx["roof_rear"], n - 1)
                        cu = U[min(range(lo, hi + 1), key=lambda i: abs(self.E[i, 1] - c["at"]))]
                    else: cu = u(c["at"])
                    part = self._band(shape, dict(c, sign=1 if q["end"] == "front" else -1), 0, cu)
                if part is not None and part.geom_type == "Polygon" and part.area > 1: reg.append((part, _cell(c), tag))

        near = [r[0] for r in reg if r[2] in ("lamp_F", "lamp_R")]
        if near:                                                     # hood and lid stay clear of the lamps
            near = unary_union(near).buffer(.8, join_style="mitre"); trim = lambda q: max(getattr(q, "geoms", [q]), key=lambda k: k.area)
            hole = [q for q, m, t in reg if m not in (None, "glass", "trim") and t is None and q.bounds[0] < U[self.idx["cowl"]]] if hd and s["hood"].get("side") else []
            both = unary_union([near, *[q.buffer(.8, join_style="mitre") for q in hole]])
            reg = [(trim(q.difference(both if t == "hood" else near).buffer(-.6, join_style="mitre").buffer(.6, join_style="mitre")), m, t) if t in ("hood", "hatch", "trunk") and q.distance(both if t == "hood" else near) < .1 else (q, m, t) for q, m, t in reg]

        def strip(p):
            x, v, y = self.lift(*p)
            q = self.mm(x, v, y)
            k = dent.get(self._k(p)) or (1.5 if any(g.contains(Point(p)) for g in wins) else 0)
            if k:                                                    # sink glass a little along the local normal
                a = self.mm(*self.lift(p[0] + 1, p[1])) - self.mm(*self.lift(p[0] - 1, p[1]))
                nrm = np.array([a[2], 0, -a[0]]); q = q - nrm / np.linalg.norm(nrm) * k * self.sz * (1 if nrm @ [0, 0, 1] >= 0 else -1)
            return q

        room = Polygon([(u, w - .6) for u, w in zip(U, self.ye)] + [(U[-1], 0), (U[0], 0)])
        pillar = Polygon([(u, w - 3.2) for u, w in zip(U, self.ye)] + [(U[-1], 0), (U[0], 0)])     # glass always leaves a pillar
        reg = [(_keep_in(q, pillar) if m == "glass" else q, m, t) for q, m, t in reg]; reg = [r for r in reg if r[0] is not None]
        wins = [q.buffer(.05) for q, m, t in reg if m == "glass"]
        wrapped = {"lamp_F", "lamp_R"}
        reg = [r for r in [(q, m, t) if t in wrapped else (_keep_in(q, room), m, t) for q, m, t in reg] if r[0] is not None]
        row0, row1 = set(), set()
        for t, m, tag in _sheet(dom, lines, reg):
            ids = [B.v(strip(p)) for p in t]
            for p, i in zip(t, ids):
                if abs(p[0] - U[0]) < 2 * GRID: row0.add((p[1], i))
                if abs(p[0] - U[-1]) < 2 * GRID: row1.add((p[1], i))
            B.tri(*ids[::-1], m, tag)

        # ---- flat floor
        front = [i for _, i in sorted(row0)]
        rear = [i for _, i in sorted(row1)]
        loop, last = rear[:], ring[len(self.E) - 1]
        for arc, dv in wells:
            loop += [B.v(side(p)) for p in refine([last, arc[0]])[1:-1]]
            last = arc[-1]
            loop += [B.v(side(arc[0])), B.v(self.mm(arc[0][0], dv, fl)), B.v(self.mm(arc[-1][0], dv, fl)), B.v(side(arc[-1]))]
        loop += [B.v(side(p)) for p in refine([last, ring[0]])[1:-1]] + front[::-1]
        pts = np.array([B.V[i][:2] for i in loop])
        look = {tuple(np.round(p, 3)): i for p, i in zip(pts, loop)}
        for t in _cdt(Polygon(np.round(pts, 3))):
            t = t[::-1] if _ccw(t) else t                            # facing down
            B.tri(*[look[tuple(np.round(p, 3))] for p in t], "underbody")
        return B

    @staticmethod
    def _k(p):
        return (round(float(p[0]), 2), round(float(p[1]), 2))

    @staticmethod
    def _clip(line, dom):
        g = LineString(line).intersection(dom)
        g = [g] if g.geom_type == "LineString" else [x for x in g.geoms if x.geom_type == "LineString"]
        return [list(x.coords) for x in g if x.length > 0.05]

    def body(self):
        """Full closed body: the half plus its mirror image, welded on the centre line."""
        H, B = self.half_body(), Builder()
        for sg, suf in ((1, "L"), (-1, "R")):
            m = [B.v(p * [1, sg, 1]) for p in H.V]
            for f, mat, tag in zip(H.F, H.mat, H.tag):
                t = tag if tag in (None, "hood", "hatch", "trunk", "bed") else tag + suf if tag[-2:] in ("_F", "_R") else f"{tag}_{suf}"
                f = [m[i] for i in f]
                B.tri(*(f if sg > 0 else f[::-1]), mat, t)
        return B


# ------------------------------------------------------------------ cutting panels out of the closed body
def plate_info(V, end):
    d = np.ptp(np.asarray(V), axis=0) / 1000
    return dict(kind="plate", end=end, width=round(float(d[1]), 3), height=round(float(d[2]), 3))


def light_info(name, V, c):
    """What a lamp is and which way it shines, so a game can put a light source at the pivot of the part."""
    role = next((r for r in ("head", "fog", "turn", "tail") if r in name), "light"); front = float(np.mean(np.asarray(V)[:, 0])) > 0
    return dict(kind="light", role=role, end="front" if front else "rear", shines=[0, 0, 1 if front else -1])


def mirror_housing(c, v0, v1, y0, y1, x0, x1, sg, mat, rnd):
    """Rounded shell of a side mirror: flat glass at the back, housing drawn in towards the front. `rnd`: 0 square, 1 oval."""
    a, b = (v1 - v0) / 2, (y1 - y0) / 2; vm, ym = (v0 + v1) / 2, (y0 + y1) / 2
    n = 4 / (rnd * 1.0 + 1e-6) if rnd < 1 else 2.0
    ang = np.radians([0, 32, 58, 90, 122, 148, 180, 212, 238, 270, 302, 328]); co, si = np.cos(ang), np.sin(ang); q = min(n, 8)
    k = (np.abs(co) ** q + np.abs(si) ** q) ** (-1 / q); ring = np.c_[k * co, k * si]
    secs = [(x1 - .6, .84), (x1, .95), (x1 - .45 * (x1 - x0), 1.0), (x0 + .12 * (x1 - x0), .74)]                 # glass, rim, widest, front
    V = [c.mm(x, sg * (vm + a * f * u), ym + b * f * w) for x, f in secs for u, w in ring]; m = len(ring); F, M = [], []
    V += [c.mm(secs[0][0], sg * vm, ym), c.mm(x0, sg * vm, ym)]
    for i in range(m):
        j = (i + 1) % m; F.append((m * 4, i, j)); M.append("mirror")
        for r in range(3): A, B, C, D = r * m + i, r * m + j, (r + 1) * m + j, (r + 1) * m + i; F += [(A, C, B), (A, D, C)]; M += ["trim" if r == 0 else mat] * 2
        F.append((m * 4 + 1, 3 * m + j, 3 * m + i)); M.append(mat)
    V, F = np.array(V, float), np.array(F); T = V[F]
    if np.einsum("ij,ij->i", T[:, 0], np.cross(T[:, 1], T[:, 2])).sum() < 0: F = F[:, ::-1]
    return V, F, M


def _ring(F):
    e = {(a, b) for f in F for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0]))}
    nxt = {a: b for a, b in e if (b, a) not in e}
    start = next(iter(nxt)); loop = [start]
    while nxt[loop[-1]] != start:
        loop.append(nxt[loop[-1]])
        if len(loop) > len(nxt) + 1: raise ValueError("a panel border crosses itself")
    if len(loop) != len(nxt):
        raise ValueError("panel outline is not a single loop")
    return loop


def _span(P):
    """Smallest-area triangulation of a closed 3D loop, without flattening it."""
    n = len(P); cost = np.zeros((n, n)); via = np.zeros((n, n), int)
    for d in range(2, n):
        for i in range(n - d):
            j = i + d; k = np.arange(i + 1, j)
            c = cost[i, k] + cost[k, j] + np.linalg.norm(np.cross(P[k] - P[i], P[j] - P[i]), axis=1)
            via[i, j] = k[c.argmin()]; cost[i, j] = c.min()
    out, todo = [], [(0, n - 1)]
    while todo:
        i, j = todo.pop()
        if j - i > 1:
            k = int(via[i, j]); out.append([i, k, j]); todo += [(i, k), (k, j)]
    return out


def _plate(P):
    """Triangulate a closed 3D loop in its best-fit plane; returns index triples wound like the loop."""
    c = P.mean(0)
    ax = np.linalg.svd(P - c)[2][:2]
    q = np.round((P - c) @ ax.T, 3)
    look = {tuple(p): i for i, p in enumerate(q)}
    area = 0.5 * np.sum(q[:, 0] * np.roll(q[:, 1], -1) - np.roll(q[:, 0], -1) * q[:, 1])
    if not Polygon(q).is_valid or len(look) < len(q):                # bent too far to be flattened, e.g. a lamp round a corner
        return _span(P)
    out = []
    for t in _cdt(Polygon(q)):
        if _ccw(t) != (area > 0):
            t = t[::-1]
        out.append([look[tuple(p)] for p in t])
    return out


def _main_piece(B, sel):
    """Keep the largest piece of a panel; slivers cut off by a neighbouring line go back to the body."""
    edge, group = {}, {i: i for i in sel}
    def root(i):
        while group[i] != i: i = group[i]
        return i
    for i in sel:
        for a, b in ((0, 1), (1, 2), (2, 0)):
            j = edge.setdefault(frozenset((B.F[i][a], B.F[i][b])), i)
            if j != i: group[root(i)] = root(j)
    V = np.array(B.V); size = {}
    for i in sel: a, b, c = (V[k] for k in B.F[i]); size.setdefault(root(i), [0, []]); size[root(i)][0] += np.linalg.norm(np.cross(b - a, c - a)); size[root(i)][1].append(i)
    best = max(size.values(), key=lambda q: q[0])[1]
    for _, q in size.values():
        if q is not best:
            for i in q: B.tag[i] = None
    return best


def split_panel(B: Builder, tag: str, thick: float, gap: float = 2.5, back="underbody", clear=5.0, follow=True):
    """Take the faces tagged `tag` out of the body as a closed slab and close the body behind it with a recess."""
    sel = [i for i, t in enumerate(B.tag) if t == tag]
    if not sel:
        return None
    sel = _main_piece(B, sel)
    F = [B.F[i] for i in sel]; M = [B.mat[i] for i in sel]
    V = np.array(B.V)
    N = np.zeros_like(V)
    for f in F:
        n = np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]])
        for i in f: N[i] += n
    ln = np.linalg.norm(N, axis=1); N[ln > 0] /= ln[ln > 0][:, None]
    loop = _ring(F)
    R, RN = V[loop], N[loop]
    # body side: walls + plate
    keep = [i for i in range(len(B.F)) if B.tag[i] != tag]
    B.F, B.mat, B.tag = [B.F[i] for i in keep], [B.mat[i] for i in keep], [B.tag[i] for i in keep]
    base = len(B.V)
    n = len(loop); used = sorted({i for f in F for i in f}); mp = {i: k for k, i in enumerate(used)}
    if follow:                                                        # the back runs parallel to the skin, so it cannot poke through
        order = loop + [i for i in used if i not in set(loop)]; at = {i: base + k for k, i in enumerate(order)}
        B.V += list(V[order] - N[order] * (thick + clear))
    else: B.V += list(R - RN * (thick + clear))                       # not welded: neighbouring recesses stay separate
    for i in range(n):
        j = (i + 1) % n
        B.tri(loop[i], loop[j], base + j, back); B.tri(loop[i], base + j, base + i, back)
    if follow:
        for f in F: B.tri(*[at[i] for i in f], back)
    else:
        for t in _plate(R - RN * (thick + clear)): B.tri(*[base + i for i in t], back)
    # the slab itself, pulled in a little so a shut line shows
    P = V[used].copy()
    T = np.roll(R, -1, 0) - np.roll(R, 1, 0)
    inw = np.cross(RN, T); inw /= np.maximum(np.linalg.norm(inw, axis=1), 1e-9)[:, None]
    for k, i in enumerate(loop):
        P[mp[i]] += inw[k] * gap
    front = P[[mp[i] for i in loop]]
    m = len(P)
    P = np.vstack([P, front - RN * thick] + ([P[[mp[i] for i in order[n:]]] - N[order[n:]] * thick] if follow else []))
    G = [[mp[i] for i in f] for f in F]
    for i in range(n):
        j = (i + 1) % n
        a, b = mp[loop[i]], mp[loop[j]]
        G += [[a, m + i, m + j], [a, m + j, b]]; M += [back, back]
    if follow:
        ix = {i: m + k for k, i in enumerate(order)}
        for f in F: G.append([ix[i] for i in f[::-1]]); M.append(back)
    else:
        for t in _plate(front - RN * thick): G.append([m + i for i in t[::-1]]); M.append(back)
    return P, np.array(G), M, loop


def _slab(V, F, N, loop, off, thick, gap):
    """Closed slab with the shape of an open patch, `off` below it. The rim is pulled in by `gap`."""
    used = sorted({i for f in F for i in f}); mp = {i: k for k, i in enumerate(used)}
    P = V[used] - N[used] * off
    R, RN = V[loop], N[loop]
    T = np.roll(R, -1, 0) - np.roll(R, 1, 0)
    inw = np.cross(RN, T); inw /= np.maximum(np.linalg.norm(inw, axis=1), 1e-9)[:, None]
    for k, i in enumerate(loop): P[mp[i]] += inw[k] * gap
    m, n = len(P), len(loop)
    order = loop + [i for i in used if i not in set(loop)]; ix = {i: m + k for k, i in enumerate(order)}
    P = np.vstack([P, P[[mp[i] for i in order]] - N[order] * thick]); G = [[mp[i] for i in f] for f in F]
    for i in range(n):
        j = (i + 1) % n; a, b = mp[loop[i]], mp[loop[j]]
        G += [[a, m + i, m + j], [a, m + j, b]]
    G += [[ix[i] for i in f[::-1]] for f in F]
    return P, np.array(G)


def _dome(c, n, r, seg=12):
    """Closed reflector bowl with a bulb: rings along the axis `n` around `c`. Returns V, F, and the ring index per face."""
    a = np.cross(n, [0, 0, 1.] if abs(n[2]) < .9 else [1., 0, 0]); a /= np.linalg.norm(a); b = np.cross(n, a)
    prof = [(1, -.12), (1, .30), (.86, .30), (.52, .02), (.34, .02), (.30, .26), (0, .36)]
    V = [c - n * .12 * r]; rows = [[0] * seg]
    for q, h in prof:
        if q == 0: rows.append([len(V)] * seg); V.append(c + n * h * r); continue
        rows.append(list(range(len(V), len(V) + seg)))
        V += [c + n * h * r + q * r * (a * np.cos(t) + b * np.sin(t)) for t in np.arange(seg) * 2 * np.pi / seg]
    F, K = [], []
    for k in range(len(rows) - 1):
        for i in range(seg):
            j = (i + 1) % seg
            for t in ((rows[k][i], rows[k][j], rows[k + 1][j]), (rows[k][i], rows[k + 1][j], rows[k + 1][i])):
                if len(set(t)) == 3: F.append(t); K.append(k)
    V, F = orient(np.array(V), np.array(F))
    return V, F, K


def _bowl(poly, at, n, D):
    """Closed reflector bowl in the shape of `poly` (lamp plane coordinates) with a small bulb; `at` lifts a plane point to space."""
    q = np.array(poly.simplify(1.5).exterior.coords)[:-1]; c = np.array(poly.representative_point().coords[0]); c = np.array(poly.centroid.coords[0]) if poly.contains(poly.centroid) else c
    if len(q) < 7: q = np.array([a + t * (b - a) for a, b in zip(q, np.roll(q, -1, 0)) for t in (0, .5)])
    m = len(q); rnd = np.array([(q[i] - c) / max(np.linalg.norm(q[i] - c), 1e-6) for i in range(m)]) * .16 * np.sqrt(poly.area)
    rings = [(q, .9), (q, .30), (c + .88 * (q - c), .30), (c + .5 * (q - c), .74), (c + rnd, .74), (c + .85 * rnd, .42)]
    V, F, K = [at(c) - n * .9 * D], [], []; rows = [[0] * m]
    for p, d in rings: rows.append(list(range(len(V), len(V) + m))); V += [at(a) - n * d * D for a in p]
    rows.append([len(V)] * m); V.append(at(c) - n * .36 * D)
    for k in range(len(rows) - 1):
        for i in range(m):
            j = (i + 1) % m
            for t in ((rows[k][i], rows[k][j], rows[k + 1][j]), (rows[k][i], rows[k + 1][j], rows[k + 1][i])):
                if len(set(t)) == 3: F.append(t); K.append(k)
    V, F = orient(np.array(V), np.array(F))
    return V, F, K


LAMP_DEPTH = 14          # smallest distance between glass and cluster, millimetres


def lamp_cluster(B, tag, depth=24.0, spots=()):
    """Turn the faces tagged `tag` into two-layer lamps: a clear cover in front, the cluster with its cells behind it.
    Returns {part name suffix: (V, F, materials)}; the body is closed behind with a recess."""
    sel = [i for i, t in enumerate(B.tag) if t == tag]
    if not sel: return {}
    V = np.array(B.V); F = [B.F[i] for i in sel]; M = [B.mat[i] for i in sel]
    N = np.zeros_like(V)
    for f in F:
        q = np.cross(V[f[1]] - V[f[0]], V[f[2]] - V[f[0]])
        for i in f: N[i] += q
    ln = np.linalg.norm(N, axis=1); N[ln > 0] /= ln[ln > 0][:, None]
    keep = [i for i in range(len(B.F)) if B.tag[i] != tag]
    B.F, B.mat, B.tag = [B.F[i] for i in keep], [B.mat[i] for i in keep], [B.tag[i] for i in keep]

    def islands(idx):
        """Groups of faces joined by edges."""
        edge = {}
        for i in idx:
            for a, b in ((0, 1), (1, 2), (2, 0)): edge.setdefault(frozenset((F[i][a], F[i][b])), []).append(i)
        nb = {i: set() for i in idx}
        for q in edge.values():
            for i in q: nb[i] |= set(q)
        left, out = set(idx), []
        while left:
            todo, grp = [min(left)], set()
            while todo:
                i = todo.pop()
                if i in grp: continue
                grp.add(i); todo += nb[i] - grp
            left -= grp; out.append(sorted(grp))
        return out

    area = lambda idx: sum(np.linalg.norm(np.cross(V[F[i][1]] - V[F[i][0]], V[F[i][2]] - V[F[i][0]])) for i in idx) / 2
    out = {}
    def add(name, v, f, m): out.setdefault(name, []).append((v, f, m))
    for grp in islands(range(len(F))):
        fs = [F[i] for i in grp]; loop = _ring(fs); size = np.sqrt(area(grp)); D = float(np.clip(.2 * size, LAMP_DEPTH, max(depth, LAMP_DEPTH)))
        per = np.linalg.norm(V[loop] - np.roll(V[loop], -1, 0), axis=1).sum(); slim = 2 * area(grp) / per      # half the width of a slim lamp
        D = min(D, 1.2 * slim + 8)
        base, n = len(B.V), len(loop); back = V[loop] - N[loop] * (D + 6); B.V += list(back)
        for i in range(n):
            j = (i + 1) % n
            B.tri(loop[i], loop[j], base + j, "underbody"); B.tri(loop[i], base + j, base + i, "underbody")
        ix = {k: base + i for i, k in enumerate(loop)}                 # the back follows the lamp, so that it never stands in front of the cluster
        for k in sorted({i for q in fs for i in q} - set(ix)): ix[k] = len(B.V); B.V.append(V[k] - N[k] * (D + 6))
        for q in fs: B.tri(*[ix[i] for i in q], "underbody")
        v, f = _slab(V, fs, N, loop, 0, 3, min(1.0, .05 * slim)); add("glass", v, f, ["lens"] * len(f))
        v, f = _slab(V, fs, N, loop, D, 3, min(1.5, .08 * slim)); add("cluster", v, f, ["reflector"] * len(f))
        for mat in sorted({M[i] for i in grp}):
            _, light, lens = mat.split(":")
            for g in islands([i for i in grp if M[i] == mat]):
                fg = [F[i] for i in g]
                try: lp = _ring(fg)
                except ValueError: continue
                w = area(g) / (np.linalg.norm(V[lp] - np.roll(V[lp], -1, 0), axis=1).sum() / 2)
                if lens != "headlight_lens":
                    v, f = _slab(V, fg, N, lp, .45 * D, .4 * D, min(5.0, .16 * w)); add(light, v, f, [lens] * len(f))
                    if spots and "tail" in light:                     # round lamps drawn inside the tail lamp stand out as lenses with a bright rim
                        fn = np.array([np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]]) for t in fg]); fn /= np.linalg.norm(fn, axis=1)[:, None] + 1e-9; tri = np.array([V[list(t)].mean(0) for t in fg])
                        for y, z, r, _ in spots:
                            i = min(range(len(fg)), key=lambda i: np.hypot(tri[i][1] - y, tri[i][2] - z)); T3 = Polygon([(V[k][1], V[k][2]) for k in fg[i]])
                            if min(Polygon([(V[k][1], V[k][2]) for k in t]).buffer(0).distance(Point(y, z)) for t in fg) > 1 or abs(fn[i][0]) < .3: continue
                            p = np.array([tri[i][0] - ((np.array([y, z]) - tri[i][1:]) @ fn[i][1:]) / fn[i][0], y, z]); v, f, ring = _dome(p - fn[i] * .42 * D, fn[i], .8 * r)
                            add(light, v, np.asarray(f), ["reflector" if z_ < 2 else lens for z_ in ring])
                    continue
                # head lamp: reflector bowls in the shape of the glass, or round ones where the drawing shows circles
                tri = np.array([V[list(t)].mean(0) for t in fg]); wt = np.array([area([i]) for i in g]); fn = np.array([np.cross(V[t[1]] - V[t[0]], V[t[2]] - V[t[0]]) for t in fg]); fn /= np.linalg.norm(fn, axis=1)[:, None] + 1e-9
                sg = np.sign((fn * wt[:, None]).sum(0)[0]) or 1.; ahead = [i for i in range(len(fg)) if fn[i][0] * sg > .45] or list(range(len(fg)))
                nn = (fn[ahead] * wt[ahead][:, None]).sum(0); nn[2] *= .3; nn /= np.linalg.norm(nn); ax = np.cross([0, 0, 1.], nn); ax /= np.linalg.norm(ax); up = np.cross(nn, ax)
                flat = lambda p: (p @ ax, p @ up); T2 = {i: Polygon([flat(V[k]) for k in fg[i]]).buffer(0) for i in ahead}; T2 = {i: q for i, q in T2.items() if q.area > .5}
                if not T2: continue
                face = unary_union([q.buffer(.05) for q in T2.values()]); face = max(getattr(face, "geoms", [face]), key=lambda q: q.area); face = Polygon(face.exterior)
                def at(q):
                    i = min(T2, key=lambda i: T2[i].distance(Point(q))); p0 = V[fg[i][0]]; base_ = ax * q[0] + up * q[1]; return base_ + nn * (((p0 - base_) @ fn[i]) / (nn @ fn[i]))
                light_ = light.replace("light_head", "light_turn_F").replace("light_tail", "light_turn_R"); mine = []
                for y, z, r, kind in spots:
                    i = min(T2, key=lambda i: np.hypot(tri[i][1] - y, tri[i][2] - z)); p = np.array([tri[i][0], y, z]); p[0] = tri[i][0] - ((p - tri[i])[1:] @ fn[i][1:]) / fn[i][0]; c2 = Point(flat(p))
                    if face.distance(c2) < 1: mine.append((c2, r, kind))
                rest = face.buffer(-.05 * w)
                for c2, r, kind in mine:
                    r = min(r, 1.4 * D + 45); v, f, ring = _dome(at((c2.x, c2.y)) - nn * .62 * D, nn, r)
                    add(light_ if kind == "t" else light, v, np.asarray(f), [("indicator_lens" if kind == "t" else "headlight_lens") if z >= 5 or kind == "t" and z >= 2 else "reflector" for z in ring]); rest = rest.difference(c2.buffer(r * 1.12))
                if any(kind != "t" for *_, kind in mine): continue
                rest = max(getattr(rest, "geoms", [rest]), key=lambda q: q.area)
                if rest.area < 100: continue
                a0, _, a1, _ = rest.bounds; h = rest.area / (a1 - a0); pieces = [rest]
                if a1 - a0 > 2.7 * h:
                    m = .5 * (a0 + a1); g_ = .02 * (a1 - a0); pieces = [rest.intersection(Polygon([(l, -1e5), (r, -1e5), (r, 1e5), (l, 1e5)])) for l, r in ((a0 - 1, m - g_), (m + g_, a1 + 1))]
                for q in pieces:
                    q = max(getattr(q, "geoms", [q]), key=lambda k: k.area)
                    if q.geom_type != "Polygon" or q.area < 60: continue
                    v, f, ring = _bowl(q, at, nn, D); add(light, v, f, ["headlight_lens" if k >= 5 else "reflector" for k in ring])
    return {k: merge(*q) for k, q in out.items()}


# ------------------------------------------------------------------ simple closed solids
def hexa(p0, p1, taper=1.0):
    """Box between two corners; `taper` scales the +x face about its centre."""
    lo, hi = np.minimum(p0, p1).astype(float), np.maximum(p0, p1).astype(float)
    V = np.array([[(lo, hi)[i][0], (lo, hi)[j][1], (lo, hi)[k][2]] for i in (0, 1) for j in (0, 1) for k in (0, 1)])
    c = (lo + hi) / 2
    V[4:, 1:] = c[1:] + (V[4:, 1:] - c[1:]) * taper
    F = [(0, 1, 3), (0, 3, 2), (4, 6, 7), (4, 7, 5), (0, 4, 5), (0, 5, 1), (2, 3, 7), (2, 7, 6), (0, 2, 6), (0, 6, 4), (1, 5, 7), (1, 7, 3)]
    return V, np.array(F)


def sweep(sections):
    """Closed solid through equally sized closed sections (k x n x 3), capped at both ends."""
    S = np.asarray(sections, float); k, n = S.shape[:2]
    F = []
    for a in range(k - 1):
        for i in range(n):
            j = (i + 1) % n
            F += [(a * n + i, a * n + j, a * n + n + j), (a * n + i, a * n + n + j, a * n + n + i)]
    F += [[i for i in t[::-1]] for t in _plate(S[0])] + [[(k - 1) * n + i for i in t] for t in _plate(S[-1])]
    return orient(S.reshape(-1, 3), np.array(F))


def orient(V, F):
    vol = np.einsum("ij,ij->i", V[F[:, 0]], np.cross(V[F[:, 1]], V[F[:, 2]])).sum()
    return V, (F if vol > 0 else F[:, ::-1])


def merge(*solids):
    V, F, M, o = [], [], [], 0
    for v, f, m in solids:
        V.append(v); F.append(np.asarray(f) + o); M += m if isinstance(m, list) else [m] * len(f); o += len(v)
    return np.vstack(V), np.vstack(F), M


def wheel(R, rim, w, seg=18, spokes=0):
    """One closed lathe: tyre with shoulders, dished rim and hub. The outer face looks to +y."""
    h = w / 2
    prof = [(0, .30 * h, "rim"), (.26 * R, .30 * h, "rim"), (.30 * R, .05 * h, "rim_dark"), (rim * .86, .30 * h, "rim"), (rim, .86 * h, "tire"),
            (.93 * R, h, "tire"), (R, .72 * h, "tire"), (R, -.72 * h, "tire"), (.93 * R, -h, "tire"), (rim, -.8 * h, "underbody"), (0, -.5 * h, None)]
    m = max(1, int(np.ceil(18 / (4 * spokes)))) if spokes else 1      # alloy: dark gaps between the spokes; with few spokes each one takes several steps, so that the tyre stays round
    if spokes: seg = 4 * spokes * m
    V, F, M = [], [], []
    rows = []
    for r, y, _ in prof:
        if r == 0:
            rows.append([len(V)] * seg); V.append((0, y, 0)); continue
        rows.append(list(range(len(V), len(V) + seg)))
        V += [(r * np.sin(2 * np.pi * i / seg), y, r * np.cos(2 * np.pi * i / seg)) for i in range(seg)]
    for a in range(len(prof) - 1):
        for i in range(seg):
            j = (i + 1) % seg
            for t in ((rows[a][i], rows[a + 1][i], rows[a + 1][j]), (rows[a][i], rows[a + 1][j], rows[a][j])):
                if len(set(t)) == 3:
                    F.append(t); M.append(("rim" if i // m % 4 < 2 else "rim_dark") if spokes and a in (1, 2) else prof[a][2])
    V, F = orient(np.array(V, float), np.array(F))
    return V, F, M


# ------------------------------------------------------------------ assembly
def build(spec: dict) -> list[Part]:
    c = Cage(spec); s = spec
    B = c.body()
    parts: list[Part] = []
    P = lambda *a, **k: parts.append(Part(*a, **k))

    def panel(tag, thick, hinge=None, **ex):
        r = split_panel(B, tag, thick, gap=1.0 if tag.startswith("light") else 3.0)
        if r is None:
            return
        V, F, M, _ = r
        pv = hinge(V) if hinge else V.mean(0)
        P(tag, V, F, M, tuple(pv), None, ex)

    for d in s.get("doors", []):
        front = d["name"].endswith("F")
        for sd, sg in (("L", 1), ("R", -1)):
            def hinge(V, sg=sg):
                k = V[:, 0] > V[:, 0].max() - 60
                return np.array([V[:, 0].max(), sg * np.abs(V[k, 1]).max(), V[:, 2].min() + 200])
            panel(d["name"] + sd, 40, hinge, kind="door", hinge_axis=[0, 1, 0], open_angle=-65 if sd == "L" else 65)
    if s.get("hood"): panel("hood", 22, lambda V: np.array([V[:, 0].min(), 0, V[V[:, 0] < V[:, 0].min() + 30][:, 2].max()]), kind="hood", hinge_axis=[1, 0, 0], open_angle=-50)
    lid = s["hatch"].get("name", "hatch") if s.get("hatch") else None
    if lid: panel(lid, 28, lambda V: np.array([V[V[:, 2] > V[:, 2].max() - 15][:, 0].max(), 0, V[:, 2].max()]), kind=lid, hinge_axis=[1, 0, 0], open_angle=75 if lid == "hatch" else 60)
    for end in "FR":
        for sd in "LR":
            for nm, (V, F, M) in lamp_cluster(B, f"lamp_{end}{sd}", spots=[(v * c.sy * (1 if sd == "L" else -1), (c.gnd - y) * c.sz, r * c.sy, k) for q in c.s["lamps"] if q["end"][0].upper() == end for v, y, r, k in q.get("spots", [])]).items():
                if nm in ("glass", "cluster"): P(f"{'cover' if nm == 'glass' else 'cluster'}_{end}{sd}", V, F, M, tuple(V.mean(0)), "body")
                else: P(nm + sd if nm[-2:] in ("_F", "_R") else f"{nm}_{sd}", V, F, M, tuple(V.mean(0)), None, light_info(nm, V, c))
    if s.get("bed"): split_panel(B, "bed", s["bed"]["depth"], back="trim", clear=0, follow=False)
    if s.get("soft"):                                                # folding top: everything painted above the belt between windscreen and rear deck
        x0, x1, y = s["soft"]; V = np.array(B.V); q = V[np.array(B.F)].mean(1); X = c.x0 - q[:, 0] / c.sx
        B.mat = ["soft" if m == "paint" and x0 < x < x1 and z / c.sz > -y else m for m, x, z in zip(B.mat, X, q[:, 2])]
    P("body", np.array(B.V), np.array(B.F), B.mat)

    # ---- grille slats and bars follow the bowed nose
    g = s.get("grille") or dict(v=1, y=[0, 1], slats=[], bars=[]); fy = lambda y: c.u_at("nose_bottom", "hood_front", y)
    gv = lambda y: float(np.interp(y, g["y"], [g["v"], g.get("v2", g["v"])]))
    def bar(vs, ya, yb, out):
        sec = []
        for v in vs:
            a, b = c.mm(*c.lift(fy(ya), v)), c.mm(*c.lift(fy(yb), v))
            o = np.array([out, 0, 0.])
            sec.append([a - o, b - o, b + o, a + o])
        return (*sweep(sec), "slat")
    def upright(v, ya, yb):                                              # an upright bar follows the curve of the nose in short pieces
        return [bar((v - .9, v + .9), a, b, 11) for ys in [np.linspace(ya, yb, max(int(abs(yb - ya) // 5), 1) + 1)] for a, b in zip(ys, ys[1:])]
    from .trace import lamp_area
    dark = lamp_area(s.get("lamps", []), "front")                                  # no slats across a lamp
    solids = [bar([k * gv(y) for k in (-1, -.5, 0, .5, 1)], y - .9, y + .9, 9) for y in g["slats"]]
    solids += [q for b in g["bars"] for k in ((-1, 1) if b else (1,)) for q in upright(k * b, g["y"][0] + 1, g["y"][1] - 1)]
    for q in s.get("shapes", []):                                         # slats clipped to the outline
        if not q.get("slats"): continue
        poly = Polygon([tuple(p) for p in q["points"]]).buffer(0); x0, y0, x1, y1 = poly.bounds; sty = q["slats"]; n = int(sty[1:] or 4)
        def cut(line):
            g = poly.buffer(-1).difference(dark.buffer(1.5)).intersection(line); return [k.coords for k in getattr(g, "geoms", [g]) if k.geom_type == "LineString" and k.length > 4]
        for i in range(n):
            f = (i + .5) / n
            if sty[0] == "h":
                y = y0 + f * (y1 - y0)
                for k in cut(LineString([(x0 - 1, y), (x1 + 1, y)])):
                    a, b = sorted((k[0][0], k[-1][0])); b = min(b, c.width_at(fy(y)) - 2.5)
                    if b - a < 3: continue
                    if a < 2: solids.append(bar([b * j for j in (-1, -.5, 0, .5, 1)], y - .8, y + .8, 9))
                    else: solids += [bar([w * j for j in (a, (a + b) / 2, b)][::w], y - .8, y + .8, 9) for w in (1, -1)]
            else:
                x = x0 + (x1 - x0) * (i / n if x0 < 2 else f)
                for k in cut(LineString([(max(x, .1), y0 - 1), (max(x, .1), y1 + 1)])):
                    a, b = sorted((k[0][1], k[-1][1])); solids += [q for w in ((1, -1) if x > .5 else (1,)) for q in upright(w * x, a, b)]
    if solids: P("grille_slats", *merge(*solids), parent="body")

    # ---- bumpers: a two-step section swept round the corners
    for end, nm in (("front", "bumper_front"), ("rear", "bumper_rear")):
        b = s.get(nm)
        if not b: continue
        y0, y1 = b["y"]; sg = 1 if end == "front" else -1
        path = np.array([(x, -v) for v, x in b["path"][:0:-1]] + [(x, v) for v, x in b["path"]], float)
        d = np.gradient(path, axis=0)
        nrm = np.c_[-d[:, 1], d[:, 0]]; nrm /= np.linalg.norm(nrm, axis=1)[:, None]
        cen = np.array([c.x0, 0]); nrm *= np.sign(np.einsum("ij,ij->i", nrm, path - cen))[:, None]
        h = y1 - y0
        t = b.get("depth", 7); prof = [(-t, y0), (-1, y0), (0, y0 + .08 * h), (0, y0 + .45 * h), (-1.6, y0 + .52 * h), (-1.6, y0 + .92 * h), (-3, y1), (-t, y1)]
        sec = [[c.mm(p[0] + n[0] * o, p[1] + n[1] * o, y) for o, y in prof] for p, n in zip(path, nrm)]
        V, F = sweep(sec)
        P(nm, V, F, [b.get("mat", "bumper")] * len(F))

    ft = s.get("front_turn")
    if ft:
        pth = np.array(s["bumper_front"]["path"], float)
        for sd, sg in (("L", 1), ("R", -1)):
            sec = []
            for v in np.linspace(*ft["v"], 2):
                x = np.interp(v, pth[:, 0], pth[:, 1])
                sec.append([c.mm(x + dx, sg * v, y) for dx, y in ((3, ft["y"][0]), (.6, ft["y"][0]), (.6, ft["y"][1]), (3, ft["y"][1]))])
            V, F = sweep(sec)
            P(f"light_turn_F{sd}", V, F, ["indicator_lens"] * len(F), tuple(V.mean(0)), extras=light_info("light_turn_F", V, c))
    fp, rp = s.get("front_plate"), s.get("rear_plate")
    on = lambda key, q: bool(s.get(key)) and min(s[key]["y"][1], q["y"][1]) - max(s[key]["y"][0], q["y"][0]) > 1.5      # a plate that sits on the bumper lies in front of it
    if fp and on("bumper_front", fp): fp = {**fp, "x": min(fp["x"], min(x for _, x in s["bumper_front"]["path"]) - .8)}
    if fp: V, F = hexa(c.mm(fp["x"] + 3, -fp["v"], fp["y"][1]), c.mm(fp["x"], fp["v"], fp["y"][0])); P("plate_front", V, F, ["plate"] * 12, tuple(V.mean(0)), extras=plate_info(V, "front"))
    ry = lambda y: c.u_at("tail_top", "rear_bottom", y)
    if rp:
        xs = [max(c.lift(ry(y), v)[0] for v in (0, rp["v"] / 2, rp["v"])) for y in rp["y"]]; ym = sum(rp["y"]) / 2; xm = max(c.lift(ry(y), v)[0] for v in (0, rp["v"]) for y in (ym, .5 * (ym + rp["y"][0]), .5 * (ym + rp["y"][1])))
        lift_ = max(0, xm - min(xs) if min(xs) < max(xs) - 6 else xm - sum(xs) / 2); xs = [x + lift_ for x in xs]          # flat plate just outside the bowed tail
        if on("bumper_rear", rp): out = max(x for _, x in s["bumper_rear"]["path"]) + .2; xs = [max(x, out) for x in xs]
        sec = [[c.mm(x + o, v, y) for y, x, o in ((rp["y"][0], xs[0], -3), (rp["y"][0], xs[0], .8), (rp["y"][1], xs[1], .8), (rp["y"][1], xs[1], -3))] for v in (-rp["v"], rp["v"])]
        V, F = sweep(sec); P("plate_rear", V, F, ["plate"] * len(F), tuple(V.mean(0)), extras=plate_info(V, "rear"), parent=lid if lid and rp["y"][1] < c.C[c.idx[s["hatch"].get("to", "tail_ridge")], 1] else None)
    for q in s.get("tubes", []):                                     # round bars: roll bars, racks, guards; path in (x, v, y)
        for sg in ((1, -1) if q.get("both", True) else (1,)):
            pt = [c.mm(x, sg * v, y) for x, v, y in q["path"]]; n = q.get("seg", 6); sec = []
            for i, p in enumerate(pt):
                d = pt[min(i + 1, len(pt) - 1)] - pt[max(i - 1, 0)]; d /= np.linalg.norm(d)
                a = np.cross(d, [0, 0, 1.] if abs(d[2]) < .9 else [0, 1., 0]); a /= np.linalg.norm(a); b = np.cross(d, a)
                sec.append([p + q["r"] * (a * np.cos(t) + b * np.sin(t)) for t in np.arange(n) * 2 * np.pi / n])
            V, F = sweep(sec); P(f"{q['name']}_{'L' if sg > 0 else 'R'}", V, F, [q.get("mat", "trim")] * len(F), tuple(V.mean(0)))
    for q in s.get("boxes", []):                                     # plain blocks: (x0, x1, v0, v1, y0, y1)
        x0, x1, v0, v1, y0, y1 = q["box"]
        for sg in ((1, -1) if v0 > 0 else (1,)):
            V, F = hexa(c.mm(x1, sg * (v0 if v0 > 0 else -v1), y1), c.mm(x0, sg * v1, y0), q.get("taper", 1.0))
            P(q["name"] + ("" if v0 <= 0 else "_L" if sg > 0 else "_R"), V, F, [q.get("mat", "paint")] * len(F), tuple(V.mean(0)))
    for x in s.get("extrusions", []):                                # spoilers and the like: a side-view section pulled across
        lo, hi = x["v"] if isinstance(x["v"], list) else (-x["v"], x["v"]); top = max(abs(lo), abs(hi))
        for sg in ((1, -1) if isinstance(x["v"], list) else (1,)):   # a pair of numbers makes a left and a right piece
            sec = [[c.mm(a + x.get("sweep", 0) * (v / top) ** 2, sg * v, b + x.get("droop", 0) * (v / top) ** 2) for a, b in x["section"]]
                   for v in np.linspace(lo, hi, x.get("steps", 1) + 1)]
            V, F = sweep(sec); P(x["name"] + {1: "L", -1: "R"}[sg] * isinstance(x["v"], list), V, F, [x["mat"]] * len(F), parent=x.get("parent"))

    # ---- side details
    tris = np.vstack([q.V[np.asarray(q.F)] for q in parts if q.name == "body" or q.name.startswith("door_")])
    tris = tris[tris[:, :, 1].min(1) > 0]
    def skin(x, y):
        """Half width of the finished body at a point of the side view: details lie on its facets, not on the ideal curve."""
        p = c.mm(x, 0, y)[[0, 2]]; a, b, d = (tris[:, i][:, [0, 2]] for i in range(3)); u, v, w = b - a, d - a, p - a
        k = u[:, 0] * v[:, 1] - u[:, 1] * v[:, 0]; k = np.where(np.abs(k) < 1e-6, np.nan, k)
        s_, t_ = (w[:, 0] * v[:, 1] - w[:, 1] * v[:, 0]) / k, (u[:, 0] * w[:, 1] - u[:, 1] * w[:, 0]) / k
        with np.errstate(invalid="ignore"): i = np.where((s_ >= -1e-6) & (t_ >= -1e-6) & (s_ + t_ <= 1 + 1e-6))[0]
        z = tris[i, 0, 1] + s_[i] * (tris[i, 1, 1] - tris[i, 0, 1]) + t_[i] * (tris[i, 2, 1] - tris[i, 0, 1])
        h = c.half(x, y); z = z / c.sy
        return float(z.max()) if len(z) and abs(z.max() - h) < 12 else h
    for sd, sg in (("L", 1), ("R", -1)):
        def slab(quad, out, mat):
            """Thin closed plate lying on the body side; `quad` in side-view pixels."""
            o = [c.mm(x, sg * (skin(x, y) + out), y) for x, y in quad]
            i = [c.mm(x, sg * (skin(x, y) - 1), y) for x, y in quad]
            V = np.array(o + i); n = len(quad)
            F = [list(t) for t in _plate(np.array(o))] + [[n + k for k in t[::-1]] for t in _plate(np.array(o))]
            for a in range(n):
                b = (a + 1) % n; F += [[b, a, n + a], [b, n + a, n + b]]
            return (*orient(V, np.array(F)), mat)
        doors = {d["name"]: Polygon(d["outline"]) for d in s.get("doors", [])}
        for m0, rs in enumerate(s.get("rub_strips", [s["rub_strip"]] if s.get("rub_strip") else [])):
            (xa, ya0), (_, ya1) = rs["front"]; (xb, yb0), (_, yb1) = rs["rear"]
            top = lambda x: np.interp(x, [xa, xb], [ya0, yb0]); bot = lambda x: np.interp(x, [xa, xb], [ya1, yb1])
            mid = LineString([(xa, (ya0 + ya1) / 2), (xb, (yb0 + yb1) / 2)]); cuts = {xa, xb}
            for d in doors.values():
                if d.intersects(mid):
                    b = d.intersection(mid).bounds; cuts |= {b[0], b[2]}
            cuts = [c for i, c in enumerate(sorted(cuts)) if not i or c - sorted(cuts)[i - 1] > 6 or c == xb]        # no gap where two doors meet
            for k, (x0, x1) in enumerate(zip(cuts, cuts[1:])):
                x0, x1 = x0 + .5, x1 - .5
                if x1 - x0 < 3: continue
                m = Point((x0 + x1) / 2, (top((x0 + x1) / 2) + bot((x0 + x1) / 2)) / 2)
                door = next((n + sd for n, d in doors.items() if d.contains(m)), None)
                sec = []; o_ = rs.get("out", 1.3); m = rs.get("mat", "trim")
                for x in np.linspace(x0, x1, max(2, int((x1 - x0) / 22) + 2)):      # follows the curve of the side
                    h0, h1 = (max(skin(q, f(q)) for q in (x, max(x - 9, x0), min(x + 9, x1))) for f in (top, bot)); sec.append([c.mm(x, sg * h, y) for h, y in ((h0 - 1.2, top(x)), (h0 + o_, top(x)), (h1 + o_, bot(x)), (h1 - 1.2, bot(x)))])
                V, F = sweep(sec)
                P(f"rub_strip_{m0}{k}{sd}", V, F, [m] * len(F), parent=door)
        for k, hd in enumerate(s.get("handles", [s["handle"]] if s.get("handle") else [])):
            (x0, x1), (y0, y1) = hd["x"], hd["y"]
            V, F, m = slab([(x0, y0), (x0, y1), (x1, y1), (x1, y0)], 1.8, hd.get("mat", "trim"))
            P(f"handle_{'FR'[k]}{sd}", V, F, [m] * len(F), parent=s["doors"][k]["name"] + sd)
        rr = s.get("roof_rail")
        if rr:                                                       # triangular tube on the roof edge, feet buried in the roof
            sec = []
            for x, y in rr["line"]:
                v = rr["v"] if np.isscalar(rr["v"]) else np.interp(x, *rr["v"])
                sec.append([c.mm(x, sg * (v - 2.2), y + rr["h"]), c.mm(x, sg * (v + 2.2), y + rr["h"]), c.mm(x, sg * v, y)])
            V, F = sweep(sec); P(f"roof_rail_{sd}", V, F, [rr.get("mat", "trim")] * len(F))
        rp_ = s.get("repeater")
        if rp_:
            (x0, x1), (y0, y1) = rp_["x"], rp_["y"]
            V, F, m = slab([(x0, y0), (x0, y1), (x1, y1), (x1, y0)], 1.2, "indicator_lens")
            P(f"light_turn_side_{sd}", V, F, [m] * len(F))
        mi = s.get("mirror")
        if mi:
            (v0, v1), (y0, y1), (x0, x1) = mi["housing_v"], mi["housing_y"], mi["x"]
            xm = (x0 + x1) / 2
            V, F, MM = mirror_housing(c, v0, v1, y0, y1, x0, x1, sg, mi.get("mat", "trim"), mi.get("round", .55))
            bx, by = mi["base"]; hb = c.half(bx, by) - 1
            arm = sweep([[c.mm(bx + dx, sg * hb, by + dy) for dx, dy in ((-3, -2.5), (3, -2.5), (3, 3), (-3, 3))],
                         [c.mm(xm + dx, sg * (v0 + 4), y1 - 1.5 + dy) for dx, dy in ((-2, -2), (2, -2), (2, 1), (-2, 1))]])
            VV, FF, M = merge((V, F, MM), (*arm, "trim"))
            P(f"mirror_{sd}", VV, FF, M, tuple(c.mm(bx, sg * hb, by)), parent=s["doors"][0]["name"] + sd if s.get("doors") else None, extras=dict(kind="mirror", hinge_axis=[0, 1, 0]))
        w = s["wheel"]
        for a in s["arches"]:
            V, F, M = wheel(w["radius"] * c.sz, w["rim"] * c.sz, w["width"] * c.sy, seg=w.get("seg", 18), spokes=w.get("spokes", 0))
            if sg < 0:
                V = V * [1, -1, 1]; F = F[:, ::-1]
            hub = np.array([(c.x0 - a["axle"][0]) * c.sx, sg * w["track_v"][0 if a["end"] == "F" else 1] * c.sy, w["radius"] * c.sz])
            P(f"wheel_{a['end']}{sd}", V + hub, F, M, tuple(hub), extras=dict(
                kind="wheel", radius=round(w["radius"] * c.sz / 1000, 4), width=round(w["width"] * c.sy / 1000, 4), spin_axis=[1, 0, 0],
                steer_axis=[0, 1, 0] if a["end"] == "F" else None, suspension_axis=[0, 1, 0], suspension_travel=[-0.08, 0.06]))
    for k, hv in enumerate(s.get("hood_vents", [s["hood_vent"]] if s.get("hood_vent") else [])):
        (x0, x1), (va, vb) = hv["x"], hv["v"]
        i0, i1 = c.idx["hood_front"], c.idx["cowl"]
        ux = lambda x: float(np.interp(x, c.C[i0:i1 + 1, 0], c.U[i0:i1 + 1]))
        sec = []
        for v in (va, vb):
            a, b, m = (np.array(c.lift(ux(x), v)) for x in (x0, x1, x0 + 6))
            sec.append([c.mm(*(a + [0, 0, 1])), c.mm(*(b + [0, 0, 1])), c.mm(*(m - [0, 0, 3.5]))])
        V, F = sweep(sec); P(f"hood_vent_{k}", V, F, ["trim"] * len(F), parent="hood")
    if s.get("kit") or s.get("axles"):
        from .kit import add_kit
        add_kit(parts, s, c.mm)
    return parts


def check(p: Part) -> dict:
    """Closed = every edge is used exactly twice, once in each direction."""
    from collections import Counter
    e = Counter((int(a), int(b)) for f in p.F for a, b in ((f[0], f[1]), (f[1], f[2]), (f[2], f[0])))
    ok = all(n == 1 and e.get((b, a), 0) == 1 for (a, b), n in e.items())
    vol = np.einsum("ij,ij->i", p.V[p.F[:, 0]], np.cross(p.V[p.F[:, 1]], p.V[p.F[:, 2]])).sum() / 6
    return dict(triangles=len(p.F), closed=bool(ok), outward=bool(vol > 0))

"""Rough landmarks for a drawing nobody has traced yet, in the same format as specs/*.json.

Outline, body widths, wheels and side windows are measured on the drawing; lamps, grille, bumpers and the door get
typical positions. Good for a first look; correct the written .landmarks.json for a faithful car."""
from __future__ import annotations
import numpy as np
from shapely.geometry import Point, Polygon
from .analyze import Vehicle

PX = 6.5  # mm per landmark unit


def autotrace(v: Vehicle) -> dict:
    H, L = float(v.z_top.max()), v.length
    x = (L - v.xs[::-1]) / PX; y = -v.z_top[::-1] / PX; hw = v.half_w[::-1] / PX      # nose first, y down
    h = H / PX
    on = np.where(-y > .42 * h)[0]; i0, i1 = on[0], on[-1]
    top = np.where(-y > .94 * h)[0]; r0, r1 = top[0], top[-1]
    f0 = min(i0 + int(.035 * len(x)), r0 - 2)                                        # behind the rounded nose edge
    def knee(a, b):
        """Index in a..b that lies furthest below the straight line between the two ends."""
        k = np.arange(a, b + 1); d = y[k] - np.interp(x[k], [x[a], x[b]], [y[a], y[b]])
        return int(k[d.argmax()]), float(d.max())
    cowl, _ = knee(f0, r0)
    deck, depth = knee(r1, i1)
    W = float(np.percentile(hw, 95))
    e1 = i1 - int(.012 * len(x))
    if depth < .04 * h:                                                              # hatchback / wagon: no boot step
        deck = e1
    floor, sill = -v.z_floor / PX, -(v.z_floor / PX + .05 * h)
    belt = float(y[cowl])
    bump = (-.35 * h, -.25 * h)
    ny, ty = float(y[f0]), float(y[deck if deck == e1 else e1])
    nx, tx = float(x[i0]), float(x[i1])
    prof = lambda yy: float(np.interp(-yy * PX, v.profile_z, v.profile_w)) if v.profile_z is not None else 1.0
    ys = sorted({-h, -.94 * h, -.85 * h, belt, .5 * (belt + sill), sill, floor})
    width = [[yy, W * (min(prof(yy), 1) if yy < belt else 1.0) * (.93 if yy >= floor else 1)] for yy in ys]
    xs = np.linspace(nx, tx, 12)
    plan = [[float(a), float(max(np.interp(a, x, hw), .88 * W))] for a in xs]
    o = []
    bow = lambda a, k: [round(a[0] + k, 2), round(a[1], 2)]
    def st(px, py, k, n=None, dz=0.0):
        d = {"e": [round(float(px), 2), round(float(py + dz), 2)], "c": bow((float(px), float(py)), k)}
        if n: d["n"] = n
        o.append(d)
    st(nx + 14, floor, -5, "nose_bottom"); st(nx + 6, bump[1], -6); st(nx + 5, bump[0], -6, "grille_bottom")
    st(nx + 1, min(.55 * ny + .45 * bump[0], ny + 4) if ny < bump[0] - 12 else bump[0] - 10, -6, "grille_top")
    st(x[f0], ny, -4, "hood_front", .02 * h)
    st(x[cowl], y[cowl], -12, "cowl", .02 * h)
    st(x[r0], y[r0], -4, "roof_front", .025 * h)
    for k in np.linspace(r0, r1, 5)[1:-1].astype(int): st(x[k], y[k], 0, None, .03 * h)
    st(x[r1], y[r1], 1, "roof_rear", .025 * h)
    boot = deck < e1 - 8                                                             # a deck behind the rear window
    if boot: st(x[deck], y[deck], 5, "glass_base", .01 * h); st(x[e1], y[e1] + 1, 5, "tail_top", .01 * h)
    else: st(x[deck], y[deck], 5, "tail_top", .01 * h)
    st(tx - 1, max(ty, y[deck]) + 6, 5, "tail_ridge"); st(tx - 3, bump[0], 5, "tail_bottom")
    st(tx - 6, bump[1], 5); st(tx - 16, floor, 5, "rear_bottom")
    E = {d["n"]: d for d in o if "n" in d}
    gt, gb = E["grille_top"]["c"][1], bump[0]; tt, tb = E["tail_ridge"]["c"][1], bump[0]
    end = lambda a: float(np.interp(a, [p[0] for p in plan], [p[1] for p in plan]))
    wn, wt = end(nx) * .96, end(tx) * .96
    arches = [dict(axle=[(L - w["x"]) / PX, -w["r"] / PX], a=1.12 * w["r_arch"] / PX, b=1.3 * w["r"] / PX, flare=4, depth_v=.68 * W,
                   end="F" if w["front"] else "R") for w in v.wheels]
    side = Polygon([d["e"] for d in o])
    glass = []
    for w in v.windows:
        p = Polygon([((L - a) / PX, -z / PX) for a, z in w]).buffer(0).intersection(side.buffer(-5))
        p = p.convex_hull.simplify(1.0) if not p.is_empty else p
        if p.geom_type == "Polygon" and p.area > 150: glass.append({"outline": [[round(a, 1), round(b, 1)] for a, b in list(p.exterior.coords)[:-1]]})
    glass.sort(key=lambda g: min(p[0] for p in g["outline"]))
    glass = [g for i, g in enumerate(glass) if all(not Polygon(g["outline"]).buffer(3).intersects(Polygon(k["outline"])) for k in glass[:i])]
    roof = lambda a: float(np.interp(a, [d["e"][0] for d in o[3:-4]], [d["e"][1] for d in o[3:-4]]))
    fa = max(arches, key=lambda a: a["end"] == "F"); ra = max(arches, key=lambda a: a["end"] == "R")
    lo, hi = fa["axle"][0] + fa["a"] + 9, ra["axle"][0] - ra["a"] - 9
    doors = []
    keep = side.buffer(-4)
    for a in arches: keep = keep.difference(Point(a["axle"]).buffer(1).buffer(max(a["a"], a["b"]) + 8))
    G = [np.array(g["outline"]) for g in glass]
    inside = [i for i, g in enumerate(G) if g[:, 0].min() < hi and .5 * (g[:, 0].min() + g[:, 0].max()) < ra["axle"][0] - .3 * ra["a"]][:2]
    cut = [max(lo, min(G[0][:, 0].min() - 8, lo + 20))] if inside else []
    for i in inside:
        cut.append(.5 * (G[i][:, 0].max() + G[i + 1][:, 0].min()) if i + 1 < len(G) else G[i][:, 0].max() + 7)
        a, b = cut[-2] + .4, cut[-1] - .4
        d = Polygon([(a, sill - 1), (a, -999), (b, -999), (b, sill - 1)]).intersection(keep)
        d = max(getattr(d, "geoms", [d]), key=lambda q: q.area).simplify(.7)
        if d.contains(Polygon(G[i]).buffer(2.4, join_style="mitre")):
            doors.append({"name": "door_F" if i == inside[0] else "door_R", "outline": [list(p) for p in list(d.exterior.coords)[:-1]]})
    hd = .56 * W; lv, lh = [.62 * wn, .93 * wn], [gt + .12 * (gb - gt), gt + .85 * (gb - gt)]
    q = lambda t: tt + t * (tb - tt); wsb = E["cowl"]["c"][1]; wst = E["roof_front"]["c"][1]; rgt, rgb = E["roof_rear"]["c"][1], E["glass_base" if boot else "tail_top"]["c"][1]
    inner = min(np.interp(-.9 * h, [p[0] for p in width], [p[1] for p in width]), W) - 9
    r = v.wheels[0]["r"] / PX if v.wheels else .22 * h
    spec = dict(_comment="Landmarks estimated automatically; units are 6.5 mm.", scale=dict(x0=sum(a["axle"][0] for a in arches) / len(arches), ground=0, sx=PX, sy=PX, sz=PX),
        floor=floor, body_width_by_height=width, plan_half_width=plan, outline=o, sill=sill, arches=arches, doors=doors, side_glass=glass, trim_width=2.2,
        crease=[E["grille_top"]["e"], *[[a, max(roof(a) + .05 * h, belt + .04 * h)] for a in (x[f0] + .06 * (tx - nx), x[cowl], .5 * (nx + tx), tx - .12 * (tx - nx))], E["tail_ridge"]["e"]],
        wheel=dict(radius=r, width=.5 * r, track_v=[.86 * W, .86 * W], rim=.68 * r), hood=dict(half=[hd, hd]), hatch={"name": "trunk", "from": "glass_base", "inset": 7} if boot else dict(inset=7),
        windscreen=dict(top=wst + 3.5, bottom=wsb - 2.5, inset=[8, 6]), rear_glass=dict(top=rgt + .18 * (rgb - rgt), bottom=rgt + .8 * (rgb - rgt), half=[inner - 4, inner]),
        headlamp=dict(shape="rounded", v=lv, y=lh), grille=dict(v=lv[0] - 3, y=[gt + 1.5, gb - 1.5], slats=[gt + k * (gb - gt) for k in (.3, .5, .7)], bars=[]),
        tail_lamps=[dict(kind="turn", v=[.72 * wt, .93 * wt], y=[q(.15), q(.5)]), dict(kind="tail", v=[.72 * wt, .93 * wt], y=[q(.5), q(.85)]),
                    dict(kind="tail", v=[.5 * wt, .72 * wt], y=[q(.15), q(.85)])],
        rear_plate=dict(v=32, y=[q(.2), q(.8)]), front_plate=dict(v=31, y=[bump[0] + 3, bump[1] + 1], x=-1),
        front_turn=dict(v=[.7 * wn, .88 * wn], y=[bump[0] + .55 * (bump[1] - bump[0]), bump[0] + .85 * (bump[1] - bump[0])]),
        mirror=dict(base=[max(x[cowl] + 22, lo), belt], arm_v=0, housing_v=[.96 * W, 1.17 * W], housing_y=[belt - 17, belt - 4], x=[x[cowl] + 22, x[cowl] + 29]))
    lx, c = L / PX, W
    spec["bumper_front"] = dict(y=list(bump), path=[[0, 0], [.5 * c, 2], [.8 * c, 6], [.92 * c, 11], [.985 * c, 22], [c, 38]])
    spec["bumper_rear"] = dict(y=list(bump), path=[[0, lx], [.5 * c, lx - 2], [.8 * c, lx - 6], [.92 * c, lx - 11], [.985 * c, lx - 22], [c, lx - 38]])
    return json_safe(spec)


def json_safe(o):
    if isinstance(o, dict): return {k: json_safe(x) for k, x in o.items()}
    if isinstance(o, (list, tuple)): return [json_safe(x) for x in o]
    return round(float(o), 3) if isinstance(o, (float, np.floating)) else int(o) if isinstance(o, np.integer) else o

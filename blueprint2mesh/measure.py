"""Straightens a drawing sheet: every view turned nose-left, scaled to centimetres and measured.

x = cm from the nose, z = cm above the ground, v = cm from the centre line."""
from __future__ import annotations
import cv2
import numpy as np
from .analyze import detect_views, _silhouette, _wheel_circles, View

S = 2                       # pixels per cm of the straightened views


def read(path, invert=False):
    g = cv2.imdecode(np.fromfile(path, np.uint8), cv2.IMREAD_GRAYSCALE)
    if g is None: raise ValueError(f"cannot read {path}")
    k = 1024 / max(g.shape)
    if k != 1: g = cv2.resize(g, None, fx=k, fy=k, interpolation=cv2.INTER_AREA if k < 1 else cv2.INTER_CUBIC)
    if invert or np.median(np.r_[g[2], g[-3], g[:, 2], g[:, -3]]) < 100: g = 255 - g
    return g


def _view(g, role, box, ground=None, find=True):
    x, y, w, h = box; crop = (g[y:y + h, x:x + w] < 215).astype(np.uint8)
    if ground is not None: crop[ground - y - 1:] = 0
    m = _silhouette(crop); ink = m | (crop > 0); ys, xs = np.where(ink.any(1))[0], np.where(ink.any(0))[0]; x0, y0, x1, y1 = xs[0], ys[0], xs[-1] + 1, ys[-1] + 1
    v = View(role, (x + x0, y + y0, x1 - x0, y1 - y0), float((ground if ground is not None else y + y1) - y - y0), m[y0:y1, x0:x1], crop[y0:y1, x0:x1])
    if role == "side" and find:
        c = _wheel_circles(g[y:y + h, x:x + w], x1 - x0); v.wheels = [(a - x0, b - y0, r) for a, b, r in c or []]
        if c and ground is None: v.ground = max(b + r for _, b, r in v.wheels)
    return v


def views(g, t):
    """`t`: trace. Boxes may be given as t["box"] = {role: [x, y, w, h]} in pixels of the 1024-wide sheet."""
    box = t.get("box", {})
    if box and ("side" in box): V = {}
    else:
        V = detect_views(g)
        ends = sorted((V[k] for k in ("front", "rear") if k in V), key=lambda v: (v.box[1] > min(q.box[1] for q in V.values() if q.role in ("front", "rear")) + 40, v.box[0]))
        for k in ("front", "rear"): V.pop(k, None)
        for k, v in zip(("rear", "front") if t.get("swap") else ("front", "rear"), ends): V[k] = v
    for k, b in box.items():
        if b: V[k] = _view(g, k, b[:4], b[4] if len(b) > 4 else None, "wh" not in t)
        else: V.pop(k, None)
    return V


def _warp(src, x0, y0, k, w, h, flip):
    """Crop starting at sheet pixel (x0, y0), k sheet pixels per cm, w x h cm."""
    M = np.array([[k / S, 0, x0], [0, k / S, y0]], float)
    out = cv2.warpAffine(src, M, (int(w * S), int(h * S)), flags=cv2.INTER_LINEAR | cv2.WARP_INVERSE_MAP, borderValue=255 if src.max() > 1 else 0)
    return out[:, ::-1] if flip else out


def _wide(img, q):
    """The view stretched sideways about its centre line by q."""
    if q == 1: return img
    c = img.shape[1] / 2
    return cv2.warpAffine(img, np.array([[q, 0, c * (1 - q)], [0, 1, 0]], float), img.shape[1::-1], flags=cv2.INTER_LINEAR, borderValue=255 if img.max() > 1 else 0)


def _tyres(g, v, right):
    """Grow the fitted circles to the outer edge of the tyre: follow the ink below each wheel."""
    x0, y0 = v.box[:2]; n = []
    for a, b, r in v.wheels:
        c = g[:, max(int(x0 + a - .12 * r), 0):int(x0 + a + .12 * r) + 1].min(1) < 170; y = int(round(y0 + b + r)) - 2; e = y; miss = 0
        while y < len(c) - 1 and y < y0 + b + 1.3 * r and miss < 3:
            y += 1; miss = 0 if c[y] else miss + 1
            if c[y]: e = y
        n.append(max(e + 1 - y0 - b - r, 0))
    d = min(n); d = 0 if d > .27 * v.wheels[0][2] else d
    v.wheels = [(a, b, r + d) for a, b, r in v.wheels]; v.ground = max(v.ground, max(b + r for _, b, r in v.wheels)) if d else v.ground


def level(g, rot):
    """Turns parts of a crooked scan level: each entry is [x, y, w, h, degrees clockwise] in pixels of the 1024-wide sheet."""
    out = g.copy()
    for x, y, w, h, a in rot:
        x, y, w, h = map(int, (x, y, w, h)); M = cv2.getRotationMatrix2D((w / 2, h / 2), -a, 1)
        out[y:y + h, x:x + w] = cv2.warpAffine(g[y:y + h, x:x + w], M, (w, h), flags=cv2.INTER_CUBIC, borderValue=255)
    return out


def straighten(g, t):
    """Returns {role: (image, mask, geometry)}; geometry maps cm to sheet pixels for overlays."""
    if t.get("rot"): g = level(g, t["rot"])
    if t.get("vt"):                                                   # top view drawn upright, nose up (nose down with a fifth value): turn it and put it under the sheet
        x, y, w, h = t["vt"][:4]; q = np.rot90(g[y:y + h, x:x + w], -1 if t["vt"][4:] else 1); q = q if t.get("nose", "L") == "L" else q[:, ::-1]
        n = np.full((g.shape[0] + w + 20, max(g.shape[1], h)), 255, g.dtype); n[:g.shape[0], :g.shape[1]] = g; n[g.shape[0] + 10:g.shape[0] + 10 + w, :h] = q
        t = {**t, "box": {**t["box"], "top": [0, g.shape[0] + 10, h, w]}}; g = n
    V = views(g, t); L = t["L"]; out = {}; right = t.get("nose", "L") == "R"
    full = {}
    for r, v in V.items():
        m = np.zeros_like(g); x, y, w, h = map(int, v.box); m[y:y + h, x:x + w] = v.mask * 255; full[r] = m
    s = V["side"]
    if s.wheels and not {"wh", "gd", "r"} & set(t): _tyres(g, s, right)
    k = t.get("kp") or s.box[2] / L * t.get("ks", 1); H = s.ground / k
    s.ground -= t.get("gd", 0) * k; H0, H = H, H - t.get("gd", 0)
    top = np.ceil(H) + 8; gy = s.box[1] + s.ground
    if right and "kp" in t: s.box = (s.box[0] + s.box[2] - L * k, s.box[1], L * k, s.box[3])
    out["side"] = [(_warp(q, s.box[0] - 10 * k, gy - top * k, k, L + 20, top + 6, right)) for q in (g, full["side"])] + [dict(k=k, x0=s.box[0], w=s.box[2], gy=gy, flip=right, top=top)]
    if t.get("xm"):                                                   # side view shot in perspective: lengths as [drawn, true] pairs (`ks` sets the scale of its heights)
        u, w = np.array(sorted(t["xm"]), float).T; h, wd = out["side"][0].shape[:2]; x = np.arange(wd) / S - 10; d = np.interp(x, w, u); d = np.where(x < w[0], u[0] + x - w[0], np.where(x > w[-1], u[-1] + x - w[-1], d))
        mx = ((d + 10) * S).astype(np.float32)[None].repeat(h, 0); my = np.arange(h, dtype=np.float32)[:, None].repeat(wd, 1); out["side"][:2] = [cv2.remap(q, mx, my, cv2.INTER_LINEAR, borderValue=b) for q, b in zip(out["side"][:2], (255, 0))]
    if t.get("sy"):                                                   # side view drawn taller (or lower) than it is long: heights drawn = true * sy
        h, wd = out["side"][0].shape[:2]; y = top - np.arange(h) / S; my = ((top - y * t["sy"]) * S).astype(np.float32)[:, None].repeat(wd, 1); mx = np.arange(wd, dtype=np.float32)[None].repeat(h, 0)
        out["side"][:2] = [cv2.remap(q, mx, my, cv2.INTER_LINEAR, borderValue=b) for q, b in zip(out["side"][:2], (255, 0))]
    out["wheels"] = [tuple(q) for q in t["wh"]] if "wh" in t else sorted([((L - (a + .5) / k) if right else (a + .5) / k, r / k) for a, _, r in s.wheels])
    if "r" in t: out["wheels"] = [(x, t["r"]) for x, _ in out["wheels"]]
    out["H"] = H
    if "top" in V:
        v = V["top"]; kt = (t.get("kp") or v.box[2] / L) * t.get("kv", {}).get("top", 1); m = v.mask; rows = np.where(m.sum(1) > .45 * m.shape[1])[0]; cy = t.get("vc", {}).get("top") or v.box[1] + (rows.min() + rows.max() + 1) / 2
        out["top"] = [_warp(q, v.box[0] - 10 * kt, cy - 115 * kt, kt, L + 20, 230, t.get("top_nose", t.get("nose", "L")) == "R") for q in (g, full["top"])] + [dict(k=kt, x0=v.box[0], w=v.box[2], cy=cy, flip=t.get("top_nose", t.get("nose", "L")) == "R")]
    for r in ("front", "rear"):
        if r not in V: continue
        v = V[r]; m = v.mask
        if r in t.get("fb", {}): v.box = (*v.box[:3], v.box[3] * (1 - t["fb"][r] / H0))       # feet of the view, where a dimension line was taken in
        kf = (t.get("kp") or v.box[3] / H * t.get("kf", 1)) * t.get("kv", {}).get(r, 1)      # `kv`: end views or top view drawn a little larger than the side view
        band = m[int(.55 * m.shape[0]):int(.8 * m.shape[0])]; xs = np.where(band.mean(0) > .5)[0]; xs = xs if len(xs) else np.array([0, m.shape[1] - 1]); cx = v.box[0] + (xs.min() + xs.max() + 1) / 2 + t.get("cx", {}).get(r, 0) * kf; gy = v.box[1] + v.box[3]; cx = t.get("vc", {}).get(r, cx)
        wide = t.get("kx", {}).get(r, 1)                                # an end view drawn wider or narrower than it is high: brought to the true width
        out[r] = [_wide(_warp(q, cx - 115 * kf, gy - top * kf, kf, 230, top + 6, False), wide) for q in (g, full[r])] + [dict(k=kf, cx=cx, gy=gy, top=top)]
        if r in t.get("zm", {}):                                        # heights that differ from the side view: [drawn, true] pairs
            u, w = np.array(sorted(t["zm"][r]), float).T; h, wd = out[r][0].shape[:2]; y = top - np.arange(h) / S
            my = (top - np.interp(y, w, u, left=np.nan, right=np.nan)) * S; my = np.where(np.isnan(my), -9, my).astype(np.float32)[:, None].repeat(wd, 1)
            mx = np.arange(wd, dtype=np.float32)[None].repeat(h, 0); out[r][:2] = [cv2.remap(q, mx, my, cv2.INTER_LINEAR, borderValue=b) for q, b in zip(out[r][:2], (255, 0))]
    return out


def bulge(x, y):
    """Smallest outward-curved line over the samples: takes noise, gaps and shut lines out of an outline."""
    h = []
    for q in zip(x, y):
        while len(h) > 1 and (h[-1][0] - h[-2][0]) * (q[1] - h[-2][1]) >= (h[-1][1] - h[-2][1]) * (q[0] - h[-2][0]): h.pop()
        h.append(q)
    h = np.array(h, float); return np.interp(x, h[:, 0], h[:, 1])


def _runs(z, w, lo, hi, bulge=.02):
    """Bridge a stretch (the mirrors) with a slightly bulged straight line."""
    k = (z > lo) & (z < hi)
    if k.any() and (~k).sum() > 2:
        t = np.clip((z[k] - lo) / (hi - lo), 0, 1); w[k] = np.interp(z[k], z[~k], w[~k]) * (1 + bulge * 4 * t * (1 - t))
    return w


def simplify(p, tol):
    p = np.asarray(p, float); keep = {0, len(p) - 1}; todo = [(0, len(p) - 1)]
    while todo:
        a, b = todo.pop()
        if b - a < 2: continue
        d = p[b] - p[a]; n = np.array([-d[1], d[0]]) / max(np.hypot(*d), 1e-9); e = np.abs((p[a + 1:b] - p[a]) @ n); i = int(e.argmax())
        if e[i] > tol: keep.add(a + 1 + i); todo += [(a, a + 1 + i), (a + 1 + i, b)]
    return p[sorted(keep)]


def med(a, n=5):
    a = np.asarray(a, float); q = np.pad(a, n // 2, mode="edge"); return np.median(np.lib.stride_tricks.sliding_window_view(q, n), axis=1)


def measure(st, t):
    """Profiles in cm: roof line top(x), nose and tail fronts by height, body half width by height and by length."""
    L, H = t["L"], st["H"]; m = st["side"][1] > 127; top = st["side"][2]["top"]
    xs = np.arange(0, int(L) + 1); col = m[:, np.clip((xs * S + 10 * S), 0, m.shape[1] - 1).astype(int)]
    z = np.where(col.any(0), top - col.argmax(0) / S, np.nan); z = np.interp(xs, xs[~np.isnan(z)], z[~np.isnan(z)]); z = med(z, 7)
    zs = np.arange(12, int(H) - 1); row = m[np.clip(((top - zs) * S).astype(int), 0, m.shape[0] - 1)]
    nose = np.where(row.any(1), row.argmax(1) / S - 10, np.nan); tail = np.where(row.any(1), (row.shape[1] - row[:, ::-1].argmax(1)) / S - 10, np.nan)
    f = lambda a: med(np.interp(zs, zs[~np.isnan(a)], a[~np.isnan(a)]), 3)
    r = dict(xs=xs, top=z, zs=zs, nose=f(nose), tail=f(tail))
    belt = t["E"][1][1]; W = t.get("W")
    ws = []
    for e in ("front", "rear"):
        if e not in st: continue
        q = st[e][1] > 127; q = q[np.clip(((top - zs) * S).astype(int), 0, q.shape[0] - 1)]; c = q.shape[1] // 2
        a = (~q[:, c:]).argmax(1) / S; b = (~q[:, :c][:, ::-1]).argmax(1) / S; 
        if t.get("chk"):                                              # rows above the roof of a view say nothing about its width
            ok = np.where((a > 8) & (b > 8))[0]
            if len(ok): a[ok[-1] + 1:] = a[ok[-1]]; b[ok[-1] + 1:] = b[ok[-1]]
        a[a == 0] = 115; b[b == 0] = 115; ws += [a, b]
    if ws:
        w = med(np.sort(np.array(ws), axis=0)[len(ws) // 4], 3); zw = zs.astype(float)
        w = _runs(zw, w, belt - t.get("mir", [10, 26])[0], belt + t.get("mir", [10, 26])[1])
        wide = np.percentile(w[(zw > .28 * H) & (zw < belt)], 90)
        w[zw < .27 * H] = np.minimum(w[zw < .27 * H], wide) ; low = zw < .24 * H; w[low] = wide * np.interp(zw[low] / H, [.08, .16, .24], [.94, .975, .995])
        w = np.minimum(w, wide)
    else:
        wide = 85.; zw = zs.astype(float); w = wide * np.interp(zw, [12, .16 * H, .24 * H, belt - 12, belt, H], [.94, .97, 1, 1, .95, .70])
    if W: w = w * (W / 2 / wide); wide = W / 2
    if t.get("w"): pts = np.array(sorted(t["w"])); w = np.interp(zw, pts[:, 0], pts[:, 1]); wide = pts[:, 1].max()
    up = np.maximum.accumulate(w[::-1])[::-1]; w = np.where(zw > .5 * H, up, w)                   # narrower towards the roof, never waisted
    if not t.get("w"):
        k = zw <= belt
        for q in (k, ~k):
            if q.sum() > 3: w[q] = .35 * w[q] + .65 * bulge(zw[q], w[q]) if not t.get("raw") else w[q]
        w = np.where(zw < .45 * H, np.maximum(w, wide * np.interp(zw / H, [.08, .24, .45], [.94, .975, .985])), w)
        w = np.minimum(np.convolve(np.pad(w, 3, mode="edge"), np.ones(7) / 7, "valid"), wide)
    r.update(zw=zw, w=w, W=wide)
    if "top" in st:
        q = st["top"][1] > 127; q = q[:, np.clip(xs * S + 10 * S, 0, q.shape[1] - 1).astype(int)]; c = q.shape[0] // 2
        a = (~q[c:]).argmax(0) / S; b = (~q[:c][::-1]).argmax(0) / S; p = np.minimum(np.where(a == 0, 115, a), np.where(b == 0, 115, b))
        for e in (slice(0, 4), slice(None, -5, -1)):                  # the outline closes at both ends: no width there is not a gap in the drawing
            v = p[e]; ok = np.where(v < 115)[0]; v[:ok[0] if len(ok) else 4] = 0 if not len(ok) else .93 * v[ok[0]]
        p = med(p, 9) if len(p) < 40 else np.r_[p[:3], med(p, 9)[3:-3], p[-3:]]
        gap = (p >= 114) | (p < 2); gap[[0, -1]] = False
        if (gap | (p < .6 * wide)).mean() > .06 and (~gap).sum() > 40:                     # the top view has no closed outline there: the usual shape of a car
            u = np.percentile(p[~gap], 85); gap |= (p < .6 * u) & (xs > 8) & (xs < L - 8); p = np.where(gap, u * np.interp(xs, [0, 6, 14, 30, 70, L - 70, L - 25, L - 8, L], [.6, .8, .88, .94, 1, 1, .95, .88, .7]), p)
        cw = t["E"][1][0]; p = _runs(xs.astype(float), p, cw - 8, cw + 62, .004); p = bulge(xs, np.minimum(p, np.percentile(p, 90))); p = np.maximum(p * wide / p.max(), .76 * wide)
    else:
        p = wide * np.interp(xs, [0, 6, 14, 30, 70, L - 70, L - 25, L - 8, L], [.6, .8, .88, .94, 1, 1, .95, .88, .7])
    if t.get("p"): pts = np.array(t["p"], float); p = np.interp(xs, pts[:, 0], pts[:, 1])
    r["plan"] = p
    return r

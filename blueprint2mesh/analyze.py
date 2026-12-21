"""Blueprint analysis: find the orthographic views, extract silhouettes and vehicle parameters."""
from __future__ import annotations
from dataclasses import dataclass, field
import cv2
import numpy as np
from scipy.ndimage import median_filter


@dataclass
class View:
    role: str                 # side | front | top | rear
    box: tuple                # x, y, w, h in image px
    ground: float             # ground row, in mask rows (can lie below the mask)
    mask: np.ndarray          # filled silhouette, cropped to the tight bbox of the body
    ink: np.ndarray = None    # line-art pixels in the same crop


def _silhouette(ink: np.ndarray, open_px: int = 9) -> np.ndarray:
    """Fill the outer contour of a line drawing; thin dimension lines/arrows are opened away."""
    closed = cv2.morphologyEx(ink, cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8))
    pad = cv2.copyMakeBorder(closed, 2, 2, 2, 2, cv2.BORDER_CONSTANT, value=0)
    ff = pad.copy()
    cv2.floodFill(ff, np.zeros((ff.shape[0] + 2, ff.shape[1] + 2), np.uint8), (0, 0), 2)
    filled = (ff != 2).astype(np.uint8)[2:-2, 2:-2]
    filled = cv2.morphologyEx(filled, cv2.MORPH_OPEN, np.ones((open_px, open_px), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(filled)
    if n < 2:
        raise RuntimeError("empty silhouette")
    k = 1 + int(np.argmax(st[1:, cv2.CC_STAT_AREA]))
    return (lab == k).astype(np.uint8)


def _cut_at_ground(crop: np.ndarray):
    """Drop the ground line and everything below it (dimension lines, text)."""
    w = crop.shape[1]
    lines = cv2.morphologyEx(crop, cv2.MORPH_OPEN, np.ones((1, max(5, int(0.3 * w))), np.uint8))
    rows = np.where(lines.any(1))[0]
    if len(rows) == 0:
        return crop, None
    out = crop.copy()
    start = rows[-1]
    while start - 1 in rows:   # last cluster of long lines = the ground line
        start -= 1
    out[start:] = 0            # ground row itself is removed too: tyres then end on the ground
    return out, int(start)


def detect_views(gray: np.ndarray, layout: dict | None = None) -> dict[str, View]:
    """Locate side/front/top/rear views. `layout` may give boxes explicitly: {role: [x,y,w,h]}."""
    ink = (gray < 140).astype(np.uint8)
    if layout:
        boxes = {r: tuple(b) for r, b in layout.items()}
    else:
        d = cv2.dilate(ink, np.ones((5, 5), np.uint8))
        n, _, st, _ = cv2.connectedComponentsWithStats(d, connectivity=8)
        big = [tuple(st[i, :4]) for i in range(1, n) if st[i, 4] > 0.02 * ink.size * 0.25 and st[i, 2] > 60 and st[i, 3] > 60]
        big.sort(key=lambda b: -b[2] * b[3])
        big = big[:4]
        if len(big) < 2:
            raise RuntimeError("could not find drawing views; pass --layout JSON")
        boxes = _assign_roles(big)
    views = {}
    for role, (x, y, w, h) in boxes.items():
        crop = ink[y:y + h, x:x + w]
        ground = None
        if role == "side":
            crop, ground = _cut_at_ground(crop)
        sil = _silhouette(crop)
        ys, xs = np.where(sil)
        x0, y0 = x + xs.min(), y + ys.min()
        views[role] = View(role, (x0, y0, xs.max() - xs.min() + 1, ys.max() - ys.min() + 1),
                           float((ground if ground is not None else ys.max() + 1) - ys.min()),
                           sil[ys.min():ys.max() + 1, xs.min():xs.max() + 1],
                           crop[ys.min():ys.max() + 1, xs.min():xs.max() + 1])
    return views


def _assign_roles(boxes):
    """Standard layout: side top-left, front top-right, top-view below the side view, rear bottom-right.
    Also copes with 3-view sheets (side/front/top)."""
    bs = sorted(boxes, key=lambda b: b[0] + b[2] / 2)
    # side view: widest box; top view: widest box overlapping it in x but lower
    wide = sorted(boxes, key=lambda b: -b[2])
    side = min(wide[:2], key=lambda b: b[1]) if len(wide) > 1 else wide[0]
    out = {"side": side}
    rest = [b for b in boxes if b != side]
    topv = [b for b in rest if b[2] > 0.6 * side[2] and b[1] > side[1] + side[3] * 0.5]
    if topv:
        out["top"] = max(topv, key=lambda b: b[2])
        rest.remove(out["top"])
    rest.sort(key=lambda b: b[1])
    if rest:
        out["front"] = rest[0]
    if len(rest) > 1:
        out["rear"] = rest[1]
    return out


@dataclass
class Vehicle:
    """Everything the mesher needs, in millimetres. x forward, y left, z up (ground z=0)."""
    length: float
    width: float
    height: float
    xs: np.ndarray            # dense x samples (0 = rear end, length = nose)
    z_top: np.ndarray
    half_w: np.ndarray
    z_floor: float
    z_belt: float
    roof_ratio: float         # roof half width / body half width
    wheels: list = field(default_factory=list)   # dicts: x, z, r, w, front(bool)
    profile_z: np.ndarray = None   # front-view half-width profile (mm height -> ratio to the shoulder width)
    profile_w: np.ndarray = None
    pillars: list = field(default_factory=list)  # (x0, x1) mm ranges of roof pillars in the side window band
    windows: list = field(default_factory=list)  # side windows: polygons [(x_mm, z_mm)]
    screens: dict = field(default_factory=dict)  # 'front'/'rear' -> polygon [(y_mm, z_mm)] (windscreen / tailgate glass)
    grille: tuple = None                         # (width_mm, z_centre, height_mm)
    lamps: dict = field(default_factory=dict)    # 'front'/'rear' -> [(y/half_w, z_mm, w/half_w, h_mm)] (right-hand side, y>0)


def _smooth(a, k):
    k = max(3, int(k) | 1)
    return median_filter(a, size=k, mode="nearest")


def extract_vehicle(views: dict[str, View], length_mm: float, nose: str = "left",
                    width_mm: float | None = None, height_mm: float | None = None) -> Vehicle:
    side = views["side"]
    # x must grow toward the nose: a nose-left drawing is mirrored
    sm = side.mask[:, ::-1] if nose == "left" else side.mask
    h_px, w_px = sm.shape
    s = length_mm / w_px                           # mm per pixel
    ground = side.ground
    has = sm.any(0)
    top_row = np.where(has, sm.argmax(0), h_px)
    z_top = np.clip((ground - top_row) * s, 0, None)
    z_top = _smooth(z_top, w_px * 0.02)
    height = height_mm or ground * s
    xs = (np.arange(w_px) + 0.5) * s
    bot_row = np.where(has, h_px - 1 - sm[::-1].argmax(0), 0)
    z_bot = (ground - bot_row - 1) * s

    wheels = _find_wheels(z_bot, z_top, xs, s)
    axle_x = sorted(w["x"] for w in wheels)

    # ---- floor height: median underside between the wheel arches
    if len(wheels) >= 2:
        r = max(w["r_arch"] for w in wheels)
        sel = (xs > axle_x[0] + r) & (xs < axle_x[-1] - r)
        seg = z_bot[sel]
    else:
        seg = z_bot
    z_floor = float(np.median(seg))

    # ---- plan view half width, resampled onto the same x grid
    top = views["top"].mask
    top = top[:, ::-1] if nose == "left" else top
    tw_px = top.shape[1]
    ts = length_mm / tw_px
    rows = top.sum(0).astype(float)
    # symmetric about the centre line: use the larger side of the centre row for robustness
    centre = top.shape[0] / 2
    up = np.array([centre - (np.where(top[:, c])[0].min() if top[:, c].any() else centre) for c in range(tw_px)])
    dn = np.array([(np.where(top[:, c])[0].max() if top[:, c].any() else centre) - centre for c in range(tw_px)])
    hw = np.minimum(up, dn) * ts * 0.5 + np.maximum(up, dn) * ts * 0.5   # mean; mirrors/wipers get averaged down
    hw = _smooth(hw, tw_px * 0.03)
    if width_mm:
        hw *= (width_mm / 2) / hw.max()
    half_w = np.interp(xs, (np.arange(tw_px) + 0.5) * ts, hw)
    # near the ends the plan outline is almost a point; keep a sensible minimum for a closed, flat end
    half_w = np.maximum(half_w, 0.30 * half_w.max() * 0 + 0.0)

    # ---- front view: roof width relative to body width (tumblehome) + belt line
    roof_ratio, z_belt = 0.82, z_floor + 0.62 * (height - z_floor)
    fv = views.get("front") or views.get("rear")
    if fv is not None:
        fm = fv.mask
        fh, fw = fm.shape
        wrow = fm.sum(1).astype(float)
        body_rows = slice(0, int(fh * 0.8))               # ignore the wheels/stands at the bottom
        wmax = wrow[body_rows].max()
        r_roof = wrow[int(fh * 0.04):int(fh * 0.12)].mean() / wmax
        roof_ratio = float(np.clip(r_roof, 0.55, 0.95))
    # belt line: the lowest roof-height point where the cabin starts rising above the hood/trunk
    zmax = z_top.max()
    low = np.percentile(z_top[xs < 0.25 * length_mm], 50), np.percentile(z_top[xs > 0.75 * length_mm], 50)
    z_belt = float(max(min(low[0], low[1]) * 0.98, z_floor + 0.4 * (zmax - z_floor)))
    veh = Vehicle(length_mm, 2 * float(half_w.max()), float(height), xs, z_top, half_w, z_floor, z_belt, roof_ratio, wheels)
    if fv is not None:
        veh.profile_z, veh.profile_w = _front_profile(fv, veh)
    veh.pillars = _find_pillars(side, nose, veh, s)
    veh.windows = _find_side_windows(side, nose, veh, s)

    for end, role in (("front", "front"), ("rear", "rear")):
        if role in views:
            veh.lamps[end] = _find_lamps(views[role], veh)
    return veh


def _front_profile(fv: View, v: Vehicle):
    """Half-width vs height from the front view: gives tumblehome and the shoulder bulge."""
    fm = fv.mask
    fh, fw = fm.shape
    sf = v.height / fh
    wrow = fm.sum(1).astype(float)[::-1]                   # index 0 = lowest row
    z = (np.arange(fh) + 0.5) * sf
    wrow = _smooth(wrow, fh * 0.03)
    ref_z = 0.35 * v.height                                # below this the stands/wheels pollute the silhouette
    ref = float(np.interp(ref_z, z, wrow))
    prof = np.clip(wrow / max(ref, 1), 0.5, 1.05)
    prof[z < ref_z] = 1.0
    return z, prof


def _find_pillars(side: View, nose: str, v: Vehicle, s: float):
    """Pillars show up as near-full-height vertical ink lines in the window band of the side drawing."""
    ink = side.ink if nose != "left" else side.ink[:, ::-1]
    if ink is None:
        return []
    h = ink.shape[0]
    zmax = v.z_top.max()
    band = slice(int(max(0, side.ground - (zmax - 0.0) / s)), int(side.ground - (v.z_belt + 0.06 * v.height) / s))
    if band.stop - band.start < 8:
        return []
    cols = ink[band].sum(0) / (band.stop - band.start)
    xs_px = np.where(cols > 0.75)[0]
    groups, cur = [], []
    for c in xs_px:
        if cur and c - cur[-1] > 4:
            groups.append(cur); cur = []
        cur.append(c)
    if cur:
        groups.append(cur)
    cab = np.where(v.z_top > v.z_belt + 0.25 * (zmax - v.z_belt))[0]
    if len(cab) == 0:
        return []
    lo, hi = cab.min() * 1.0, cab.max() * 1.0
    out = []
    for g in groups:
        c = (g[0] + g[-1]) / 2
        if lo + 0.12 * (hi - lo) < c < hi - 0.12 * (hi - lo):
            out.append(((c - 4) * s, (c + 4) * s))
    return out


def _find_lamps(fv: View, v: Vehicle):
    """Lamps are small closed contours in the lower-middle of the front/rear drawing."""
    ink = fv.ink
    if ink is None:
        return []
    h, w = ink.shape
    cnts, hier = cv2.findContours(ink.copy(), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    sf = v.height / h
    cx = w / 2
    found = []
    for c, hh in zip(cnts, hier[0]):
        if hh[3] < 0:
            continue                                        # only inner contours (holes) = enclosed shapes
        x, y, ww, hg = cv2.boundingRect(c)
        a = ww * hg
        if not (0.002 * h * w < a < 0.02 * h * w) or not (1.2 < ww / max(hg, 1) < 5):
            continue
        zc = (h - (y + hg / 2)) * sf
        if not (0.25 * v.height < zc < 0.62 * v.height) or x + ww / 2 < cx + 0.12 * w:
            continue                                        # right half of the picture only (we mirror it)
        found.append(((x + ww / 2 - cx) / (w / 2), zc, ww / (w / 2), hg * sf))
    found.sort(key=lambda f: -f[2] * f[3])
    return found[:2]


def _find_wheels(z_bot, z_top, xs, s):
    """Wheel arches show up as gaps in the underside of the side silhouette: columns whose underside
    is far above the sill line. The arch width gives the wheel size, its centre the axle position."""
    floor = np.median(z_bot[(xs > 0.3 * xs.max()) & (xs < 0.7 * xs.max())])
    hi = z_bot > floor + 0.08 * z_top.max()
    runs, start = [], None
    for c, v in enumerate(np.append(hi, False)):
        if v and start is None:
            start = c
        elif not v and start is not None:
            runs.append((start, c - 1)); start = None
    runs = [r for r in runs if (r[1] - r[0]) * s > 0.12 * xs.max() * 0.5]
    runs = sorted(sorted(runs, key=lambda r: -(r[1] - r[0]))[:2])
    wheels = []
    for a, b in runs:
        r_arch = (b - a + 1) * s / 2
        r = r_arch * 1.08
        wheels.append(dict(x=(a + b + 1) / 2 * s, z=r, r=r, r_arch=r_arch, w=r * 0.55, front=False))
    if wheels:
        wheels[-1]["front"] = True
    return wheels


def _holes(ink):
    cnts, hier = cv2.findContours(ink.copy(), cv2.RETR_CCOMP, cv2.CHAIN_APPROX_SIMPLE)
    return [c for c, h in zip(cnts, hier[0]) if h[3] >= 0]


def _poly(c, eps=0.02):
    ap = cv2.approxPolyDP(c, eps * cv2.arcLength(c, True), True)[:, 0, :].astype(float)
    return ap


def _find_side_windows(side: View, nose: str, v: Vehicle, s: float):
    """Window panes = enclosed outlines in the glasshouse of the side drawing."""
    ink = side.ink[:, ::-1] if nose == "left" else side.ink
    zmax = v.z_top.max()
    out = []
    for c in _holes(ink):
        x, y, w, h = cv2.boundingRect(c)
        zc = (side.ground - (y + h / 2)) * s
        zlo = (side.ground - (y + h)) * s
        if cv2.contourArea(c) < 0.012 * ink.shape[0] * ink.shape[1] or w * h > 0.2 * ink.shape[0] * ink.shape[1]:
            continue
        if zlo < v.z_belt - 0.05 * v.height or zc < v.z_belt or zc > zmax:
            continue
        p = _poly(c)
        if len(p) < 3 or len(p) > 10:
            continue
        out.append([((px + 0.5) * s, (side.ground - py) * s) for px, py in p])
    return out


def _find_screen(fv: View, v: Vehicle):
    """Windscreen / rear glass: the biggest enclosed outline in the upper part of the front or rear drawing."""
    ink = fv.ink
    h, w = ink.shape
    sf = v.height / h
    best, area = None, 0
    for c in _holes(ink):
        x, y, ww, hh = cv2.boundingRect(c)
        zc = (h - (y + hh / 2)) * sf
        a = cv2.contourArea(c)
        if zc > 0.62 * v.height and ww > 0.35 * w and hh > 0.12 * h and a > area:
            best, area = c, a
    if best is None:
        return None
    p = _poly(best, 0.015)
    return [((px - w / 2) * sf, (h - py) * sf) for px, py in p]


def _find_grille(fv: View, v: Vehicle):
    ink = fv.ink
    h, w = ink.shape
    sf = v.height / h
    best, area = None, 0
    for c in _holes(ink):
        x, y, ww, hh = cv2.boundingRect(c)
        zc = (h - (y + hh / 2)) * sf
        a = ww * hh
        if abs(x + ww / 2 - w / 2) < 0.1 * w and 0.2 * v.height < zc < 0.55 * v.height and 0.2 * w < ww < 0.6 * w and hh < 0.25 * h and a > area:
            best, area = (ww * sf, zc, hh * sf), a
    return best

"""Loose pieces (badges, number plate, rear wiper, spoiler ..) that lie on a door, the hood or the tail lid belong to it, so that they move when it opens."""
import re
import numpy as np
from scipy.spatial import cKDTree as KD

PANEL = re.compile(r"^(door_[FR][LR]|hood|hatch(_[LR])?|trunk|tailgate)$")
FIXED = re.compile(r"^(body|upper_|wheel|mirror|light_|reflector|cluster|cover|glass|seal|inner_screen|bumper|grille|slats|frame|cowl|line_|gutter|roof|soft|door_[FR][LR]|hood$|hatch|trunk$|tailgate$|bed)")


def spread(V, F, step):
    """points spread over the triangles, about one per step x step"""
    P = V[F]; a = np.linalg.norm(np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0]), axis=1) / 2; n = np.clip(np.ceil(a / step ** 2), 1, 4000).astype(int); i = np.repeat(np.arange(len(F)), n)
    r = np.random.default_rng(0).random((len(i), 2)); f = r.sum(1) > 1; r[f] = 1 - r[f]; return np.vstack([V[np.unique(F)], P[i, 0] + r[:, :1] * (P[i, 1] - P[i, 0]) + r[:, 1:] * (P[i, 2] - P[i, 0])])


def attach(parts, unit=1.):
    """parts: [(name, vertices in the frame of the car, triangles, parent)], unit: length of 1 mm. Returns {name: panel} for the pieces that should move with a panel"""
    top = {n: p for n, _, _, p in parts}
    def panel(n):
        while n and not PANEL.match(n): n = top.get(n)
        return n
    skin = [(panel(n), spread(np.asarray(V, float), np.asarray(F), 25 * unit)) for n, V, F, _ in parts if len(F) and re.match(r"^(body|upper_|glass|bumper|cowl)", n) or PANEL.match(n)]
    if not any(k for k, _ in skin): return {}
    P = np.vstack([q for _, q in skin]); who = np.concatenate([[k or ""] * len(q) for k, q in skin]).astype(object); tree = KD(P); out = {}; rest = []
    for n, V, F, p in parts:
        if not len(F) or FIXED.match(n) or panel(p): continue
        q = spread(np.asarray(V, float), np.asarray(F), 25 * unit); d, i = tree.query(q); w, c = np.unique(who[i].astype(str), return_counts=True); share = dict(zip(w, c / len(i))); k = w[c.argmax()]
        if k and share[k] > .8 and (np.median(d) < 45 * unit or d[who[i] == k].min() < 8 * unit): out[n] = str(k)
        rest.append((n, q, share))
    on = {}                                                             # what stands on such a piece goes with it: the blade of a spoiler on its feet, the ring of a star on its stem
    for n, q, _ in rest:
        if n in out: on.setdefault(out[n], []).append(q)
    for n, V, F, p in parts:
        if len(F) and panel(p) and not FIXED.match(n): on.setdefault(panel(p), []).append(spread(np.asarray(V, float), np.asarray(F), 25 * unit))
    more = True
    while more:
        more = False
        for k in list(on):
            t = KD(np.vstack(on[k]))
            for n, q, share in rest:
                if n not in out and share.get(k, 0) > .3 and t.query(q)[0].min() < 10 * unit: out[n] = k; on[k].append(q); more = True
    return out

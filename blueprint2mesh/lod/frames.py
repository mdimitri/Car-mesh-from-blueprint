"""Raised frames round the panes: one unbroken bead that follows the edge of the glass over the skin."""
import numpy as np
from .mesh import facen, grad, unit

PROFILE = {"max": [(1.3, -.35), (1.1, .4), (.5, .85), (-.35, .8), (-.95, .25), (-1.15, -.8)], "ultra": [(1.3, -.35), (.95, .6), (-.4, .8), (-1.15, -.8)], "high": [(1.35, -.6), (.1, 1.15), (-1.2, -.5)]}
STEP = dict(max=.05, ultra=.13, high=.3)


def loops(M, f):
    """edges of the outer face of a pane, in order; [(points, closed)]. A pane that crosses the centre line gives a path from y = 0 to y = 0"""
    m = M.trim_by_plane((0, 1, 0), 0).to_mesh(); V, i = np.unique(np.round(m.vert_properties[:, :3].astype(float), 4), axis=0, return_inverse=True); T = i.reshape(-1)[m.tri_verts.astype(int)]
    T = T[(T[:, 0] != T[:, 1]) & (T[:, 1] != T[:, 2]) & (T[:, 0] != T[:, 2])]; T = T[((unit(facen(V, T)) * grad(f, V[T].mean(1))).sum(1) > .6) & (f(*V.T)[T].min(1) > -.6)]
    E = set(map(tuple, np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]).tolist())); E = [(a, b) for a, b in E if (b, a) not in E and not (V[a, 1] < 1e-3 and V[b, 1] < 1e-3)]; nx = {}
    for a, b in E: nx.setdefault(a, []).append(b)
    into = {b for _, b in E}; out = []
    for s in sorted(nx, key=lambda k: k in into):                       # open paths first
        while nx.get(s):
            p = [s]
            while nx.get(p[-1]):
                p.append(nx[p[-1]].pop())
                if p[-1] == s: break
            c = p[-1] == s; P = despur(V[p[:-1] if c else p])
            if np.linalg.norm(np.diff(P, axis=0), axis=1).sum() > 25: out.append((P, c))
    return out


def despur(P):
    """leave out points where the edge runs out and straight back on itself"""
    while len(P) > 4:
        a, b = P[1:-1] - P[:-2], P[2:] - P[1:-1]; k = (a * b).sum(1) < -.5 * np.linalg.norm(a, axis=1) * np.linalg.norm(b, axis=1)
        if not k.any(): break
        P = np.delete(P, 1 + int(k.argmax()), 0)
    return P


def thin(P, tol):
    """fewest points of an open path within tol"""
    if len(P) < 3: return P
    d = P[-1] - P[0]; L = np.linalg.norm(d); q = P - P[0]; e = np.linalg.norm(q - np.outer(q @ d / max(L * L, 1e-9), d), axis=1) if L > 1e-6 else np.linalg.norm(q, axis=1); i = int(e.argmax())
    return np.vstack([P[[0]], P[[-1]]]) if e[i] < tol else np.vstack([thin(P[:i + 1], tol)[:-1], thin(P[i:], tol)])


def frame(found, f, level, size=(2.4, .85)):
    """vertices, triangles, corner normals of the bead along the loops"""
    pr = np.array(PROFILE[level]) * [size[0] / 2.45, size[1] / .85]; k = len(pr); d = np.diff(pr, axis=0); sn = unit(np.c_[-d[:, 1], d[:, 0]]); sn *= np.sign((sn * [0, 1]).sum(1) + 1e-6)[:, None]
    pn = unit(np.vstack([sn[:1], sn[:-1] + sn[1:], sn[-1:]])); VV, TT, NN = [], [], []; off = 0
    for P, closed in found:
        if closed: P = np.roll(P, -int(np.linalg.norm(P - P.mean(0), axis=1).argmax()), axis=0); j = int(np.linalg.norm(P - P[0], axis=1).argmax()); P = np.vstack([thin(P[:j + 1], STEP[level])[:-1], thin(np.vstack([P[j:], P[:1]]), STEP[level])[:-1]])
        else: P = thin(P, STEP[level])
        keep = np.linalg.norm(P - np.roll(P, 1, 0), axis=1) > .15; keep[0] = True; keep[-1] |= not closed; P = P[keep]; m = len(P)
        if m < 3: continue
        n = grad(f, P); s = unit(np.roll(P, -1, 0) - P)                 # direction of the piece after each point; the skin lies to the right of it, the glass to the left
        if not closed: s[-1] = s[-2]; n[[0, -1], 1] = 0; n = unit(n)
        a = np.roll(s, 1, 0)
        if not closed: a[0] = s[0]
        o1, o2 = unit(np.cross(a, n)), unit(np.cross(s, n)); b = (o1 + o2) / np.maximum(1 + (o1 * o2).sum(1), .7)[:, None]
        if not closed: b[[0, -1], 1] = 0; b[[0, -1]] = unit(b[[0, -1]]); P = P.copy(); P[[0, -1], 1] = 0
        V = (P[:, None] + b[:, None] * pr[None, :, :1] + n[:, None] * pr[None, :, 1:]).reshape(-1, 3); N = unit(unit(b)[:, None] * pn[None, :, :1] + n[:, None] * pn[None, :, 1:]).reshape(-1, 3)
        T = []
        for i in range(m if closed else m - 1):
            h = (i + 1) % m
            for j in range(k - 1): q = (i * k + j, h * k + j, h * k + j + 1, i * k + j + 1); T += [(q[0], q[1], q[2]), (q[0], q[2], q[3])]
        T = np.array(T); w = (facen(V, T) * N[T].sum(1)).sum(1) < 0; T[w] = T[w][:, ::-1]; VV.append(V); TT.append(T + off); NN.append(N[T]); off += len(V)
    return (np.vstack(VV), np.vstack(TT), np.concatenate(NN)) if VV else None

"""Triangle work: reduction, edge flips, extra vertices where the shading needs them, normals from the true surface."""
import numpy as np
from scipy.spatial import cKDTree as KD


def unit(q): return q / (np.linalg.norm(q, axis=-1)[..., None] + 1e-12)
def grad(f, V, e=.25): I = np.eye(3) * e; return unit(np.stack([f(*(V + d).T) - f(*(V - d).T) for d in I], 1))
def facen(V, T): P = V[T]; return np.cross(P[:, 1] - P[:, 0], P[:, 2] - P[:, 0])


def normals(V, T, f=None, cos=.8, crease=.82, near=.5):
    """per corner (N,3,3): the surface normal where a face lies along the surface, else smooth over near-parallel neighbours"""
    n = facen(V, T); u = unit(n); m = len(T); vi = T.reshape(-1); fi = np.repeat(np.arange(m), 3); o = np.argsort(vi, kind="stable"); cnt = np.bincount(vi, minlength=len(V)); st = np.r_[0, np.cumsum(cnt)]
    c = cnt[vi]; a = np.repeat(np.arange(3 * m), c); k = np.arange(len(a)) - np.repeat(np.cumsum(c) - c, c); b = fi[o[st[vi[a]] + k]]; ok = (u[fi[a]] * u[b]).sum(1) > crease
    N = np.stack([np.bincount(a[ok], n[b[ok], i], minlength=3 * m) for i in range(3)], 1); N = unit(N).reshape(m, 3, 3)
    if f is not None and cos < 1:
        G = grad(f, V)[T]; d = np.einsum("fkc,fc->fk", G, u); nr = np.abs(f(*V[T].mean(1).T)) < near; s = (d > cos) & nr[:, None]; g = (d < -cos) & nr[:, None]; N[s] = G[s]; N[g] = -G[g]
    return N


def flip(V, T, f, passes=4):
    """turns the diagonal of two faces on the skin where the other one follows the surface better"""
    on = np.abs(f(*V.T)) < .12; G = grad(f, V); n = len(V)
    def err(a, b): m = (V[a] + V[b]) / 2; s = unit(G[a] + G[b]); return (1 - np.clip((s * grad(f, m)).sum(1), -1, 1)) ** .5 + .12 * np.abs(f(*m.T))
    T = T.copy(); bad = None
    for _ in range(passes):
        F = np.arange(len(T)); he = np.concatenate([np.c_[T[:, i], T[:, (i + 1) % 3], T[:, (i + 2) % 3], F] for i in range(3)]); key = he[:, 0] * n + he[:, 1]; o = np.argsort(key); he, key = he[o], key[o]
        a, b, c, g = he.T; w = (a < b) & on[a] & on[b] & on[c]; a, b, c, g = a[w], b[w], c[w], g[w]; r = b * n + a; i = np.minimum(np.searchsorted(key, r), len(key) - 1); ok = key[i] == r; a, b, c, g, i = a[ok], b[ok], c[ok], g[ok], i[ok]; d, h = he[i, 2], he[i, 3]
        ex = lambda p, q: key[np.minimum(np.searchsorted(key, p * n + q), len(key) - 1)] == p * n + q
        ok = on[d] & ~ex(c, d) & ~ex(d, c); Q = np.c_[a, b, c, d, g, h][ok]
        if not len(Q): break
        A, B, C, D = (V[Q[:, i]] for i in range(4)); n1 = np.cross(B - A, C - A); n2 = np.cross(A - B, D - B); m1 = np.cross(D - C, B - C); m2 = np.cross(C - D, A - D); gm = unit(G[Q[:, :4]].sum(1)); ar = lambda q: np.linalg.norm(q, axis=1); dt = lambda p, q: (unit(p) * q).sum(1)
        Q = Q[(dt(n1, unit(n2)) > .9) & (dt(n1, gm) > .8) & (dt(n2, gm) > .8) & (dt(m1, gm) > .85) & (dt(m2, gm) > .85) & (np.minimum(ar(m1), ar(m2)) > .25 * np.minimum(ar(n1), ar(n2)))]
        if not len(Q): break
        gain = err(Q[:, 0], Q[:, 1]) - err(Q[:, 2], Q[:, 3]); used = set(); made = set(); cnt = 0
        for i in np.argsort(-gain):
            if gain[i] < .004: break
            a, b, c, d, g, h = Q[i].tolist(); e = (min(c, d), max(c, d))
            if g in used or h in used or e in made: continue
            T[g] = [c, d, b]; T[h] = [d, c, a]; used |= {g, h}; made.add(e); cnt += 1
        if cnt < 5: break
    return T


TS = np.array([.12, .25, .38, .5, .62, .75, .88])
def split(V, T, f, ang=5., L=2., room=10**9):
    """adds a vertex on an edge where the shading would miss the true curve, at the place where that helps most; at most about `room` new faces"""
    he = np.sort(np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]), 1); K = np.unique(he, axis=0); fv = np.abs(f(*V.T)); G = grad(f, V)
    ln = np.linalg.norm(V[K[:, 0]] - V[K[:, 1]], axis=1); K = K[(ln > L) & (fv[K] < .2).all(1) & ((G[K[:, 0]] * G[K[:, 1]]).sum(1) > .3)]
    if not len(K) or room < 8: return V, T
    A, B = V[K[:, 0]], V[K[:, 1]]; ga, gb = G[K[:, 0]], G[K[:, 1]]; pts = A[None] * (1 - TS)[:, None, None] + B[None] * TS[:, None, None]; gt = grad(f, pts.reshape(-1, 3)).reshape(pts.shape); fm = f(*pts.reshape(-1, 3).T).reshape(len(TS), -1)
    an = lambda a, b: np.degrees(np.arccos(np.clip((a * b).sum(-1), -1, 1))); e0 = an(unit(ga[None] * (1 - TS)[:, None, None] + gb[None] * TS[:, None, None]), gt).max(0); best = np.full(len(K), 1e9); at = np.zeros(len(K), int)
    for j, t in enumerate(TS):
        m = gt[j]; e = np.zeros(len(K))
        for i, u in enumerate(TS):
            if i == j: continue
            w = u / t if u < t else (u - t) / (1 - t); a_, b_ = (ga, m) if u < t else (m, gb); e = np.maximum(e, an(unit(a_ * (1 - w) + b_ * w), gt[i]))
        ok = e < best; best[ok] = e[ok]; at[ok] = j
    idx = np.arange(len(K)); w = ((e0 > ang) | (np.abs(fm).max(0) > .2)) & (np.abs(fm[at, idx]) < 1) & (e0 - best > .3 * ang)
    if w.sum() * 2 > room: q = np.where(w, e0, 0); w &= q >= np.sort(q)[-max(int(room // 2), 1)]
    if not w.any(): return V, T
    fn = unit(facen(V, T)); cut = np.abs((fn[:, None] * G[T]).sum(2)).max(1) < .6
    rim = {(min(a, b), max(a, b)) for t in T[cut].tolist() for a, b in ((t[0], t[1]), (t[1], t[2]), (t[2], t[0]))}; new = {}; add = []
    for i in np.where(w)[0]:
        p = pts[at[i], i]; k = (int(K[i][0]), int(K[i][1])); new[k] = len(V) + len(add); add.append(p - gt[at[i], i] * np.clip(fm[at[i], i], -.5, .5) * (abs(p[1]) > .01 and k not in rim))
    V = np.vstack([V, add]); T2 = []
    for t in T.tolist():
        h = [new.get((min(t[i], t[(i + 1) % 3]), max(t[i], t[(i + 1) % 3]))) for i in range(3)]; n = sum(x is not None for x in h)
        if n == 0: T2.append(t); continue
        if n == 3: a, b, c = t; x, y, z = h; T2 += [[a, x, z], [x, b, y], [z, y, c], [x, y, z]]; continue
        while h[0] is None or (n == 2 and h[1] is None): t = t[1:] + t[:1]; h = h[1:] + h[:1]
        a, b, c = t
        if n == 1: T2 += [[a, h[0], c], [h[0], b, c]]
        else: T2 += [[h[0], b, h[1]], [a, h[0], h[1]], [a, h[1], c]]
    return V, np.array(T2)


def rim_of(T):
    """edges used by one face only; None if an edge is used twice the same way"""
    n = int(T.max()) + 1; e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]).astype(np.int64); k = e[:, 0] * n + e[:, 1]
    if len(np.unique(k)) < len(k): return None
    return e[~np.isin(k, e[:, 1] * n + e[:, 0])]


def volume(V, T): return np.einsum("ij,ij->i", V[T[:, 0]], np.cross(V[T[:, 1]], V[T[:, 2]])).sum()


def reduce(V, T, n, centre, w=None, loose=.25, q=.35):
    """quadric edge collapse down to n faces; a part cut on the centre line keeps its cut edge in the plane"""
    import pymeshlab
    for k in (1, 1.15, 1.35, 1.7, 2.3, 3.2, 4.5, 6.5, 10):
        if n * k >= len(T): return V, T
        ms = pymeshlab.MeshSet(verbose=False); ms.add_mesh(pymeshlab.Mesh(V, T) if w is None else pymeshlab.Mesh(V, T, v_scalar_array=w))
        ms.meshing_decimation_quadric_edge_collapse(targetfacenum=int(n * k), qualitythr=q, preserveboundary=False, boundaryweight=30., preservenormal=True, preservetopology=True, optimalplacement=True, planarquadric=True, planarweight=.002, qualityweight=w is not None)
        m = ms.current_mesh(); W, U = m.vertex_matrix().copy(), m.face_matrix().astype(int)
        if len(U) < 4: continue
        e = rim_of(U)
        if e is None: continue
        r = np.unique(e)
        if centre and len(r) and np.abs(W[r, 1]).max() < .6: W[r, 1] = 0; W[:, 1] = np.maximum(W[:, 1], 0)
        elif len(r): continue
        if centre: W[np.setdiff1d(np.where(W[:, 1] == 0)[0], r), 1] = .05
        if abs(volume(W, U) / volume(V, T) - 1) < loose: return W, U
    return V, T


def spots(V, T, n):
    a = np.linalg.norm(facen(V, T), axis=1); r = np.random.default_rng(1); i = r.choice(len(T), n, p=a / a.sum()); u = r.random((n, 2)); u[u.sum(1) > 1] = 1 - u[u.sum(1) > 1]; P = V[T]
    return P[i, 0] + u[:, :1] * (P[i, 1] - P[i, 0]) + u[:, 1:] * (P[i, 2] - P[i, 0])


def outline(V, T, step=1.):
    """points along the sharp edges of a part: the outline of a panel, which must stay in place or its gap opens"""
    n = len(V); u = unit(facen(V, T)); e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]).astype(np.int64); f = np.tile(np.arange(len(T)), 3); k = e[:, 0] * n + e[:, 1]; o = np.argsort(k); r = e[:, 1] * n + e[:, 0]
    j = o[np.minimum(np.searchsorted(k[o], r), len(k) - 1)]; q = e[(k[j] == r) & ((u[f] * u[f[j]]).sum(1) < .6) & (e[:, 0] < e[:, 1])]; A, B = V[q[:, 0]], V[q[:, 1]]; m = np.maximum(np.ceil(np.linalg.norm(B - A, axis=1) / step).astype(int), 1); i = np.repeat(np.arange(len(q)), m); t = ((np.arange(len(i)) - np.repeat(np.cumsum(m) - m, m)) / m[i])[:, None]
    return A[i] * (1 - t) + B[i] * t


def best(V, T, n, centre, w, loose, keep, qs=(.15, .35, .6, .85), ks=(.92, 1.), edge=0.):
    """tries several reductions to about n faces and keeps the one that stays closest to the full part"""
    A = keep(spots(V, T, 4000)); ka = KD(A); out = []; R = keep(outline(V, T)) if edge else ()
    for q in qs:
        for k in ks:
            v, t = reduce(V, T, n * k, centre, w, loose, q); B = keep(spots(v, t, 4000))
            if len(B) < 50: continue
            d = np.r_[ka.query(B)[0], KD(B).query(A)[0]]; r = keep(outline(v, t)) if len(R) else (); gap = np.r_[KD(r).query(R)[0], KD(R).query(r)[0]] if len(r) else np.zeros(1)
            out.append((np.sqrt((d * d).mean()) * max(len(t) / n, 1.) ** .7 + .02 * np.percentile(d, 99.5) + edge * np.percentile(gap, 99), len(out), v, t))
    return min(out, key=lambda o: o[:2])[2:] if out else reduce(V, T, n, centre, w, loose)


def half_of(M):
    """the y >= 0 half of a solid, open on the centre plane when it was cut there: V, T, cut?"""
    def w(P): P = P.copy(); P[np.abs(P[:, 1]) < .03, 1] = -.03; return P
    a = M.warp_batch(w).trim_by_plane((0, 1, 0), 0).to_mesh(); V, T = a.vert_properties[:, :3].astype(float), a.tri_verts.astype(int); V[np.abs(V[:, 1]) < 1e-5, 1] = 0; cen = bool(V[:, 1].min() == 0)
    if cen: T = T[np.abs(V[T][:, :, 1]).max(1) != 0]; u, i = np.unique(T, return_inverse=True); V, T = V[u], i.reshape(-1, 3)
    return V, T, cen


def simple_half(M, tol):
    """half_of the simplified solid; a very thin part that vanishes when simplified is taken as it is"""
    q = M.simplify(tol); return half_of(M if q.is_empty() else q)


def unchord(V, T):
    """an edge inside the part must not lie in the centre plane, or the two halves would share it: it gets a middle vertex just off the plane"""
    for _ in range(3):
        r = rim_of(T)
        if r is None: return V, T
        n = len(V); e = np.concatenate([T[:, [0, 1]], T[:, [1, 2]], T[:, [2, 0]]]); e = e[(V[e][:, :, 1] == 0).all(1)]; k = set(map(tuple, r.tolist())); e = {(min(a, b), max(a, b)) for a, b in e.tolist() if (a, b) not in k}
        if not e: return V, T
        new = {}; add = []; used = set(); out = []
        for q in e: new[q] = n + len(add); m = (V[q[0]] + V[q[1]]) / 2; m[1] = .05; add.append(m)
        todo = T.tolist()
        while todo:                                                     # a face with two such edges is split twice
            t = todo.pop()
            for i in range(3):
                a, b, c = t[i], t[(i + 1) % 3], t[(i + 2) % 3]; q = new.get((min(a, b), max(a, b)))
                if q is not None: todo += [[a, q, c], [q, b, c]]; break
            else: out.append(t)
        V = np.vstack([V, add]); T = np.array(out)
    return V, T

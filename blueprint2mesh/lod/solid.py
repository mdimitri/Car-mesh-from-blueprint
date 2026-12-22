"""Closed solids {f < -d} of a surface, by marching cubes with the vertices moved exactly onto the surface."""
import numpy as np, manifold3d as m3
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes
M3 = m3.Manifold
STEP = np.array([1.6, 1.4, 1.])


class Solids:
    def __init__(s, S, h=STEP):
        s.S, s.h = S, np.asarray(h, float); x0, x1, z0, z1 = S.box; s.X, s.Y, s.Z = np.arange(x0, x1 + h[0], h[0]), np.arange(-4 * 1., S.W + 6, h[1]), np.arange(z0, z1, h[2])
        F = np.concatenate([S.f(*np.meshgrid(q, s.Y, s.Z, indexing="ij")).astype(np.float32) for q in np.array_split(s.X, 12)])
        g = np.gradient(F, *s.h); s.F = F / np.clip(np.sqrt(sum(a * a for a in g)), .4, 3); s.cache = {}
    def __call__(s, d=0., tidy=None):
        k = round(float(d), 3)
        if k not in s.cache: s.cache[k] = s.make(k)
        return s.cache[k]
    def make(s, d):
        F = s.F; f = np.maximum(gaussian_filter(F, (1 / s.h) * (1.2 if d < 3 else 2.4)) + d, F + .7 * d) if d > 1.15 else F + d
        V, T, _, _ = marching_cubes(np.pad(f, 1, constant_values=9.), 0); V = (V - 1) * s.h + [s.X[0], s.Y[0], s.Z[0]]
        if d <= 1.15:
            e = .2
            for _ in range(2):
                a = s.S.f(*V.T); g = np.stack([s.S.f(*(V + k).T) - s.S.f(*(V - k).T) for k in np.eye(3) * e], 1) / (2 * e); q = np.sqrt(np.maximum((g * g).sum(1), .16)); w = (a / q + d)[:, None] * g / q[:, None]; l = np.linalg.norm(w, axis=1)[:, None]; V = V - w * np.minimum(1, .6 / np.maximum(l, 1e-9))
        mk = lambda T: M3(m3.Mesh(V.astype(np.float32), T.astype(np.uint32))); M = mk(T); M = M if M.volume() > 0 else mk(T[:, ::-1])
        return M.simplify(.03 if d <= .3 else .08 if d <= 1.15 else .4)

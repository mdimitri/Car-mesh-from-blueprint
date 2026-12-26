"""Small z-buffered software renderer: shaded preview sheets and orthographic views for checking against the drawing."""
from __future__ import annotations
import os
import cv2
import numpy as np
from .gltf import MATERIALS, corners

_GPU_OK: bool | None = None


def _try_gpu_render(parts, az, el, w, h, scale, centre, bg, paint, packed):
    global _GPU_OK
    if _GPU_OK is False or os.environ.get("B2M_CPU_RENDER") == "1":
        return None
    try:
        from . import gpu_preview
        img = gpu_preview.render(parts, az, el, w=w, h=h, scale=scale, centre=centre, bg=bg, paint=paint, packed=packed)
        _GPU_OK = True
        return img
    except Exception:
        _GPU_OK = False
        return None


def camera(az, el):
    """Rows = right, up, toward-viewer, for a viewer at azimuth `az` (0 = front, 90 = the car's left) and elevation `el`."""
    a, e = np.radians(az), np.radians(el)
    to = np.array([np.cos(a) * np.cos(e), np.sin(a) * np.cos(e), np.sin(e)])
    right = np.array([-np.sin(a), np.cos(a), 0]); up = np.cross(to, right)
    return np.array([right, up, to])


def render(parts, az, el, w=900, h=520, scale=None, centre=None, ss=2, wire=False, bg=236, offsets=None, paint=None, packed=None):
    if not wire and offsets is None:
        gpu_img = _try_gpu_render(parts, az, el, w, h, scale, centre, bg, paint, packed)
        if gpu_img is not None:
            return gpu_img
    W, H = w * ss, h * ss
    R = camera(az, el)
    allv = np.vstack([p.V for p in parts]); c = (allv.max(0) + allv.min(0)) / 2 if centre is None else np.asarray(centre, float)
    if scale is None:
        q = (allv - c) @ R.T
        scale = .92 * min(w / np.ptp(q[:, 0]), h / np.ptp(q[:, 1])); c = c + R[:2].T @ ((q.max(0) + q.min(0)) / 2)[:2]
    k = scale * ss
    img = np.full((H, W, 3), bg, np.uint8); zb = np.full((H, W), -1e9)
    L = R.T @ (np.array([-.45, .75, .6]) / np.linalg.norm([-.45, .75, .6])); hv = L + R[2]; hv /= np.linalg.norm(hv)
    for p in sorted(parts, key=lambda p: len(MATERIALS[p.mat[0]][0])):    # see-through parts last
        T, N, _ = corners(p)
        if offsets and p.name in offsets: T = offsets[p.name](T)
        Q = (T - c) @ R.T
        for t, n, m in zip(Q, N, p.mat):
            x = W / 2 + t[:, 0] * k; y = H / 2 - t[:, 1] * k
            x0, x1 = max(int(x.min()), 0), min(int(x.max()) + 1, W - 1); y0, y1 = max(int(y.min()), 0), min(int(y.max()) + 1, H - 1)
            d = (y[1] - y[2]) * (x[0] - x[2]) + (x[2] - x[1]) * (y[0] - y[2])
            if x1 < x0 or y1 < y0 or d >= -1e-9:                      # culls back faces like an engine does
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + .5, np.arange(y0, y1 + 1) + .5)
            a = ((y[1] - y[2]) * (gx - x[2]) + (x[2] - x[1]) * (gy - y[2])) / d
            b = ((y[2] - y[0]) * (gx - x[2]) + (x[0] - x[2]) * (gy - y[2])) / d
            g = 1 - a - b
            z = a * t[0, 2] + b * t[1, 2] + g * t[2, 2]
            sub = zb[y0:y1 + 1, x0:x1 + 1]; ok = (a >= -1e-6) & (b >= -1e-6) & (g >= -1e-6) & (z > sub)
            if not ok.any(): continue
            col, me, ro, _e = MATERIALS[m]; al = col[3] if len(col) == 4 else 1; col = col[:3]
            if al == 1: sub[ok] = z[ok]
            nn = a[ok, None] * n[0] + b[ok, None] * n[1] + g[ok, None] * n[2]; nn /= np.linalg.norm(nn, axis=1)[:, None] + 1e-9
            lin = np.array(col) * (.38 + .22 * nn[:, 2:3] + .85 * np.clip(nn @ L, 0, 1)[:, None]) + (1 - ro) * .45 * (np.clip(nn @ hv, 0, 1) ** 40)[:, None]
            if wire:
                e = np.minimum(np.minimum(a[ok] * abs(d) / np.hypot(x[1] - x[2], y[1] - y[2]), b[ok] * abs(d) / np.hypot(x[0] - x[2], y[0] - y[2])), g[ok] * abs(d) / np.hypot(x[0] - x[1], y[0] - y[1]))
                lin[e < .55 * ss] = (.8, .8, .8)
            new = (np.clip(lin, 0, 1) ** (1 / 2.2) * 255)[:, ::-1]
            img[y0:y1 + 1, x0:x1 + 1][ok] = new if al == 1 else al * new + (1 - al) * img[y0:y1 + 1, x0:x1 + 1][ok]
    return cv2.resize(img, (w, h), interpolation=cv2.INTER_AREA)


def sheet(parts, path):
    v = [render(parts, 38, 16), render(parts, 142, 16), render(parts, 90, 0), render(parts, 38, 16, wire=True)]
    cv2.imwrite(path, np.vstack([np.hstack(v[:2]), np.hstack(v[2:])]))

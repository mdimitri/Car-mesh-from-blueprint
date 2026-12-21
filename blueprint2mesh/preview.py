"""Tiny software renderer (painter's algorithm) for a 4-up preview of the generated scene."""
import cv2
import numpy as np


def render(scene, path, size=520):
    geoms = []
    for name in scene.graph.nodes_geometry:
        T, gname = scene.graph[name]
        g = scene.geometry[gname]
        V = (np.c_[g.vertices, np.ones(len(g.vertices))] @ T.T)[:, :3]
        col = np.array(g.visual.material.baseColorFactor[:3], float) / 255
        geoms.append((V, g.faces, col))
    allv = np.vstack([g[0] for g in geoms])
    c, ext = (allv.max(0) + allv.min(0)) / 2, (allv.max(0) - allv.min(0)).max()
    light = np.array([0.4, 0.8, 0.5]); light /= np.linalg.norm(light)
    views = {"3/4": (35, -30), "side": (0, -90), "top": (89.9, -90), "front": (0, 0)}   # (elevation, azimuth) deg
    tiles = []
    for label, (el, az) in views.items():
        a, e = np.radians(az), np.radians(el)
        Rz = np.array([[np.cos(a), 0, np.sin(a)], [0, 1, 0], [-np.sin(a), 0, np.cos(a)]])
        Rx = np.array([[1, 0, 0], [0, np.cos(e), -np.sin(e)], [0, np.sin(e), np.cos(e)]])
        R = Rx @ Rz
        tris = []
        for V, F, col in geoms:
            P = (V - c) @ R.T
            for f in F:
                t = P[f]
                n = np.cross(t[1] - t[0], t[2] - t[0]); nn = np.linalg.norm(n)
                if nn < 1e-12 or n[2] <= 0:
                    continue
                n /= nn
                sh = 0.35 + 0.65 * max(0.0, float(n @ (R @ light)))
                tris.append((t[:, 2].mean(), t, col * sh))
        img = np.full((size, size, 3), 245, np.uint8)
        zb = np.full((size, size), -1e9)
        k = 0.85 * size / ext
        for _, t, col in tris:
            p = np.c_[size / 2 + t[:, 0] * k, size / 2 - t[:, 1] * k]
            x0, y0 = np.floor(p.min(0)).astype(int); x1, y1 = np.ceil(p.max(0)).astype(int)
            x0, y0, x1, y1 = max(x0, 0), max(y0, 0), min(x1, size - 1), min(y1, size - 1)
            if x1 < x0 or y1 < y0:
                continue
            d = (p[1, 1] - p[2, 1]) * (p[0, 0] - p[2, 0]) + (p[2, 0] - p[1, 0]) * (p[0, 1] - p[2, 1])
            if abs(d) < 1e-9:
                continue
            gx, gy = np.meshgrid(np.arange(x0, x1 + 1) + 0.5, np.arange(y0, y1 + 1) + 0.5)
            l0 = ((p[1, 1] - p[2, 1]) * (gx - p[2, 0]) + (p[2, 0] - p[1, 0]) * (gy - p[2, 1])) / d
            l1 = ((p[2, 1] - p[0, 1]) * (gx - p[2, 0]) + (p[0, 0] - p[2, 0]) * (gy - p[2, 1])) / d
            l2 = 1 - l0 - l1
            inside = (l0 >= -0.01) & (l1 >= -0.01) & (l2 >= -0.01)
            depth = l0 * t[0, 2] + l1 * t[1, 2] + l2 * t[2, 2]
            sub = zb[y0:y1 + 1, x0:x1 + 1]
            m = inside & (depth > sub)
            sub[m] = depth[m]
            img[y0:y1 + 1, x0:x1 + 1][m] = (np.clip(col, 0, 1)[::-1] * 255).astype(np.uint8)
        # outlines of creases are skipped on purpose: the shaded render shows true surface relationships
        cv2.putText(img, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
        tiles.append(img)
    cv2.imwrite(path, np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]))

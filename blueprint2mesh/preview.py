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
        k = 0.85 * size / ext
        for _, t, col in sorted(tris, key=lambda x: x[0]):
            pts = np.c_[size / 2 + t[:, 0] * k, size / 2 - t[:, 1] * k].astype(np.int32)
            cv2.fillConvexPoly(img, pts, tuple(int(255 * x) for x in col[::-1]), cv2.LINE_AA)
            cv2.polylines(img, [pts], True, (60, 60, 60), 1, cv2.LINE_AA)
        cv2.putText(img, label, (8, 22), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 1)
        tiles.append(img)
    cv2.imwrite(path, np.vstack([np.hstack(tiles[:2]), np.hstack(tiles[2:])]))

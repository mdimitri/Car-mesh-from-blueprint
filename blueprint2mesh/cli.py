"""python -m blueprint2mesh DRAWING [--landmarks FILE.json | --length-mm 3490] [--nose left|right] [-o outdir]"""
import argparse, json, os
import cv2
import numpy as np
from .analyze import detect_views, extract_vehicle
from .autotrace import autotrace
from .cage import build, check
from .gltf import write_glb
from .preview import sheet


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("image")
    ap.add_argument("--landmarks", help="traced landmarks; without them they are estimated from the drawing")
    ap.add_argument("--length-mm", type=float, default=4200.0)
    ap.add_argument("--nose", choices=["left", "right"], default="left")
    ap.add_argument("--layout", help='JSON {"side":[x,y,w,h],"top":[...],"front":[...],"rear":[...]} to override view detection')
    ap.add_argument("-o", "--out", default="output")
    ap.add_argument("--name")
    a = ap.parse_args(argv)
    name = a.name or os.path.splitext(os.path.basename(a.image))[0]
    os.makedirs(a.out, exist_ok=True)
    prefix = os.path.join(a.out, name)
    if a.landmarks:
        spec = json.load(open(a.landmarks, encoding="utf-8"))
    else:
        gray = cv2.imdecode(np.fromfile(a.image, np.uint8), cv2.IMREAD_GRAYSCALE)     # handles any Windows path
        if gray is None:
            raise ValueError(f"cannot read {a.image}")
        k = 1100 / max(gray.shape)
        if k < 1: gray = cv2.resize(gray, None, fx=k, fy=k, interpolation=cv2.INTER_AREA)
        layout = json.load(open(a.layout, encoding="utf-8")) if a.layout else None
        if layout and k < 1: layout = {r: [int(c * k) for c in b] for r, b in layout.items()}
        spec = autotrace(extract_vehicle(detect_views(gray, layout), a.length_mm, a.nose))
        json.dump(spec, open(prefix + ".landmarks.json", "w"), indent=1)
    parts = build(spec)
    rep = {p.name: check(p) for p in parts}
    open_ = [n for n, r in rep.items() if not (r["closed"] and r["outward"])]
    if open_:
        raise ValueError(f"mesh is not closed: {open_}")
    V = np.vstack([p.V for p in parts]); body = next(p for p in parts if p.name == "body")
    z = body.V[np.unique(body.F)][:, 2]
    flat = int(np.isclose(body.V[body.F][:, :, 2], z.min(), atol=.05).all(1).sum())
    report = dict(landmarks="traced" if a.landmarks else "estimated", triangles=sum(r["triangles"] for r in rep.values()),
                  size_mm=dict(zip(("length", "width_with_mirrors", "height"), np.ptp(V, 0).round().tolist())), flat_floor_triangles=flat, parts=rep)
    write_glb(parts, prefix + ".glb")
    json.dump(report, open(prefix + "_report.json", "w"), indent=1)
    sheet(parts, prefix + "_preview.png")
    print(f"       {report['triangles']} triangles, {len(parts)} closed parts, landmarks {report['landmarks']}")
    return report


if __name__ == "__main__":
    main()

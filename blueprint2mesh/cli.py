"""blueprint2mesh INPUT.jpg --length-mm 3490 [--nose left|right] [--layout layout.json] [-o outdir]"""
import argparse, json, os
import cv2
from .analyze import detect_views, extract_vehicle
from .build import build_body, build_parts
from .export import export
from .preview import render


def main(argv=None):
    ap = argparse.ArgumentParser(description="Blueprint (side/top/front[/rear] drawing) -> game-ready low-poly vehicle .glb")
    ap.add_argument("image")
    ap.add_argument("--length-mm", type=float, required=True, help="overall length printed on the drawing")
    ap.add_argument("--width-mm", type=float)
    ap.add_argument("--height-mm", type=float)
    ap.add_argument("--nose", choices=["left", "right"], default="left", help="which way the car faces in the side view")
    ap.add_argument("--layout", help='JSON {"side":[x,y,w,h],"top":[...],"front":[...]} to override view detection')
    ap.add_argument("-o", "--out", default="output")
    ap.add_argument("--name")
    ap.add_argument("--obj", action="store_true", help="also write a merged .obj")
    a = ap.parse_args(argv)
    gray = cv2.imread(a.image, cv2.IMREAD_GRAYSCALE)
    if gray is None:  # noqa
        raise SystemExit(f"cannot read {a.image}")
    layout = json.load(open(a.layout)) if a.layout else None
    views = detect_views(gray, layout)
    veh = extract_vehicle(views, a.length_mm, a.nose, a.width_mm, a.height_mm)
    body, fm, _ = build_body(veh)
    parts = build_parts(veh, body)
    os.makedirs(a.out, exist_ok=True)
    name = a.name or os.path.splitext(os.path.basename(a.image))[0].replace(" ", "_")
    prefix = os.path.join(a.out, name)
    report, scene = export(veh, body, fm, parts, prefix, obj=a.obj)
    render(scene, prefix + "_preview.png")
    tris = sum(p.get("triangles", 0) for p in report["parts"].values())
    print(f"{prefix}.glb  triangles(body)={report['body_triangles']} total={tris} body_closed={report['body_closed_watertight']}")
    return report


if __name__ == "__main__":
    main()

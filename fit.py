"""Batch entry point:  python fit.py --input input --output output

Converts every drawing in INPUT that has no matching <name>.glb in OUTPUT yet.
Per-drawing settings come from an optional sidecar next to the image, <name>.json:
    {"length_mm": 3490, "nose": "left", "width_mm": 1542, "height_mm": 1390, "layout": {"side": [x,y,w,h], ...}}
Without a sidecar the length falls back to --default-length-mm (the real length is printed on the drawing).
"""
import argparse
import json
import os
import sys
import tempfile
import traceback

IMAGE_EXT = {".jpg", ".jpeg", ".png", ".bmp", ".tif", ".tiff", ".webp"}


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--input", default="input")
    ap.add_argument("--output", default="output")
    ap.add_argument("--default-length-mm", type=float, default=4200.0)
    ap.add_argument("--force", action="store_true", help="rebuild even if the .glb exists")
    a = ap.parse_args(argv)
    from blueprint2mesh.cli import main as run

    os.makedirs(a.output, exist_ok=True)
    todo = sorted(f for f in os.listdir(a.input) if os.path.splitext(f)[1].lower() in IMAGE_EXT)
    failed = 0
    for f in todo:
        stem = os.path.splitext(f)[0]
        if os.path.exists(os.path.join(a.output, stem + ".glb")) and not a.force:
            print(f"skip   {f} (already converted)")
            continue
        side = os.path.join(a.input, stem + ".json")
        cfg = json.load(open(side, encoding="utf-8")) if os.path.exists(side) else {}
        if "length_mm" not in cfg:
            print(f"warn   {f}: no {stem}.json with length_mm, assuming {a.default_length_mm:g} mm")
        args = [os.path.join(a.input, f), "--length-mm", str(cfg.get("length_mm", a.default_length_mm)),
                "--nose", cfg.get("nose", "left"), "-o", a.output, "--name", stem]
        for key, flag in (("width_mm", "--width-mm"), ("height_mm", "--height-mm")):
            if key in cfg:
                args += [flag, str(cfg[key])]
        tmp = None
        if "layout" in cfg:
            tmp = tempfile.NamedTemporaryFile("w", suffix=".json", delete=False)
            json.dump(cfg["layout"], tmp); tmp.close()
            args += ["--layout", tmp.name]
        try:
            print(f"fit    {f}")
            run(args)
        except BaseException as e:      # keep going with the other drawings
            if isinstance(e, KeyboardInterrupt):
                raise
            failed += 1
            print(f"FAILED {f}: {e}", file=sys.stderr)
            traceback.print_exc()
        finally:
            if tmp:
                os.unlink(tmp.name)
    print(f"done: {len(todo)} drawing(s), {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

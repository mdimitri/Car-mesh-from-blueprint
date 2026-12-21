"""Batch entry point:  python fit.py --input input --output output

Converts every drawing in INPUT that has no matching <name>.glb in OUTPUT yet (--force rebuilds all).
Landmarks are looked up as input/<name>.landmarks.json, then specs/<name>.json. Without them they are estimated from
the drawing, using the optional sidecar input/<name>.json: {"length_mm": 3490, "nose": "left", "layout": {...}}.
Drawings in INPUT/auto are converted when traces/<name>.json exists (see traces/README.md).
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
    traced = {os.path.splitext(f)[0] for f in os.listdir(t)} if os.path.isdir(t := os.path.join(os.path.dirname(os.path.abspath(__file__)), "traces")) else set()
    todo = sorted(f for f in os.listdir(a.input) if os.path.splitext(f)[1].lower() in IMAGE_EXT and os.path.splitext(f)[0] not in traced)
    failed = 0
    for f in todo:
        stem = os.path.splitext(f)[0]
        if os.path.exists(os.path.join(a.output, stem + ".glb")) and not a.force:
            print(f"skip   {f} (already converted)")
            continue
        here = os.path.dirname(os.path.abspath(__file__))
        marks = [m for m in (os.path.join(a.input, stem + ".landmarks.json"), os.path.join(here, "specs", stem + ".json")) if os.path.exists(m)]
        side = os.path.join(a.input, stem + ".json")
        cfg = json.load(open(side, encoding="utf-8")) if os.path.exists(side) else {}
        args = [os.path.join(a.input, f), "-o", a.output, "--name", stem]
        if marks:
            args += ["--landmarks", marks[0]]
        else:
            if "length_mm" not in cfg:
                print(f"warn   {f}: no {stem}.json with length_mm, assuming {a.default_length_mm:g} mm")
            args += ["--length-mm", str(cfg.get("length_mm", a.default_length_mm)), "--nose", cfg.get("nose", "left")]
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
    # drawings with a short trace, in INPUT itself or in INPUT/auto
    here = os.path.dirname(os.path.abspath(__file__))
    for folder in (a.input, os.path.join(a.input, "auto")):
        for f in sorted(os.listdir(folder)) if os.path.isdir(folder) else []:
            stem, ext = os.path.splitext(f); mark = os.path.join(here, "traces", stem + ".json"); out = os.path.join(a.output, stem + ".glb")
            if ext.lower() not in IMAGE_EXT or not os.path.exists(mark) or os.path.exists(out) and not a.force: continue
            from blueprint2mesh.trace import convert
            print(f"trace  {f}")
            try: bad = convert(os.path.join(folder, f), json.load(open(mark, encoding="utf-8")), out)
            except Exception as e: bad = [str(e)]
            if bad: failed += 1; print(f"FAILED {f}: {bad}", file=sys.stderr)
    print(f"done: {len(todo)} drawing(s), {failed} failed")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())

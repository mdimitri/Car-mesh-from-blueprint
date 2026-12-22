"""unpack.py [--clean] [OUTPUT] : put every model of OUTPUT/packs/*.zip as a loose .glb straight into OUTPUT (default ../output).

A vehicle can sit in several packs; the highest numbered pack is used. Every file is read back and compared.
--clean then deletes the packs and the *_preview.png / *_report.json files, but only if every model was written correctly."""
import glob, os, re, sys, zipfile
args = [a for a in sys.argv[1:] if a != "--clean"]
CLEAN = "--clean" in sys.argv
OUT = os.path.abspath(args[0]) if args else os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "output")

def number(path):
    m = re.search(r"(\d+)\.zip$", path.lower())
    return int(m[1]) if m else -1

packs = sorted(glob.glob(os.path.join(OUT, "packs", "*.zip")), key=number)
latest = {}
for z in packs:
    with zipfile.ZipFile(z) as f:
        for i in f.infolist():
            if i.filename.lower().endswith(".glb"): latest[os.path.basename(i.filename)] = (z, i)
by_pack, written, wrong = {}, 0, []
for name, (z, i) in latest.items(): by_pack.setdefault(z, []).append((name, i))
def content(path):
    if not os.path.exists(path): return None
    with open(path, "rb") as f: return f.read()
for z, items in by_pack.items():
    with zipfile.ZipFile(z) as f:
        for name, i in items:
            path, data = os.path.join(OUT, name), f.read(i)
            if content(path) != data:
                with open(path, "wb") as new: new.write(data)
                written += 1
                if content(path) != data: wrong.append(name)
print(f"{len(packs)} packs, {len(latest)} models in them, {written} written to {OUT}, {len(wrong)} wrong", *wrong)
levels = {"MAX": 0, "ULTRA": 0, "HIGH": 0, "MEDIUM": 0}
for f in glob.glob(os.path.join(glob.escape(OUT), "*.glb")):
    m = re.search(r"\.(ultra|high|medium)\.glb$", f.lower()); levels[m[1].upper() if m else "MAX"] += 1
print("loose files now:", levels, "total", sum(levels.values()))
if wrong: sys.exit(1)
if CLEAN:
    extra = [p for e in ("*_preview.png", "*_report.json") for p in glob.glob(os.path.join(glob.escape(OUT), e))]
    for p in packs + extra: os.remove(p)
    folder = os.path.join(OUT, "packs")
    if os.path.isdir(folder) and not os.listdir(folder): os.rmdir(folder)
    print(f"deleted {len(packs)} packs and {len(extra)} preview/report files")
    print("other files left:", [f for f in os.listdir(OUT) if not f.lower().endswith(".glb")])

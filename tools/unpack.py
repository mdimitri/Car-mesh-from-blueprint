"""unpack.py [PACKS] [OUT] : write every model in output/packs/*.zip as a loose .glb in glb/MAX, glb/ULTRA, glb/HIGH, glb/MEDIUM.

A vehicle can sit in several packs; the one in the highest numbered pack is used. Running it again only rewrites what changed."""
import glob, os, re, sys, zipfile
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PACKS = sys.argv[1] if len(sys.argv) > 1 else os.path.join(ROOT, "output", "packs")
OUT = sys.argv[2] if len(sys.argv) > 2 else os.path.join(ROOT, "glb")

def number(path):
    m = re.search(r"(\d+)\.zip$", path.lower())
    return int(m[1]) if m else -1

latest = {}
for z in sorted(glob.glob(os.path.join(PACKS, "*.zip")), key=number):
    with zipfile.ZipFile(z) as f:
        for i in f.infolist():
            if i.filename.lower().endswith(".glb"): latest[os.path.basename(i.filename)] = (z, i)
by_pack, count, written = {}, {}, 0
for name, (z, i) in latest.items(): by_pack.setdefault(z, []).append((name, i))
for z, items in by_pack.items():
    with zipfile.ZipFile(z) as f:
        for name, i in items:
            m = re.search(r"\.(ultra|high|medium)\.glb$", name.lower())
            level = m[1].upper() if m else "MAX"
            count[level] = count.get(level, 0) + 1
            path = os.path.join(OUT, level, name)
            data = f.read(i)
            if os.path.exists(path):
                with open(path, "rb") as old:
                    if old.read() == data: continue
            os.makedirs(os.path.dirname(path), exist_ok=True)
            with open(path, "wb") as new: new.write(data)
            written += 1
for level in ("MAX", "ULTRA", "HIGH", "MEDIUM"): print(f"{level:7}{count.get(level, 0):5} files")
print(f"{len(latest)} files in {OUT}, {written} new or changed")

"""Serve the vehicle library viewer.  Usage: python serve.py [library_dir] [port]
library_dir defaults to ..\\output (any *.glb in it, recursively, shows up in the selector).
Models may also sit inside library_dir/packs/*.zip (GLBs at the top level); a pack beats a loose file of the same name,
and a newer pack beats an older one. Packs are read in place, never unpacked.
Optional sidecar <name>.json next to a glb: {"name": "...", "brand": "...", "sub": "..."}"""
import http.server, json, os, sys, urllib.parse

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "output"))
INPUT = os.path.abspath(os.path.join(LIB, "..", "input"))
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8765

BRANDS = ["Alfa Romeo", "Land Rover", "Mercedes-Benz", "Mercedes", "Volkswagen", "Audi", "Volvo", "Zastava", "BMW", "Ford", "Fiat",
          "Opel", "Renault", "Peugeot", "Citroen", "Toyota", "Honda", "Nissan", "Mazda", "Skoda", "Seat", "Porsche", "Jaguar",
          "Saab", "Lada", "Dacia", "Chevrolet", "Hyundai", "Kia", "Mitsubishi", "Subaru", "Suzuki", "Lancia", "Mini", "Tesla", "VW"]

import re, struct
_cache = {}
def count_tris(j):
    acc = j.get("accessors", [])
    per = []
    for m in j.get("meshes", []):
        t = 0
        for p in m.get("primitives", []):
            if p.get("mode", 4) != 4: continue
            a = p.get("indices", p.get("attributes", {}).get("POSITION"))
            if a is not None and p.get("indices") is None: a = p["attributes"]["POSITION"]
            t += acc[a]["count"] // 3 if a is not None else 0
        per.append(t)
    uses = [n["mesh"] for n in j.get("nodes", []) if "mesh" in n]
    return sum(per[i] for i in uses) if uses else sum(per)

import zipfile, time

GLB_EXT = (".glb", ".gltf")

def open_src(src):
    """Open a catalog source: ('file', path, None, mtime) or ('zip', zip_path, member, mtime) -> binary file-like."""
    kind, path, member, _ = src
    if kind == "file": return open(path, "rb")
    zf = zipfile.ZipFile(path)
    f = zf.open(member)
    orig = f.close
    f.close = lambda: (orig(), zf.close())
    return f

def read_src(src):
    with open_src(src) as f: return f.read()

def glb_extras(src):
    """asset.extras (brand/title) plus _tris from a .glb's JSON chunk, cached by source + mtime."""
    key = src
    if key in _cache: return _cache[key]
    ex = {}
    try:
        if src[2] is None and src[1].lower().endswith(".glb") or src[2] and src[2].lower().endswith(".glb"):
            with open_src(src) as f:
                head = f.read(20)
                if head[:4] == b"glTF" and head[16:20] == b"JSON":
                    n = struct.unpack("<I", head[12:16])[0]
                    j = json.loads(f.read(n))
                    ex = dict(j.get("asset", {}).get("extras", {}) or {})
                    ex["_tris"] = count_tris(j)
    except Exception:
        ex = {}
    _cache[key] = ex
    return ex

_cat = {"t": 0, "v": None}
def catalog():
    """rel path -> source for every model: loose files under LIB, then packs/*.zip (a pack beats a loose file,
    and among packs the one with the later file time wins). Rescanned at most every 2 seconds."""
    if time.time() - _cat["t"] < 2 and _cat["v"] is not None: return _cat["v"]
    cat = {}
    packs_dir = os.path.join(LIB, "packs")
    for root, dirs, files in os.walk(LIB):
        if os.path.abspath(root) == LIB and "packs" in dirs: dirs.remove("packs")
        for f in files:
            if f.lower().endswith(GLB_EXT):
                full = os.path.join(root, f)
                rel = os.path.relpath(full, LIB).replace(os.sep, "/")
                cat[rel] = ("file", full, None, os.path.getmtime(full))
    if os.path.isdir(packs_dir):
        zips = sorted((os.path.getmtime(os.path.join(packs_dir, z)), z) for z in os.listdir(packs_dir) if z.lower().endswith(".zip"))
        for mt, z in zips:                       # oldest first, so later packs overwrite earlier ones
            zp = os.path.join(packs_dir, z)
            try:
                with zipfile.ZipFile(zp) as zf:
                    for info in zf.infolist():
                        if info.is_dir() or not info.filename.lower().endswith(GLB_EXT): continue
                        rel = info.filename.replace("\\", "/").split("/")[-1]      # GLBs sit at the top level of a pack
                        cat[rel] = ("zip", zp, info.filename, mt)
            except Exception:
                pass                              # half-copied or corrupt zip: ignore until it is complete
    _cat["t"] = time.time(); _cat["v"] = cat
    return cat

IMG_EXT = (".jpg", ".jpeg", ".png", ".webp", ".gif", ".bmp")
def find_sketch(stem):
    """Source drawing for a model: input/<stem>.<img> or input/auto/<stem>.<img> (relative path) or None."""
    for sub in ("", "auto"):
        for e in IMG_EXT:
            p = os.path.join(INPUT, sub, stem + e)
            if os.path.isfile(p): return (sub + "/" if sub else "") + stem + e
    return None

def tail_of(stem):
    t = stem.split("__", 1)[1] if "__" in stem else stem
    return re.sub(r"^\d{4}-", "", t)

def brand_of(stem):
    n = tail_of(stem)
    n = n.replace("_", " ").replace("-", " ").strip()
    low = n.lower()
    for b in BRANDS:
        if low.startswith(b.lower().replace("-", " ")):
            return b if b != "VW" else "Volkswagen"
    return (n.split() or ["Other"])[0].capitalize()

def pretty(stem):
    n = tail_of(stem).replace("_", " ")
    return n if any(c.isupper() for c in n) else n.replace("-", " ").title()

class H(http.server.SimpleHTTPRequestHandler):
    def __init__(self, *a, **k):
        super().__init__(*a, directory=HERE, **k)
    def end_headers(self):
        self.send_header("Cache-Control", "no-store")
        super().end_headers()
    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path == "/library.json":
            _cat["t"] = 0
            cat = catalog()
            vehicles = []
            for rel, src in sorted(cat.items()):
                f = rel.split("/")[-1]
                if rel.startswith("lod/") or re.search(r"\.(ultra|high|medium)\.(glb|gltf)$", f.lower()): continue   # levels attach to the base car
                stem = os.path.splitext(f)[0]
                meta = {}
                if src[0] == "file":
                    side = os.path.splitext(src[1])[0] + ".json"
                    if os.path.exists(side):
                        try: meta = json.load(open(side, encoding="utf-8"))
                        except Exception: pass
                ex = glb_extras(src)
                if "name" not in meta and ex.get("title"): meta["name"] = ex["title"]
                if "brand" not in meta and ex.get("brand"): meta["brand"] = ex["brand"]
                tris = ex.get("_tris")
                variants = {"max": {"url": "/lib/" + urllib.parse.quote(rel), "tris": tris}}
                base, ext = os.path.splitext(rel)
                for q in ("ultra", "high", "medium"):
                    for cand in (base + "." + q + ext, "lod/" + q + "/" + rel):    # name.ultra.glb  or  lod/ultra/name.glb
                        if cand in cat:
                            variants[q] = {"url": "/lib/" + urllib.parse.quote(cand), "tris": glb_extras(cat[cand]).get("_tris")}
                            break
                sk = find_sketch(stem)
                vehicles.append({"tris": tris, "variants": variants, "sketch": ("/sketch/" + urllib.parse.quote(sk)) if sk else None,
                                 "id": rel, "file": rel, "url": "/lib/" + urllib.parse.quote(rel),
                                 "name": meta.get("name", pretty(stem)), "brand": meta.get("brand", brand_of(stem)), "sub": meta.get("sub", "")})
            vehicles.sort(key=lambda v: (v["brand"].lower(), v["name"].lower()))
            sig = "%d:%d" % (len(cat), int(max([s_[3] for s_ in cat.values()] or [0])))
            body = json.dumps({"vehicles": vehicles, "sig": sig}).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body); return
        if path.startswith("/sketch/"):
            rel = urllib.parse.unquote(path[8:])
            full = os.path.abspath(os.path.join(INPUT, rel))
            if not full.startswith(INPUT + os.sep) or not os.path.isfile(full) or not full.lower().endswith(IMG_EXT):
                self.send_error(404); return
            data = open(full, "rb").read()
            ctype = "image/png" if full.lower().endswith(".png") else "image/jpeg"
            self.send_response(200); self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
        if path.startswith("/lib/"):
            rel = urllib.parse.unquote(path[5:])
            src = catalog().get(rel)
            if src is None: self.send_error(404); return
            try: data = read_src(src)
            except Exception: self.send_error(404); return
            self.send_response(200)
            self.send_header("Content-Type", "model/gltf-binary" if rel.lower().endswith(".glb") else "model/gltf+json")
            self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
        super().do_GET()
    def log_message(self, *a): pass

if __name__ == "__main__":
    os.makedirs(LIB, exist_ok=True)
    print(f"Library: {LIB}\nViewer:  http://localhost:{PORT}/  (Ctrl+C to stop)")
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()

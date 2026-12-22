"""Serve the vehicle library viewer.  Usage: python serve.py [library_dir] [port]
library_dir defaults to ..\\output (any *.glb in it, recursively, shows up in the selector).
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

def glb_extras(path):
    """asset.extras (brand/title) from a .glb's JSON chunk, cached by mtime."""
    try:
        key = (path, os.path.getmtime(path))
        if key in _cache: return _cache[key]
        ex = {}
        if path.lower().endswith(".glb"):
            with open(path, "rb") as f:
                head = f.read(20)
                if head[:4] == b"glTF" and head[16:20] == b"JSON":
                    n = struct.unpack("<I", head[12:16])[0]
                    j = json.loads(f.read(n))
                    ex = dict(j.get("asset", {}).get("extras", {}) or {})
                    ex["_tris"] = count_tris(j)
        _cache[key] = ex
        return ex
    except Exception:
        return {}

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
            vehicles = []
            for root, dirs, files in os.walk(LIB):
                if os.path.abspath(root) == LIB and "lod" in dirs: dirs.remove("lod")   # lod/<level>/ holds lower-detail copies
                for f in sorted(files):
                    if f.lower().endswith((".glb", ".gltf")):
                        if re.search(r"\.(ultra|high|medium)\.(glb|gltf)$", f.lower()): continue   # detail levels are attached to the base car
                        rel = os.path.relpath(os.path.join(root, f), LIB).replace(os.sep, "/")
                        meta = {}
                        side = os.path.join(root, os.path.splitext(f)[0] + ".json")
                        if os.path.exists(side):
                            try: meta = json.load(open(side, encoding="utf-8"))
                            except Exception: pass
                        ex = glb_extras(os.path.join(root, f))
                        if "name" not in meta and ex.get("title"): meta["name"] = ex["title"]
                        if "brand" not in meta and ex.get("brand"): meta["brand"] = ex["brand"]
                        tris = ex.get("_tris")
                        variants = {"max": {"url": "/lib/" + urllib.parse.quote(rel), "tris": tris}}
                        stem_rel, ext = os.path.splitext(rel)
                        for q in ("ultra", "high", "medium"):
                            for cand in (stem_rel + "." + q + ext, "lod/" + q + "/" + rel):    # name.ultra.glb  or  lod/ultra/name.glb
                                lp = os.path.join(LIB, cand)
                                if os.path.isfile(lp):
                                    variants[q] = {"url": "/lib/" + urllib.parse.quote(cand), "tris": glb_extras(lp).get("_tris")}
                                    break
                        sk = find_sketch(os.path.splitext(f)[0])
                        vehicles.append({"tris": tris, "variants": variants, "sketch": ("/sketch/" + urllib.parse.quote(sk)) if sk else None, "id": rel, "file": rel, "url": "/lib/" + urllib.parse.quote(rel),
                                         "name": meta.get("name", pretty(os.path.splitext(f)[0])),
                                         "brand": meta.get("brand", brand_of(os.path.splitext(f)[0])),
                                         "sub": meta.get("sub", "")})
            vehicles.sort(key=lambda v: (v["brand"].lower(), v["name"].lower()))
            body = json.dumps({"vehicles": vehicles}).encode()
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
            full = os.path.abspath(os.path.join(LIB, rel))
            if not full.startswith(LIB + os.sep) or not os.path.isfile(full):
                self.send_error(404); return
            data = open(full, "rb").read()
            self.send_response(200)
            self.send_header("Content-Type", "model/gltf-binary" if full.lower().endswith(".glb") else "model/gltf+json")
            self.send_header("Content-Length", str(len(data))); self.end_headers(); self.wfile.write(data); return
        super().do_GET()
    def log_message(self, *a): pass

if __name__ == "__main__":
    os.makedirs(LIB, exist_ok=True)
    print(f"Library: {LIB}\nViewer:  http://localhost:{PORT}/  (Ctrl+C to stop)")
    http.server.ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()

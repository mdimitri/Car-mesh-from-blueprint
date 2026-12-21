"""Serve the vehicle library viewer.  Usage: python serve.py [library_dir] [port]
library_dir defaults to ..\\output (any *.glb in it, recursively, shows up in the selector).
Optional sidecar <name>.json next to a glb: {"name": "...", "sub": "..."}"""
import http.server, json, os, sys, urllib.parse

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "output"))
PORT = int(sys.argv[2]) if len(sys.argv) > 2 else 8765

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
            for root, _, files in os.walk(LIB):
                for f in sorted(files):
                    if f.lower().endswith((".glb", ".gltf")):
                        rel = os.path.relpath(os.path.join(root, f), LIB).replace(os.sep, "/")
                        meta = {}
                        side = os.path.join(root, os.path.splitext(f)[0] + ".json")
                        if os.path.exists(side):
                            try: meta = json.load(open(side, encoding="utf-8"))
                            except Exception: pass
                        vehicles.append({"id": rel, "file": rel, "url": "/lib/" + urllib.parse.quote(rel),
                                         "name": meta.get("name", os.path.splitext(f)[0].replace("_", " ")),
                                         "sub": meta.get("sub", "")})
            body = json.dumps({"vehicles": vehicles}).encode()
            self.send_response(200); self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(body))); self.end_headers(); self.wfile.write(body); return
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

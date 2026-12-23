"""attach.py file.glb ..: hangs loose pieces that lie on a door, the hood or the tail lid on that panel, in finished files. Meshes stay as they are; only the tree of nodes changes."""
import json, struct, sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from blueprint2mesh.lod.attach import attach

KIND = {5121: "u1", 5123: "<u2", 5125: "<u4", 5126: "<f4"}


def run(path):
    raw = Path(path).read_bytes(); n = struct.unpack("<I", raw[12:16])[0]; J = json.loads(raw[20:20 + n]); rest = raw[20 + n:]; B = rest[8:]
    def acc(i):
        a = J["accessors"][i]; v = J["bufferViews"][a["bufferView"]]; k = {"SCALAR": 1, "VEC3": 3}[a["type"]]; t = np.dtype(KIND[a["componentType"]]); o = v.get("byteOffset", 0) + a.get("byteOffset", 0); st = v.get("byteStride", t.itemsize * k)
        return np.lib.stride_tricks.as_strided(np.frombuffer(B, t, offset=o, count=(st * (a["count"] - 1)) // t.itemsize + k), (a["count"], k), (st, t.itemsize)).copy()
    N = J["nodes"]; up = {c: i for i, q in enumerate(N) for c in q.get("children", [])}
    if any(k in q for q in N for k in ("rotation", "scale", "matrix")): raise ValueError(f"{path}: nodes are turned or scaled")
    def at(i): return np.array(N[i].get("translation", (0, 0, 0)), float) + (at(up[i]) if i in up else 0)
    parts = []
    for i, q in enumerate(N):
        if "mesh" not in q: continue
        V, F, k = [], [], 0
        for p in J["meshes"][q["mesh"]]["primitives"]: v = acc(p["attributes"]["POSITION"]); f = acc(p["indices"]).reshape(-1, 3).astype(int) if "indices" in p else np.arange(len(v)).reshape(-1, 3); V.append(v); F.append(f + k); k += len(v)
        parts.append((q["name"], np.vstack(V) + at(i), np.vstack(F), N[up[i]].get("name") if i in up else None))
    on = attach(parts, .001); idx = {q.get("name"): i for i, q in enumerate(N)}
    for a, b in on.items():
        i, j = idx[a], idx[b]; w = at(i) - at(j)
        for lst in ([N[up[i]]["children"]] if i in up else [s["nodes"] for s in J["scenes"] if i in s["nodes"]]): lst.remove(i)
        N[i]["translation"] = [round(float(x), 6) for x in w]; N[j].setdefault("children", []).append(i); up[i] = j
    if on:
        for q in N:
            if q.get("children") == []: del q["children"]
        t = json.dumps(J, separators=(",", ":")).encode(); t += b" " * (-len(t) % 4); Path(path).write_bytes(struct.pack("<4sII", b"glTF", 2, 20 + len(t) + len(rest)) + struct.pack("<I4s", len(t), b"JSON") + t + rest)
    return on


if __name__ == "__main__":
    for p in sys.argv[1:]: print(Path(p).name, run(p))

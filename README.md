# Car mesh from blueprint

Turns a multi-view technical drawing into a low-poly, closed, game-ready vehicle (`.glb`).

    pip install -r requirements.txt          # Python 3.10+
    python fit.py --input input --output output [--force]

On Windows `start.bat` installs everything, converts new drawings and opens the viewer.

## How it works
1. **Landmarks.** The lines of the drawing as numbers: outline, windows, doors, arches, lamps, grille, bumpers.
   Taken from `input/<name>.landmarks.json` or `specs/<name>.json` when present (traced, accurate). Otherwise
   `autotrace.py` estimates them from the drawing and writes `output/<name>.landmarks.json`, which can be corrected and
   moved to `input/`. The estimate reads `input/<name>.json`: `{"length_mm": 3490, "nose": "left"}`.
2. **Mesh** (`cage.py`). The body is a side sheet and a centre strip, cut along the landmarks (constrained triangulation)
   and sewn into one closed shell with a flat floor and wheel wells. Doors, hood, hatch and lamps are then cut out as
   closed slabs, and the body is closed again behind each of them. A mesh that is not closed is refused.
3. **Export** (`gltf.py`). +Y up, +Z forward, +X left, metres, origin on the ground at the wheelbase centre.
4. **Check.** `python overlay.py DRAWING LANDMARKS OUT.png` draws the model's edges over the drawing (traced landmarks with `views`).

## Nodes
`body`, `door_FL/FR(/RL/RR)`, `hood`, `hatch` (origin = hinge), `wheel_FL/FR/RL/RR` (origin = wheel centre, axle X; suspension
travel in extras), `mirror_L/R`, `light_head_L/R`, `light_tail_L/R`, `light_turn_FL/FR/RL/RR`, `bumper_front/rear`.
Materials: paint, glass, trim, underbody, bumper, grille, slat, plate, tire, rim, rim_dark, mirror and the lamp lenses. Glass is
opaque: there is no interior.

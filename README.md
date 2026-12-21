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

## Short traces
Most cars use a short trace in `traces/` (centimetres, about 40 numbers, see `traces/README.md`). `measure.py` straightens the
sheet and measures outline, widths, wheels and plan shape; `trace.py` joins both into the full landmark set. Drawings in
`input/auto` are converted when they have a trace.

## Tracing a car in full
Copy the closest file in `specs/` (hatchback: Yugo 45, sedans: Yugo 1100 and Audi 90, wagons: Audi A4 and Volvo 850, side and
top view only: Volvo XC90), replace the numbers and check with `overlay.py`. Optional entries: `lamps` (with `wrap` for a lamp
that runs round the corner), `panels` (dark intakes), `rub_strips`, `handles`, `roof_rail`, `extrusions` (spoilers,
overriders), `hood_vents`, and `image_scale` when the landmarks were read on a resized drawing.

## Nodes
`body`, `door_FL/FR(/RL/RR)`, `hood`, `hatch` or `trunk` (origin = hinge), `wheel_FL/FR/RL/RR` (origin = wheel centre, axle X; suspension
travel in extras), `mirror_L/R`, `cover_*` (clear lamp glass), `cluster_*` (reflector housing), `light_head_L/R`, `light_tail_L/R`, `light_turn_FL/FR/RL/RR`, `bumper_front/rear`.
`asset.extras` holds `brand` and `title`.
Materials: paint, glass, lens, reflector, beacon, paint2, canopy, canvas, wood, trim, underbody, bumper, grille, slat, plate, chrome, tire, rim, rim_dark, mirror and the lamp lenses. Glass is
opaque: there is no interior.

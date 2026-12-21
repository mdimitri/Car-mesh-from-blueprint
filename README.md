# Car mesh from blueprint

Turns a multi-view technical drawing (side + top + front/rear, any layout) into a game-ready, low-poly,
closed vehicle model (`.glb`).

    pip install -r requirements.txt          # Python 3.10+
    python fit.py --input input --output output

Every drawing in `input/` without a matching `.glb` in `output/` is converted. Optional sidecar `<name>.json`
next to the drawing: `{"length_mm": 3490, "nose": "left"}` (length printed on the drawing; `nose` = direction the
car faces in the side view; optional `width_mm`, `height_mm`, `layout` boxes `{"side":[x,y,w,h],...}` to override
view detection). Single file: `python -m blueprint2mesh drawing.jpg --length-mm 3490 -o output`.

## Pipeline
1. `analyze.py` finds the views (connected ink blobs), fills outer contours, removes the ground and dimension lines,
   and measures: roofline, plan half-width, floor height, wheel arches (-> axle positions, wheel radius), roof/body width ratio.
2. `build.py` lofts ~30 adaptive cross-sections (12 verts each) into one closed body with a flat floor and wheel-arch
   cut-outs, then builds wheels, lamps and mirrors as separate closed shells.
3. `export.py` writes glTF 2.0 (Y up, +Z forward, +X left, metres, origin on the ground at the wheelbase centre),
   PBR materials, box-projected UVs, and a `_report.json` (triangle counts, closed/flat-floor checks).

## Scene contract
Nodes: `body` (material `paint`), `body_glass`, `body_underbody`, `wheel_{F,R}{L,R}` (origin = wheel centre, axle along X,
extras: radius, width, steerable, suspension travel), `rim_*` (child of wheel), `light_head_{L,R}`, `light_tail_{L,R}`,
`light_turn_{F,R}{L,R}`, `mirror_{L,R}` (origin = hinge).

## Known limits (v1)
Doors/hood/tailgate are not separate panels yet; the cross-section is a parametric loft (plan width x side profile x
front-view taper), so details visible in one view only are approximate; lamps use default positions; length must be given
(no OCR of dimension text yet).

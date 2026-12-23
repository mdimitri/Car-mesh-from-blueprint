# Recipe: a vehicle from its technical drawing, in four levels of detail

This is the working instruction for every vehicle, present and future. The reference is the Golf VI
(`blueprint2mesh/golf6`), which was accepted level by level. All numbers were measured on it.
Lengths are centimetres on the real vehicle unless stated otherwise.

## 1. What a vehicle has to be, at every level

1. **The drawing decides.** Every outline in the side, front, rear and top view is matched. A detail that is drawn is
   built as geometry, in the shape drawn. Nothing generic is put in its place: a square lamp is square, a lamp that runs
   round the corner runs round the corner, a wheel gets the number and shape of openings that are drawn.
2. **One smooth body.** The body is a continuous curved surface with the creases that are drawn, not a set of flat bands.
   Reflections must run without dents, steps, pinches or facets across hood, roof, doors and corners.
3. **Only faces that can be seen.** Parts are built as closed volumes with their faces outward, and closed is checked. Then the faces
   that can never be seen from outside are left out: door insides, pocket floors, backs of panes. The game draws back faces black, so an
   open door looks the same and the triangles go where they show.
4. **Flat, plain underside.** No detail below the floor line, no triangles spent there.
5. **Separate moving parts with pivots:** doors (front edge), hood (rear edge), tailgate or trunk lid (upper edge), mirrors,
   wheels (hub: spin, steer at the front, suspension travel). Opening limits are in the file.
6. **Two-layer lamps:** a dark or bright cluster underneath, coloured lamp bodies on it, a clear cover on top. Head lamp,
   turn signal, tail lamp, reverse lamp and brake light are separate, each tagged with its role.
   **Never** a cone, funnel or loudspeaker-like insert.
7. **Material-ready:** `paint`, `underbody`, `glass`, `trim`, `lens`, `headlight_lens`, `indicator_lens`,
   `taillight_lens`, `reverse_lens`, `reflector`, `chrome`, `grille`, `slat`, `plate`, `mirror`, `tire`, `rim`, `rim_dark`.
   Paint is only on faces of the outer skin. Gaps and pockets are `underbody`.
8. **Missing views are estimated** from the views that exist and from the same body type, and reported as estimated.

## 2. The four levels

| | MAX | ULTRA | HIGH | MEDIUM |
|---|---|---|---|---|
| Purpose | close-ups, showroom, the car the player drives | the player's car in normal play | cars nearby in traffic | cars further away, many at once |
| **Triangles, whole vehicle** | **50,000** | **20,000** | **10,500** | **5,000** |
| Allowed range | 47,000 to 50,000 | 18,800 to 20,000 | 9,900 to 10,600 | 4,700 to 5,000 |
| Golf VI | 49,700 | 19,738 | 10,518 | 4,972 |
| File | `<name>.glb` | `<name>.ultra.glb` | `<name>.high.glb` | `<name>.medium.glb` |

The targets are the same for every vehicle. A bus or a truck does not get more; its budget is spread differently (section 4).

### What each level shows

| Feature | MAX | ULTRA | HIGH | MEDIUM |
|---|---|---|---|---|
| Outline in all four views | indistinguishable from the drawing | same, corners just visible in close-up | long flat pieces on tight curves | visibly angular, proportions exact |
| Body creases, wheel-arch lips | all, rounded as drawn | all | main shoulder line and arch swelling | main shoulder line only as shading |
| Door mouldings, sill steps | yes | yes | sill only | sill only |
| Panel gaps (doors, hood, tailgate) | thin even dark line, about 0.4 | thin even dark line | thin line, may vary a little | present, may vary in width |
| Lamps | sunk in a pocket: cover, lamp bodies, reflector, cluster | the same parts | plates on the skin: cluster, lamp bodies, cover | same plates, half the corners |
| Lamp outline | smooth curve | 16 to 24 corners | 10 to 14 corners | 6 to 8 corners |
| Grille | real opening with separate slats | the same | dark plate with the main chrome bar | dark plate with the bar |
| Windows | pane sunk behind a black seal | the same | pane on the skin, no seal | pane on the skin, no seal |
| Badge | modelled emblem | modelled emblem | plain disc | plain disc |
| Door handles | handle and recess | handle and recess | handle | handle |
| Mirrors | rounded housing, glass, foot | the same, coarser | faceted housing, glass, foot | the same, coarser |
| Wheels | 44-sided, modelled spokes and rim depth, bolts | 24-sided tyre, modelled spokes | 16-sided, openings as dark shapes on a disc | same as HIGH |
| Aerial, small trims | yes | yes | no | no |

**A level only ever loses detail, never moves it.** All four share part names, pivots, materials and proportions, so
switching between them must not make the vehicle jump.

### How exact each level is (painted skin, measured on the Golf VI)

| | MAX | ULTRA | HIGH | MEDIUM |
|---|---|---|---|---|
| Average distance from the true surface | 0.05 | 0.09 | 0.22 | 0.47 |
| 95 % of the skin is closer than | 0.1 | 0.2 | 1.4 | 1.6 |
| Typical edge length on the skin | 4 | 6 | 8 | 17 |
| Outline against the drawing, limit | 1.0 | 1.2 | 2.0 | 3.0 |

## 3. Where the triangles go on a passenger car

| Group | MAX | ULTRA | HIGH | MEDIUM |
|---|---|---|---|---|
| Body shell | 16,300 | 6,400 | 4,200 | 1,150 |
| Hood | 800 | 400 | 400 | 120 |
| Tailgate or trunk lid | 2,400 | 950 | 750 | 220 |
| Doors, all | 6,400 | 2,450 | 1,600 | 740 |
| Panes | 1,450 | 750 | 450 | 340 |
| Window seals | 2,100 | 1,150 | none | none |
| Head lamps with turn signals | 1,900 | 800 | 340 | 160 |
| Tail lamps and reflectors | 2,150 | 850 | 600 | 360 |
| Grille and lower openings | 900 | 550 | 180 | 170 |
| Badges and plates | 1,000 | 600 | 120 | 100 |
| Mirrors | 1,650 | 450 | 280 | 160 |
| Handles, pillars, cowl, spoiler, aerial | 1,600 | 750 | 420 | 300 |
| Wheels, all four | 11,000 | 3,650 | 1,130 | 1,130 |

HIGH is MEDIUM with 3 times the body-panel and 2 times the lamp triangles.

**Spending rules.** Triangles follow curvature: tight corners, arch lips, lamp surrounds and pillars first; doors, roof and
hood centre last. If the total is over, take from hidden faces first, then flat areas, then wheels, and from lamps and outline last.
If it is under, give to the outline first, then to wheel arches and lamps.

## 4. Other body types

- **Two doors, pick-up, convertible, van:** the budget of missing parts goes to the body shell.
- **Vans and buses:** nearly flat sides need few triangles; spend on the window surrounds, the corner radii and the front.
- **Upright off-roaders:** real edges are sharp. Keep small radii (1 to 3), do not melt them into a soft shape.
- **Old cars with separate bumpers, round lamps, drawn mudguards:** bumpers are their own closed part standing off the body; round
  lamps are flat or slightly domed discs in a chrome ring; separate mudguards keep the groove to the body.
- **Trucks:** cab as a car body, then chassis, tank, box, crane as their own closed parts. Extra axles share the wheel
  budget: with six wheels every wheel gets two thirds of a car's wheel.
- **Folding tops and open beds** are built as drawn, with inner walls and a floor.

## 5. Method

1. **Measure the sheet.** Turn each view nose-left, scale by the real length, read the roof line, nose and tail profiles, half width by
   height and by length, wheel centres and radii. Check that front, rear and top view agree on width and height.
2. **Trace** what a program cannot tell apart: windows, shut lines, lamps in the side view *and* the end view, grilles, creases, plates (`TRACES.md`).
   The general program for all vehicles is `blueprint2mesh/lod/`; the Golf VI has its own in `blueprint2mesh/golf6/`.
3. **True surface.** One smooth function gives the distance to the skin anywhere: the plan outline, moved inward by the
   height profiles of side, nose and tail; cut from above by hood, windscreen and roof with their crown; blended with the
   radius drawn at each edge; arches and creases added. There must be no jump in it anywhere: a jump shows as a pinch in the paint.
4. **Solid and cuts.** Turn it into a closed solid, then cut lamps, panes, doors, hood, lid and grilles with their drawn outlines, pulled
   through the view in which they were drawn. The parts are the pieces cut out, so they always fit.
5. **MAX first.** Reduce to budget, then add vertices where the shading would leave the true surface. Shading normals come from the true surface, not from the triangles.
6. **ULTRA** is the same solid with coarser outlines and a stronger reduction.
7. **HIGH and MEDIUM** are cut again without pockets: lamps, panes and grilles become plates lying over the skin, one above the other
   with 0.5 or more between layers, because sunken parts reduced this far tear their edges.
   Several reductions are tried per part and the one closest to the full part is kept.
8. **Checks and looking,** section 6, then the next vehicle.

## 6. Checks

### By program, each level, all must pass
- triangle total inside the allowed range
- every part closed and facing outward before the hidden faces are taken out
- centre of the front and rear view on the mirror axis (`tools/axis.py`): a dimension line beside the car shifts it
- same part names and pivots as MAX (seals, aerial and badge bases may be missing in HIGH and MEDIUM)
- outline in side, front, rear and top view within the limit of section 2
- wheels stand on the ground, are round and centred in their arches, and do not touch the body
- left and right are mirror images

### By eye, on renders next to the drawing, every vehicle
Look at the side, front, rear and top laid over the drawing, then at three-quarter views from the front and from behind. Ask:
1. Would somebody name the car from the render alone? If not, what is missing?
2. **Face:** lamp outline, size, slant and distance from the grille; grille height; bumper openings.
3. **Lamps from the side:** how far they run back, where the tip ends.
4. **Tail:** lamp outline (does it run up the rear pillar? then it is traced to its top, and the lid is cut beside it), lid shut line, bumper edge, plate position, rear window corners.
5. **Glass:** pillar thickness, window line, corner radii, windscreen slope.
6. **Hood and roof:** slope, crown, where the hood ends, sharpness of its edges.
7. **Stance:** wheel size, gap in the arch, overhangs, ground clearance.
8. **Surface:** dents, pinches, dark triangles, jagged gaps, skin poking through glass or lamps, floating parts.

### Rounds
- Round 1 builds MAX and lists the faults, worst first. Every later round fixes the listed causes, in the trace or in the
  surface, then looks again. Never patch a single triangle.
- Stop when nothing from the list is visible at normal viewing distance, or after **5 rounds**. What is still open is written down.
- Only when MAX is right are ULTRA, HIGH and MEDIUM built and looked at, side by side with MAX.
- A fault seen on two vehicles is fixed in the program, not in the trace, and the vehicles already done are rebuilt.

### Step by step, one vehicle at a time

Square-on renders of all four views are laid under the lines of the drawing at 4 px per cm. Up to four rounds, and what a round corrects is decided only from the last render. Every round adds a column to the mosaic of the vehicle (drawing, start, round 1 ...), headed with the vehicle, the level and its polygons. The lower levels are built from the final trace and looked at too.

Before the first round, enlarge every view of the drawing and list every line in it; each needs a place in the model or a reason why not. Lines that were missed on the first car:

- Bonnet: the profile up to the windscreen without the wipers, recessed centre, air grille.
- Side: fold lines along the panels, gutter, triangle at the mirror, repeater.
- Rear: the true edge of the lid (it often follows the lamps), recess round the plate, separate lamp cells, letters, wiper, aerial.
- From behind and in front: body tapering in below the bumpers, arch covers, spoiler, indicators in the bumper.
- A two-tone body, white walls, rings and trim where the drawing shades them.

For every closed band, also decide its material. A line drawing does not shade it, but a band along the doors, its continuation on both bumpers and a lower edge that runs along the sills and under both bumpers are dark plastic (`trim`), not lines on the paint. Body colour or chrome only where the drawing or the real vehicle says so.

## 7. Known traps

- The body width in an end view often includes flares and mirrors: take it from the top view.
- Dark flares, sills, spoilers and badges are easily missed: look for grey areas in the drawing.
- In the lower levels the outline of a lid or a window can lose a corner and open a wide black gap: look at the tail at an angle.

- Lamps traced by habit as a box at bumper height: many hatchbacks and vans carry them up the rear pillar. Run `tools/lamps.py` for front and
  rear and look at every outline over the drawing before building.
- A front or rear view measured off centre: lamps, grille and widths all move sideways. `tools/axis.py` finds it, `cx` corrects it.
- Gaps in the outline of the top view: the corners cave in. The gaps are filled with the usual plan shape; look at the corners from above.
- A thin part that vanishes when simplified: take it as it is.
- Skin showing through a pane or lamp at HIGH and MEDIUM: raise the plate, do not add triangles.
- A dark triangle in the paint: a skin face counted as a gap; correct the paint rule.
- Jagged line beside a gap: a sliver of skin between two cuts; let the cuts overlap.
- A pinch across the fender: a jump in the surface function.
- A narrow moulding kept at a low level turns into teeth: leave it out completely.
- Wobbling doors at HIGH: too few triangles for mouldings. Use the simple surface.
- The width in the front view includes mirrors; the roof line includes aerials and roof racks. Take them out before measuring.
- **Corner lamps.** Check how much of each drawn lamp the finished model fills (85 % or more), and that it does not run past its drawn outer edge. The outer edge may move only when the lamp really sits on the corner.
- **Upright tails.** On vans and off-roaders with a steep tail the tailgate's upper shut line lies at one height, under the roof edge. A bowed line seen from above dips over the rear window.
- **Windscreen top.** The pane ends where the roof line bends. A pane traced past the bend gives a dark band on the roof.
- **Spare wheel.** Its sideways position is signed in the rear view. Check it against the rear drawing, not by habit.
- **Height scale.** Overlay the roof before anything else: a side frame that misses the roof leaves the roof open and shifts every height.
- **Level bonnet.** The front shut line must lie on the nose, clearly below the bonnet. When it is set at the height of a nearly level bonnet it skims the surface and tears holes in the panel (`HL` sets the line). A bonnet or lid in more than one piece, without a pane or lamp that splits it, is torn.
- **Openings in a panel.** A grille or dark field that lies in the bonnet or lid needs its dark floor just like one in the body. Look straight at every opening: it must be closed behind.
- **Sunken bumper.** Where the body bulges past the bumper, the bumper disappears in the middle or gets thin. Measure how much of it is hidden (at most 12 %) and move it outwards by 2 to 4 cm.
- **Base of the windscreen.** The pane starts at the rear edge of the bonnet. A body-coloured crescent between the two means that the traced lower edge is too high.
- **Missing end view.** Without a rear view the plan from above can pinch the tail. Take the width from the front view and compare the corners with a similar car.
- **Load bed.** Keep the wheel boxes, otherwise the tops of the tyres show through the bed.
- **Open cars.** Behind the windscreen only its pillars and header remain; no body may be left between them.
- **Louvres.** They stand 0.5 cm proud of the skin and follow its slope; at the same height as the skin they vanish.
- **One grille or two.** A badge in the middle of a grille does not split it. Look at the frame line in the front view.
- **Pieces on moving panels.** Plate, badges, rear wiper, spoiler and handles must move with the door, bonnet or tailgate they lie on. The builder hangs them there by itself (`lod/attach.py`); `tools/attach.py` does the same for finished files.
- **Plastic bumper with lamps in it.** When fog lamps or an intake disappear at ULTRA, the bumper has too few triangles: the pocket was reduced away.

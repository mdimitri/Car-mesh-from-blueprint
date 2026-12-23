# Short traces

`traces.json` has one line per drawing, named like the drawing. All lengths are centimetres: x from the nose, z above the ground, v from the centre line.
The program measures the outline, widths, wheels and plan shape from the drawing; the trace adds what a program cannot tell apart.

| key | meaning |
|---|---|
| `L`, `nose`, `swap`, `box` | real length, nose left/right, front/rear swapped, view boxes `[x, y, w, h]` in pixels of the 1024-wide sheet |
| `wh`, `r`, `gd`, `kf`, `cx`, `fb` | corrections: wheels `[x, radius]`, tyre radius, ground line, scale and centre of the end views |
| `rot` | views of a crooked scan to turn level before measuring, `[[x, y, w, h, degrees clockwise], ...]` in sheet pixels |
| `vt` | top view drawn upright: `[x, y, w, h]` in sheet pixels, nose up; a fifth value 1 means nose down |
| `E`, `C` | where the side turns into hood, glass and roof (hood front, cowl, roof front, roof rear, glass base on sedans, tail top); x of the same points on the centre line |
| `top`, `nz`, `tz`, `w`, `p`, `W` | corrections of roof line, nose, tail, half width by height, half width by length, full width |
| `g`, `d`, `dn` | side windows; door edges (x at the belt, x at the sill); door names |
| `H`, `T`, `FG`, `R`, `RT`, `RR` | head, turn, fog, tail, rear turn and reverse lamps: `[v, z, radius]`, `[v0, v1, z0, z1]`, or `[v, v, z0, z1, z0, z1, x0, x1]` when it runs round the corner |
| `Hp`, `Rp` | outline of the head and tail lamp as drawn in the front and rear view, `[[v, z], ...]` |
| `Hs`, `Rs`, `Ts`, `Fs` | outline of the head, tail, turn and fog lamp as drawn in the **side view**, `[[x, z], ...]`; the lamp then runs round the corner exactly as drawn |
| `Tp`, `Fp` | outline of the turn lamp, and list of outlines of the fog lamps, in the front view |
| `eh` | 1 = the side edge `E` is exact; it is not lifted over a lamp that reaches up to the hood edge in the side view |
| `H2` | outlines of further head lamps beside the main one, front view, `[[[v, z], ...], ..]` |
| `HL` | shut line of the hood in the front view: `[z of the front edge, [[v, z], ...]]`, from the lamp up to the windscreen |
| `TL` | lower corner of the tailgate: `[v under the lamp, v at the lower edge, z under the lamp]` |
| `Hr`, `Rr` | round lamps drawn inside it, `[v, z, radius]`, with `"t"` for a turn signal; without them the reflectors take the shape of the glass |
| `asd` | 1 = lamps that run round the corner end exactly where the side view draws them, without the automatic reach |
| `soft`, `sm`, `chk` | folding top; even roof curve; ignore frames and aerials above the roof |
| `ht`, `rt`, `rr` | the turn or reverse cell inside a lamp: `["outer", v]` (`["outer", v, 1]` = exactly there, also near the corner), `["above", z]`, `["below", z]`, `["inner", v]` = the part towards the centre line |
| `rb` | pale band across a tail lamp, `[z0, z1]` |
| `gr` | windows in the slope of the roof, outlines in the side view |
| `Go`, `Ro` | openings in the nose and tail as drawn: `p` outline `[[v, z], ...]` (half, from the centre line), `s` slats such as `h4` or `v7`, `m` material |
| `lip` | how far (cm) the rear edge of the boot lid may stand out over the tail below it; also keeps the front edge of the hood from standing out over the nose |
| `pt`, `mo`, `noE` | tolerance of the plan outline, roundness of the mirrors (below .2: a square-cut box), keep the hood edge as traced |
| `G`, `Gs`, `P`, `PR`, `BF`, `BR` | grille, slats, dark openings front and rear, bumpers |
| `ws`, `rg`, `hh`, `ld`, `lz`, `lid`, `bed` | windscreen, rear glass, hood width, lid width and lower edge, no lid, pick-up bed `[wall, depth]` |
| `rs`, `rl`, `mi`, `hd`, `rp`, `sp`, `pf`, `pr` | rub strip, roof rail, mirror, handles, side repeater, spoiler, plates |
| `BF[3]`, `BR[3]` | fourth value of a bumper: centimetres it stands further out than drawn; the plate follows. A fifth value moves its sides outward |
| `rs2` | a second strip or dark sill, written like `rs` |
| `mz` | height at which the mirror arm meets the body |
| `wt`, `raw` | the half widths `w` count up to this height (otherwise only to 5 cm below the roof edge), for roofs with slanted edges; 1 = widths by height keep hard bends |
| `noT` | 1 = keep the traced numbers exactly, without the small automatic corrections to roof, hood, windows and bumpers |
| `tu`: `lod` | `hi` = MAX and ULTRA, `high` = down to HIGH, `low` = MEDIUM only (a plain copy with few sides) |
| `tu`, `bx`, `ex`, `FL`, `RL` | extra tubes, boxes, profiles, raised lines on nose and tail |
| `f`, `s`, `ar`, `k`, `ri`, `tw`, `col` | floor, sill, wheel arches, spokes, rim, tyre width, paint |
| `bd` | side-view bands standing on the body, `{p: outline, o: thickness, m: material}`: dark wheel-arch flares and sills |
| `ph`, `pw`, `spm` | plate height, plate half width, material of the roof spoiler |
| `fo` | folds pressed into the side, `{l: path in the side view, d: depth, w: width of the step, h: height over which it fades, t: length over which it runs out at the rear end}` |
| `dv` | shallow recesses with soft edges, `{v: "top" or "rear", b: [from, to, half width], d: depth, e: edge}` in the hood or the tail; the half width may be `[at from, at to]` or a curve `[[x, v], ..]` (bonnet folds); `lod` `max` keeps a fine one out of the lower levels, `hi` keeps it to MAX and ULTRA |
| `tp` | lower body drawing in towards an end, `[x where it starts, x where it is complete, [[z, inset], ...]]` |
| `lp`, `lb`, `lx` | edge of the tail lid in the rear view as traced `[[v, z], ...]`; square lid `[half width, z0, z1]`; x of its upper edge, or that edge as a curve in the top view `[[x, v], ...]` from the centre outwards |
| `lines` | thin parts lying on the skin: path `l` in view `v`, width `w`, thickness `o`, material `m`, panel `on`, `lod` `hi` or `lo` |
| `tt` | second paint colour inside these outlines, view `v` and polygon `p` (with `v="front"` and `x=[from, to]` also for the tail), or another material `m` such as `soft` |
| `ap`, `wp`, `wx`, `bl`, `rc` | arch outline that is not round (by number); windscreen post half width; windscreen widths exactly as traced; indicators in the front bumper `[v0, v1, z0, z1]`; inner upper cell of the tail lamp `[v, z]` |
| `cp`, `er`, `lim`, `lamr`, `lame`, `crn`, `rsl`, `bw`, `wh_w` | roof crown exponent; side edge straight between its points; how far the drawn centre line may leave the traced one; stiffness of centre and edge line; rounding of its bends; rear window frame width; how far a chrome bumper reaches round; white wall radius |
| `hp`, `hr`, `hs` | hood that wraps round the wings: outline in the front view, rear edge in the top view `[[x, v], ...]`, parts taken off in the side view; `hrl` = plainer rear edge for MEDIUM only |
| `fla` | flared arches round the `ap` outlines: `[how far out, flat up to, gone at]` |
| `cut` | side-view outlines removed from the body, for a nose or tail that ends higher than the sills |
- `fl` (cm): when `cut` raises the floor in steps, faces that look down and lie below this height are kept as floor; set `scz` just above the highest step so the dark screens behind the wheels keep their full length.
| `scz` | height at which the dark screens inside the arches start, when the sills are cut higher than the flat floor |
| `pF`, `pR`, `bcF`, `bcR` | bumper paths from the top view `[[v, x], ...]`; caps and strips on the bumper `[v0, v1, z0, z1, material]` |
| `fr`, `fm` | window frames: width and height of the raised bead in cm (2.4, .85), material |
| `pp`, `cpf` | half plan outline traced from the top view; softer roof crown at the front `[exponent, from x, to x]` |
| `gc` | window round the rear corner: outline in the side view, outline in the rear view |
| `do` | door outlines as traced, by name; `hd` = `[]` leaves the standard handles out |
| `wh_seg` | corners of the tyres at MEDIUM (12 when the vehicle has four axles or more) |
| `med_total` | triangles aimed at for MEDIUM (4900 when left out), for vehicles with many loose parts |
| `ma`, `wh_s` | mirror on a rod, points of the rod; slots in the hub cap `[count, inner, outer radius as share of the rim, half angle]`, a fifth value turns them by so many degrees; or `{n: count, p: nine points of the first opening}` as shares of the rim radius (x to the rear, y up) for swirl spokes, together with `k` 5 |
| `wh_e` | star in a ring on the hub cap, outer radius (MAX and ULTRA) |
| `cup` | hollows behind the door handles, `[[x0, x1, z0, z1], ..]` in the side view (MAX and ULTRA) |
| `nl`, `tl` | nose and tail below the bumper in the side view, `[[x, z], ..]` from the floor upwards |
| `wd` | how deep the body is hollow behind the window panes in cm (2.2); 5 where a window lies in a second colour (`tt`) and that colour shows through the pane |
| `wr` | corner radius of windscreen and rear window, `[front, rear]`; the traced windscreen is then used exactly as drawn |
| `nocowl` | 1 = no dark strip between hood and windscreen |
| `em` | points of the roof edge between its front and rear end, `[[x, z], ..]` in the side view |
| `lines`: `z0` | lowest height for a strip drawn in the top view |
| `wc` | lower edge of the windscreen as drawn from above, `[[x, v], ..]` from the centre line outwards |
| `wb` | lower edge of the rear window as drawn from above, written like `wc` |
| `wh_b` | hub standing out of the wheel: `hub` outline `[[radius, distance from the middle of the tyre], ..]`, `nuts` `[count, circle, radius, from, to]` |
| `wh_d` | double spokes, each with a slot down its middle: `[half slot width, slot from, slot to]` as shares of the rim radius; the first spoke points up |
| `so` | flat-sided pieces standing on their own (load bed, mudguards, square bumper, lamps in them): name `n`, material `m`, and the outlines they fill, `side` (with `y` range), `front`, `top`, `box` `[x0, x1, v0, v1, z0, z1]`; `rev` turns an outline round axis `ax` at `at`; `hull` wraps blocks, `add` and `no` join and cut blocks, `skin` ends the piece this far outside the body; `lod` `hi` (MAX, ULTRA), `high` (down to HIGH), `lo` (HIGH and MEDIUM), `low` (MEDIUM only); `nt` most triangles of one half per level, `{max, ultra, high, medium}`, for a piece that is glass or trim wrapped on the skin |
| `so` with `wing` | mudguard standing free of the body: `side` outline, `plan` `[[x, v], ..]`, `wide` `[[z, v], ..]`, `inner` `[[x, v], ..]`, `k` roundness of the outer edge, `rise` `[v0, v1, cm]` climbing towards the body; `nt` triangles of one half per level |
| `pit` | open cockpit of a roadster: `[{top: outline [[x, v], ..] reaching to v -4, z: height of its floor, m: material}, ..]`, hollowed out from above (`nows` 1 and no `g`, `ws`, `rg`; windscreen, seats and folded top are `so` pieces, see tx026.py) |
| `so` with `pts` | the body wrapped round loose points `[[x, v, z], ..]`; joined with `add` it follows curves, such as a bowed windscreen and its frame |
| `so`: `one` | `'L'` or `'R'`: a piece (with `mid=0`) that stands on one side of the car only but follows its skin, such as a number plate beside the grille |
| `so`: `at_v`, `low` | a piece drawn round its own centre and set this far to the car's left (minus: right), such as a spare wheel; corners of a `rev` piece at HIGH and MEDIUM |
| `hpk` | 1 = the head lamp keeps its end outline `Hp` exactly (hollows between round cells stay); draw the outer cell out to v 99 |
| `ct` | 1 = the centre line follows the traced end lines `nl`, `nz`, `top`, `tz`, `tl` themselves; for noses and tails with a step in them |
| `dv` with `wing`, `sh` | wings lying lower than the hood, outside the line `[[x, v], ..]`; back door hinged at the side (1 = the car's left, -1 = right) |
| `twin` | half gap in cm. Two tail doors (`hatch_L`, `hatch_R`), parted on the centre line, each hinged at its outer side. The rear glass is kept clear of the centre by this much. |
| `twv` | `[to, edge]`: tail doors of unequal width (with `twin`). The parting line moves to `to` cm, plus is the car's left; from `edge` cm outwards nothing moves. |
| `ts` | 1 = the outline from above slides inwards with height. Use it for vans and other upright bodies whose sides lean in, otherwise the rear corners bulge at the top. `lame`: how strongly the long roof edge is evened out (1500 by default, 60 keeps the traced points). |
| `ks`, `xm` | side view shot in perspective: factor on the pixels per cm that follow from the drawn length, so that heights fit, and `[[drawn x, true x], ...]` that puts nose, axles and tail where the written dimensions want them |
| `tr` as a pair, `dual` | track of the front and of the rear wheels when they differ; `dual: 1` on a vehicle with two axles gives the rear axle twin tyres (`tr` is then the middle of the outer tyre) |
| `ds` | fields pressed into the side panels: `{b: [x0, x1, z0, z1], d: depth, e: width of the sloping edge}` (MAX, ULTRA, HIGH) |
| `kv` | an end view or the top view drawn at another scale than the side view: `{front: 1.026}` |
| `mx` | mirror depth in x: [before, behind] its centre |
| `kx` | an end view drawn wider or narrower than it is high: `{front: factor}` brings it to the true width |
| `zm` | end views whose heights differ from the side view: `{front: [[drawn z, true z], ...]}` stretches them piece by piece |
| `gr` with `{t:[x0,x1,v0,v1]}`, `bd` with `whole`, `tu` with `e` | roof window drawn from above; gutter in one piece over the doors; tube with rounded ends |

## Trucks
`cab` = x where the cab ends: the shell stops there and the rest is put together from the blocks in `K`. Extra axles come from `wh`; `dual` marks twin tyres, `tv` is the
half width over the wheels. `kp` (pixels per cm) and `vc` (centre of the end views) fix the scale of a sheet by hand. A block has a name `n`, a material `m` and one shape:

| shape | meaning |
|---|---|
| `s` + `v` | outline in the side view `[x, z]`, pulled from v0 to v1 (both sides when v0 > 0, unless `one`) |
| `c` + `x` | half outline in the front view `[v, z]`, pulled along one or more `[x0, x1]`; `e` scales the ends, `c2` is another outline at the far end |
| `b` | boxes `[x0, x1, v0, v1, z0, z1]` |
| `a`, `b`, `p` | turned body between two points `[x, v, z]` with profile `[position 0..1, radius]` |
| `fe` + `v` | mudguard `[x, z, radius, thickness, from angle, to angle, steps]` |
| `sh` + `v`, `sr` + `x` | roller shutter on the side or the tail |
| `at` + `cells` | two-layer lamp `[x, v0, v1, z0, z1]`, cells `head`, `turn`, `tail`, `rev`; `d` = -1 faces forward |

## Extra data in the GLB
Every moving part has its pivot on its hinge or axle and `extras` with `hinge_axis` and the opening limit `open_angle` in degrees (wheels: `spin_axis`, `steer_axis`, `suspension_travel` in metres). Plates are separate nodes with the pivot in the
centre of the plate, `extras` with width and height, and texture coordinates that fill the plate from 0 to 1. Lamp nodes carry their role (head, fog, turn, tail),
the end of the car and the direction in which they shine.

# Short traces

`traces.json` has one line per drawing, named like the drawing. All lengths are centimetres: x from the nose, z above the ground, v from the centre line.
The program measures the outline, widths, wheels and plan shape from the drawing; the trace adds what a program cannot tell apart.

| key | meaning |
|---|---|
| `L`, `nose`, `swap`, `box` | real length, nose left/right, front/rear swapped, view boxes `[x, y, w, h]` in pixels of the 1024-wide sheet |
| `wh`, `r`, `gd`, `kf`, `cx`, `fb` | corrections: wheels `[x, radius]`, tyre radius, ground line, scale and centre of the end views |
| `vt` | top view drawn upright: `[x, y, w, h]` in sheet pixels, nose up; a fifth value 1 means nose down |
| `E`, `C` | where the side turns into hood, glass and roof (hood front, cowl, roof front, roof rear, glass base on sedans, tail top); x of the same points on the centre line |
| `top`, `nz`, `tz`, `w`, `p`, `W` | corrections of roof line, nose, tail, half width by height, half width by length, full width |
| `g`, `d`, `dn` | side windows; door edges (x at the belt, x at the sill); door names |
| `H`, `T`, `FG`, `R`, `RT`, `RR` | head, turn, fog, tail, rear turn and reverse lamps: `[v, z, radius]`, `[v0, v1, z0, z1]`, or `[v, v, z0, z1, z0, z1, x0, x1]` when it runs round the corner |
| `Hp`, `Rp` | outline of the head and tail lamp as drawn in the front and rear view, `[[v, z], ...]` |
| `Hs`, `Rs`, `Ts`, `Fs` | outline of the head, tail, turn and fog lamp as drawn in the **side view**, `[[x, z], ...]`; the lamp then runs round the corner exactly as drawn |
| `Tp`, `Fp` | outline of the turn lamp, and list of outlines of the fog lamps, in the front view |
| `HL` | shut line of the hood in the front view: `[z of the front edge, [[v, z], ...]]`, from the lamp up to the windscreen |
| `TL` | lower corner of the tailgate: `[v under the lamp, v at the lower edge, z under the lamp]` |
| `Hr`, `Rr` | round lamps drawn inside it, `[v, z, radius]`, with `"t"` for a turn signal; without them the reflectors take the shape of the glass |
| `soft`, `sm`, `chk` | folding top; even roof curve; ignore frames and aerials above the roof |
| `ht`, `rt`, `rr` | the turn or reverse cell inside a lamp: `["outer", v]`, `["above", z]`, `["below", z]` |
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
| `noT` | 1 = keep the traced numbers exactly, without the small automatic corrections to roof, hood, windows and bumpers |
| `tu`, `bx`, `ex`, `FL`, `RL` | extra tubes, boxes, profiles, raised lines on nose and tail |
| `f`, `s`, `ar`, `k`, `ri`, `tw`, `col` | floor, sill, wheel arches, spokes, rim, tyre width, paint |
| `bd` | side-view bands standing on the body, `{p: outline, o: thickness, m: material}`: dark wheel-arch flares and sills |
| `ph`, `pw`, `spm` | plate height, plate half width, material of the roof spoiler |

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

Golf VI, built a second way: a smooth surface from the curves of the drawing (`surf.py`), turned into a solid (`mk.py`),
then lamps, glass, doors, hood and hatch are cut out of it in their drawn outlines (`car.py`).
Mirrors and wheels are in `bits.py`, shading normals in `nrm.py`, triangle reduction in `red.py`.

Four levels of detail, same part names and pivots, every part closed:

| level | triangles | what changes |
|---|---|---|
| `max` | 49,700 | everything |
| `ultra` | 19,738 | same parts, fewer triangles |
| `high` | 10,518 | as medium, with 3 times the body panel and 2 times the lamp triangles |
| `medium` | 4,972 | grilles and lamps are plates on the skin; no window seals, grille slats, antenna, door mouldings; plain badges and wheels |

    pip install numpy scipy shapely scikit-image manifold3d pymeshlab triangle
    python blueprint2mesh/golf6/car.py max      # or ultra, high, medium; writes golf6_<level>.glb to the current folder

The viewer switches between `<name>.glb` (max), `<name>.ultra.glb`, `<name>.high.glb` and `<name>.medium.glb`.

Golf VI as a test of a second way to build a car: a smooth surface from the curves of the drawing (`surf.py`),
turned into a solid (`mk.py`), then lamps, glass, doors, hood and hatch are cut out of it in their drawn outlines (`car.py`).
Mirrors and wheels are in `bits.py`, shading normals in `nrm.py`. Writes `golf6.glb` to the current folder.

    pip install numpy scipy shapely scikit-image manifold3d
    python blueprint2mesh/golf6/car.py

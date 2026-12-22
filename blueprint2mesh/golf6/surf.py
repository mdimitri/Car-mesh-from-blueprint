"""Smooth body surface of the Golf VI from the lines of its drawing. cm; x back from the nose, y half width, z up."""
import numpy as np
from scipy.interpolate import PchipInterpolator, CubicSpline, RegularGridInterpolator
from scipy.ndimage import gaussian_filter1d
import shapely
from shapely.geometry import Polygon
def cur(p, ext=True):
    p = np.array(p, float); f = PchipInterpolator(p[:, 0], p[:, 1]); lo, hi = p[0, 0], p[-1, 0]; a, b = f(lo, 1), f(hi, 1)
    def g(x):
        x = np.asarray(x, float); c = np.clip(x, lo, hi); return f(c) + (a * np.minimum(x - lo, 0) + b * np.maximum(x - hi, 0) if ext else 0)
    return g
def lin(p, s):                                                     # broken line with corners softened over about s cm
    p = np.array(p, float); X = np.arange(p[0, 0] - 20, p[-1, 0] + 20, .1); Y = np.interp(X, p[:, 0], p[:, 1]); a = (p[1, 1] - p[0, 1]) / (p[1, 0] - p[0, 0]); b = (p[-1, 1] - p[-2, 1]) / (p[-1, 0] - p[-2, 0])
    Y += a * np.minimum(X - p[0, 0], 0) + b * np.maximum(X - p[-1, 0], 0); Y = gaussian_filter1d(Y, s / .2, mode='nearest'); return lambda x: np.interp(x, X, Y)
def step(x, a, b): t = np.clip((x - a) / (b - a), 0, 1); return t * t * (3 - 2 * t)
def smax(a, b, k): h = np.maximum(k - np.abs(a - b), 0) / k; return np.maximum(a, b) + h * h * k / 4
def smin(a, b, k): return -smax(-a, -b, k)

# ---- plan outline at bumper height (top view)
fr = [(0,0),(.2,10),(.8,20),(1.9,30),(4,40),(8.2,50),(15,60),(24.3,70),(31,75),(40,80),(51,84.6),(62,86),(85,87),(110,87),(150,86.7),(200,86.7),(250,86.3),(300,85.6),(335,85.3),(360,85),(375,84),(386,80.5),(395,75),(402,68),(408,58),(412,46),(414.6,32),(416,16),(416.5,0)]
q = np.array(fr, float); t = np.r_[0, np.cumsum(np.hypot(*np.diff(q, axis=0).T))]; full = np.vstack([q, q[-2:0:-1] * [1, -1]]); full = np.vstack([full, full[:1]]); tt = np.r_[0, np.cumsum(np.hypot(*np.diff(full, axis=0).T))]
cs = PchipInterpolator(tt, full); cs2 = CubicSpline(tt, full, bc_type='periodic'); plan = Polygon(.35 * cs(np.linspace(0, tt[-1], 1500)) + .65 * cs2(np.linspace(0, tt[-1], 1500)))
gx, gy = np.arange(-12, 432, 1.), np.arange(0, 104, 1.); G = np.stack(np.meshgrid(gx, gy, indexing='ij'), -1); pts = shapely.points(G.reshape(-1, 2))
D = shapely.distance(pts, plan.exterior) * np.where(shapely.contains(plan, pts), -1, 1); P0 = RegularGridInterpolator((gx, gy), D.reshape(G.shape[:2]), bounds_error=False, fill_value=None)

crease = lin([(0,78.5),(105,78.5),(130,80.6),(200,86.3),(262,89.6),(335,92.4),(421,93)], 6)
S_low  = lin([(14,8),(17.5,5.5),(20,3.2),(26,2.4),(28,1.5),(31,1.2),(101,1.2)], .9)      # sill, door, up to the crease
S_up   = lin([(-20,0),(-9,.4),(0,2.3),(7.5,6.2),(20,12.4),(47,27),(60,34.5)], .9)                       # over the crease line: shoulder, glass
S_f    = lin([(14,14),(17,11.5),(19.5,8.5),(22,3),(24,.6),(26,.6),(40,.3),(52,.3),(55,.8),(57,4.3),(60,4.9),(65,6.9),(70,9.6),(75,13),(80,17.5),(90,28)], .8)
S_r    = lin([(14,18),(25,11.5),(35,3.6),(39.5,1),(41,1),(43,1.7),(55,1.6),(57,.2),(59.4,.5),(61.2,6.5),(66,7),(100,7)], .8)
taper  = lin([(0,0),(195,0),(250,1.5),(300,5),(330,7),(380,8.5),(421,9)], 15)
Xr     = lin([(20,418),(60.2,418),(61.6,409),(67.5,408),(77.5,408),(80.5,409.6),(84,409.4),(91,408.4),(101.5,403),(104,402),(108.5,398.4),(118.5,390),(126,383),(133,375),(145,362)], 1.0)
bulge  = cur([(0,0),(16,.5),(30,2),(42,4.6),(50,8),(58,13),(66,20),(76,32),(90,55)])
Zhood  = cur([(-10,50),(0,61),(4,66.5),(7,69.8),(10,72.3),(15,75.8),(20,78.9),(30,83),(40,86),(50,88.2),(60,90),(80,93.4),(100,96),(110,97),(140,100)])
crown  = cur([(0,16),(10,14),(20,14),(30,11.2),(40,8.8),(60,6.4),(80,4.8),(105,2.6),(130,2)])
yv     = cur([(0,39),(19,44.5),(112,67),(140,74)])
Zwind  = cur([(60,72),(103.5,95.6),(110,98.9),(120,104.5),(130,110),(140,115.4),(150,120.8),(160,126),(170,130.8),(180,135),(200,142)])
Zroof  = cur([(150,130),(170,134),(180,136.2),(190,138.5),(200,140.4),(210,142),(220,143.3),(240,144.7),(265,145.1),(290,144.7),(320,143.6),(340,142.5),(358,141.2),(380,139)])

SIMPLE = [False]                                                   # lowest level: leaves out the lines too fine for its triangles
def field(x, y, z):
    """Roughly the distance to the skin in cm, negative inside."""
    y = np.abs(y); p = P0((x, np.minimum(y, 103)))
    ze = z - crease(x); up = S_up(ze); side = S_low(z) - 1.2 * step(z, 26, 29) + 1.25 * ((np.clip(z, 28, 100) - 62) / 34) ** 2 * (1 - .75 * step(z, 78, 100)) + up + taper(x) * (.25 * step(ze, -14, 0) + .75 * step(ze, 0, 9))
    zf = np.where(z < 66, z - 3.6 * np.minimum(y / 72, 1.2) ** 3 * step(z, 44, 54), z - 3.6 * np.minimum(y / 72, 1.2) ** 3 * (1 - step(z, 66, 74)))
    wf = 1 - step(x, 22, 74); wr = step(x, 366, 398)
    off = side * (1 - wf) * (1 - wr) + S_f(zf) * wf + (S_r(z) + (side - S_r(z)) * step(z, 63, 82)) * wr
    # arches: a raised lip round the opening and the soft shoulder over it
    for cx in (87., 343.):
        r = np.hypot(x - cx, z - 31.5); off = off - (0 if SIMPLE[0] else .9) * (1 - step(r, 38.6, 41.6)) * step(z, 14, 30) - (1.1 if SIMPLE[0] else .6) * (1 - step(r, 41, 54)) * step(z, 30, 46)
    m = lambda a, b, s: step(z, a - s, a + s) * (1 - step(z, b - s, b + s))
    off = off - (0 if SIMPLE[0] else .9) * m(31.3, 40, .9) * step(x, 131, 141) * (1 - step(x, 288, 300)) - 1.3 * m(18, 25, .8) * step(x, 124, 130) * (1 - step(x, 292, 296))        # door moulding, sill
    sl = np.sqrt(1 + (.55 * step(ze, 0, 6)) ** 2); f = (p + off) / sl
    dx = 17 * (y / 68) ** 2.3; hood = Zhood(x) - crown(x) * (y / 67) ** 2.2 - .10 * np.logaddexp(0, (y - yv(x)) * 1.2) / 1.2 * step(x, 12, 30)
    wind = Zwind(x - dx * (1 - .55 * step(z, 96, 135))) ; roof = Zroof(x) - 3.2 * (y / 51) ** 2
    # hood or glass whichever is higher, under the roof
    fh = (z - hood) / 1.05; fw = (z - wind) / 1.14; top = smax(smin(fh, fw, 1.2), (z - roof), 5)
    f = smax(f, top, 5. + 2 * step(x, 90, 135) + 3 * (1 - step(x, 30, 80)))
    xr = x - Xr(z) + bulge(y); return smax(f, xr / np.where(z > 100, 1.3, 1.0), 4 + 2 * step(z, 100, 106))

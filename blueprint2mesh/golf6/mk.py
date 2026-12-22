import numpy as np, manifold3d as m3
from scipy.ndimage import gaussian_filter
from skimage.measure import marching_cubes
from surf import field
H=np.array([1.2,1.,.6]); X=np.arange(-4,422,H[0]); Y=np.arange(-4,94,H[1]); Z=np.arange(12,151,H[2])
def _b(x): return field(*np.meshgrid(x,Y,Z,indexing='ij')).astype(np.float32)
def grid():
    from multiprocessing import Pool
    with Pool(4) as p: F=np.concatenate(p.map(_b,np.array_split(X,16)))
    g=np.gradient(F,*H); n=np.sqrt(sum(a*a for a in g)); return F/np.clip(n,.35,3)
def solid(F,d=0):
    """closed solid {field < -d}; the skin itself is moved exactly onto the surface"""
    f=np.maximum(gaussian_filter(F,(1/H)*(1.2 if d<3 else 2.4))+d,F+.7*d) if d>1.15 else F+d; f=np.pad(f,1,constant_values=9.); V,T,_,_=marching_cubes(f,0); V=(V-1)*H+[X[0],Y[0],Z[0]]
    if d in (0,.03):
        e=.15
        for _ in range(2):
            a=field(*V.T); g=np.stack([field(*(V+k).T)-field(*(V-k).T) for k in np.eye(3)*e],1)/(2*e); n=np.maximum((g*g).sum(1),.1); q=n**.5; w=(a/q+d)[:,None]*g/q[:,None]; l=np.linalg.norm(w,axis=1)[:,None]; V=V-w*np.minimum(1,.5/np.maximum(l,1e-9))
    mk=lambda T: m3.Manifold(m3.Mesh(V.astype(np.float32),T.astype(np.uint32)))
    M=mk(T); M=M if M.volume()>0 else mk(T[:,::-1]); return M.simplify(.02 if d<=.3 else .08 if d<=1.15 else .45)

import numpy as np
from surf import field
NEAR_=[.5]
def grad(V,e=.25,field=field):
    I=np.eye(3)*e; g=np.stack([field(*(V+d).T)-field(*(V-d).T) for d in I],1); return g/np.maximum(np.linalg.norm(g,axis=1),1e-9)[:,None]
def normals(V,T,cos=.80,crease=.82,fld=None):
    fl=fld or field
    """per corner normals (N,3,3): the surface normal where the face lies along the surface, else smooth over near-parallel neighbours"""
    P=V[T]; n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); a=np.linalg.norm(n,axis=1); u=n/np.maximum(a,1e-12)[:,None]
    G=grad(V,.25,fl)[T]; d=np.einsum('fkc,fc->fk',G,u); near=np.abs(fl(*P.mean(1).T))<NEAR_[0]
    # crease-aware average
    N=np.zeros_like(P); idx=[[] for _ in V]
    for f,t in enumerate(T):
        for i in t: idx[i].append(f)
    ok=(d>cos)&near[:,None]; ng=d<-cos
    for f,t in enumerate(T):
        for k,i in enumerate(t):
            if ok[f,k] or ng[f,k]: continue
            fs=np.array(idx[i]); w=n[fs[u[fs]@u[f]>crease]].sum(0); N[f,k]=w/max(np.linalg.norm(w),1e-12)
    N[ok]=G[ok]; N[ng]=-G[ng]; return N

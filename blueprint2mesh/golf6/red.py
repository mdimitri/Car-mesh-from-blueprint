import numpy as np
def edges_ok(T):
    e={}
    for t in T.tolist():
        for a,b in ((t[0],t[1]),(t[1],t[2]),(t[2],t[0])):
            if (a,b) in e: return None
            e[(a,b)]=1
    return [k for k in e if (k[1],k[0]) not in e]
def reduce(V,T,n,centre,w=None,loose=.25,q_=.35):
    """quadric edge collapse down to n faces; a part cut on the centre line keeps its cut edge in the plane"""
    import pymeshlab
    for k in (1,1.15,1.35,1.7,2.3,3.2):
        if n*k>=len(T): return V,T
        ms=pymeshlab.MeshSet(verbose=False); ms.add_mesh(pymeshlab.Mesh(V,T) if w is None else pymeshlab.Mesh(V,T,v_scalar_array=w)); ms.meshing_decimation_quadric_edge_collapse(targetfacenum=int(n*k),qualitythr=q_,preserveboundary=True,boundaryweight=4.,preservenormal=True,preservetopology=True,optimalplacement=True,planarquadric=True,planarweight=.002,qualityweight=w is not None)
        m=ms.current_mesh(); W,U=m.vertex_matrix(),m.face_matrix(); q=edges_ok(U)
        if q is None: continue
        W=W.copy(); rim=np.array(sorted({i for e in q for i in e}),int)
        if centre and len(rim) and np.abs(W[rim,1]).max()<.6: W[rim,1]=0; W[:,1]=np.maximum(W[:,1],0)
        elif len(rim): continue
        if centre and (W[:,1]==0).sum()!=len(rim): W[np.setdiff1d(np.where(W[:,1]==0)[0],rim),1]=.05
        vol=lambda V,T: np.einsum('ij,ij->i',V[T[:,0]],np.cross(V[T[:,1]],V[T[:,2]])).sum()
        if abs(vol(W,U)/vol(V,T)-1)<loose: return W,U
    return V,T

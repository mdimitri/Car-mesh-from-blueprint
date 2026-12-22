import numpy as np, manifold3d as m3
from skimage.measure import marching_cubes
from surf import smax,step
import shapely
from shapely.geometry.polygon import orient
from shapely.geometry import Polygon,Point,LineString
M3=m3.Manifold
def _smooth(p,n=2):
    for _ in range(n): p=[q for a,b in zip(p,p[1:]+p[:1]) for q in ((a[0]*.75+b[0]*.25,a[1]*.75+b[1]*.25),(a[0]*.25+b[0]*.75,a[1]*.25+b[1]*.75))]
    return Polygon(p)
def mc(f,X,Y,Z,h):
    f=np.pad(f,1,constant_values=9.); V,T,_,_=marching_cubes(f,0); V=(V-1)*h+[X[0],Y[0],Z[0]]; M=M3(m3.Mesh(V.astype(np.float32),T.astype(np.uint32))); return M if M.volume()>0 else M3(m3.Mesh(V.astype(np.float32),T[:,::-1].astype(np.uint32)))
_o=_smooth([(78.6,88.6),(79,101),(81.5,104),(88,103.6),(94,101.8),(98.6,99.2),(99.8,95.8),(98,91.6),(93.6,88.8),(86,88)])
def mfield(x,y,z):
    p=shapely.points(y,z); d=shapely.distance(p,_o.exterior)*np.where(shapely.contains(_o,p),-1,1); xs=x-.30*(y-80); u=np.clip((155-xs)/14,0,None)
    return smax(smax(d+5.2*u**2.2,(143-xs)*.8,3),xs-157.6,2.2)
def mirror():
    """side mirror: outline from the front view, depth and sweep from side and top view"""
    h=.5; X=np.arange(134,170,h); Y=np.arange(74,104,h); Z=np.arange(84,108,h); x,y,z=np.meshgrid(X,Y,Z,indexing='ij')
    o=_smooth([(78.6,88.6),(79,101),(81.5,104),(88,103.6),(94,101.8),(98.6,99.2),(99.8,95.8),(98,91.6),(93.6,88.8),(86,88)]); yy,zz=np.meshgrid(Y,Z,indexing='ij'); p=shapely.points(yy,zz); d=shapely.distance(p,o.exterior)*np.where(shapely.contains(o,p),-1,1)
    xs=x-.30*(y-80); u=np.clip((155-xs)/14,0,None); f=smax(d[None]+5.2*u**2.2,(143-xs)*.8,3); f=smax(f,xs-157.6,2.2); B=mc(f,X,Y,Z,h)
    g=mc(np.maximum(d[None]+1.7,np.maximum(156.3-xs,xs-159.6)),X,Y,Z,h); glass=mc(np.maximum(d[None]+1.8,np.maximum(155.9-xs,xs-156.9)),X,Y,Z,h)
    arm=M3.cube((9,10,3.2)).translate((146,72.5,88.4)).refine_to_length(3); body=(B-g)+arm
    mat=lambda V,T:['trim' if c[2]<91.2 or c[1]<79.5 and c[2]<92 else 'paint' for c in V[T].mean(1)]
    lo=(B-g)^M3.cube((60,60,20)).translate((130,60,71.4)); hi=(B-g)-M3.cube((60,60,20)).translate((130,60,71.6)); return [('mirror_',lo+arm+(hi^M3()),'trim',dict(parent='door_F')),('housing_mirror_',hi,'paint',dict(parent='mirror_')),('glass_mirror_',glass,'mirror',dict(parent='mirror_'))]
_w=None
def wheel_low(n=16):
    """the same wheel for the lowest level: a plain tyre and a disc with the five openings painted dark"""
    import triangle; from nrm import normals
    a=np.arange(n)*2*np.pi/n; prof=[(20.8,-10.5),(30.9,-10.2),(31.4,9.2),(27.5,11.),(21.2,9.9)]; V=np.array([(r*np.cos(t),y,r*np.sin(t)) for t in a for r,y in prof]); m=len(prof); F=[]
    for i in range(n):
        for k in range(m):
            p,q,r,s=i*m+k,i*m+(k+1)%m,((i+1)%n)*m+(k+1)%m,((i+1)%n)*m+k; F+=[(p,q,r),(p,r,s)]
    out=[(V,np.array(F),['tire']*len(F))]; ring=[(21.4*np.cos(t),21.4*np.sin(t)) for t in a]; hole=[(-4.6,8.4),(-7.2,15.6),(-3.4,19.3),(3.4,19.3),(7.2,15.6),(4.6,8.4)]; H=[]; pts=list(ring); seg=[(i,(i+1)%n) for i in range(n)]
    for k in range(5):
        c,s=np.cos(k*2*np.pi/5),np.sin(k*2*np.pi/5); h=[(x*c-y*s,x*s+y*c) for x,y in hole]; H.append(Polygon(h)); b=len(pts); pts+=h; seg+=[(b+i,b+(i+1)%6) for i in range(6)]
    t=triangle.triangulate(dict(vertices=np.array(pts),segments=np.array(seg)),'pQ'); P=t['vertices']; T=t['triangles']; k=len(P); r=np.hypot(*P.T)
    front=np.c_[P[:,0],8.2+1.2*(r/21.4)**2,P[:,1]]; back=np.c_[P[:n,0],np.full(n,4.),P[:n,1]]; c0=k+n; W=np.vstack([front,back,[[0,4.,0]]]); G=[]; M=[]
    for q in T: G.append(tuple(q[::-1])); M.append('rim_dark' if any(h.contains(Point(P[q].mean(0))) for h in H) else 'rim')
    for i in range(n): j=(i+1)%n; G+=[(i,j,k+j),(i,k+j,k+i),(k+i,k+j,c0)]; M+=['rim','rim','underbody']
    out.append((W,np.array(G),M)); R=[]; o=0
    for V,T,M in out:
        T=np.array(T); vol=np.einsum('ij,ij->i',V[T[:,0]],np.cross(V[T[:,1]],V[T[:,2]])).sum(); T=T if vol>0 else T[:,::-1]; N=normals(V,T,cos=2,crease=.80); R.append((V*[-10,10,10],T[:,::-1]+o,(N*[-1,1,1])[:,::-1],M)); o+=len(V)
    return np.vstack([r[0] for r in R]),np.vstack([r[1] for r in R]),np.concatenate([r[2] for r in R]),sum([r[3] for r in R],[])
def wheel(n=44,total=None):
    """17 inch wheel with five oval openings as drawn; returns V, T, N, materials for the left side (mm, about the hub, outside = +y)"""
    global _w
    if total==0: return wheel_low()
    if _w: return tuple(np.copy(q) if isinstance(q,np.ndarray) else list(q) for q in _w)
    def rev(p,seg=n):
        C=m3.CrossSection([np.array(orient(Polygon(p)).exterior.coords)[:-1]]); return C.revolve(seg).rotate((-90,0,0))          # profile (radius, outwards) turned about the axle
    tyre=rev([(21.9,-10.4),(23,-11.2),(28.6,-11.0),(30.6,-9.6),(31.4,-7),(31.4,7),(30.6,9.6),(28.6,11.0),(23,11.2),(21.9,10.4)])
    if total: tyre=rev([(21.9,-10.4),(28.8,-11.1),(31.4,-7.4),(31.4,7.4),(28.8,11.1),(21.9,10.4)],24)
    barrel=rev([(20.6,-10.2),(21.95,-10.3),(21.95,10.5),(21.4,10.9),(20.6,9.8)])
    face=rev([(0,4.2),(20.9,4.4),(20.9,9.6),(20,9.9),(17,9.4),(8,7.6),(5.2,7.2),(3.6,7.4),(3.4,8.0),(0,8.2)])
    hole=_smooth([(-4.4,8.2),(-6.4,11),(-7.2,15.4),(-6.2,18.4),(-2.5,19.6),(2.5,19.6),(6.2,18.4),(7.2,15.4),(6.4,11),(4.4,8.2),(1.6,7.2),(-1.6,7.2)],1).simplify(.02 if n>40 else .3 if n>20 else 1.6); bolts=[Point(5.4*np.sin(a),5.4*np.cos(a)).buffer(.75,quad_segs=2) for a in np.arange(5)*2*np.pi/5+np.pi/5]
    def ex(q,a,b): return m3.CrossSection([np.array(orient(q).exterior.coords)[:-1]]).extrude(b-a).translate((0,0,a)).transform(np.array([[1,0,0,0],[0,0,1,0],[0,1,0,0]],float))
    for k in range(5): face-=ex(hole,0,20).rotate((0,72*k,0))
    for b in bolts if n>20 else []: face-=ex(b,6.6,20)
    disc=rev([(0,1.5),(15.5,1.5),(15.5,3.2),(0,3.2)],max(8,n*3//4)); back=rev([(0,-9),(20.7,-9),(20.7,-3),(0,-3)],n)
    Vs,Ts,Ns,Ms=[],[],[],[]; from nrm import normals; from red import reduce; k=0; share=dict(tire=.26,rim_dark=.05,underbody=.07); seen=0
    for M,mat in ((tyre,'tire'),(barrel,'rim'),(face,'rim'),(disc,'rim_dark'),(back,'underbody')):
        M=M.simplify(.05 if n>40 or mat=='tire' else .12 if n>20 else .4); a=M.to_mesh(); V,T=a.vert_properties[:,:3].astype(float),a.tri_verts.astype(int)
        if total and mat!='tire': w=share.get(mat) or (.14 if not seen else .48); seen+=mat=='rim'; V,T=reduce(V,T,max(16,int(w*total)),False)
        N=normals(V,T,cos=2,crease=.86); V=V*[-10,10,10]; N=N*[-1,1,1]; T=T[:,::-1]; N=N[:,::-1]
        Vs.append(V); Ts.append(T+k); Ns.append(N); Ms+=[mat]*len(T); k+=len(V)
    _w=(np.vstack(Vs),np.vstack(Ts),np.concatenate(Ns),Ms); return wheel()

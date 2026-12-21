"""Model edges drawn over the drawing: python overlay.py DRAWING SPEC OUT.png"""
import json, sys, cv2, numpy as np
from blueprint2mesh.cage import build
from blueprint2mesh.preview import camera
g=cv2.imread(sys.argv[1]); s=json.load(open(sys.argv[2])); ps=build(s); sc=s["scale"]
k=s.get("image_scale",1)   # landmark units per image pixel
g=cv2.resize(g,None,fx=2*k,fy=2*k,interpolation=cv2.INTER_CUBIC if k==1 else cv2.INTER_AREA); g=cv2.addWeighted(g,.55,np.full_like(g,255),.45,0)
# view: (az, image position of world origin at ground, px per mm horizontally/vertically)
views=s["views"]
for az,o,kx,ky in ((a,views[n],p,q) for a,n,p,q in ((90,"side",1/sc["sx"],1/sc["sz"]),(0,"front",1/sc["sy"],1/sc["sz"]),(180,"rear",1/sc["sy"],1/sc["sz"]),("top","top",1/sc["sx"],1/sc["sy"])) if n in views):
    for p in ps:
        n=np.cross(p.V[p.F[:,1]]-p.V[p.F[:,0]],p.V[p.F[:,2]]-p.V[p.F[:,0]]); n/=np.linalg.norm(n,axis=1)[:,None]+1e-9
        to=np.array([0,0,1.]) if az=="top" else camera(az,0)[2]
        if az=="top": q=np.c_[o[0]-p.V[:,0]*kx,o[1]-p.V[:,1]*ky*-1]
        else: q=np.c_[o[0]+p.V@camera(az,0)[0]*kx,o[1]-p.V[:,2]*ky]
        q=(q*2).round().astype(int); E={}
        for f,m,nn in zip(p.F,p.mat,n):
            for a,b in ((0,1),(1,2),(2,0)): E.setdefault(tuple(sorted((f[a],f[b]))),[]).append((nn,m))
        for (a,b),x in E.items():                      # feature edges only: silhouettes, creases, material borders
            vis=[nn@to>.02 for nn,_ in x]
            if any(vis) and (not all(vis) or x[0][1]!=x[1][1] or x[0][0]@x[1][0]<.8): cv2.line(g,tuple(map(int,q[a])),tuple(map(int,q[b])),(30,30,230),1,cv2.LINE_AA)
cv2.imwrite(sys.argv[3],g)

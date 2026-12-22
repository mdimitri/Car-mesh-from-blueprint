"""axis.py [names...] : finds the mirror axis of each front and rear view and lists the vehicles whose measured centre is 2 cm or more off.
The shift found goes into `cx` of the trace. The drawings are read from the folder in DRAWINGS (default input/auto)."""
import sys,json,glob,numpy as np,cv2; import os; ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,ROOT); DR=os.environ.get('DRAWINGS',ROOT+'/input/auto')+'/'
from blueprint2mesh.measure import *; import blueprint2mesh.measure as M; from blueprint2mesh.trace import tidy
from multiprocessing import Pool
T=json.load(open(ROOT+'/traces.json',encoding='utf8'))
def one(n):
    t=T[n]; o={}
    try: st=straighten(read(glob.glob(DR+glob.escape(n)+'*')[0],t.get('inv',0)),tidy(t))
    except Exception: return n,o
    for v in ('front','rear'):
        if v not in st: continue
        i=st[v][0]; g=st[v][2]; f=.5; a=cv2.resize(255-i,None,fx=f,fy=f,interpolation=cv2.INTER_AREA).astype(np.float32); a=cv2.GaussianBlur(a,(0,0),1.2*M.S*f); s=M.S*f; h,w=a.shape; c=w/2; r=[]
        for d in np.arange(-30,30.1,.5):
            x=c+d*s; k=int(min(x,w-x,85*s)); 
            if k<45*s: continue
            x0=int(round(x)); L=a[:,x0-k:x0][:,::-1]; R=a[:,x0:x0+k]; L=L-L.mean(); R=R-R.mean(); r.append((float((L*R).sum()/np.sqrt((L*L).sum()*(R*R).sum()+1e-6)),d))
        if r: b=max(r); z=min(r,key=lambda q:abs(q[1])); o[v]=[b[1],round(b[0],2),round(z[0],2)]
    return n,o
if __name__=='__main__':
    ks=sys.argv[1:]; ns=[n for n in T if not ks or any(n.startswith(k) for k in ks)]
    with Pool(2) as p: R=p.map(one,ns,chunksize=8)
    pass
    for n,o in R:
        for v,(d,b,z) in o.items():
            if abs(d)>=2 and b-z>.05: print(n[:44],v,d,b,z,'cx',T[n].get('cx'))

"""lamps.py rear|front OUT.png A B [names...] : the lamps of the A..B-th vehicles, or of the named ones, with the traced outlines over the drawing.
The drawings are read from the folder in DRAWINGS (default input/auto)."""
import sys,json,glob,numpy as np,cv2; import os; ROOT=os.path.dirname(os.path.dirname(os.path.abspath(__file__))); sys.path.insert(0,ROOT); DR=os.environ.get('DRAWINGS',ROOT+'/input/auto')+'/'
from blueprint2mesh.measure import *; import blueprint2mesh.measure as M; from blueprint2mesh.trace import tidy
from multiprocessing import Pool
T=json.load(open(ROOT+'/traces.json',encoding='utf8')); S=M.S; Z=3.2
def one(a):
    n,end=a; t=T[n]; rear=end=='rear'; o=[]
    try: st=straighten(read(glob.glob(DR+glob.escape(n)+'*')[0],t.get('inv',0)),tidy(t))
    except Exception as e: return np.full((330,480,3),200,np.uint8)
    L=t['L']; key='R' if rear else 'H'; q=(t.get(key) or [None])[0]; q=q if isinstance(q,list) else None; pts=[p for p in [*(t.get(key+"s") or []),*(t.get(key+"p") or [])] if isinstance(p,list)]; zz=[p[1] for p in pts]+([q[2],q[3]] if q and len(q)>3 else [q[1]+10,q[1]-10] if q else [70]); zc=(max(zz)+min(zz))/2; z1=max(zc+48,max(zz)+8); z0=z1-103
    for vw,x0,x1 in (('side',L-78,L+3) if rear else ('side',-3,78),(end,15,90)):
        w=int((x1-x0)*Z); h=int((z1-z0)*Z)
        if vw not in st: o.append(np.full((h,w,3),235,np.uint8)); continue
        i,_,g=st[vw]; off=10 if vw=='side' else i.shape[1]/S/2; c=cv2.warpAffine(i,np.array([[S/Z,0,(x0+off)*S],[0,S/Z,(g['top']-z1)*S]],float),(w,h),flags=cv2.INTER_LINEAR|cv2.WARP_INVERSE_MAP,borderValue=255); c=cv2.cvtColor(c,cv2.COLOR_GRAY2BGR); c=(255-(255-c.astype(int))*.75).astype(np.uint8)
        P=lambda p:np.array([[(a-x0)*Z,(z1-b)*Z] for a,b in p],np.int32)
        for zt in range(int(z0//20+1)*20,int(z1),20): cv2.putText(c,str(zt),(0,int((z1-zt)*Z)),0,.33,(200,90,0),1); cv2.line(c,(0,int((z1-zt)*Z)),(6,int((z1-zt)*Z)),(200,90,0),1)
        for xt in range(int(x0//20+1)*20,int(x1),20): cv2.putText(c,str(xt),(int((xt-x0)*Z)-8,h-2),0,.33,(200,90,0),1); cv2.line(c,(int((xt-x0)*Z),h-14),(int((xt-x0)*Z),h-18),(200,90,0),1)
        for j,q in enumerate(t.get(key) or []):
            if isinstance(q,dict): cv2.polylines(c,[P(q['p'])],1,(255,0,200),2) if 'p' in q and vw!='side' else None; continue
            if vw=='side':
                if t.get(key+'s') and not j: cv2.polylines(c,[P(t[key+'s'])],1,(0,0,255),2)
                elif len(q)>=8: e=L if rear else 0; cv2.polylines(c,[P([(e,q[4]),(q[6],q[4]),(q[7],q[5]),(e,q[5])])],1,(255,0,200),2)
            elif t.get(key+'p') and not j: cv2.polylines(c,[P(t[key+'p'])],1,(0,0,255),2)
            elif len(q)==3: cv2.circle(c,tuple(P([q[:2]])[0].tolist()),int(q[2]*Z),(255,0,200),2)
            else: cv2.polylines(c,[P([(q[0],q[2]),(q[1] if len(q)<8 else 90,q[2]),(q[1] if len(q)<8 else 90,q[3]),(q[0],q[3])])],1,(255,0,200),2)
        o.append(c)
    r=np.hstack(o); cv2.putText(r,n[:30],(3,12),0,.4,(0,130,0),1); r[-1]=0; r[:,-2:]=0; return cv2.resize(r,(499,330))
if __name__=='__main__':
    end,out,a,b=sys.argv[1],sys.argv[2],int(sys.argv[3]),int(sys.argv[4]); ns=[n for n in T if not T[n].get('cab')][a:b] if len(sys.argv)<6 else [q for k in sys.argv[5:] for q in T if q.startswith(k)]
    with Pool(2) as p: R=p.map(one,[(n,end) for n in ns])
    while len(R)%4: R.append(np.full((330,499,3),255,np.uint8))
    cv2.imwrite(out,np.vstack([np.hstack(R[i:i+4]) for i in range(0,len(R),4)]))

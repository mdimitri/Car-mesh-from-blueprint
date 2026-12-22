import sys; import os; sys.path[:0]=[os.path.dirname(os.path.abspath(__file__)),os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..')]; import time
from mk import *; from nrm import *; from surf import field,Xr,bulge; from red import reduce
from blueprint2mesh.cage import Part,check,light_info; from blueprint2mesh.gltf import write_glb
from shapely.geometry.polygon import orient
from shapely.geometry import Polygon,box,Point,LineString
M3=m3.Manifold
LEVEL=next((a for a in sys.argv if a in ('max','ultra','high','medium')),'max')          # level of detail
OUTL,BASE,ARCH,TOL,ANG,SEG={'max':(.02,0,72,.08,(9,7,6,5,5),44),'ultra':(.22,.32,36,.03,(9,),26),'high':(.3,.5,28,.05,(16,),14),'medium':(.7,.8,18,.08,(),14)}[LEVEL]
import surf; surf.SIMPLE[0]=LEVEL in ('high','medium')
import nrm; nrm.NEAR_[0]={'max':.5,'ultra':1.,'high':3.,'medium':3.}[LEVEL]
MAX=LEVEL=='max'; LOW=LEVEL in ('high','medium'); HIGH=LEVEL=='high'; SNAP={'max':.25,'ultra':.25,'high':.5,'medium':1.6}[LEVEL]
def smooth(p,n=2,keep=48):
    """rounds the bends of a drawn outline, corners sharper than `keep` degrees stay"""
    p=[tuple(map(float,q)) for q in p]
    for _ in range(n):
        o=[]
        for i,b in enumerate(p):
            a,c=np.array(p[i-1]),np.array(p[(i+1)%len(p)]); b=np.array(b); u,v=b-a,c-b; t=np.degrees(np.arccos(np.clip(u@v/np.linalg.norm(u)/np.linalg.norm(v),-1,1)))
            if t>keep or t<3: o.append(tuple(b))
            else: o+=[tuple(b-u*.25),tuple(b+v*.25)]
        p=o
    return Polygon(p).buffer(0)
def xs(q): q=orient(q); return m3.CrossSection([np.array(r.coords)[:-1] for r in [q.exterior,*q.interiors]])
AX={'side':[[1,0,0,0],[0,0,1,0],[0,1,0,0]],'front':[[0,0,1,0],[1,0,0,0],[0,1,0,0]],'top':[[1,0,0,0],[0,1,0,0],[0,0,1,0]]}
def pr(poly,view,a,b,g=0):
    """prism of a drawn outline, from a to b along the direction of view, grown by g"""
    poly=poly.simplify(OUTL); poly=poly.buffer(g,join_style='mitre',mitre_limit=2) if g else poly; out=M3()
    for q in getattr(poly,'geoms',[poly]):
        if q.is_empty: continue
        C=xs(q); out+=C.extrude(b-a).translate((0,0,a)).transform(np.array(AX[view],float))
    return out
box3=lambda x0,x1,y0,y1,z0,z1: M3.cube((x1-x0,y1-y0,z1-z0)).translate((x0,y0,z0))
F=None if 'fin' in sys.argv else grid(); _in={}
def flip(V,T,passes=6):
    """turns the diagonal of two faces on the skin where the other one follows the surface better"""
    on=np.abs(field(*V.T))<.12; G=grad(V)
    def err(a,b):
        m=(V[a]+V[b])/2; s=G[a]+G[b]; s=s/(np.linalg.norm(s,axis=1)[:,None]+1e-9); g=grad(m); return (1-np.clip((s*g).sum(1),-1,1))**.5+.12*np.abs(field(*m.T))
    T=T.copy(); cache={}
    for _ in range(passes):
        F=np.arange(len(T)); he=np.concatenate([np.c_[T[:,i],T[:,(i+1)%3],T[:,(i+2)%3],F] for i in range(3)]); k={(a,b):(c,f) for a,b,c,f in he.tolist()}; Q=[]
        for (a,b),(c,f) in k.items():
            if a<b and (b,a) in k:
                d,g=k[(b,a)]
                if on[a] and on[b] and on[c] and on[d] and (c,d) not in k and (d,c) not in k: Q.append((a,b,c,d,f,g))
        if not Q: break
        Q=np.array(Q); A,B,C,D_=(V[Q[:,i]] for i in range(4)); n1=np.cross(B-A,C-A); n2=np.cross(A-B,D_-B); m1=np.cross(D_-C,B-C) ; m2=np.cross(C-D_,A-D_)
        nn=lambda q: q/(np.linalg.norm(q,axis=1)[:,None]+1e-12); gm=G[Q[:,0]]+G[Q[:,1]]+G[Q[:,2]]+G[Q[:,3]]; gm=nn(gm)
        ar=lambda q: np.linalg.norm(q,axis=1); flat=((nn(n1)*nn(n2)).sum(1)>.9)&((nn(n1)*gm).sum(1)>.8)&((nn(n2)*gm).sum(1)>.8)
        good=flat&((nn(m1)*gm).sum(1)>.85)&((nn(m2)*gm).sum(1)>.85)&(np.minimum(ar(m1),ar(m2))>.25*np.minimum(ar(n1),ar(n2)))
        Q=Q[good]
        if not len(Q): break
        gain=err(Q[:,0],Q[:,1])-err(Q[:,2],Q[:,3]); used=set(); made=set(); cnt=0
        for i in np.argsort(-gain):
            if gain[i]<.004: break
            a,b,c,d,f,g=Q[i].tolist()
            if f in used or g in used or (min(c,d),max(c,d)) in made: continue
            T[f]=[c,d,b]; T[g]=[d,c,a]; used|={f,g}; made.add((min(c,d),max(c,d))); cnt+=1
        if cnt<5: break
    return T
def In(d):
    """the body, its skin moved inwards by d; at the lower levels every depth is made from one light skin so that parts stay in step"""
    if d not in _in:
        if MAX: M=solid(F,d)
        else:
            if 0 not in _raw:
                m=solid(F,0).simplify(BASE).to_mesh(); V=m.vert_properties[:,:3].astype(float); T=m.tri_verts.astype(int); T=flip(V,T); _raw[0]=(V,T,grad(V))
            if d<=2.6: V,T,G=_raw[0]; M=M3(m3.Mesh((V-G*d).astype(np.float32),T.astype(np.uint32)))
            else: M=solid(F,d).simplify(BASE*1.6 if not LOW else 3.)
        _in[d]=M.trim_by_plane((0,1,0),-2.5).trim_by_plane((0,0,1),17.5)
    return _in[d]
_raw={}
shell=lambda a,b: In(a)-In(b)
P=[]            # name, manifold, material function or name, dict
SKIP=('seal_','reflector_F','antenna','badge_front_base','badge_rear_base') if LOW else ()
def add(n,M,mat,side='both',crease=False,**k):
    if n.startswith(SKIP): return
    if M.is_empty(): print('EMPTY',n); return
    P.append(dict(n=n,M=M,mat=mat,side=side,crease=crease,**k))

# ================= outlines read from the drawing
head_f=smooth([(41,63.5),(42.3,68),(47,70.3),(55,74),(62,76.8),(68,78),(100,79.5),(100,61),(71,60.6),(62,58.8),(50,57.2),(45,57.2),(42,59.8)])
head_s=smooth([(-5,57),(-5,76),(20,76),(28,76.4),(35,78.6),(41,79.8),(47,80),(49.6,78.6),(49.6,75.5),(46.5,69.8),(41,64),(34,61.2),(24,59),(12,57)])
tail_r=smooth([(35,81.5),(36,85.5),(39.5,90),(46,92.8),(56,94.6),(66,96),(100,97.5),(100,77.2),(41,76.8),(37,78.6)])
tail_s=smooth([(372,79),(373,84),(376.5,91),(380.5,95.6),(386,96.6),(430,97),(430,77),(374.5,77)])
glF=smooth([(152.6,92.6),(152.9,107.5),(160,113),(170,118.6),(185,125.6),(200,129.8),(215,132),(232,133.7),(240.6,134.2),(238,122),(234.5,107),(231.5,97),(229.5,96.2),(200,94.6),(177,93.4)])
tri=smooth([(134.8,91.8),(135,95),(140,100.8),(151,109.6),(151.8,107),(151.4,92.4)])
glR=Polygon([(248.8,97.6),(251,115),(253.5,134.3),(270,134.5),(290,134),(308.4,133),(306.8,118),(304.8,101.6),(275,99.2)])
glQ=smooth([(307.6,101.8),(309.2,118),(311,132.9),(318,131.6),(324,129),(328.4,122),(332,112),(331.4,107.4),(326.5,102.6)])
doorF=smooth([(133,26.2),(131,35),(129.3,60),(130,75),(131.4,87),(133.4,95),(138.5,101.5),(150.5,111),(168,120.6),(185,128),(200,132.9),(220,136),(235,137.2),(247.6,138),(245.5,124),(240.5,101),(238,88),(236,75),(235,60),(235.4,40),(236.4,27.6)])
doorR=smooth([(236.4,27.6),(235.4,40),(235,60),(236,75),(238,88),(240.5,101),(245.5,124),(247.6,138),(270,138.1),(300,137.2),(318,135.6),(327,133),(332,127),(337,116),(339,108),(337.2,100),(332,91),(322,74),(311,57),(304,45),(298.5,36.5),(293.5,31.6),(288,29.2),(282,28.4)])
hood_t=smooth([(-6,-3),(-6,42.4),(11,42.4),(15,46),(20,50),(30,57.6),(38,63.4),(42.5,66.2),(60,67.8),(80,69.2),(100,70.4),(111.6,69.6),(109,62),(104.5,46),(99.6,25),(97.6,10),(97,-3)])
wind_t=smooth([(103.5,-3),(104,10),(106,25),(110.5,44),(115.4,58),(119,65),(124,67),(140,64.6),(160,60.2),(178,56),(185.5,53.6),(184,40),(182.4,20),(181.8,-3)])
hatch_s=smooth([(358.5,150),(358.6,139.5),(366,128),(374,115),(380.6,104),(381.2,97),(381.2,95.4),(430,95.4),(430,150)])
hatch_r=smooth([(-3,63.8),(43,63.8),(48,64.8),(51.6,68),(53.5,72),(55,77),(55.6,97),(-3,97)])
rgl_r=smooth([(-3,130.4),(30,130),(50.5,128.6),(54,124),(59,112),(62,104.6),(60,103.6),(-3,103.6)])
gr_f=smooth([(-3,57.4),(42.6,57.4),(40.8,61),(40.4,64),(41.6,67.2),(-3,67.2)])
low_f=smooth([(-3,42),(45.5,42),(44,36),(41,31),(37.5,28.8),(-3,28)])
fog_f=smooth([(55.2,27.6),(57.4,43.4),(75,43.8),(76,42),(75.4,36),(73,30.6),(69,28.2)])
fogb_f=Polygon([(56.4,28.8),(58.1,42.4),(68.6,42.4),(66.9,28.8)])

# ================= body
def carve():
    global S,hatch,hood,dF,dR
    S=In(0.)
    for cx in (87,343): S-=M3.cylinder(45,36,36,ARCH).rotate((90,0,0)).translate((cx,100,31.5))
    S-=box3(376.5,430,-3,100,0,25); S-=box3(345,430,55,100,0,25)
    low=pr(low_f,'front',-10,30); up=pr(gr_f,'front',-10,30); 
    if not LOW: S-=low-In(5.); S-=up-In(3.5)
    
    if not LOW: S-=pr(fog_f,'front',-10,40)-In(1.1); S-=pr(fogb_f,'front',-10,40)-In(6.)
    # the lowest level has no pockets: lamps, grilles and panes are plates lying on the skin, one over the other
    lay=(lambda a,b,c,d: shell(c,d)) if LOW else (lambda a,b,c,d: shell(a,b))
    # lamps
    H=lambda g: pr(head_f,'front',-10,60,g)^pr(head_s,'side',30,100,g)
    Tm=lambda g: pr(tail_r,'front',360,425,g)^pr(tail_s,'side',20,100,g)
    
    if not LOW: S-=H(0)-In(4.9); S-=Tm(0)-In(5.)
    add('cover_F',H(-.12)^lay(.1,.55,-2.2,-1.8),'lens',parent='body'); add('cluster_F',H(-.3)^lay(3.7,4.5,-.6,.6),'trim',parent='body')
    hm=pr(head_f,'front',-10,60,-.9)^pr(head_s,'side',30,100,-.9)
    sl=lambda y0,y1: pr(Polygon([(y0-2.6,50),(y1-2.6,50),(y1+2.6,90),(y0+2.6,90)]),'front',-10,60)
    hi_=pr(head_f,'front',-10,60,-2.2)^pr(head_s,'side',30,100,-2.2)
    add('reflector_F',(hm^sl(20,120))^shell(1.9,3.),'reflector',parent='body')
    add('light_head_',(hi_^(sl(50.6,59.8)+sl(61.2,120)))^lay(1.05,1.8,-1.6,0),'headlight_lens',light=1)
    add('light_turn_F',(hi_^sl(20,49.2))^lay(1.05,1.8,-1.6,0),'indicator_lens',light=1)
    add('cover_R',Tm(-.12)^lay(.1,.55,-2.2,-1.8)^box3(300,430,55.6,100,50,110),'lens',parent='body'); add('cover_hatch_',Tm(-.12)^lay(.1,.55,-2.2,-1.8)^box3(300,430,0,54.9,50,110),'lens',parent='hatch')
    add('cluster_R',Tm(-.3)^lay(3.8,4.6,-.6,.6)^box3(300,430,55.6,100,50,110),'reflector',parent='body'); add('cluster_hatch_',Tm(-.3)^lay(3.8,4.6,-.6,.6)^box3(300,430,0,54.9,50,110),'reflector',parent='hatch')
    tm=pr(tail_r,'front',360,425,-.7)^pr(tail_s,'side',20,100,-.7)
    add('light_tail_',tm^lay(1.2,3.2,-1.6,0)^box3(300,430,56,100,82.8,110),'taillight_lens',light=1); add('light_turn_R',tm^lay(1.2,3.2,-1.6,0)^box3(300,430,56,100,50,82),'indicator_lens',light=1)
    add('light_tail_inner_',tm^lay(1.2,3.2,-1.6,0)^box3(300,430,0,54.5,82.8,110),'taillight_lens',light=1,parent='hatch'); add('reverse_lamp_',tm^lay(1.2,3.2,-1.6,0)^box3(300,430,0,54.5,50,82),'reverse_lens',light=1,parent='hatch')
    # hatch, hood, doors
    G=.2
    def panel(cutter,t):
        global S
        a=S^cutter(-G); a=a-In(t); S=S-(cutter(G)-In(t+.6)); return a
    hatch=panel(lambda g:(pr(hatch_s,'side',-3,100,g)^box3(300,430,-3,100,95.4-g,150))+(pr(hatch_r,'front',380,430,g)),4.)
    hatch=max(hatch.decompose(),key=lambda q:q.volume())
    hood=panel(lambda g:(pr(hood_t,'top',67.6-g,120,g)-H(.25)),3.); hood=max(hood.decompose(),key=lambda q:q.volume())
    dF=panel(lambda g:pr(doorF,'side',30,100,g),6.); dR=panel(lambda g:pr(doorR,'side',30,100,g),6.)
    # glass: a black seal round every pane, the pane a little under the skin
    def pane(host,cutter,name,parent,seal=1.0):
        global S
        if LOW:                                                         # the pane lies over the edge of its opening, so its own outline is what shows
            add('glass_'+name,cutter(.1)^shell(-1.4 if HIGH else -1.1,.6),'glass',parent=parent); c=cutter(-1.6)-In(2.2)
            if host is None: S=S-c; return
            return host-c
        c=cutter(0)
        add('seal_'+name,(cutter(-.02)-cutter(-seal))^shell(.25,1.6),'trim',parent=parent); add('glass_'+name,cutter(-seal-.02)^shell(.4,1.4),'glass',parent=parent)
        if host is None: S=S-(c-In(2.2)); return
        return host-(c-In(2.2))
    WT=lambda g:pr(wind_t,'top',86,150,g); pane(None,WT,'windscreen','body',1.6)
    RG=lambda g:pr(rgl_r,'front',362,430,g); hatch=pane(hatch,RG,'rear','hatch',1.4)
    dF=pane(dF,lambda g:pr(glF,'side',30,100,g),'F','door_F',.8); dR=pane(dR,lambda g:pr(glR,'side',30,100,g),'R','door_R',.8); dR=pane(dR,lambda g:pr(glQ,'side',30,100,g),'Q','door_R',.8)
    cr=pr(tri,'side',30,100); add('trim_mirror_',cr^shell(-1. if LOW else -.1,1.),'trim',parent='door_F'); dF-=M3() if LOW else cr-In(2.)
    # black pillar between the doors
    for d,poly,n in (('F',Polygon([(231.9,96.6),(234.9,107),(238.4,122),(241,134.2),(247.1,135.),(245,124),(240,101.2),(239.2,96.9)]),'door_F'),('R',Polygon([(240,97.2),(241,101),(246,124),(247.9,135.),(253.1,134.3),(250.6,115),(248.4,97.5)]),'door_R')):
        p=pr(poly,'side',30,100,-.02); c=pr(poly,'side',30,100,0); add('pillar_'+d,p^shell(-1. if LOW else .03,1.),'trim',parent=n)
        if LOW: continue
        if d=='F': dF-=c-In(1.3)
        else: dR-=c-In(1.3)
    # cowl under the windscreen
    cow=smooth([(97.4,-3),(98,10),(100,25),(105,46),(109.4,62),(112,69.6),(118.5,66.5),(126,60),(126,-3)]).difference(wind_t.buffer(-.6)); cow=max(getattr(cow,'geoms',[cow]),key=lambda q:q.area); c=pr(cow,'top',90,122); S-=M3() if LOW else c-In(1.8); add('cowl',pr(cow.difference(wind_t),'top',90,122,-.1)^shell(-1. if LOW else .3,1.7),'trim',parent='body')
    # ================= details standing on the skin
    def on(poly,view,a,b,out,mat,name,parent,back=.3,**k): add(name,pr(poly,view,a,b)^(In(-out)-In(back)),mat,parent=parent,**k)
    for d,x0,z0 in (('F',209.5,81.2),('R',298.5,86)):
        c=LineString([(x0+2.6,z0),(x0+20,z0+.7)]).buffer(2.3,quad_segs=5); cup=LineString([(x0+6,z0-2.2),(x0+14,z0-2)]).buffer(3,quad_segs=5)
        h=pr(c,'side',30,100)^(In(-2.4)-In(-1.2)); feet=pr(c.intersection(box(x0,0,x0+4,200).union(box(x0+17,0,x0+30,200))),'side',30,100)^(In(-1.3)-In(.3)); add('handle_'+d,h+feet,'paint',parent='door_'+d)
        q=M3() if LOW else pr(cup,'side',30,100)-In(1.6)
        if d=='F': dF-=q
        else: dR-=q
    def slats(zs,h,poly,a,b): return M3.batch_boolean([box3(-10,30,-3,60,z-h,z+h) for z in zs],m3.OpType.Add)^pr(poly,'front',-10,30,-.05)^shell(a,b)
    if LOW: add('grille_slats',(pr(low_f,'front',-10,30)+pr(gr_f,'front',-10,30))^shell(-1.3,.9),'grille',parent='body'); add('fog_slats_',pr(fogb_f,'front',-10,40)^shell(-1.3,.5),'grille',parent='body')
    else: add('grille_slats',(slats([31.2,34,36.8,39.6],.45,low_f,1.6,5.2)+slats([59.6,64.6],.4,gr_f,1.,3.7)),'slat',parent='body')
    add('grille_bar',slats([62.2],.55,gr_f,*((-2.,-.3) if LOW else (.3,3.7))),'chrome',parent='body')
    if not LOW: add('fog_slats_',M3.batch_boolean([box3(-10,40,50,75,z-.4,z+.4) for z in (32,35.6,39.2)],m3.OpType.Add)^pr(fogb_f,'front',-10,40,-.05)^shell(1.8,6.2),'slat',parent='body')
    def badge(z,r,x0,x1,name,parent,out):
        if LOW:                                                         # a flat eight-sided disc
            X=np.linspace(x0,x1,2000); X=X[field(X,0*X,0*X+z)<0]; x=X[0] if x0<0 else X[-1]; s=1 if x0<0 else -1; a,b=sorted((x-s*out,x+s*2.5)); a_=np.arange(8)*np.pi/4+np.pi/8
            add(name,pr(Polygon(np.c_[r*np.cos(a_),z+r*np.sin(a_)]).intersection(box(-3,0,99,199)),'front',a,b),'chrome',parent=parent,crease=True); return
        c=Point(0,z).buffer(r,quad_segs=8); k=.12*r; lines=[LineString([(0,z-.02*r),(.42*r,z+.80*r)]),LineString([(0,z+.02*r-.12*r),(.36*r,z-.78*r),(.80*r,z+.44*r)])]
        lines+=[LineString([(-x,y) for x,y in l.coords]) for l in lines]; let=[l.buffer(.085*r,cap_style='flat',join_style='mitre') for l in lines]; from shapely.ops import unary_union
        sh=c if LOW else unary_union([c.difference(c.buffer(-k)),*[l.intersection(c) for l in let]]).intersection(box(-3,0,99,199)); add(name+'_base',pr(c.buffer(-.3).intersection(box(-3,0,99,199)),'front',x0,x1)^(In(-out)-In(3.8)),'trim',parent=parent); add(name,pr(sh,'front',x0,x1)^(In(-out-.45)-In(.2)),'chrome',parent=parent)
    badge(63.2,6.7,-10,30,'badge_front','body',4. if HIGH else 2.8 if LOW else .5); badge(84.5,6.9,380,430,'badge_rear','hatch',1.2 if LOW else .35)
    add('plate_front',box3(-1.0,2.5,-3,26,42.8,53.2)-(M3() if LOW else In(1.)),'plate',parent='body',kind='plate',end='front')
    S-=pr(smooth([(-3,42),(24,42),(28.5,46),(30.6,55.6),(-3,55.6)]),'front',400,430)-In(1.)
    add('plate_rear',box3(410,416.,-3,26,43.3,54.3)-(M3() if LOW else In(1.6)),'plate',parent='body',kind='plate',end='rear')
    c=smooth([(58,39.4),(60.5,35.6),(73.5,35.6),(76.5,38.6)]); on(c,'front',380,430,.25,'taillight_lens','reflector_',"body")
    # black apron under the rear bumper
    ap=smooth([(-3,20),(-3,36),(30,36),(48,34.6),(54,31.5),(60,25.5),(61,20)]); S-=M3() if LOW else pr(ap,'front',385,430)-In(1.); add('apron',pr(ap,'front',385,430,-.12)^shell(-1. if HIGH else -.5 if LOW else .2,.95)^box3(300,430,-3,100,25.1,60),'trim',parent='body')
    # roof spoiler with the high brake light
    sp=smooth([(354,140),(357,141.6),(366,140.8),(376.3,139.6),(377.2,138.6),(373,134.4),(364,134.8)],1); sp=pr(sp,'side',-3,50.5).refine_to_length(6.).warp_batch(lambda v: np.c_[v[:,0]-bulge(abs(v[:,1]))*(v[:,0]>358),v[:,1],v[:,2]-3.0*(v[:,1]/51)**2+.15])
    sp=sp-In(.5)-M3(); add('spoiler',sp-box3(370,380,-3,15,135.4,136.9),'paint',parent='hatch',crease=True)
    add('light_brake_high',(box3(360,380,-3,14.6,135.5,136.8)^sp.translate((-.15,0,0)))-In(.5)-box3(300,370.3,-3,99,100,150),'taillight_lens',light=1,parent='hatch',crease=True)
    fin=smooth([(336.5,142),(341,143.6),(346.6,148),(348,147.6),(347,144),(348.4,142)]); fin=fin.buffer(0); add('antenna',pr(fin,'side',-2,.9)-In(.2),'trim',parent='body',crease=True)
    add('hood',hood,'skin'); add('hatch',hatch,'skin'); add('door_F',dF,'skin'); add('door_R',dR,'skin'); add('body',S,'body')
    from bits import mirror,wheel
    from bits import mfield
    for n,M,mat,k in mirror(): add(n,M,mat,crease=True,fld='m' if n!='glass_mirror_' else None,**k)


import pickle
if 'fin' in sys.argv:
    P=[dict(d,M=M3(m3.Mesh(*d['M']))) for d in pickle.load(open('P_'+LEVEL+'.pkl','rb'))]
    from bits import wheel,mfield
else: carve(); from bits import wheel
# ================= to parts
def outer(V,T):
    """faces that lie on the skin: all corners on it and facing out"""
    f=field(*V.T)[T]; P=V[T]; n=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); n/=np.linalg.norm(n,axis=1)[:,None]+1e-9; g=grad(V)[T].sum(1); g/=np.linalg.norm(g,axis=1)[:,None]+1e-9
    if LOW: return (f.mean(1)>-1.9)&(f.min(1)>-2.6)&((n*g).sum(1)>.5)
    return (f.min(1)>-1.)&((n*g).sum(1)>.45)
def skin(V,T,inner='underbody'): return ['paint' if a else inner for a in outer(V,T)]
def bodymat(V,T):
    C=V[T].mean(1); f=field(*C.T); m=[]; O=outer(V,T)
    for c,a,o in zip(C,f,O):
        if o and not (c[2]<24.8 and c[0]>372): m.append('paint'); continue
        if (HIGH and c[0]<60 and 48<c[2]<61 and a>-1.8) or (c[0]>345 and 55<c[2]<67 and a>-1.8 and (c[1]>56 or c[2]<63.5)) or (95<c[0]<126 and c[2]>85 and a>-.45): m.append('paint'); continue        # top of the rear bumper, strip under the windscreen
        q=Point(c[1],c[2]); m.append('grille' if c[0]<30 and (gr_f.buffer(.1).contains(q) or low_f.buffer(.1).contains(q) or fogb_f.buffer(.1).contains(q)) else 'paint' if (c[0]<40 and fog_f.buffer(.1).contains(q)) or (c[0]>400 and c[2]<57 and c[1]<32) or (MAX and a>-.7 and c[2]>25.2) else 'underbody')
    return m
TS=np.array([.12,.25,.38,.5,.62,.75,.88])
def split(V,T,ang=5.,L=2.,rounds=1):
    """adds a vertex on an edge where the shading would miss the true curve, at the place where that helps most"""
    for _ in range(rounds):
        he=np.sort(np.concatenate([T[:,[0,1]],T[:,[1,2]],T[:,[2,0]]]),1); K=np.unique(he,axis=0); fv=np.abs(field(*V.T)); G=grad(V)
        ln=np.linalg.norm(V[K[:,0]]-V[K[:,1]],axis=1); K=K[(ln>L)&(fv[K]<.2).all(1)&((G[K[:,0]]*G[K[:,1]]).sum(1)>.3)]
        if not len(K): break
        A,B=V[K[:,0]],V[K[:,1]]; ga,gb=G[K[:,0]],G[K[:,1]]; pts=A[None]*(1-TS)[:,None,None]+B[None]*TS[:,None,None]; gt=grad(pts.reshape(-1,3)).reshape(pts.shape); fm=field(*pts.reshape(-1,3).T).reshape(len(TS),-1)
        nl=lambda q: q/(np.linalg.norm(q,axis=-1)[...,None]+1e-9); an=lambda a,b: np.degrees(np.arccos(np.clip((a*b).sum(-1),-1,1)))
        e0=an(nl(ga[None]*(1-TS)[:,None,None]+gb[None]*TS[:,None,None]),gt).max(0); best=np.full(len(K),1e9); at=np.zeros(len(K),int)
        for j,t in enumerate(TS):
            m=gt[j]; e=np.zeros(len(K))
            for i,u in enumerate(TS):
                if i==j: continue
                w=u/t if u<t else (u-t)/(1-t); a_,b_=(ga,m) if u<t else (m,gb); e=np.maximum(e,an(nl(a_*(1-w)+b_*w),gt[i]))
            ok=e<best; best[ok]=e[ok]; at[ok]=j
        idx=np.arange(len(K)); w=((e0>ang)|(np.abs(fm).max(0)>.2))&(np.abs(fm[at,idx])<1)
        if not w.any(): break
        P=V[T]; fn=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); fn/=np.linalg.norm(fn,axis=1)[:,None]+1e-9; cut=(np.abs((fn[:,None]*G[T]).sum(2)).max(1)<.6)          # faces standing across the skin
        rim={(min(a,b),max(a,b)) for t in T[cut].tolist() for a,b in ((t[0],t[1]),(t[1],t[2]),(t[2],t[0]))}; new={}; add_=[]
        for i in np.where(w)[0]: p=pts[at[i],i]; g=gt[at[i],i]; new[tuple(K[i])]=len(V)+len(add_); add_.append(p-g*np.clip(fm[at[i],i],-.5,.5)*(abs(p[1])>.01 and tuple(K[i].tolist()) not in rim))
        V=np.vstack([V,add_]); T2=[]
        for t in T:
            t=list(map(int,t)); h=[new.get((min(t[i],t[(i+1)%3]),max(t[i],t[(i+1)%3]))) for i in range(3)]; n=sum(x is not None for x in h)
            if n==0: T2.append(t); continue
            if n==3: a,b,c=t; x,y,z=h; T2+=[[a,x,z],[x,b,y],[z,y,c],[x,y,z]]; continue
            while h[0] is None or (n==2 and h[1] is None): t=t[1:]+t[:1]; h=h[1:]+h[:1]
            a,b,c=t
            if n==1: T2+=[[a,h[0],c],[h[0],b,c]]
            else: T2+=[[h[0],b,h[1]],[a,h[0],h[1]],[a,h[1],c]]
        T=np.array(T2)
    return V,T
def mf():
    from bits import mfield; return mfield
def spots(V,T,n=2500):
    P=V[T]; a=np.linalg.norm(np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]),axis=1); r=np.random.default_rng(1); i=r.choice(len(T),n,p=a/a.sum()); u=r.random((n,2)); u[u.sum(1)>1]=1-u[u.sum(1)>1]
    return P[i,0]+u[:,:1]*(P[i,1]-P[i,0])+u[:,1:]*(P[i,2]-P[i,0])
def best(V,T,n,centre,w,loose,sk):
    """tries several reductions to about n faces and keeps the one that stays closest to the full part (on the skin only, for panels)"""
    from scipy.spatial import cKDTree as KD
    N=6000 if sk else 2500; keep=lambda p: p[np.abs(field(*p.T))<(4. if LOW else 1.)] if sk else p; A=keep(spots(V,T,N)); ka=KD(A); out=[]
    base=np.sort(np.r_[ka.query(keep(spots(V,T,N+1)))[0]]).mean()
    for q in ((.15,.35,.6,.85) if not MAX else (.6,.85)):
        for k in ((.9,.95,1.) if not MAX else (1.,)):
            v,t=reduce(V,T,n*k,centre,w,loose,q); B=keep(spots(v,t,N)); 
            if len(B)<50: continue
            d=np.r_[ka.query(B)[0],KD(B).query(A)[0]]; out.append((np.sqrt((d*d).mean())*(max(len(t)/n,1.))**.7+.02*np.percentile(d,99.5),len(out),v,t))
    return min(out,key=lambda o:o[:2])[2:] if out else reduce(V,T,n,centre,w,loose)
def mesh(d,tol):
    M=d['M'].simplify(tol).trim_by_plane((0,1,0),0); a=M.to_mesh(); V,T=a.vert_properties[:,:3].astype(float),a.tri_verts.astype(int); centre=V[:,1].min()<1e-3
    V[np.abs(V[:,1])<2e-3,1]=0
    if centre: T=T[~(np.abs(V[T][:,:,1]).max(1)==0)]; u,iv=np.unique(T,return_inverse=True); V,T=V[u],iv.reshape(-1,3)
    if FAC<1:
        sk=not d['crease'] and d['mat'] in ('skin','body'); w=np.where(np.abs(field(*V.T))<.6,1.,.2 if HIGH else .12 if LOW else .4) if sk else None
        V,T=best(V,T,CAP.get(d['n']) or max(12,len(T)*FAC),centre,w,.25 if sk else .5,sk)
        if sk:                                                          # corners of the skin go back onto the true surface
            f=field(*V.T); i=np.where(np.abs(f)<(1.5 if LOW else .6))[0]; k=V[i]
            for _ in range(2):
                e=.2; g=np.stack([field(*(k+q).T)-field(*(k-q).T) for q in np.eye(3)*e],1)/(2*e); k=k-field(*k.T)[:,None]*g/np.maximum((g*g).sum(1),.2)[:,None]
            k=V[i]+np.clip(k-V[i],-SNAP,SNAP); k[V[i][:,1]==0,1]=0; k[V[i][:,2]<17.6,2]=V[i][V[i][:,2]<17.6,2]; V[i]=k
    if not d['crease']:
        T=flip(V,T)
        for a_ in ANG: V,T=split(V,T,a_,2.); T=flip(V,T)
    N=normals(V,T,cos=.5 if not MAX and not d['crease'] else .7 if d.get('fld') else 2 if d['crease'] else .80,fld=mf() if d.get('fld') else None); m=d['mat']; m=skin(V,T) if m=='skin' else bodymat(V,T) if m=='body' else list(m(V,T)) if callable(m) else [m]*len(T); T,N,m=seen(d,V,T,N,m); return V,T,N,m,centre
def seen(d,V,T,N,m):
    """only what can be seen from outside: no black inside, no backs of plates; the back faces are drawn black instead"""
    m=np.asarray(m,object); P=V[T]; u=np.cross(P[:,1]-P[:,0],P[:,2]-P[:,0]); u/=np.linalg.norm(u,axis=1)[:,None]+1e-9
    if d['mat'] in ('skin','body'): keep=(m!='underbody')|(u[:,2]<-.9)&(P[:,:,2].max(1)<18.6)
    elif d.get('fld') or d['crease'] or d['n'].startswith('handle'): keep=np.ones(len(T),bool)
    else: g=grad(P.mean(1)); keep=(u*g/(np.linalg.norm(g,axis=1)[:,None]+1e-9)).sum(1)>-.5
    if keep.sum()<2: keep[:]=True
    return T[keep],N[keep],m[keep].tolist()
import os
FAC={'max':.775,'ultra':.525,'high':.31,'medium':.31}[LEVEL]; MORE={'max':1.,'ultra':1.,'high':1.95,'medium':1.68}[LEVEL]; FAC=float(os.environ.get('FAC',FAC)); TOL=float(os.environ.get('TOL',TOL)); CAP=dict(cover_F=24,cluster_F=28,cover_R=20,cluster_R=20,cover_hatch_=20,cluster_hatch_=20,light_head_=20,grille_slats=60,fog_slats_=12,badge_front=26,badge_rear=26,glass_mirror_=16,plate_front=8,plate_rear=8,light_brake_high=8,cowl=30,grille_bar=22,spoiler=36,apron=24,handle_F=12,handle_R=12,trim_mirror_=10,reflector_=10,glass_F=26,glass_R=20,glass_Q=12,glass_windscreen=70,glass_rear=48,mirror_=22,housing_mirror_=36,hood=70,hatch=110,door_F=210,door_R=190,light_tail_inner_=14,body=int(os.environ.get('BODY') or 610)) if LOW else dict(glass_mirror_=160 if MAX else 40)
if HIGH:                                                                 # as medium, with 3 times the body panels and 2 times the lamps
    for k in ('body','hood','hatch','door_F','door_R','handle_F','handle_R','spoiler','housing_mirror_','mirror_'): CAP[k]=int(CAP[k]*float(os.environ.get('KB',2.0)))
    for k in ('cover_F','cluster_F','cover_R','cluster_R','cover_hatch_','cluster_hatch_','light_head_','light_tail_inner_'): CAP[k]=int(CAP[k]*float(os.environ.get('KL',2)))
    for k in ('light_turn_F','light_tail_','light_turn_R','reverse_lamp_','light_brake_high'): CAP[k]=int(float(os.environ.get('KL',2))*CAP.get(k,14))
if HIGH: CAP.update(glass_windscreen=100,apron=40,glass_Q=20,glass_R=24,glass_F=32)
if LOW: CAP={k:int(v*MORE) if k in ('body','hood','hatch','door_F','door_R','housing_mirror_','mirror_') else v for k,v in CAP.items()}
def weld(V,T):
    q,i=np.unique(np.round(V,3),axis=0,return_inverse=True); return q,i.reshape(-1)[T]
def _m(i): d=P[i]; return mesh(d,(.16 if MAX else .45 if not LOW else 1.1) if d.get('fld') else (.08 if MAX else .15 if not LOW else .3) if d['crease'] else TOL)
def finish():
    from multiprocessing import Pool
    parts=[]
    with Pool(4) as pool: R=pool.map(_m,range(len(P)),chunksize=1)
    for d,(V,T,N,m,centre) in zip(P,R):
        n=d['n']; mm=lambda V: np.c_[(215-V[:,0])*10,V[:,1]*10,V[:,2]*10]
        def mk(name,V,T,N,m,parent):
            V=mm(V); p=Part(name,V,T,m,tuple(V.mean(0)),parent); p.N=N; parts.append(p)
            if d.get('light'): p.extras=light_info(name,V,None)
            if d.get('kind')=='plate': p.extras=dict(kind='plate',end=d['end'],width=round(float(np.ptp(V[:,1]))/1000,3),height=round(float(np.ptp(V[:,2]))/1000,3))
            return p
        n1=N*[-1,1,1]; par=d.get('parent')
        if centre:
            k=len(V); VV=np.vstack([V,V*[1,-1,1]]); i=np.arange(k); mir=np.where(V[:,1]==0,i,i+k); T2=mir[T]; TT=np.vstack([T[:,::-1],T2]); NN=np.concatenate([n1[:,::-1],n1*[1,-1,1]])
            cen=V[T][:,:,1]==0
            for A,fl in ((NN[:len(T)],cen[:,::-1]),(NN[len(T):],cen)):             # across the centre line the normals agree
                A[fl,1]=0; A[fl]/=np.linalg.norm(A[fl],axis=1)[:,None]+1e-9
            u,iv=np.unique(TT,return_inverse=True); mk(n.rstrip('_'),VV[u],iv.reshape(-1,3),NN,m+m,par)
        else:
            sub=lambda q,s: q if q in ('body','hatch',None) else q+s
            if n.endswith('_F') or n.endswith('_R') or n[-1]=='_' or n[-1]=='Q' or 1:
                sL=n+'L'; sR=n+'R'
            mk(sL,V,T[:,::-1],n1[:,::-1],m,sub(par,'L')); mk(sR,V*[1,-1,1],T,n1*[1,-1,1],m,sub(par,'R'))
    by={p.name:p for p in parts}
    for p in parts:
        V=p.V; sg=1 if p.V[:,1].mean()>0 else -1
        if p.name.startswith('door_'): k=V[:,0]>V[:,0].max()-60; p.pivot=(V[:,0].max(),sg*np.abs(V[k,1]).max(),V[:,2].min()+200); p.extras=dict(kind='door',hinge_axis=[0,1,0],open_angle=-65 if sg>0 else 65)
        if p.name=='hood': p.pivot=(V[:,0].min(),0,V[V[:,0]<V[:,0].min()+30][:,2].max()); p.extras=dict(kind='hood',hinge_axis=[1,0,0],open_angle=-50)
        if p.name=='hatch': p.pivot=(V[V[:,2]>V[:,2].max()-15][:,0].max(),0,V[:,2].max()); p.extras=dict(kind='hatch',hinge_axis=[1,0,0],open_angle=75)
        if p.name=='body': p.pivot=(0,0,0)
        if p.name.startswith('mirror_') : p.pivot=(p.V[:,0].mean(),sg*np.abs(p.V[:,1]).min(),p.V[:,2].mean()); p.extras=dict(kind='mirror',hinge_axis=[0,1,0])
    for cx,e in ((87,'F'),(343,'R')):
        for sg,s in ((1,'L'),(-1,'R')):
            hub=np.array([(215-cx)*10,sg*(742 if e=='F' else 738),314.])
            V,T,N,m=wheel(SEG,{'max':None,'ultra':850,'high':0,'medium':0}[LEVEL]); V=V*[1,sg,1]; N=N*[1,sg,1]
            if sg<0: T=T[:,::-1]; N=N[:,::-1]
            p=Part(f'wheel_{e}{s}',V+hub,T,m,tuple(hub),None,dict(kind='wheel',radius=.314,width=.225,spin_axis=[1,0,0],steer_axis=[0,1,0] if e=='F' else None,suspension_axis=[0,1,0],suspension_travel=[-.08,.06])); p.N=N; parts.append(p)
    return parts
if __name__=='__main__' and 'fin' not in sys.argv:
    import pickle; pickle.dump([dict(d,M=(lambda a:(a.vert_properties[:,:3],a.tri_verts))(d['M'].to_mesh())) for d in P],open('P_'+LEVEL+'.pkl','wb'))
if __name__=='__main__':
    t=time.time(); parts=finish(); bad=[]
    order=[p for p in parts if p.name=='body']+[p for p in parts if p.name!='body']
    for p in order:
        q=Part(p.name,*(lambda w:(w[0],w[1]))(weld(p.V,p.F)),p.mat); c=check(p)
        if p.name=='body': f=field(*((215-p.V[p.F].mean(1)[:,0]/10),*(p.V[p.F].mean(1)[:,1:]/10).T)); print('body faces outer',(abs(f)<.15).sum(),'near',((f<=-.15)&(f>-2)).sum(),'deep',(f<=-2).sum())
        if not c['closed'] and p.name.startswith(('wheel','mirror_','housing')): bad.append((p.name,c))
    print({p.name:len(p.F) for p in order if not p.name.endswith('R') or 'F' not in p.name}); print('triangles',sum(len(p.F) for p in parts),'parts',len(parts),'not closed',bad)
    write_glb(order,'golf6_'+LEVEL+'.glb',dict(brand='Volkswagen',title='Golf VI MK6 A6 5 K GTI 5 Door Hatchback 2009')); print(time.time()-t)

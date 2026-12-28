"""Vůle kardanu přistávacího motoru: nejmenší vzdálenost pohyblivých dílů od všeho kolem.

    pip install trimesh python-fcl scipy rtree networkx
    python3 tools/cad/kolize_tvc.py            (P1=cesta.stl vyzkouší jiný trup P1)

+X = tryska k CAD +X, +Y = tryska k CAD -Z (od serva Y). Horní špička a odjišťovací páka jsou pryč, klapky se nepočítají."""
import numpy as np, trimesh, fcl, itertools, glob, os, multiprocessing as mp
R=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../CAD/Daidalos_V2/')
rot=lambda p,d,a:trimesh.transformations.rotation_matrix(np.radians(a),d,p)
tr=lambda *v:trimesh.transformations.translation_matrix(v)
X,Y,Z=np.eye(3); O=(0,0,0); I=np.eye(4); PUL=rot(O,Y,180); SX=rot(O,X,-5)
def L(n,T=I,name=None):
    f=[p for s in('k_vyrobe','nakoupene','dalsi_kusy') for p in glob.glob(f'{R}*/{s}/{n}.stl')] if '/' not in n else [R+n+'.stl']
    assert len(f)==1,(n,f); m=trimesh.load(f[0]); m.apply_transform(T); return m
def cyl(r,h,c,ax):
    m=trimesh.creation.cylinder(r,h,sections=64)
    if ax=='x': m.apply_transform(rot(O,Y,90))
    if ax=='y': m.apply_transform(rot(O,X,90))
    m.apply_translation(c); return m
P={}   # jmeno: (skupina, mesh)
def add(g,n,T=I,name=None,m=None): P[name or n]=(g,m if m is not None else L(n,T))
P1=os.environ.get('P1','trup_P1_v6')
P['P1']=('B',trimesh.load(P1) if P1.endswith('.stl') else L(P1))
P2=os.environ.get('P2','trup_P2_v5'); P['P2']=('B',trimesh.load(P2) if P2.endswith('.stl') else L(P2))
for n in('dolni_spicka_v3','odjisteni_paka_v2','servo_Y','dvirka_ariadna_v3','rbf_kryt','rbf_pin'): add('B',n)
add('B','01_spicka/nakoupene/odjisteni_servo',name='servo_spicky'); add('B','odjisteni_servo_packa_v2')
del P['odjisteni_paka_v2']                                   # odletí se špičkou
for n in('cep_Y','drzak_loziska_Y'): add('J',n); add('J',n,PUL,n+'_2')
add('J','lozisko_Y1');add('J','lozisko_Y2')
add('R','tvc_ram_osy_Y_v3'); add('R','servo_X',SX)
for n in('cep_X','lozisko_X','drzak_loziska_X'): add('K',n); add('K',n,PUL,n+'_2')
add('M','tvc_drzak_motoru_v3')
for n in('motor_pristani_trubka','motor_pristani_zatka','motor_pristani_tryska','servo_klapek','pripojeni_k_motoru_1','pripojeni_k_motoru_2'): add('M',n,PUL)
add('XH','servo_X_paka_v5',SX); add('XL','servo_X_tahlo_v2')
add('YH','servo_Y_paka_v2'); add('YL','servo_Y_tahlo_v2')
KR=[tr(-5,95,31.3),tr(9,95,31.3),rot(O,Y,90),None]
KR[2]=tr(36.4,-26,0)@rot(O,Y,90);KR[3]=tr(23.1,-26,34.9)@rot(O,Y,90)
for k,(g,n) in enumerate((('M','krytka_motor'),('XH','krytka_pakaX'),('R','krytka_ram'),('YH','krytka_pakaY'))): add(g,'krytka_tahla_M3_v2',KR[k],n)
P['hlava_Y']=('YH',cyl(2.85,1.65,(16.5+1.65/2,-41.13,34.85),'x'))      # šrouby pák v CADu chybí
P['hlava_X']=('XH',cyl(2.75,.3,(14,146.02,29.85),'z'))
FBY=dict(S=(20,-41.13,34.85),P0=(20,-26.,34.85),Q0=(20,-26.,0),d=X)
FBX=dict(S=(14,146.02,30),P0=(9,95.,30),Q0=(-5,95.,30),d=Z)
def four(S,P0,Q0,d,q):
    S,P0,Q0=map(np.array,(S,P0,Q0)); S,P0,Q0=[v.astype(float) for v in(S,P0,Q0)]
    e1=np.cross(d,[1,0,0]) if abs(d[0])<.9 else np.cross(d,[0,1,0]); e2=np.cross(d,e1); p=lambda v:np.array([v@e1,v@e2])
    Q=(rot(O,d,q)@np.r_[Q0,1])[:3]; h=np.linalg.norm(p(P0-S)); l=np.linalg.norm(p(Q0-P0))
    v=p(Q-S); D=np.linalg.norm(v); a=(h*h-l*l+D*D)/2/D; k=np.sqrt(h*h-a*a); u=v/D; pr=np.array([-u[1],u[0]])
    v0=p(Q0-S);w=p(P0-S); sg=np.sign(v0[0]*w[1]-v0[1]*w[0]); P2=a*u+sg*k*pr
    an=lambda v:np.degrees(np.arctan2(v[1],v[0])); s=(an(P2)-an(w)+180)%360-180
    Th=rot(S,d,s); Pn=(Th@np.r_[P0,1])[:3]
    lk=(an(p(Q-Pn))-an(p(Q0-P0))+180)%360-180
    return s,Th,tr(*(Pn-P0))@rot(P0,d,lk)
def pose(tx,ty):
    A=rot(O,X,ty); M=A@rot(O,Z,tx); sy,Hy,Ly=four(**FBY,q=ty); sx,Hx,Lx=four(**FBX,q=tx)
    return dict(B=I,J=I,R=A,K=A,M=M,XH=A@Hx,XL=A@Lx,YH=Hy,YL=Ly),(sx,sy)
def bvh(m):
    b=fcl.BVHModel(); b.beginModel(len(m.vertices),len(m.faces)); b.addSubModel(m.vertices,m.faces); b.endModel(); return b
OB={}
def ob(n):
    if n not in OB: OB[n]=fcl.CollisionObject(bvh(P[n][1]),fcl.Transform())
    return OB[n]
def setp(T):
    for n,(g,_) in P.items(): ob(n).setTransform(fcl.Transform(T[g][:3,:3],T[g][:3,3]))
def bb(n,T):
    b=P[n][1].bounds; c=np.array(list(itertools.product(*b.T))); c=c@T[:3,:3].T+T[:3,3]; return c.min(0),c.max(0)
def dist(a,b):
    if fcl.collide(ob(a),ob(b),fcl.CollisionRequest(),fcl.CollisionResult()): return 0.,None
    r=fcl.DistanceResult(); d=fcl.distance(ob(a),ob(b),fcl.DistanceRequest(enable_nearest_points=True),r); return d,np.round(r.nearest_points[0],1)
JOINT={frozenset(q) for q in(('J','B'),('J','R'),('K','R'),('K','M'),('K','J'),('XH','XL'),('YH','YL'),('XL','M'),('YL','R'))}
def near(tx,ty,lim=2.,only=None):
    T,_=pose(tx,ty); setp(T); B={n:bb(n,T[P[n][0]]) for n in P}; o=[]
    for a,b in itertools.combinations(P,2):
        ga,gb=P[a][0],P[b][0]
        if ga==gb or frozenset((ga,gb)) in JOINT or {a,b} in({'servo_X','servo_X_paka_v5'},{'servo_Y','servo_Y_paka_v2'},{'servo_X','hlava_X'},{'servo_Y','hlava_Y'}): continue
        if only and only not in(a,b): continue
        A,C=B[a],B[b]
        if np.any(A[0]-lim>C[1]) or np.any(C[0]-lim>A[1]): continue
        d,p=dist(a,b)
        if d<lim: o.append((round(d,2),a,b,None if p is None else p.tolist()))
    return sorted(o,key=lambda q:q[0])

def job(q): return q,near(*q,1.5)
def hranice(q):
    """Největší násobek směru q (krok 0,05 °), při kterém se ještě nic nedotýká."""
    k=4.5
    while k<9 and not [1 for t in near(q[0]*k,q[1]*k,.02) if t[0]<=0]: k+=.05
    return q,round(k-.05,2)
if __name__=='__main__':
    with mp.Pool(4) as p:
        for u,krok in ((5,1.),(4.5,1.5)):
            g=[float(v) for v in np.arange(-u,u+.01,krok)]; W={}
            for q,r in p.imap_unordered(job,[(x,y) for x in g for y in g]):
                for d,a,b,_ in r:
                    if (a,b) not in W or d<W[a,b][0]: W[a,b]=(d,q)
            print(f'celý čtverec ±{u}°, nejmenší vůle v mm:')
            for k,(d,q) in sorted(W.items(),key=lambda t:t[1][0]):
                if d<1: print('  %.2f'%d,' ~ '.join(k),'při X, Y =',q)
        print('dotyk až za (X, Y ve °):')
        for q,k in p.imap(hranice,((1,0),(-1,0),(0,1),(0,-1),(1,1),(-1,1),(1,-1),(-1,-1))): print('  ',tuple(round(v*k,2) for v in q))
    print('servo X při X = -5 / +5: %.2f / %.2f°'%tuple(four(**FBX,q=q)[0] for q in(-5,5)))

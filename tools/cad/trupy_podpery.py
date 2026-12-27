"""Trupy P1 až P4 upravené tak, aby se při tisku podepřely co nejvíc samy.
Poloha tisku: P1 a P3 špičkovým koncem (menší y) na podložku, P2 a P4 zadním koncem.
python trupy_podpery.py P1|P2|P3|P4 vstup vystup   (cesty bez přípony, čte i píše STEP a STL)"""
import sys,numpy as np,trimesh,cadquery as cq
V=cq.Vector;S=cq.Solid;Y=V(0,1,0);B=trimesh.boolean;R0=49.6;RM=50.1
cy=lambda r,a,b:S.makeCylinder(r,b-a,V(0,a,0),Y)
box=lambda x0,x1,y0,y1,z0,z1:S.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))
rot=lambda s,a:s.rotate(V(0,0,0),V(0,1,0),-a)                       # úhel roste od +X k +Z
def hran(p,o,u,n,t):
    """Hranol z obrysu p=[(a,y)], a běží ve směru u od bodu o, vytažený o t ve směru n."""
    w=[V(o[0]+a*u[0],b,o[1]+a*u[1]) for a,b in p]
    return S.extrudeLinear(cq.Wire.makePolygon(w,close=True),[],V(n[0]*t,0,n[1]*t))
def toc(p):return cq.Workplane('XY').polyline(p).close().revolve(360,(0,0,0),(0,1,0)).val()
one=lambda s:sorted(s.Solids(),key=lambda q:-q.Volume())[0]
def tm(k):
    v,f=k.tessellate(.01,.1);q=trimesh.Trimesh([p.toTuple() for p in v],f);q.merge_vertices()
    if q.volume<0:q.invert()
    assert q.is_watertight,'nastroj neni uzavreny';return q
def plocha(t,y,x,z):
    """Rovná plocha dílu kolmá na osu ve výšce y se středem u (x,z)."""
    F=[f for f in t.Faces() if f.geomType()=='PLANE' and abs(abs(f.normalAt().y)-1)<1e-3 and abs(f.Center().y-y)<.03]
    return min(F,key=lambda f:(f.BoundingBox().center.x-x)**2+(f.BoundingBox().center.z-z)**2)
def pod(f,s,h):                                                           # plocha vytažená o h k podložce (s = směr k podložce)
    return S.extrudeLinear(f.outerWire(),f.innerWires(),V(0,s*(h+.3),0)).translate(V(0,-s*.3,0))
def klin(f,s,u,p0,h=99.,L=None):
    """Klín 45° pod plochou f: hloubka roste ve směru u od místa p0. L = hloubka klínu v p0 (pro oblouk z obou stran, záporný směr)."""
    y=f.Center().y;q=[(p0-1,y-s*1),(p0-1,y-s*1+0),(p0+70,y-s*1),(p0+70,y+s*70),(p0,y)]
    q=[(p0-.0,y-s*1),(p0+70,y-s*1),(p0+70,y+s*70),(p0,y)]
    n=(-u[1],u[0]);k=pod(f,s,min(h,60)).intersect(hran(q,(-n[0]*70,-n[1]*70),u,n,140.))
    return k.intersect(cy(RM,y-61,y+61))
def P1(t):
    C=[];A=[];D=[];s=-1
    # ucha horních vzpěr: náběh 45° od zaoblení ucha dolů ke stěně
    c=(58.,97.);r=7.;p=(c[0]+r*.7071,c[1]-r*.7071);k0=p[1]-(p[0]-50.)
    for d in range(4):
        a=np.radians(45+90*d);u=(np.cos(a),np.sin(a));n=(-u[1],u[0])
        for w in (5.31,-11.99):A.append(hran([(50.,k0),p,(p[0]-1.5,p[1]+1.5),(57,93.),(50.,93.)],(n[0]*w,n[1]*w),u,n,6.68))
    # bloky ložisek kardanu a prstenec kolem nich: klín 45° až na stěnu, vnitřní hrana sražená o 5 mm
    y=-18.38;F=[plocha(t,y,x,z) for x,z in ((-28,-2),(31,5),(-2.6,-45.6),(12.5,-44.7))]
    kuz=lambda q:cy(RM,y-20,y+2).cut(toc([(0,y-60),(0,y+3),(q,y+3),(q,y),(q+60,y-60)]))
    for f in F:                                                           # mimo servo odjištění nohou (x 4 až 34, z pod -24)
        for k in pod(f,s,16).intersect(kuz(45.)).intersect(cy(RM,-60,20)).cut(box(4.,34.,-60,-18.3,-60,-24)).Solids():A.append(k)
    c5=5.
    for f,u in ((F[0],(-1,0)),(F[1],(1,0))):
        g=klin(f,s,u,36.3+c5).intersect(box(-60,60,-60,20,-26,26))
        A+=g.Solids()
        C.append(hran([(35,y-1),(36.3+c5+1,y-1),(36.3+c5,y),(36.3,y+c5),(35,y+c5)],(0 if u[0]>0 else 0,-26*1.),u,(0,1),52.))
    return C,A,D
def P2(t):
    C=[];A=[];D=[];s=1
    for z in (20.,-36.):C.append(box(-1.,3.4,181.,192.4,z,z+16))          # zobáčky nad hranou desky Ariadny kratší, deska končí u x=4,6
    y=192.2;f=plocha(t,192.2,6.8,29.4);A+=klin(f,s,(1,0),6.2).intersect(box(0,13.6,150,260,24,33.8)).Solids()   # před x=6 leží deska Ariadny
    f=plocha(t,191.6,8.8,-4.9);A+=klin(f,s,(1,0),6.2).intersect(box(0,13.6,150,260,-32.8,-23.72)).cut(box(0,9.8,191.7,230,-26.6,-23)).Solids()   # a vývody konektoru
    for z in (-28.7,29):                                                  # oblouk mezi sloupkem desky a stěnou
        f=plocha(t,191.6,30.3,z);y=191.6
        A+=klin(f,s,(-1,0),-(17.2+10)).Solids()
        A+=pod(f,s,12).intersect(cy(RM,y-1,y+15).cut(toc([(0,y-2),(0,y+60),(R0-10+60,y+60),(R0-10,y),(R0-10,y-2)]))).Solids()
    f=plocha(t,191.6,8.8,-4.9);g=box(12.9,18,150,260,-23.8,24.1)                  # příčka mezi sloupky desky: oblouk do špičky
    for u,p in (((0,1),0.15),((0,-1),-.15)):
        k=pod(f,s,30).intersect(g).intersect(hran([(p-.1 if u[1]>0 else -p+.1-.2,190),(40,190),(40,260),(23.9 if 0 else 24.,215.7),(0.05,191.61)],(0,0),u,(1,0),30.));A+=k.Solids()
    for y in (197.2,245.1):                                               # příčky od sloupků ke stěně
        for z in (-40.8,41.3):
            f=plocha(t,y,15.1,z);b=f.BoundingBox();q=min(abs(b.zmin),abs(b.zmax));u=(0,-np.sign(z))
            A+=klin(f,s,u,-(q+6.5)).Solids()
            A+=pod(f,s,9).intersect(cy(RM,y-1,y+12).cut(toc([(0,y-2),(0,y+60),(R0-6.5+60,y+60),(R0-6.5,y),(R0-6.5,y-2)]))).Solids()
    b=plocha(t,240.02,25.7,1.4).innerWires()[0].BoundingBox();A.append(box(b.xmin-.5,b.xmax+.5,239.57,239.97,b.zmin-.5,b.zmax+.5))
    return C,A,D
def P3(t):
    C=[];A=[];D=[];s=-1
    for y,x,z,u,p0 in ((348.,-42.6,12,(-1,0),37.),(381.,-42.4,-17,(-1,0),37.),(381.,-43,12,(-1,0),37.),(445.7,42.7,-8.4,(1,0),36.),(445.7,42.7,8.4,(1,0),36.)):
        A+=klin(plocha(t,y,x,z),s,u,p0).Solids()
    y=463.41;f=plocha(t,y,-32,0)
    for z in (-21.5,0.,21.5):                                             # tři žebra pod policí
        k=hran([(14.,y+.5),(14.,y-1.2),(RM,y-1.2-(RM-14.)*1.),(RM,y+.5)],(0,z-.65),(-1,0),(0,1),1.3)
        if z==0:k=k.cut(box(-31.,-17.,y-4.5,y+.0,-3,3))
        A.append(k.intersect(cy(RM,400,470)))
    for w in f.innerWires():
        b=w.BoundingBox();A.append(box(b.xmin-.5,b.xmax+.5,y,y+.4,b.zmin-.5,b.zmax+.5))
    return C,A,D
def P4(t):
    C=[];A=[];D=[];s=1;RI=25.8
    # rovná přepážka mimo střed a pět svislých žeber pryč
    C.append(cy(R0,598.5,649.).cut(cy(RI-.5,640.,650.)).cut(cy(10.05,590.,641.)))
    # místo nich kužel 45°: od spodku lůžka motoru ke stěně
    T=2.4*2**.5;yb=656.;q=lambda r:yb+(r-RI)
    k=toc([(RI-1,q(RI-1)),(RI,q(RI)),(RM,q(RM)),(RM,q(RM)-T-3),(R0-3,q(R0-3)-T),(RI+4,q(RI+4)-T),(RI,q(RI)-T-5),(RI-1,q(RI)-T-5)])
    for a,w in OKNA:                                                      # okna na dráty se stropem do špičky
        k=k.cut(rot(okno(w),a))
    A.append(one(k))
    C.append(toc([(22.,q(22.)),(RI+.0,q(RI)),(RI,q(RI)+2),(22.,q(RI)+2)]))                                 # spodek lůžka motoru navazuje na kužel
    A.append(rot(t.intersect(cy(RM,546.,599.).cut(cy(45.,540,605))),60).translate(V(0,52,0)))             # síť žeber se opakuje po 26 mm a 30°
    return C,A,D
OKNA=[]
def okno(w):
    h=w/2;r0,r1=44.,36.;r2=r1-(h-2.5)/2**.5                                  # rovné boky, pak 45° v ploše kužele, nahoře 5 mm rovně
    return S.extrudeLinear(cq.Wire.makePolygon([V(r0,600,-h),V(r0,600,h),V(r1,600,h),V(r2,600,2.5),V(r2,600,-2.5),V(r1,600,-h)],close=True),[],V(0,110,0))
if __name__=='__main__':
    d,i,o=sys.argv[1:4];t=one(cq.importers.importStep(i+'.step').val());m=trimesh.load(i+'.stl');vm=m.volume;v0=t.Volume(1e-6)
    if d=='P4':OKNA[:]=[(100.,23.),(245.,15.),(316.,17.5)]
    C,A,D=globals()[d](t);A=[a for a in A if a.Volume()>10]
    print(d,'pridavky cm3',[round(a.Volume()/1e3,2) for a in A])
    if C:m=B.difference([m]+[tm(k) for k in C],engine='manifold')
    m=B.union([m]+[tm(k) for k in A],engine='manifold')
    if D:m=B.difference([m]+[tm(k) for k in D],engine='manifold')
    m.merge_vertices();L=[p for p in m.split(only_watertight=False) if abs(p.volume)>5]   # zahodí nulové slupky po řezech
    m=trimesh.util.concatenate(L);m.export(o+'.stl');m=trimesh.load(o+'.stl');L=m.split(only_watertight=False)
    print(d,'STL uzavrene',m.is_watertight,'casti',[round(float(p.volume),1) for p in L],m.extents.round(2),'zmena objemu %.2f g'%((m.volume-vm)*1.24e-3),flush=True)
    def krok(t,k,plus):                                                   # OCC občas tiše selže, proto se zkouší víc tolerancí
        for tol in (None,1e-3,1e-4,1e-2,5e-3):
            try:n=t.fuse(k,tol=tol) if plus else t.cut(k,tol=tol)
            except Exception:continue
            dv=n.Volume()-t.Volume()
            if n.isValid() and (-.01*k.Volume()-1<=dv<=k.Volume()*1.01+1 if plus else -k.Volume()*1.01-1<=dv<=1) and (not plus or dv>.05*k.Volume()):return n
        c=k.Center();k2=k.translate(c*-1).scale(.9985).translate(c)              # pak o chlup menší nástroj, ať plochy neleží na sobě
        for tol in (None,1e-3):
            try:n=t.fuse(k2,tol=tol) if plus else t.cut(k2,tol=tol)
            except Exception:continue
            dv=n.Volume()-t.Volume()
            if n.isValid() and (0<dv<=k.Volume()*1.01+1 if plus else -k.Volume()*1.01-1<=dv<0):return n
        print(d,'STEP: nepovedl se nastroj',round(k.Volume(),1),k.Center().toTuple());return t
    for k in C:t=krok(t,k,0)
    for k in A:t=krok(t,k,1)
    for k in D:t=krok(t,k,0)
    s=sorted(t.Solids(),key=lambda q:-q.Volume());print(d,'STEP teles',[round(q.Volume(),2) for q in s],'platne',s[0].isValid(),'zmena %.2f g'%((s[0].Volume(1e-6)-v0)*1.24e-3))
    a=cq.Assembly();a.add(s[0],name=o.split('/')[-1],color=cq.Color(.72,.75,.8));a.export(o+'.step')

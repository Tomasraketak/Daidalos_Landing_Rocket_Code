"""Držáky bočních tyčí v4: krček na celou šířku oka, vybrání jen podle skutečné hrany trupu P1 (po 0,5 mm šířky)."""
from zaklad import *
import cadquery as cq
from shapely.geometry import Polygon,box,Point
from shapely.ops import unary_union
from shapely import affinity as af
KON,V,R0,DZ=122.5,.22,4.5,.5
pl=lambda z:cq.Plane(origin=tuple(M[:3,:3].T@[0,0,z]),xDir=tuple(M[0,:3]),normal=tuple(M[2,:3]))
P=lambda x,y,z:cq.Vector(*(M[:3,:3].T@[x,y,z]))
Pt=tm('04_trup_P1/k_vyrobe/trup_P1_v5.stl')
def rez(z):
    p=None
    for e in sorted((Polygon(e[:,:2]).buffer(0) for e in Pt.section([0,0,1],[0,0,z]).discrete),key=lambda q:-q.area):p=e if p is None else p.symmetric_difference(e)
    return p.intersection(box(44,-60,60,-52))
KRC=Polygon([(42.95,-46.2),(47,-49),(51.7,-47),(52.4,-44),(52.4,-37),(50.5,-34),(44.5,-34),(42.95,-36)])
if __name__=='__main__':
    P1=man(Pt).trim_by_plane([1,0,0],35).trim_by_plane([0,-1,0],20);uh=np.arange(112,KON+.01,.25)
    for n,sg in(('A',-1),('B',1)):
        D=P(*(DA if n=='A' else DB))
        s=max(cq.importers.importStep(C+'05_nohy/nepouzivat/drzak_vzpery_%s_v2.step'%n).val().Solids(),key=lambda q:q.Volume()).translate(D);v=s.Volume()
        f=[f for f in s.Faces() if f.geomType()=='CYLINDER' and abs(f._geomAdaptor().Cylinder().Radius()-3.05)<.02][0]._geomAdaptor().Cylinder().Axis()
        A0=cq.Vector(f.Location().X(),f.Location().Y(),f.Location().Z());AD=cq.Vector(f.Direction().X(),f.Direction().Y(),f.Direction().Z());AD=AD*(1 if AD.y>0 else -1)
        yd=[(g.Center()-A0).dot(AD) for g in s.Faces() if g.geomType()=='PLANE' and abs(g.normalAt().dot(AD))>.999 and g.Center().y<-40][0]
        tr_=s.intersect(cq.Workplane('XY').box(400,60,400).translate((0,-38.3+30,0)).val());tr_=max(tr_.Solids(),key=lambda q:q.Volume())
        z0,z1=sorted((sg*28.5,sg*38.5));ks=[]
        for a in np.arange(z0,z1-.01,DZ):
            prof=unary_union([rez(q) for q in np.linspace(a+.02,a+DZ-.02,4)]).buffer(V,quad_segs=8)
            U=unary_union([af.rotate(prof,g,origin=tuple(H)) for g in uh]);oko=R0
            if abs(a+DZ/2)<29:oko=R0-.45           # sražení proti rádiusu u ouška P1
            q=unary_union([KRC,Point(H).buffer(oko,quad_segs=24)]).difference(U).simplify(.012);q=max(q.geoms,key=lambda g:g.area) if q.geom_type!='Polygon' else q
            ks.append(cq.Workplane(pl(a)).polyline(list(q.exterior.coords)[:-1]).close().extrude(DZ).val())
        r=ks[0].fuse(*ks[1:]);print(n,'krček',r.isValid(),len(r.Solids()),round(r.Volume(),1),round(sum(k.Volume() for k in ks),1))
        r=r.fuse(tr_);w=max(r.Solids(),key=lambda q:q.Volume());print('  + trubka',r.isValid(),len(r.Solids()),round(w.Volume(),1))
        w=w.cut(cq.Solid.makeCylinder(3.05,40,A0+AD*yd,AD)).cut(cq.Solid.makeCylinder(2,14,P(H[0],H[1],z0-2),P(0,0,1)));w=max(w.Solids(),key=lambda q:q.Volume())
        q=w.translate(D*-1);print('  objem v2 %.0f -> v4 %.0f'%(v,q.Volume()),q.isValid(),len(q.Faces()))
        a=cq.Assembly();a.add(q,name='drzak_vzpery_%s_v4'%n);a.export('drzak_vzpery_%s_v4.step'%n)
        for tol in((.01,.08),(.015,.1),(.02,.12),(.006,.06),(.03,.15),(.008,.2)):
            q.exportStl('drzak_vzpery_%s_v4.stl'%n,*tol);t=trimesh.load('drzak_vzpery_%s_v4.stl'%n)
            if t.is_watertight:break
        print('  uzavřené',t.is_watertight,len(t.split()),t.volume)
        t.apply_transform(M);k=man(t).translate(DA if n=='A' else DB)
        print('  průřez',[(y,round(k.rotate([90,0,0]).slice(y).area(),1)) for y in(-48,-46,-45,-44,-43,-42,-41,-40,-39,-38,-37,-35)])
        for g in(0,10,30,60,90,110,117,119,120,121,122,123,124,125,126):
            G=tr(k,np.radians(g),H);i=G^P1;print('  ',g,round(i.volume(),3),round(G.min_gap(P1,3),2),[[round(x,1) for x in q.bounding_box()] for q in i.decompose()][:2])

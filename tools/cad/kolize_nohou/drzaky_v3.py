"""Držáky bočních tyčí v3: vůle proti trupu P1 v celém rozsahu vyklopení (oko, bok a mělká kapsa pod krčkem)."""
from zaklad import *
import cadquery as cq
from shapely.geometry import Polygon,box,Point
from shapely.ops import unary_union
from shapely import affinity as af
KON,V,R0=123.5,.3,4.5
pl=lambda z:cq.Plane(origin=tuple(M[:3,:3].T@[0,0,z]),xDir=tuple(M[0,:3]),normal=tuple(M[2,:3]))
P=lambda x,y,z:cq.Vector(*(M[:3,:3].T@[x,y,z]))
def kv(x0,x1,y0,y1,z0,z1): return cq.Workplane(pl(z0)).polyline([(x0,y0),(x1,y0),(x1,y1),(x0,y1)]).close().extrude(z1-z0).val()
Pt=tm('04_trup_P1/k_vyrobe/trup_P1_v5.stl')
def rez(z):
    p=None
    for e in sorted((Polygon(e[:,:2]).buffer(0) for e in Pt.section([0,0,1],[0,0,z]).discrete),key=lambda q:-q.area):p=e if p is None else p.symmetric_difference(e)
    return p.intersection(box(44,-60,60,-52))
ZONY=((27.,30.2),(30.2,31.7),(31.7,35.3),(35.3,36.8),(36.8,40.))   # hranice mimo povrch díry na tyč, jinak OCC řez selže
if __name__=='__main__':
    P1=man(Pt).trim_by_plane([1,0,0],35).trim_by_plane([0,-1,0],20)
    for n,sg in(('A',-1),('B',1)):
        d=DA if n=='A' else DB;D=cq.Vector(*(M[:3,:3].T@d))
        s=max(cq.importers.importStep(C+'05_nohy/nepouzivat/drzak_vzpery_%s_v2.step'%n).val().Solids(),key=lambda q:q.Volume()).translate(D);v=s.Volume()
        # zesílení krčku na straně k trupu: hranol v šířce oka, mimo obě díry
        z0,z1=sorted((sg*28.5,sg*38.5));kr=cq.Workplane(pl(z0)).polyline([(42.95,-46.2),(47,-46.2),(47,-34),(44.5,-34),(42.95,-36)]).close().extrude(10).val()
        f=[f for f in s.Faces() if f.geomType()=='CYLINDER' and abs(f._geomAdaptor().Cylinder().Radius()-3.05)<.02][0]._geomAdaptor().Cylinder().Axis()
        A0=cq.Vector(f.Location().X(),f.Location().Y(),f.Location().Z());AD=cq.Vector(f.Direction().X(),f.Direction().Y(),f.Direction().Z());AD=AD*(1 if AD.y>0 else -1)
        dna=[g for g in s.Faces() if g.geomType()=='PLANE' and abs(g.normalAt().dot(AD))>.999];yd=min((g.Center()-A0).dot(AD) for g in dna if 5<g.Area()<32) if dna else None
        print(n,'dno díry na tyč y',round((A0+AD*yd).y,2),[(round(g.Center().y,1),round(g.Area(),1)) for g in dna])
        kr=kr.cut(cq.Solid.makeCylinder(3.05,40,A0+AD*yd,AD)).cut(cq.Solid.makeCylinder(2,12,P(H[0],H[1],z0-1),P(0,0,1)))
        s=s.fuse(kr);s=max(s.Solids(),key=lambda q:q.Volume());print('  zesíleno',round(s.Volume(),1),s.isValid());r=s
        for z,z2 in ZONY:
            a_,b_=sorted((sg*z,sg*z2));prof=unary_union([rez(q) for q in np.linspace(a_+.02,b_-.02,9)]).buffer(V)
            U=unary_union([af.rotate(prof,g,origin=tuple(H)) for g in np.arange(112,KON+.01,.25)]).simplify(.01)
            for p in([U] if U.geom_type=='Polygon' else U.geoms):
                p=p.difference(Point(H).buffer(R0+.02))
                for p in([p] if p.geom_type=='Polygon' else p.geoms):
                    if p.area<.02:continue
                    for e,sm in((0,.01),(.013,.02),(.027,.03),(.041,.015)):
                        t=cq.Workplane(pl(a_-e)).polyline(list(p.simplify(sm).exterior.coords)[:-1]).close().extrude(b_-a_+2*e).val();q=r.cut(t);w=q.Volume();u=r.intersect(t).Volume()
                        if q.isValid() and abs(r.Volume()-u-w)<.05:r=max(q.Solids(),key=lambda q:q.Volume());break
                    else:print('řez selhal',z)
        zz=sorted((sg*27.5,sg*39.5));N3=P(0,0,1)
        shell=cq.Workplane(pl(zz[0])).center(*H).circle(7).circle(R0).extrude(12).val().cut(kv(30,65,-44.8,-20,zz[0]-1,zz[1]+1))
        hr=P(H[0],H[1],min(sg*28.5,sg*29.1));k1,k2=(8,4) if sg<0 else (4,8)
        hrana=cq.Solid.makeCylinder(8,.6,hr,N3).cut(cq.Solid.makeCone(R0-.6 if sg>0 else R0,R0 if sg>0 else R0-.6,.6,hr,N3)).cut(kv(30,65,-44.8,-20,zz[0]-1,zz[1]+1))
        for tool in(shell,hrana,cq.Solid.makeCylinder(8.6,8.5,P(H[0],H[1],min(sg*20,sg*28.5)),N3)):
            q=r.cut(tool);print(' ',round(r.Volume(),1),round(q.Volume(),1),q.isValid());r=max(q.Solids(),key=lambda q:q.Volume())
        q=r.translate(D*-1);print(n,'objem',round(v,1),'->',round(q.Volume(),1),q.isValid())
        a=cq.Assembly();a.add(q,name='drzak_vzpery_%s_v3'%n);a.export('drzak_vzpery_%s_v3.step'%n);
        for tol in((.01,.08),(.015,.1),(.02,.12),(.006,.06),(.03,.15),(.008,.2)):
            q.exportStl('drzak_vzpery_%s_v3.stl'%n,*tol);t=trimesh.load('drzak_vzpery_%s_v3.stl'%n)
            if t.is_watertight:break
        print(' uzavřené',t.is_watertight,len(t.split()))
        t.apply_transform(M);k=man(t).translate(d)
        for g in(0,10,30,60,90,110,117,120,122,123.5,124.5,125.5,127):
            G=tr(k,np.radians(g),H);i=G^P1;print('  ',g,round(i.volume(),3),round(G.min_gap(P1,3),2),[[round(x,1) for x in q.bounding_box()] for q in i.decompose()][:2])

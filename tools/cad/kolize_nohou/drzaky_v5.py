"""Držáky bočních tyčí v5: hladký tvar. Trubka je proti díře pro tyč posunutá o 0,5 mm od hrany trupu P1, takže žádné vybrání není potřeba."""
from zaklad import *
import cadquery as cq
R,E,RO=4.8,.5,4.5           # poloměr trubky, její posunutí od P1, poloměr oka
SK=13.                       # odtud je pata pod celou trubkou (blíž k oku by vadila P1)
V=lambda a:cq.Vector(*(M[:3,:3].T@np.asarray(a,float)))
big=lambda s:max(s.Solids(),key=lambda q:q.Volume())
def drzak(n):
    sg=-1 if n=='A' else 1;D=DA if n=='A' else DB
    s=cq.importers.importStep(C+'05_nohy/nepouzivat/drzak_vzpery_%s_v1.step'%n).val().translate(V(D))
    a=[f for f in s.Faces() if f.geomType()=='CYLINDER' and abs(f._geomAdaptor().Cylinder().Radius()-3.05)<.02][0]._geomAdaptor().Cylinder().Axis()
    q,u=(M[:3,:3]@[g.X(),g.Y(),g.Z()] for g in(a.Location(),a.Direction()));u=u*np.sign(u[1]);q=q+u*(H[1]-q[1])/u[1]
    st=[(M[:3,:3]@np.array(g.Center().toTuple())-q)@u for g in s.Faces() if g.geomType()=='PLANE' and abs((M[:3,:3]@np.array(g.normalAt().toTuple()))@u)>.999]
    kon=max(st);dno=min((M[:3,:3]@np.array(p.toTuple())-q)@u for g in s.Faces() if g.geomType()=='CYLINDER' and abs(g._geomAdaptor().Cylinder().Radius()-3.05)<.02 for p in g.tessellate(.01,.1)[0])   # dno díry pro tyč a konec trubky
    z=[(M[:3,:3]@np.array(p.toTuple()))[2] for p in(v.Center() for v in s.Vertices())];zb=sg*38.5;zt=sg*28.5
    f=np.array([u[0],u[1],0]);f/=np.linalg.norm(f);w=np.array([f[1],-f[0],0]);up=np.array([0,0,-sg])   # podél, k hraně P1, nahoru při tisku
    B=np.array([H[0],H[1],zb]);xd=V(f);rovina=cq.Plane(origin=V(B),xDir=xd,normal=V(up));k=float(np.dot(np.cross(up,f),w))  # +1/-1 orientace w v rovině
    ex=lambda pts,h0,h1:cq.Workplane(rovina).workplane(offset=h0).polyline([(x,y*k) for x,y in pts]).close().extrude(h1-h0).val()
    kr=lambda r,h0,h1:cq.Workplane(rovina).workplane(offset=h0).circle(r).extrude(h1-h0).val()
    tr_=cq.Solid.makeCylinder(R,kon+3,V(q-w*E),V(u))
    ha=lambda x:abs(zb-q[2])+x*abs(u[2]);yi,yo=R-E,-R-E;K=kon+3
    # pata sahá až k ose trubky, která se od podložky zvedá
    kl=cq.Workplane(cq.Plane(origin=V(B+w*yo),xDir=xd,normal=V(np.cross(f,up)))).polyline([(0,0),(K,0),(K,ha(K)),(0,ha(0))]).close()
    kl=kl.extrude(float(np.dot(np.cross(f,up),w))*(yi-yo)).val()
    pata=ex([(0,yo),(K,yo),(K,yi),(SK+2.5,yi),(SK,.6),(0,.6)],0,ha(K)).intersect(kl)
    t=tr_.fuse(pata)
    # obrys shora: tečny z oka na boky trubky
    def tec(P,s_):
        d=np.hypot(*P);b=np.arctan2(P[1],P[0])+s_*np.arccos(RO/d);return RO*np.cos(b),RO*np.sin(b)
    p1,p2=tec((9,yo),-1),tec((K,yi+.02),1)
    wp=cq.Workplane(rovina).moveTo(p1[0],p1[1]*k).lineTo(9,yo*k).lineTo(K,yo*k).lineTo(K,(yi+.02)*k).lineTo(p2[0],p2[1]*k).threePointArc((-RO,0),(p1[0],p1[1]*k)).close().extrude(20).val()
    t=big(t.intersect(wp));t=big(t.fuse(cq.Workplane(obj=kr(RO,0,10)).faces(cq.selectors.DirectionMinMaxSelector(V(up),True)).edges().chamfer(.5).val()).clean())
    t=t.cut(cq.Solid.makeCylinder(3.05,60,V(q+u*dno),V(u))).cut(cq.Solid.makeCylinder(2,14,V([*H,zb-sg*-2]),V(up)))
    t=t.intersect(cq.Workplane(cq.Plane(origin=V(q+u*kon),xDir=V(w),normal=V(-u))).rect(60,60).extrude(60).val())
    return big(t).translate(V(D)*-1),q,u,w,dno,kon,z
if __name__=='__main__':
    P1=man(tm('04_trup_P1/k_vyrobe/trup_P1_v6.stl')).trim_by_plane([1,0,0],35).trim_by_plane([0,-1,0],20)
    for n in 'AB':
        s,q,u,w,dno,kon,z=drzak(n);print(n,s.isValid(),len(s.Solids()),'ploch',len(s.Faces()),'objem %.0f'%s.Volume(),'dno %.2f konec %.2f'%(dno,kon),'z',min(z),max(z))
        a=cq.Assembly();a.add(s,name='drzak_vzpery_%s_v5'%n);a.export('drzak_vzpery_%s_v5.step'%n);s.exportStl('drzak_vzpery_%s_v5.stl'%n,.01,.08)
        t=trimesh.load('drzak_vzpery_%s_v5.stl'%n);print('  uzavřené',t.is_watertight,len(t.split()));t.apply_transform(M);k=man(t).translate(DA if n=='A' else DB);print('  meze',np.array(k.bounding_box()).round(2))
        print('  průřez',[(y,round(k.rotate([90,0,0]).slice(y).area(),1)) for y in(-48,-46,-45,-44,-42,-40,-38,-36,-34,-30,-20)])
        for g in(0,60,110,118,120,121,122,123,124,125,126):
            G=tr(k,np.radians(g),H);i=G^P1;print('  ',g,round(i.volume(),3),round(G.min_gap(P1,3),2),[[round(x,1) for x in b.bounding_box()] for b in i.decompose()][:2])

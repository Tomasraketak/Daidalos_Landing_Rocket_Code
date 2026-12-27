"""Píst v4: zuby západky řezané rovně přes celou šířku, bez postranních lemů (na boku se tisknou bez podpěr)."""
import cadquery as cq,trimesh,sys
from nohy_tisk_dily import rovina,uloz,L,q2,S,V
def pist():
    pl=rovina((q2,0,-q2));s=L('pist_v3').transformShape(pl.fG);v=s.Volume();b=s.BoundingBox()
    # profil zubů ve středu pístu (z = 0), nad hranou y = 66 mm
    lic=[f for f in s.Faces() if f.geomType()=='PLANE' and abs(f.normalAt().y)>.99]
    yt=b.ymax;yd=max(y for y in {round(f.Center().y,3) for f in lic} if y<yt-1.5)
    x0=b.xmin+20;x1=b.xmax-10
    plna=S.makeBox(x1-x0,yt+1-yd,.02,V(x0,yd,2.99));rez=s.intersect(plna)      # tenký plátek zubů
    f=[g for t in rez.Solids() for g in t.Faces() if g.geomType()=='PLANE' and g.normalAt().z>.99]
    zuby=[S.extrudeLinear(g.outerWire(),[],V(0,0,b.zmax-b.zmin)).translate(V(0,0,b.zmin-g.Center().z)) for g in f]
    n=s.cut(S.makeBox(x1-x0,yt+1-yd,b.zmax-b.zmin+2,V(x0,yd,b.zmin-1)))
    for z in zuby:n=n.fuse(z)
    return n.clean(),pl,v,yd,len(zuby)
if __name__=='__main__':
    n,pl,v,yd,k=pist();print('dno zubů y',yd,'zubů',k,n.isValid(),len(n.Solids()),len(n.Faces()));uloz(n,pl,'pist_v4',v)

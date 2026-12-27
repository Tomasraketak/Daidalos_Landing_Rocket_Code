"""Píst v5: zuby západky v kapsách jako u v3, ale lemy po stranách jsou plné (bez zářezů na horní a dolní hraně)."""
import cadquery as cq
from nohy_tisk_dily import rovina,uloz,fuse,L,q2,S,V
def pist():
    pl=rovina((q2,0,-q2));s=L('pist_v3').transformShape(pl.fG);b=s.BoundingBox();yt=b.ymax
    F=[f for f in s.Faces() if f.geomType()=='PLANE']
    yd=max(f.Center().y for f in F if abs(f.normalAt().y)>.99 and f.Center().y<yt-1.5)            # dno kapes
    kap=[f for f in F if abs(f.normalAt().z)>.99 and f.Center().y>yd and abs(f.Center().z)<6]      # boky kapes
    zh=min(f.Center().z for f in kap if f.Center().z>0);zd=max(f.Center().z for f in kap if f.Center().z<0)
    n=s
    for z0,z1 in((b.zmin,zd),(zh,b.zmax)):n=fuse(n,S.makeBox(62,yt-yd,z1-z0,V(147.5,yd,z0)))
    return n.clean(),pl,s.Volume(),(yd,zd,zh)
if __name__=='__main__':
    n,pl,v,k=pist();print('kapsy: dno, boky',k,n.isValid(),len(n.Solids()),len(n.Faces()));uloz(max(n.Solids(),key=lambda q:q.Volume()),pl,'pist_v5',v)

import sys;nm=sys.argv[1];from trychtyr_geo import *;import trimesh
yb=650.;g=4.;t=2.4;x=t*2**.5;q=lambda r:yb-(r-RI)
p=[(4.2,648),(22.8,648),(22.8,653),(25.8,656),(25.8,650),(49.6,q(49.6)),(49.6,673.15),(44.3,681),(44.3,697),(50.8,697),(50.8,575),(49.6,575),(49.6,q(49.6)-x-g),(49.6-g/1.5,q(49.6-g/1.5)-x),(RI+3,q(RI+3)-x),(RI,q(RI)-x-4),(RI,640),(10,640),(10,633),(7,633),(7,640),(4.2,640)]
b=T.rot(T.toc(p),190)
if 'z' in nm:
    for k in zebra():
        n=b.fuse(k);print(len(n.Solids()),n.isValid(),round(n.Volume()-b.Volume()),end=' ');b=n.Solids()[0]
for a,w in OK:b=b.cut(T.rot(okno(w),a))
s=sorted(b.Solids(),key=lambda s:-s.Volume());b=s[0];b.exportBrep(nm+'.brep');b.exportStl(nm+'.stl',.02,.1);print(nm,'teles',len(s),'%.1f g plne'%(b.Volume()*1.24e-3),b.isValid(),trimesh.load(nm+'.stl').is_watertight)

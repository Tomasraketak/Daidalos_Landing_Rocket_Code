import sys;nm=sys.argv[1];from trychtyr_geo import *;import trimesh
Y0=575.
w=cy(50.8,Y0,697).cut(cy(49.6,Y0-1,698)).fuse(cy(49.8,681.5,697).cut(cy(44.3,680,698))).fuse(T.toc([(49.7,673),(49.7,682),(44.3,682),(44.3,681)]))
st=cy(RI,640,656).cut(cy(22.8,648,657)).fuse(cy(10,633,641)).cut(cy(4.2,630,660)).cut(cy(7,630,640))
b=w.fuse(st);o=OK
if nm=='v5':
    q=lambda r:656+(r-RI);t=2.4*2**.5
    b=b.fuse(T.toc([(RI-1,q(RI-1)),(RI,q(RI)),(50,q(50)),(50,q(50)-t-3),(46.6,q(46.6)-t),(RI+4,q(RI+4)-t),(RI,q(RI)-t-5),(RI-1,q(RI)-t-5)]))
    for a in UH:b=b.fuse(zebro([(7.2,633.),(20.,633.),(25.,638.),(49.9,624.),(49.9,q(49.9)-.5),(RI-.5,q(RI)-1.5),(RI-.5,640.5),(7.2,640.5)],2.,a).cut(cy(7.05,630,660)))
    for a,x in o:b=b.cut(T.rot(T.okno(x),a))
    b=b.cut(T.toc([(22.,q(22.)),(RI,q(RI)),(RI,q(RI)+2),(22.,q(RI)+2)]))
else:
    k=T.rot(kuzel(),190)
    for a,x in o:k=k.cut(T.rot(okno(x),a))
    b=T.rot(b,190).fuse(k)
    if 'z' in nm:
        for k in zebra():
            for tol in(None,1e-4,1e-3):
                n=b.fuse(k,tol=tol);d=n.Volume()-b.Volume()
                if len(n.Solids())==1 and n.isValid() and 5<d<k.Volume()+1:b=n;break
            else:print('nejde zebro',d,len(n.Solids()))
    b=b.cut(T.toc([(22.,652.2),(RI,656),(RI,658),(22.,658)]))
s=sorted(b.Solids(),key=lambda s:-s.Volume());b=s[0];b.exportBrep(nm+'.brep');b.exportStl(nm+'.stl',.02,.1);print(nm,'teles',len(s),'%.1f g plne'%(b.Volume()*1.24e-3),b.isValid(),trimesh.load(nm+'.stl').is_watertight)

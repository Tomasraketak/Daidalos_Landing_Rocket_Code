"""P4 v8: trychtýř vychází z horní strany lůžka. g8.py nazev styl t zeber"""
import sys;from trychtyr_geo import *;import trimesh
UH8={6:(340,20,60,140,205,280),9:(345,15,45,72,128,158,188,218,275)}
def profil(styl,t,yl=643.,ri=17.,g=4.):
    x=t*2**.5
    if styl=='bok':q=lambda r:650.-(r-RI);H=[(RI+3,q(RI+3)-x),(RI,q(RI)-x-4),(RI,640)];s0=650.
    else:
        q=lambda r:yl-(r-RI);s0=yl                       # zadní plocha; prstenec ri..RI stojí na lůžku přímo nad zátkou
        yp=q(RI)-x;H=[(RI+2.5,q(RI+2.5)-x),(ri+3.,q(RI+2.5)-x+1.),(ri,q(RI+2.5)-x+4.),(ri,640)]
    p=[(4.2,648),(22.8,648),(22.8,655),(RI,655),(RI,s0),(49.6,q(49.6)),(49.6,673.15),(44.3,681),(44.3,697),(50.8,697),(50.8,570),(49.6,570),(49.6,q(49.6)-x-g),(49.6-g/1.5,q(49.6-g/1.5)-x)]+H+[(10,640),(10,633),(7,633),(7,640),(4.2,640)]
    return p,q
def model(styl,t,nz,rt=2.):
    p,q=profil(styl,t);b=T.rot(T.toc(p),190);d=lambda r:655.83+(r-RI)
    for a in UH8[nz]:
        k=zebro([(RI-1.1,q(RI)-1.3),(RI,q(RI)-1.3),(50.13,q(50.13)-1.3),(50.13,d(50.13)),(RI+.17,655.),(RI-1.1,655.)] if styl=='bok' else [(RI-1.1,q(RI)-1.),(RI,q(RI)-1.3),(50.13,q(50.13)-1.3),(50.13,d(50.13)),(RI+.17,654.9),(RI-1.1,654.9)],rt,a)
        n=b.fuse(k);assert n.isValid() and len(n.Solids())==1;b=n.Solids()[0]
    for a,w in OK:b=b.cut(T.rot(okno(w).intersect(cy(60,600,q(RI)-0.)) if 0 else okno(w),a))
    return b
if __name__=='__main__':
    nm,styl,t,nz=sys.argv[1:5];b=model(styl,float(t),int(nz));s=sorted(b.Solids(),key=lambda s:-s.Volume());b=s[0]
    b.exportBrep(nm+'.brep');b.exportStl(nm+'.stl',.02,.1);w=b.intersect(cy(49.6,600,681)).Volume()*1.24e-3
    print(nm,'teles',len(s),'platne',b.isValid(),trimesh.load(nm+'.stl').is_watertight,'prepazka %.1f g plne'%w,flush=True)

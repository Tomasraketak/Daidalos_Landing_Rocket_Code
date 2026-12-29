"""Pouzdro v4 a píst v6: rameno západky je otočené, kořen má u ústí a zub na volném konci. Pružina ho tlačí na vzpěr
do kapsy pístu, takže se samo neotevře. Spuštění: python3 nohy_zapadka_v4.py ../../CAD/Daidalos_V2"""
import cadquery as cq
from nohy_tisk_dily import rovina,uloz,L,q2,S,V
import math
X0=196.14;LK=226.;UST=234.;T=4.5;TIP=66.25;k=math.tan(math.radians(10))
B=lambda x0,x1,y0,y1,z0,z1:S.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))
def H(pts,w): return S.extrudeLinear(cq.Wire.makePolygon([V(x,y,-w) for x,y in pts],close=True),[],V(0,0,2*w))
def slep(s,*d):
    for q in d:
        r=s.fuse(q);assert r.isValid(),'fuse';s=r
    return s.clean()
def uber(s,*d):
    for q in d:
        r=s.cut(q);assert r.isValid(),'cut';s=r
    return s
def pouzdro():
    pl=rovina((q2,0,-q2));o=L('pouzdro_pruziny_v3').transformShape(pl.fG);v=o.Volume()
    s=uber(o,B(149,215,68.9,90,-15,15),B(148.01,149.1,74.3,90,-15,15)) # staré rameno pryč
    s=uber(s,B(208,215,40,90,-15,15),B(195,215,66,90,-5.3,5.3))        # i starý zub
    # dřík až k ústí: dno a boky, bez stropu nad zubem a ramenem
    dr=B(207.9,UST,51.3,68.95,-9.99,10.01).cut(B(200,UST+1,53.55,68.95,-7.75,7.75))
    st=B(148.9,X0-1.1,68.9,71.3,-9.99,10.01)                              # strop nad pružinou
    kl=H([(147.9,71.2),(147.9,74.3),(152,74.3),(158,71.2)],5)               # náběh k háčku
    bok=[B(X0-1.2,UST,68.9,71.3,a,b) for a,b in((-9.99,-7.75),(6.55,10.01))]  # dole místo na podpěru, nahoře vůle na průvěs mostu
    s=uber(s,B(X0-1.2,215,68.85,90,-7.75,6.55))
    s=slep(s,dr,st,kl,*bok)
    # ústí drží rameno, zesílené
    s=slep(s,H([(LK,69.05),(UST,69.05),(UST,75),(UST-1,76),(LK+2.5,76),(LK,73.55)],5).fuse(B(LK,UST,69.05,73.55,-9.99,10.01)).clean())
    r=69.05;top=r+T
    ram=H([(X0+7,r),(LK+.5,r),(LK+.5,top),(X0+7,top)],5)
    hl=H([(X0+.45,r),(X0+7.5,r),(X0+7.5,top),(X0+5,76),(X0-6,76),(X0-6,73.1),(X0+.45,73.1)],5)
    zub=H([(X0-(66.85-TIP)*k,TIP),(X0+2.36-.0,TIP),(X0+2.36+r-TIP+.3,r+.3),(X0+(r+.3-66.85)*k,r+.3)],4.4)
    a=slep(ram,hl,zub);s=slep(s,a)
    return s,pl,v
def pist():
    pl=rovina((q2,0,-q2));o=L('pist_v5').transformShape(pl.fG);v=o.Volume();yt=68.65;yd=66.65
    s=slep(o,B(147.5,209.5,yd,yt,-5.3,5.3))
    F=[150.95+7.5*i for i in range(7)]+[202.45]
    for f in F:
        e=5.61 if f<202 else 4.63
        s=uber(s,H([(f,yd),(f+2.75,yd),(f+e,yt),(f+e,yt+1),(f+3*k,yt+1)],5.5))
    return s,pl,v
if __name__=='__main__':
    for n,f in(('pouzdro_pruziny_v4',pouzdro),('pist_v6',pist)):
        s,pl,v=f();b=s.BoundingBox();print(n,len(s.Solids()),[round(q,2) for q in(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)]);uloz(s,pl,n,v)

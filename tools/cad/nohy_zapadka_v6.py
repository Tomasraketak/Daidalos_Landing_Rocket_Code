"""Pouzdro v6 (větší rohy zubu než v5) a píst v7: zub západky drží píst jen za rohy, střed má vybraný na poloměr RP kolem osy OZ, takže kolem něj
volně projde pružina Ø14,5. Rameno a profil zubu jsou jako u v4. Spuštění: python3 nohy_zapadka_v6.py ../../CAD/Daidalos_V2"""
import cadquery as cq,math
from nohy_tisk_dily import rovina,uloz,L,q2,S,V,strop
from nohy_zapadka_v4 import B,H,slep,uber,X0,UST,LK,TIP,k
OSA=61.3;OZ=60.92;RP=7.6;W=7.3;R0=69.05;T5=3.9   # poloměr vybrání, půlka šířky ramene i zubu, spodek a tloušťka ramene
def kuzel(x0,x1,r0,r1): return S.makeCone(r0,r1,x1-x0,V(x0,OSA,0),V(1,0,0))
def trychtyr(x,c,y0,y1,w):   # zkosení hranaté díry u ústí: loft dvou obdélníků
    f=lambda x,d:cq.Wire.makePolygon([V(x,y0-d,-w-d),V(x,y1+d,-w-d),V(x,y1+d,w+d),V(x,y0-d,w+d)],close=True)
    return S.makeLoft([f(x-c,0),f(x+.01,c+.01)],True)
def pouzdro():
    pl=rovina((q2,0,-q2));o=L('pouzdro_pruziny_v4').transformShape(pl.fG);v=o.Volume()
    s=uber(o,B(195.2,202.6,65.5,R0,-4.6,4.6))                                            # starý zub
    s=uber(s,B(X0+7.49,LK+2.51,R0+T5,77,-11,11),B(X0+4.9,X0+7.5,73.6,77,-11,11))             # rameno ztenčit, znovu se postaví širší
    for a,b in((W,11),(-11,-W)):s=uber(s,B(194.9,204,65.2,71.5,a,b),B(203.9,LK,68.6,71.5,a,b)) # boky pod širším ramenem
    s=uber(s,B(X0+.46,LK,R0-.001,71.5,5.001,W+.01),B(X0+.46,LK,R0-.001,71.5,-W-.01,-5.001))
    s=uber(s,B(203.9,LK,68.5,R0,5,W+.01),B(X0-1.1,X0+.46,68.5,72,5,W+.01));top=R0+T5
    s=slep(s,H([(X0+.45,R0),(LK+1,R0),(LK+1,top),(X0+10,top),(X0+5,75.4),(X0+.45,75.4)],W),
        H([(LK,R0),(UST,R0),(UST,75),(UST-1,76),(LK+3.5,76),(LK+.0,top)],W))
    ko=H([(LK-9,68.5),(LK-9,68.55),(LK-1,73.),(LK+.5,73.),(LK+.5,68.5)],10)                   # klín boku do ústí vedle ramene, bez vrubu
    s=slep(s,ko.intersect(B(200,230,60,80,7.75,10.01)),ko.intersect(B(200,230,60,80,-9.99,-7.75)))
    for g in(1,-1):   # rameno u kořene užší: mezera ke klínu 1,35 mm, při tisku se neslepí
        s=uber(s,S.extrudeLinear(cq.Wire.makePolygon([V(LK-11,68.8,g*(W+.1)),V(LK-9.9,68.8,g*6.4),V(LK,68.8,g*6.4),V(LK,68.8,g*7.75),V(LK-11,68.8,g*7.75)],close=True),[],V(0,8,0)))
    z=H([(X0-(66.85-TIP)*k,TIP),(X0+2.36,TIP),(X0+2.36+R0-TIP+.3,R0+.3),(X0+(R0+.3-66.85)*k,R0+.3)],W).cut(S.makeCylinder(RP,30,V(185,OZ,0),V(1,0,0)))
    s=slep(s,*z.Solids())
    s=uber(s,S.makeCylinder(7.9,26,V(110,OSA,0),V(1,0,0)),strop(110,136,OSA,0,7.9,8.5),kuzel(134.5,139,7.9,11.).intersect(B(130,140,53.55,68.9,-7.75,7.75)))   # hladký přechod do kulaté díry
    s=uber(s,S.extrudeLinear(cq.Wire.makePolygon([V(195,53.55,7.7),V(195,53.55,7.75),V(198,53.55,8.1),V(223,53.55,8.1),V(226,53.55,7.75),V(226,53.55,7.7)],close=True),[],V(0,15.4,0)))   # nad zubem se strop tiskne jako dlouhý most, rezerva na průvěs
    s=uber(s,S.makeCylinder(7.68,UST-109,V(110,OZ,0),V(1,0,0)).intersect(B(110,UST+1,53,60,-7.7,7.7)))   # mělký žlábek ve dně, pružina v něm leží níž a zub může být širší
    s=uber(s,trychtyr(UST,1.2,53.55,68.95,7.75),H([(193.8,68.85),(195.1,70.1),(195.1,68.85)],7.75))                # náběhy
    return s,pl,v
def pist():
    pl=rovina((q2,0,-q2));o=L('pist_v6').transformShape(pl.fG);v=o.Volume();yt=68.65;yd=66.65;s=o
    for f in [150.95+7.5*i for i in range(7)]+[202.45]:
        e=5.61 if f<202 else 4.63;s=uber(s,H([(f,yd),(f+2.75,yd),(f+e,yt),(f+e,yt+1),(f+3*k,yt+1)],8))
    return s,pl,v
if __name__=='__main__':
    for n,f in(('pouzdro_pruziny_v6',pouzdro),('pist_v7',pist)):
        s,pl,v=f();b=s.BoundingBox();print(n,[round(a.Volume(),1) for a in s.Solids()],[round(q,2) for q in(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax)]);uloz(s,pl,n,v)

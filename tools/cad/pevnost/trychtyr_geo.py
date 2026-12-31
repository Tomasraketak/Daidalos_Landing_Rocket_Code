"""Obrácený trychtýř P4: motor (tlačí k −y) ho stlačuje. Sdílené nástroje pro FEM model i skutečný díl."""
import sys;sys.path.insert(0,'/home/user/Daidalos_Landing_Rocket_Code/tools/cad')
import cadquery as cq,trupy_podpery as T
S=cq.Solid;V=cq.Vector;cy=T.cy;RI=25.8;UH=(340,20,60,140,205,280);OK=((100.,23.),(245.,15.),(316.,17.5))
def zebro(P,t,a):return T.rot(T.hran(P,(0,-t/2),(1,0),(0,1),t),a)
def okno(w):                                       # rovné boky, ke stěně 45° do špičky, 5 mm rovně
    h=w/2;r0,r1=32.,37.;r2=r1+(h-2.5)/2**.5
    return S.extrudeLinear(cq.Wire.makePolygon([V(r0,600,-h),V(r0,600,h),V(r1,600,h),V(r2,600,2.5),V(r2,600,-2.5),V(r1,600,-h)],close=True),[],V(0,110,0))
def kuzel(yb=650.,t=2.4,g=4.,Rw=49.9):             # zadní plocha y=yb-(r-RI); g = klín u stěny a u lůžka
    q=lambda r:yb-(r-RI);x=t*2**.5
    return T.toc([(RI-1,q(RI-1)-0.),(RI,q(RI)),(Rw,q(Rw)),(Rw,q(49.6)-x-g),(49.6,q(49.6)-x-g),(49.6-g/1.5,q(49.6-g/1.5)-x),(RI+3,q(RI+3)-x),(RI,q(RI)-x-3-1),(RI-1,q(RI)-x-3-1)])
def zebra(yb=650.,rt=2.,plna=1):                    # zezadu, spodní hrana 45° se tiskne sama
    q=lambda r:yb-(r-RI);d=lambda r:656.+(r-RI)
    if plna:P=[(RI-1.1,q(RI)-1.3),(RI,q(RI)-1.3),(50.13,q(50.13)-1.3),(50.13,d(50.13)-.17),(RI,d(RI)-.17),(RI-1.1,d(RI)-.17)]
    return [zebro(P,rt,a) for a in UH]

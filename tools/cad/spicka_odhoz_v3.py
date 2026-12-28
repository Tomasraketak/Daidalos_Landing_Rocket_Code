"""Odhoz špičky bez kolizí s klapkami v6 (motor otočený o 180° proti STEPu, klapky zavřené).

Z platných dílů v CAD/Daidalos_V2/01_spicka udělá:
  odjisteni_paka_v2         rameno o 8 mm dál od klapek, na konci háček na gumičku
  horni_spicka_v3           výřez dvířek nahoře širší a o 3 mm vyšší, příčka o 3 mm výš
  horni_spicka_dvirka_v3    dvířka na nový výřez, po obvodu vůle 0,3 mm
  odjisteni_servo_packa_v2  rovná páčka bez čepu, gumička z ní otočením sklouzne

TVC musí být při odhozu do 1° od středu.

Souřadnice jsou z CADu sestavy: y = osa rakety (hrot záporně), +z = směr odhozu.
Použití: python3 tools/cad/spicka_odhoz_v3.py [výstupní složka]   (cadquery, gmsh)
"""
import sys,os,math
import cadquery as cq
from cadquery import Vector as V
KOREN=os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','CAD','Daidalos_V2','01_spicka')
def nacti(n):
    for d in('k_vyrobe','nepouzivat'):
        f=os.path.join(KOREN,d,n+'.step')
        if os.path.exists(f):return cq.importers.importStep(f).val().Solids()[0]
    raise FileNotFoundError(n)
def kvadr(x0,x1,y0,y1,z0,z1):return cq.Solid.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))
def jedno(s):
    s=s.clean();t=sorted(s.Solids(),key=lambda q:-q.Volume())
    assert s.isValid() and all(q.Volume()<1 for q in t[1:]),[q.Volume() for q in t]
    return t[0]

# ---------------------------------------------------------------- páka
XI,XO=33.4,36.8                  # vnitřní a vnější bok ramene (klapky sahají do 31, límec špičky má r 45,2)
def paka():
    p=nacti('odjisteni_paka_v1')
    hlava=p.intersect(kvadr(-4,4,-90,-60,30,50))              # čep a zub beze změny
    # obrys v rovině xz: šikmá část, rameno, na konci háček otevřený ke středu rakety
    o=[(-4,31),(-4,29),(XI,14),(XI,-19.5),(35.4,-19.5),(35.4,-22.4),(33.6,-22.4),(33.6,-21.8),(32.6,-21.8),(32.6,-26),
       (33.6,-26),(33.6,-25.4),(35.9,-25.4),(XO,-23.9),(XO,15.5),(4,32.5),(4,31)]
    r=cq.Workplane('XZ',origin=(0,-67.7,0)).polyline(o).close().extrude(16.3).val()   # y -84 až -67,7
    dole=cq.Workplane('YZ',origin=(-10,0,0)).polyline([(-75,-30),(-75,18),(-67.7,29),(-67.7,40),(-60,40),(-60,-30)]).close().extrude(60).val()
    # sražená hrana u ohybu: bez ní páka narazí do stěny špičky už ve 48° a zub se může vrátit na nosník
    hrana=cq.Workplane('XY',origin=(0,0,-14)).polyline([(XO+1,-85),(XO+1,-79),(XO-5,-85)]).close().extrude(42).val()
    r=r.cut(hrana).cut(dole).cut(kvadr(33.6,35.4,-85,-82.6,-25.4,-22.4)) # sedlo gumičky
    return jedno(hlava.fuse(r,tol=1e-3))

# ---------------------------------------------------------------- výřez
YH=-151.7                              # horní hrana výřezu (dřív -148,7)
OBRYS=[(33,-141),(27,-146.7),(25,YH)]  # pravý bok zdola nahoru; u příčky nesmí být širší než její plocha v z = -35,2
PR=(-153.7,-146.7)                     # příčka pod dvířky i s doraz. zubem nahoře (dřív -150,7 až -143,7)
VULE=.3
def vyrez(v,z0,z1,dole=-60.):          # výřez v bočním pohledu vytažený v z, v = zmenšení obrysu
    b=[(33,dole)]+OBRYS;w=cq.Workplane('XY',origin=(0,0,z0)).polyline(b+[(-x,y) for x,y in b[::-1]]).close()
    return (w.offset2D(-v,'intersection') if v else w).extrude(z1-z0).val()
def prstenec(sp,y0,y1):                # skořepina a plné těleso z řezu špičky x = 0, z > 0
    b=kvadr(-.01,0,y0,y1,0,70).intersect(sp);f=max(b.Faces(),key=lambda q:q.Area() if abs(q.normalAt().x)>.99 else 0)
    osa=(V(0,0,0),V(0,1,0));w=f.outerWire()
    sk=cq.Solid.revolve(w,[],360.,*osa)
    e=[q for q in w.Edges() if q.BoundingBox().ylen>.9*(y1-y0)];vn=max(e,key=lambda q:q.Center().z)
    a,c=sorted((vn.startPoint(),vn.endPoint()),key=lambda q:q.y);h=lambda y:V(a.x,y,0)
    pl=cq.Wire.assembleEdges([vn,cq.Edge.makeLine(c,h(c.y)),cq.Edge.makeLine(h(c.y),h(a.y)),cq.Edge.makeLine(h(a.y),a)])
    return sk,cq.Solid.revolve(pl,[],360.,*osa)
def magnet(x,z0,z1):                   # kapsa na magnet Ø4 x 2, otevřená ke hrotu
    d=PR[0]+2-(-148.7)
    k=cq.Solid.makeCylinder(2.15,z1-z0,V(x,-146.55+d,z0),V(0,0,1))
    return k.fuse(kvadr(x-2.15,x+2.15,-149+d,-146.55+d,z0,z1))
def spicka(sp):
    Y0,Y1=-158.,-122.
    sk,pl=prstenec(sp,Y0,Y1);okoli=kvadr(-40,40,Y0+1,Y1-1,-60,-24)
    s=sp.cut(okoli).fuse(sk.intersect(okoli))
    pr=kvadr(-40,40,YH,PR[1],-35.2,-31.2).fuse(kvadr(-10,10,PR[0],YH,-50,-31.2)).intersect(pl)
    ot=vyrez(0,-60,-26,-122)
    drzi=kvadr(-40,40,YH,PR[1],-35.2,-20)                  # příčka zůstane, výřez jde jen nad ni
    s=s.cut(ot.cut(drzi)).fuse(pr)
    for x in(-18,18):s=s.cut(magnet(x,-34.6,-32.3))
    return jedno(s)
def dvirka(sp,dv):
    sk,pl=prstenec(sp,-158.,-118.)
    d=dv.intersect(kvadr(-40,40,-122,-60,-60,-20)).fuse(sk.intersect(kvadr(-40,40,-157,-122,-60,-20)))
    d=d.fuse(kvadr(-40,40,YH,PR[1],-50,-35.2).intersect(pl))
    d=d.cut(kvadr(-40,40,-160,PR[1],-35.2,0))                  # dosedací plocha na příčku
    d=d.intersect(vyrez(VULE,-60,-20))
    for x in(-1,1):d=d.cut(kvadr(*sorted((x*26.9,x*(27+VULE))),-80.8,-74.6,-39,-32.9))   # vůle proti patce špičky
    d=d.cut(kvadr(-40,40,-74.9,-70,-60,-20))                   # 0,2 mm od dolní špičky
    for x in(-18,18):d=d.cut(magnet(x,-38.,-35.7))
    for x in(-13,13):d=d.cut(kvadr(x-1.5,x+1.5,-150.7,-147.7,-38,-35))
    return jedno(d)

# ---------------------------------------------------------------- páčka serva
def packa():
    p=nacti('odjisteni_servo_packa_v1');n=V(.788,0,.616).normalized()
    pl=cq.Plane(origin=(27.96,-30.79,-30.18),xDir=(0,1,0),normal=n.toTuple())
    l=p.transformShape(pl.fG).intersect(cq.Solid.makeCylinder(4.5,3,V(0,0,-1.5),V(0,0,1)))        # náboj beze změny
    b=(cq.Workplane('XY',origin=(0,0,-1.5)).polyline([(3.6,-2.4),(11,-1.6),(11,1.6),(3.6,2.4)]).close().extrude(3)
       .union(cq.Workplane('XY',origin=(11,0,-1.5)).circle(1.6).extrude(3)))
    b=b.val().cut(cq.Solid.makeCylinder(3.6,5,V(0,0,-2.5),V(0,0,1)))
    return jedno(l.fuse(b)).transformShape(pl.rG)

def stl(step,cil):
    import gmsh
    gmsh.initialize();gmsh.option.setNumber('General.Terminal',0)
    try:
        gmsh.model.occ.importShapes(step);gmsh.model.occ.synchronize()
        for k,h in(('Mesh.MeshSizeMax',6),('Mesh.MeshSizeMin',.15),('Mesh.MeshSizeFromCurvature',40),('Mesh.Algorithm',6),('Mesh.Binary',1)):gmsh.option.setNumber(k,h)
        gmsh.model.mesh.generate(2);gmsh.write(cil)
    finally:gmsh.finalize()
if __name__=='__main__':
    ven=sys.argv[1] if len(sys.argv)>1 else os.path.join(KOREN,'k_vyrobe')
    os.makedirs(ven,exist_ok=True);sp=nacti('horni_spicka_v2');dv=nacti('horni_spicka_dvirka_v2')
    for n,s in(('odjisteni_paka_v2',paka()),('odjisteni_servo_packa_v2',packa()),('horni_spicka_v3',spicka(sp)),('horni_spicka_dvirka_v3',dvirka(sp,dv))):
        a=cq.Assembly();a.add(s,name=n,color=cq.Color(.72,.75,.8));f=os.path.join(ven,n);a.export(f+'.step');stl(f+'.step',f+'.stl')
        b=s.BoundingBox();print(n,'objem %.0f mm3'%s.Volume(),'%.1f x %.1f x %.1f'%(b.xlen,b.ylen,b.zlen),flush=True)

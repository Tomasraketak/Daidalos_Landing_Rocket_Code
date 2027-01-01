"""Páka serva X v4 a krytka táhla v2.   python tvc_paka_X_v4.py vystupni_slozka"""
import cadquery as cq, os, sys, trimesh
R=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../CAD/Daidalos_V2/03_tvc_a_motor_pristani/')
O=sys.argv[1]; V=cq.Vector
imp=lambda f:cq.importers.importStep(f).val()
def uloz(s,n):
    s=s.Solids()[0]; assert s.isValid(); a=cq.Assembly(); a.add(s,name=n); a.export(f'{O}/{n}.step')
    cq.exporters.export(cq.Workplane(s),f'{O}/{n}.stl',tolerance=.01,angularTolerance=.1); m=trimesh.load(f'{O}/{n}.stl'); print(n,'uzavřené',m.is_watertight,m.extents.round(2),'%.1f mm3'%s.Volume(),len(s.Solids()))
def paka():
    # v CADu leží páka nakloněná o 5° jako servo X; upravuje se narovnaná a pak se vrátí zpátky
    r=lambda q,a:q.rotate(V(0,0,0),V(1,0,0),a)
    najdi=lambda n:next(imp(f'{R}{d}/{n}.step') for d in('k_vyrobe','nepouzivat') if os.path.exists(f'{R}{d}/{n}.step'))
    v3,v1=r(najdi('servo_X_paka_v3'),-5),r(najdi('servo_X_paka_v1'),-5)
    hub=lambda q,a:q.intersect(cq.Solid.makeBox(60,80,60,V(-15,127.9 if a else 47.9,0)))
    s=hub(v3,0).fuse(hub(v1,1)).clean()                                      # hlava páky zpátky plná
    s=s.fuse(cq.Solid.makeCylinder(3.4,1.5,V(14,146.02,28.5)))                # zahloubení na hlavu pryč, stěna nad drážkováním 1,5 mm
    s=s.cut(cq.Workplane('XY',origin=(14,146.02,28.4)).circle(1.6).extrude(3).val())
    s=s.cut(cq.Solid.makeCone(1.55,2.95,1.4,V(14,146.02,28.6),V(0,0,1)))       # kužel na zápustný šroub M3 (hlava Ø5,5)
    p=[(15.5,30),(19.8,28.1),(19.8+1.5,28.1-1.9*1.5/4.3),(21.3,31),(15.5,31)]
    s=s.cut(cq.Workplane('XZ',origin=(0,118,0)).polyline(p).close().extrude(-40).val())
    return r(s.clean(),5)
def krytka():
    k=imp(R+'nepouzivat/krytka_tahla_M3_v1.step')
    t=cq.Workplane('XZ').polyline([(4.1,1.8),(5.4,.5),(7,.5),(7,2.5),(4.1,2.5)]).close().revolve(360,(0,0,0),(0,1,0)).val()
    return k.cut(t)
if __name__=='__main__': uloz(paka(),'servo_X_paka_v4'); uloz(krytka(),'krytka_tahla_M3_v2')

"""Díly pro volný celý čtverec TVC ±5° × ±5°: servo_X_paka_v5, servo_X_tahlo_v2, tvc_drzak_motoru_v3, dolni_spicka_v3.

    python tvc_ctverec_5st.py vystupni_slozka

Táhlo X je dlouhé 14 mm a dřív mělo čep motoru v ose (x = 0) a čep páky na x = 14, takže páka v rohu X-/Y+ narazila
do pláště P1. Teď jsou čepy na x = -5 a x = 9 a celé táhlo je o 1 mm níž. Servo X, rám i trup P1 v6 zůstávají."""
import cadquery as cq, sys, trimesh, math, os, numpy as np, manifold3d as M
CAD=os.path.join(os.path.dirname(os.path.abspath(__file__)),'../../CAD/Daidalos_V2/')
R=CAD+'03_tvc_a_motor_pristani/'
V=cq.Vector; S=cq.Solid; Z=V(0,0,1); Y=V(0,1,0)
A=9.                                                          # x čepu páky, čep motoru je na A - 14
najdi=lambda r,n:next(f'{r}{d}/{n}' for d in('k_vyrobe','nepouzivat') if os.path.exists(f'{r}{d}/{n}.step'))
imp=lambda n:cq.importers.importStep(najdi(R,n)+'.step').val()
box=lambda x0,x1,y0,y1,z0,z1:S.makeBox(x1-x0,y1-y0,z1-z0,V(x0,y0,z0))

def uloz(s,n,O):
    s=s.Solids(); assert len(s)==1,(n,len(s)); s=s[0]; assert s.isValid(),n
    a=cq.Assembly(); a.add(s,name=n); a.export(f'{O}/{n}.step'); cq.exporters.export(cq.Workplane(s),f'{O}/{n}.stl',tolerance=.01,angularTolerance=.1)
    m=trimesh.load(f'{O}/{n}.stl'); assert m.is_watertight,n; print(n,m.extents.round(2),'%.0f mm3'%s.Volume())

def tahlo():
    t=cq.Workplane('XY',origin=(7,95,28)).slot2D(26.5,12.5).extrude(3).faces('>Z').edges().fillet(1)
    t=t.union(cq.Workplane('XY',origin=(0,95,25)).circle(6.25).extrude(3.5))
    return t.cut(cq.Workplane('XY',origin=(0,95,20)).pushPoints([(0,0),(14,0)]).circle(4.05).extrude(20)).translate((A-14,0,0)).val()

def paka():
    r=lambda q,a:q.rotate(V(0,0,0),V(1,0,0),a)               # v CADu leží páka nakloněná o 5° jako servo X
    H=V(14,146.02,0); hub=r(imp('servo_X_paka_v4'),-5).intersect(cq.Workplane('XY',origin=(14,146.02,20)).circle(5.5).extrude(20).val())
    t=(cq.Workplane('XY',origin=(0,0,25)).moveTo(A+6.25,95).lineTo(18.6,143).lineTo(14,146).lineTo(9.8,149.5)
       .spline([(6.3,142.5),(A-6.25,116)],tangents=[(-1,-1.1),(0,-1)],includeCurrent=True).lineTo(A-6.25,95).close().extrude(5).val())
    t=t.cut(box(-20,40,80,102.6,28,31)).cut(S.makeCylinder(5.3,12,H+V(0,0,20),Z))
    s=t.fuse(hub).fuse(S.makeCylinder(6.25,3,V(A,95,25),Z)).fuse(S.makeCylinder(3.93,5.3,V(A,95,26),Z)).cut(S.makeCylinder(1.3,20,V(A,95,20),Z)).clean()
    # sražený vnější bok: podél těla a přes roh hlavy, nad drážkováním serva zbývá 0,8 mm
    b=math.atan2(A+5.9-18.6,143-102.6); sk=1.15
    klin=lambda u,d,y0,y1:cq.Workplane('XZ',origin=(0,y0,0)).polyline([(d,30),(d,31),(d+9,31),(d+9,30-9*sk)]).close().extrude(y0-y1).val().rotate(V(0,0,0),Z,u).translate(H)
    d=4.6*math.cos(b)-3.02*math.sin(b)-2.4
    s=s.cut(klin(math.degrees(b)-4,d,-38,20)).cut(klin(45,3.7,-20,20)).clean()
    return r(s.cut(box(-20,40,80,160,20,25.3)).clean(),5)     # spodek o 0,3 mm výš, vůle k držáku motoru

def drzak():
    m=A-14; h=imp('tvc_drzak_motoru_v2')
    h=h.cut(box(-6,6,89,101,24.62,34)).fuse(S.makeCylinder(1.37,.87,V(0,95,23.7),Z))               # starý čep pryč, díra zaplněná
    c=S.makeCylinder(3.93,19,V(m,95,12.3),Z).cut(S.makeCylinder(23.6,30,V(0,80,0),Y))
    h=h.fuse(c).cut(S.makeCylinder(1.3,8.5,V(m,95,23.9),Z))
    # hrana lůžka ložiska X u serva Y: sražená z (y -12, z 25,9) do (y -9,6, z 29,57)
    (y0,z0),(y1,z1)=(-12,25.9),(-9.6,29.57); n=math.hypot(y1-y0,z1-z0); dy,dz=(y1-y0)/n,(z1-z0)/n
    p=[(y0-12*dy,z0-12*dz),(y1+12*dy,z1+12*dz)]; p+=[(q[0]-6*dz,q[1]+6*dy) for q in p[::-1]]
    h=h.cut(cq.Workplane('YZ',origin=(-14,0,0)).polyline(p).close().extrude(28).val())
    return next(q for q in(h.clean(),h,h.fix()) if len(q.Solids())==1 and q.Solids()[0].isValid())

def spicka(O,n='dolni_spicka_v3'):
    # oblé vybrání zevnitř pro roh serva klapek, ve stěně 3,3 mm zbývá 1,7 mm
    D=najdi(CAD+'01_spicka/','dolni_spicka_v2_drazky25'); a=math.radians(-151); c=V(34.25*math.sin(a),0,34.25*math.cos(a))
    k=S.makeCylinder(15,7.5,c+V(0,-76.5,0),Y).fuse(S.makeCone(15,11,4,c+V(0,-69,0),Y)).clean()
    s=cq.importers.importStep(D+'.step').val().Solids()[0]; q=s.cut(k); assert len(q.Solids())==1
    A_=cq.Assembly(); A_.add(q,name=n); A_.export(f'{O}/{n}.step')
    m=trimesh.load(D+'.stl'); v,f=k.tessellate(.01,.05); t=trimesh.Trimesh([p.toTuple() for p in v],f); t.merge_vertices()
    if t.volume<0: t.invert()
    def mm(x):
        g=M.Mesh(np.asarray(x.vertices,np.float32),np.asarray(x.faces,np.uint32)); g.merge(); return M.Manifold(g)
    w=(mm(m)-mm(t)).to_mesh(); z=trimesh.Trimesh(w.vert_properties[:,:3],w.tri_verts); z.export(f'{O}/{n}.stl')
    print(n,'STEP ubráno %.0f mm3, STL %.0f mm3'%(s.Volume()-q.Volume(),m.volume-z.volume))

if __name__=='__main__':
    O=sys.argv[1]; os.makedirs(O,exist_ok=True)
    uloz(tahlo(),'servo_X_tahlo_v2',O); uloz(paka(),'servo_X_paka_v5',O); uloz(drzak(),'tvc_drzak_motoru_v3',O); spicka(O)

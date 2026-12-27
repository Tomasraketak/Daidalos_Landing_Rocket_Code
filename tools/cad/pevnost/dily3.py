"""Rám v3 na původní čepy, pojištěná táhla os (šroub M3 a krytka na každém čepu)."""
import cadquery as cq,sys
D='/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/03_tvc_a_motor_pristani/';S=cq.Solid;V=cq.Vector;E=.3;P=1.3   # prodloužení čepu, poloměr předvrtání
def L(f):s=cq.importers.importStep(D+f+'.step').val();return max(s.Solids(),key=lambda q:q.Volume())
def valec(r,h,p,d):return S.makeCylinder(r,h,V(*p),V(*d))
def fuse(s,k):
    for t in(None,1e-3,1e-4,1e-2):
        r=s.fuse(k,tol=t) if t else s.fuse(k)
        if r.isValid() and len(r.Solids())==1:return r.Solids()[0]
    raise SystemExit('fuse')
def out(s,n,v0):
    s=max(s.Solids(),key=lambda q:q.Volume());import trimesh
    s.exportStl(n+'.stl',.02,.1);m=trimesh.load(n+'.stl');a=cq.Assembly();a.add(s,name=n,color=cq.Color(.72,.75,.8));a.export(n+'.step');s.exportBrep(n+'.brep');print(n,'platny',s.isValid(),'STL uzavrene',m.is_watertight,'teles',len(m.split()),'zmena %.2f g'%((s.Volume()-v0)*1.24e-3),flush=True)
# rám: díra Ø5,1 až k hlavě čepu (36,4) a těsná kapsa na hlavu Ø10,1; čep: dřík 24,5 až 36,5, hlava do 38,4
s=L('nepouzivat/tvc_ram_osy_Y_v1');v=s.Volume()
w=cq.Wire.makePolygon([V(-7,-8,34.8),V(-7,8,34.8),V(-7,8,36),V(-7,6.8,38.9),V(-7,-6.8,38.9),V(-7,-8,36)],close=True)
s=fuse(s,S.extrudeLinear(w,[],V(14,0,0)));s=fuse(s,valec(5.8,4.2,(0,0,-34.8),(0,0,-1)))
s=fuse(s,valec(3.92,E+.5,(35.6,-26,0),(1,0,0)))
for g in(1,-1):s=s.cut(valec(2.55,9,(0,0,g*30),(0,0,g))).cut(valec(5.05,4,(0,0,g*36.45),(0,0,g)))
s=s.cut(valec(P,12,(26,-26,0),(1,0,0)));out(s,'tvc_ram_osy_Y_v3',v)
s=L('k_vyrobe/tvc_drzak_motoru');v=s.Volume()
s=fuse(s,valec(3.92,E+.5,(0,95,31.5),(0,0,1))).cut(valec(P,12,(0,95,23.9),(0,0,1)));out(s,'tvc_drzak_motoru_v2',v)
s=L('k_vyrobe/servo_Y_paka');v=s.Volume()
s=fuse(s,valec(4,10.8,(12.3,-26,34.9),(1,0,0))).cut(valec(P,15,(11,-26,34.9),(1,0,0)));out(s,'servo_Y_paka_v2',v)
s=L('k_vyrobe/servo_X_paka_v2');v=s.Volume();import numpy as np
f=[a for a in s.Faces() if a.geomType()=='CYLINDER' and abs(a._geomAdaptor().Cylinder().Radius()-3.92)<.01][0];c=f._geomAdaptor().Cylinder();d=c.Axis().Direction();p=c.Axis().Location();d=np.array([d.X(),d.Y(),d.Z()]);p=np.array([p.X(),p.Y(),p.Z()]);d*=np.sign(d[2])
t=max(np.dot(np.array(q.toTuple())-p,d) for q in f.Vertices());print('konec cepu paky X',p+d*t)
s=fuse(s,valec(3.92,E+.5,p+d*(t-.5),d)).cut(valec(P,14,p+d*(t-10),d));out(s,'servo_X_paka_v3',v)
# krytka: Ø11 × 1,8, zahloubení na M3 DIN 7991
k=valec(5.3,1.8,(0,0,0),(0,0,1)).cut(valec(1.7,3,(0,0,-1),(0,0,1))).cut(S.makeCone(1.7,3.2,1.5,V(0,0,.31),V(0,0,1)));k=cq.Workplane(obj=k).faces('<Z').edges('%CIRCLE').edges(cq.selectors.RadiusNthSelector(1)).chamfer(.3).val();out(k,'krytka_tahla_M3',0)
# táhlo Y v2: u páky serva ubraný kousek ohybu, aby se tam krytka volně otáčela
s=L('k_vyrobe/servo_Y_tahlo');v=s.Volume();s=s.cut(valec(6.2,4,(22.75,-26,34.9),(1,0,0)));out(s,'servo_Y_tahlo_v2',v)

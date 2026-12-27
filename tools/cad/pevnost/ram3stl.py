"""STL rámu v3 přes manifold (OCC teselace v1 má u ložiska Y netěsnou hranu)."""
import cadquery as cq,trimesh,numpy as np
B=trimesh.boolean;S=cq.Solid;V=cq.Vector
def tm(s):
    s.exportStl('/tmp/q.stl',.01,.05);return trimesh.load('/tmp/q.stl')
c=lambda r,h,p,d:tm(S.makeCylinder(r,h,V(*p),V(*d)))
w=cq.Wire.makePolygon([V(-7,-8,34.8),V(-7,8,34.8),V(-7,8,36),V(-7,6.8,38.9),V(-7,-6.8,38.9),V(-7,-8,36)],close=True)
o=trimesh.load('/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/03_tvc_a_motor_pristani/nepouzivat/tvc_ram_osy_Y_v1.stl')
m=B.union([o,tm(S.extrudeLinear(w,[],V(14,0,0))),c(5.8,4.2,(0,0,-34.8),(0,0,-1)),c(3.92,.8,(35.6,-26,0),(1,0,0))],engine='manifold')
m=B.difference([m]+[c(2.55,9,(0,0,g*30),(0,0,g)) for g in(1,-1)]+[c(5.05,4,(0,0,g*36.45),(0,0,g)) for g in(1,-1)]+[c(1.3,12,(26,-26,0),(1,0,0))],engine='manifold')
p=[q for q in m.split(only_watertight=False) if abs(q.volume)>5];m=trimesh.util.concatenate(p);m.export('tvc_ram_osy_Y_v3.stl');m=trimesh.load('tvc_ram_osy_Y_v3.stl')
s=cq.Shape.importBrep('tvc_ram_osy_Y_v3.brep');print(o.is_watertight,m.is_watertight,len(p),m.volume,s.Volume(),o.volume,m.extents,o.extents)

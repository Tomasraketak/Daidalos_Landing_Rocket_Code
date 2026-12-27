import cadquery as cq,trimesh
S=cq.Solid;V=cq.Vector
s=S.makeCylinder(2.5,16.1,V(0,0,24.5)).fuse(S.makeCylinder(5,1.9,V(0,0,40.6))).clean();print(s.isValid(),s.Volume()*2.7e-3,s.BoundingBox().zmax)
a=cq.Assembly();a.add(s,name='cep_X_v2',color=cq.Color(.72,.75,.8));a.export('cep_X_v2.step');s.exportStl('cep_X_v2.stl',.01,.1);print(trimesh.load('cep_X_v2.stl').is_watertight)

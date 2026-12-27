"""sit.py nazev h [vyraz velikosti]"""
import sys,numpy as np,gmsh,time
nm=sys.argv[1];expr=sys.argv[2];t0=time.time()
gmsh.initialize();O=gmsh.option.setNumber;O('General.Terminal',0);O('General.NumThreads',4);O('Geometry.Tolerance',1e-4)
gmsh.model.occ.importShapes(nm+'.brep')
if len(sys.argv)>3:gmsh.model.occ.healShapes(tolerance=float(sys.argv[3]))
gmsh.model.occ.synchronize()
F=gmsh.model.mesh.field;F.add('MathEval',1)
F.setString(1,'F',expr)
F.setAsBackgroundMesh(1);O('Mesh.MeshSizeExtendFromBoundary',0);O('Mesh.MeshSizeFromPoints',0);O('Mesh.MeshSizeFromCurvature',0);O('Mesh.MeshSizeMin',.5);O('Mesh.Algorithm',6);O('Mesh.Algorithm3D',10)
gmsh.model.mesh.generate(3);O('Mesh.SecondOrderLinear',1);gmsh.model.mesh.setOrder(2)
t,c,_=gmsh.model.mesh.getNodes();X=np.zeros((int(t.max())+1,3));X[t.astype(int)]=c.reshape(-1,3)
et,en,nn=gmsh.model.mesh.getElements(3);C=nn[list(et).index(11)].reshape(-1,10).astype(int)[:,[0,1,2,3,4,5,6,7,9,8]]
et,en,nn=gmsh.model.mesh.getElements(2);T=nn[list(et).index(9)].reshape(-1,6).astype(int)
u,C=np.unique(C,return_inverse=True);C=C.reshape(-1,10);m=np.zeros(len(X),int);m[u]=np.arange(len(u));T=m[T];X=X[u]
g=abs(np.einsum('ij,ij->i',np.cross(X[C[:,1]]-X[C[:,0]],X[C[:,2]]-X[C[:,0]]),X[C[:,3]]-X[C[:,0]]))/6
print('uzlu',len(X),'prvku',len(C),'objem',g.sum()/1e3,round(time.time()-t0),'s',flush=True)
np.savez(nm+'_mesh.npz',X=X,C=C,T=T,V=g)

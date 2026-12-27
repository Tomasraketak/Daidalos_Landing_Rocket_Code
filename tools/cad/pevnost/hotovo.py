import sys;sys.path.insert(0,'/home/user/w/tr');w=sys.argv[1];sys.argv=['x','x']
import cadquery as cq,trimesh,numpy as np,trupy_podpery as T,p4m
B=trimesh.boolean;S=cq.Solid;V=cq.Vector;C='/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/'
def chk(m,o,n):
    m.merge_vertices();L=[p for p in m.split(only_watertight=False) if abs(p.volume)>5];m=trimesh.util.concatenate(L);m.export(n+'.stl');m=trimesh.load(n+'.stl');print(n,'uzavrene',m.is_watertight,'teles',len(m.split(only_watertight=False)),'zmena g %.2f'%((m.volume-o.volume)*1.24e-3),(m.extents-o.extents).round(3),flush=True);return m
if w=='P4':
    f=C+'08_trup_P4_a_motor_start/nepouzivat/trup_P4_v4';RI=25.8;q=lambda r:656+(r-RI)
    A=[p4m.zebro([(7.2,633.),(20.,633.),(25.,638.),(49.9,624.),(49.9,q(49.9)-.5),(RI-.5,q(RI)-1.5),(RI-.5,640.5),(7.2,640.5)],2.,a) for a in(340,20,60,140,205,280)]
    Q=[T.rot(T.okno(b),a) for a,b in((100.,23.),(245.,15.),(316.,17.5))]
    print('zebro x okno',[round(sum(z.intersect(k).Volume() for k in Q),2) for z in A]);n='trup_P4_v5';D=[]
    # žebra jen mimo díru na šroub a kapsu
    A=[z.cut(T.cy(7.05,630,660)) for z in A]
else:
    f=C+'03_tvc_a_motor_pristani/nepouzivat/tvc_ram_osy_Y_v1';n='tvc_ram_osy_Y_v2';A=[];Z=40.6
    for g in(1,-1):A.append(S.extrudeLinear(cq.Wire.makePolygon([V(-7,-8,g*34.8),V(-7,8,g*34.8),V(-7,8,g*36),V(-7,5.5,g*Z),V(-7,-5.5,g*Z),V(-7,-8,g*36)],close=True),[],V(14,0,0)))
    D=[S.makeCylinder(2.55,12,V(0,0,g*30),V(0,0,g)) for g in(1,-1)]
    for a in A:T.tm(a).export('nalitek%d.stl'%A.index(a))
o=trimesh.load(f+'.stl');m=B.union([o]+[T.tm(a) for a in A],engine='manifold')
if D:m=B.difference([m]+[T.tm(a) for a in D],engine='manifold')
m=chk(m,o,n)
s=cq.importers.importStep(f+'.step').val();s=max(s.Solids(),key=lambda q:q.Volume());v=s.Volume()
for k in A:
    for tol in(None,1e-3,1e-4,1e-2):
        r=s.fuse(k,tol=tol) if tol else s.fuse(k);d=r.Volume()-s.Volume()
        if r.isValid() and len(r.Solids())==1 and 5<d<=k.Volume()+1:s=r.Solids()[0];break
    else:print('NEPOVEDLO',d,len(r.Solids()))
for k in D:
    r=s.cut(k);s=max(r.Solids(),key=lambda q:q.Volume())
print(n,'STEP platny',s.isValid(),'zmena g %.2f'%((s.Volume()-v)*1.24e-3));a=cq.Assembly();a.add(s,name=n,color=cq.Color(.72,.75,.8));a.export(n+'.step')

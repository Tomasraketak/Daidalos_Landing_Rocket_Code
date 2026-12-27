import trimesh,numpy as np,glob
C='/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/';B=trimesh.boolean
a=trimesh.load(C+'05_nohy/k_vyrobe/patka.stl');b=trimesh.load('patka_v2.stl');print('uzavrene',a.is_watertight,b.is_watertight)
import shapely
def pr(q,d):
    M=trimesh.geometry.align_vectors(d,[0,0,1]);v=(q.vertices@M[:3,:3].T)[:,:2];P=shapely.polygons(v[q.faces[(q.face_normals@d)>.02]]);P=P[shapely.area(P)>1e-5];return shapely.union_all(shapely.buffer(P,.002),grid_size=.001).area
e1=np.array([1,0,1])/2**.5;u=np.array([.332,.943]);u/=np.linalg.norm(u);Y=np.array([0,1.,0]);ea=u[1]*e1-u[0]*Y;es=u[0]*e1+u[1]*Y;E=np.array([ea,np.cross(es,ea),es]);P=66.107*e1+np.array([0,333.06,0])
for n,d in(('let',Y),('vyklopeno',np.cos(np.radians(60))*Y+np.sin(np.radians(60))*e1)):
    print(n,'celni plocha v1 %.0f v2 %.0f'%tuple(pr(q,d) for q in(a,b)),'nejzazsi bod',[(q.vertices@d).max().round(1) for q in(a,b)])
def flat(q,d):  # tupé čelní plošky: normála do 25° proti proudu
    k=q.face_normals@(-d)>np.cos(np.radians(25));return q.area_faces[k].sum()
print('tupe plosky proti proudu v1 %.0f v2 %.0f mm2'%(flat(a,Y),flat(b,Y)))
for f in sorted(glob.glob(C+'0[4-9]*/k_vyrobe/*.stl')+glob.glob(C+'05_nohy/nakoupene/*.stl')+glob.glob(C+'1*/k_vyrobe/*.stl')):
    m=trimesh.load(f)
    if f.endswith('patka.stl') or (m.bounds[0]>b.bounds[1]).any() or (m.bounds[1]<b.bounds[0]).any():continue
    try:r=[round(B.intersection([q,m],engine='manifold').volume,2) for q in(a,b)]
    except Exception as e:r='?'
    print(f.split('/')[-1],'prunik v1, v2',r)

for q,n in((a,'v1'),(b,'v2')):
    q=q.copy();q.vertices=(q.vertices-P)@E.T;q.apply_translation([0,0,-q.bounds[0][2]]);q.export('tisk_patka_%s.stl'%n);print(n,'det %.2f'%np.linalg.det(E),'plocha na podlozce %.0f'%q.area_faces[(q.face_normals[:,2]<-.99)&(q.triangles_center[:,2]<.05)].sum())

"""Patka nohy v2: stejné dutiny jako v1 (žlábek, sedlo, objímky, drážka, otvory na pásku), nové hladké vnější tělo.
Místní osy: a = ven od žlábku, t = tečně, s = podél žlábku k zádi."""
import cadquery as cq,numpy as np,trimesh,sys
from shapely.geometry import Point,Polygon,LineString
from shapely.ops import unary_union
from shapely import affinity
from scipy.ndimage import gaussian_filter
from scipy.interpolate import PchipInterpolator as I
S=cq.Solid;V=cq.Vector;K='/home/user/Daidalos_Landing_Rocket_Code/CAD/Daidalos_V2/05_nohy/'
s0=cq.importers.importStep(K+(sys.argv[1] if len(sys.argv)>1 else 'k_vyrobe/patka')+'.step').val();s0=max(s0.Solids(),key=lambda q:q.Volume())
e1=np.array([1,0,1])/2**.5;u=np.array([.332,.943]);u/=np.linalg.norm(u);Y=np.array([0,1.,0])
ea=u[1]*e1-u[0]*Y;es=u[0]*e1+u[1]*Y;et=np.cross(es,ea);P0=66.107*e1+np.array([0,333.06,0]);TC=-.4*np.sign(et@np.array([-1,0,1]))
pl=cq.Plane(origin=tuple(P0),xDir=tuple(ea),normal=tuple(es))
E=np.array([ea,et,es]);L0=s0.transformShape(pl.fG);b=L0.BoundingBox();print('v1 mistne a %.1f..%.1f t %.1f..%.1f s %.1f..%.1f'%(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax),'objem',L0.Volume())
g=np.sign(et@np.array([-1,0,1]))
R=[(np.array([10.58,g*-12.07,-3.58]),np.array([-.2592,g*.058,.9640])),(np.array([10.42,g*11.37,-3.6]),np.array([-.2585,g*-.059,.9642]))]
R=[(p-d*(p[2]/d[2]),d/np.linalg.norm(d)) for p,d in R];os_=lambda i,s:R[i][0][:2]+R[i][1][:2]/R[i][1][2]*s
SE=43.                                     # konec špičky
Wf=I([-19.5,-18.5,-16,-10,5,20,31,SE],[9.8,11.0,12.1,12.6,12.9,13.2,13.2,13.2]);At=I([-19.5,-18,-14,0,30,SE],[7.5,8.0,8.4,8.4,8.4,8.4]);Ab=I([-19.5,-18,-12,0,20,30,SE],[-8.8,-9.8,-10.9,-11,-10.8,-9.5,-9.5])
def zmens(s):
    x=np.clip((s-30.3)/(SE-30.3),0,1);return (1-x**2.2)**.5
SX=np.r_[-19.5,-18.6,-17.3,-15.5,-13.5,-11.5,-9.5,-7.,-3.5,1,6,11,16,21,25.5,29,31.5,33.5,35.5,37.5,39,40.3,41.4,42.2,42.7,42.93]
N=64;th=np.linspace(-np.pi,np.pi,N,endpoint=False);O=[];Ce=[]
fine=np.linspace(-19.5,SE-.02,240)
def obrys(s):
    s_=min(s,30.3);A,B,W=float(At(s_)),float(Ab(s_)),float(Wf(s_));q=np.linspace(0,2*np.pi,200)
    a=np.cos(q);t=np.sin(q);p=2/2.4;c=-1.5
    base=Polygon(np.c_[c+np.where(a>0,A-c,c-B)*abs(a)**p*np.sign(a),TC+W*abs(t)**p*np.sign(t)])
    x=np.clip((s_+20.5)/15.5,0,1);w=x*x*(3-2*x);k=[base]
    for i in(0,1):
        z=os_(i,s_);n=np.array([1.5,TC+np.sign(z[1])*6.5]);k.append(Point(*(n+(z-n)*w)).buffer(5.05,64))
    return unary_union(k).buffer(9,64).buffer(-9,64)
RR=np.zeros((len(fine),N))
for i,s in enumerate(fine):
    o=obrys(s);c=Point(-1.,TC)
    for j,t in enumerate(th):RR[i,j]=o.boundary.intersection(LineString([(-1,TC),(-1+60*np.cos(t),TC+60*np.sin(t))])).distance(c) if True else 0
RR=gaussian_filter(RR,[5,1.0],mode=['nearest','wrap'])
W=[]
for s in SX:
    r=np.array([np.interp(s,fine,RR[:,j]) for j in range(N)])*zmens(s);ca=-1+2.2*(1-zmens(s))
    e=cq.Edge.makeSpline([V(ca+x*np.cos(t),TC+x*np.sin(t),s) for x,t in zip(r,th)],periodic=True);W.append(cq.Wire.assembleEdges([e]))
T=S.makeLoft(W,False);print('telo',T.isValid(),T.Volume());T0=T
# dutiny
box=lambda a,b,c,d,e,f:S.makeBox(b-a,d-c,f-e,V(a,c,e))
tl=min(TC-6.51,TC+6.51)
k0=box(-20,6.7,tl,tl+13.02,0,10).cut(L0);f_=max((f for f in k0.Faces() if f.geomType()=='PLANE' and abs(f.Center().z)<1e-3),key=lambda f:f.Area());print('profil zlabku',f_.Area())
kan=[S.extrudeLinear(f_.outerWire(),[],V(0,0,q)) for q in(19.5,-25)];kan=[kan[0].fuse(kan[1]).clean(),S.makeCone(6.5,5.2,10.,V(0,TC,19.5),V(0,0,1)),S.makeCylinder(5.5,45,V(-11.49,TC,19.5),V(0,0,1)).fuse(box(-25,-11.49,TC-5.5,TC+5.5,19.5,64.5))]
mirr=lambda t:t
ods=[]
for p,d in R:
    e=p+d*(31.4/d[2]);ods.append(S.makeCylinder(3.08,90,V(*e),V(*(-d))))
for t in(TC+8.64,TC-8.64) if False else ():pass
for lo,hi in((7.2,9.25),(-10.15,-8.1)):
    a,b_=sorted((g*lo,g*hi));ods.append(box(-20,20,a,b_,-17.1,-13.1))
for q in kan+ods:
    if q.Volume()<1:continue
    n=T.cut(q);T=max(n.Solids(),key=lambda z:z.Volume())
print('hotovo',T.isValid(),len(T.Solids()),'objem %.0f (v1 %.0f)'%(T.Volume(),L0.Volume()));b=T.BoundingBox();print('v2 a %.1f..%.1f t %.1f..%.1f s %.1f..%.1f'%(b.xmin,b.xmax,b.ymin,b.ymax,b.zmin,b.zmax))

def tm(q):
    q.exportStl('/tmp/q.stl',.01,.06);z=trimesh.load('/tmp/q.stl');assert z.is_watertight,q.Volume();return z
m=trimesh.boolean.difference([tm(T0)]+[tm(q) for q in kan+ods if q.Volume()>1],engine='manifold');m=max(m.split(only_watertight=False),key=lambda q:q.volume);m.export('pat2_mistni.stl');print('STL objem %.0f'%m.volume)
L0.exportStl('/tmp/pat1_mistni.stl',.02,.1);T.exportBrep('pat2_mistni.brep')
G=T.transformShape(pl.rG);m.apply_transform(np.vstack([np.c_[E.T,P0],[0,0,0,1]]));m.export('patka_v2.stl');a=cq.Assembly();a.add(G,name='patka_v2',color=cq.Color(.85,.55,.3));a.export('patka_v2.step');m=trimesh.load('patka_v2.stl');print('STL',m.is_watertight,len(m.split()),G.isValid(),m.bounds.round(1).tolist())

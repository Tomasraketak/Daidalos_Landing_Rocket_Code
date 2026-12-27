"""Voxelový MKP držáku A (v1, v3, v4, v5) s vlepenou tyčí: tlak v tyči 500 N, páčení do strany a ohyb ve směru vyklápění 1 N·m."""
import sys,numpy as np,time,trimesh;from zaklad import *
import scipy.sparse as sp,pypardiso
h=.33;n=sys.argv[1];f={'v1':C+N+'nepouzivat/drzak_vzpery_A_v1.stl','v3':C+N+'nepouzivat/drzak_vzpery_A_v3.stl','v4':C+N+'nepouzivat/drzak_vzpery_A_v4.stl','v5':C+N+'k_vyrobe/drzak_vzpery_A_v5.stl'}[n]
t=trimesh.load(f);t.apply_transform(M);D=man(t).translate(DA);R=(man(tm(LEG['boční tyč B'])).translate(DA)^mf.Manifold.cube([40,36,40]).translate([30,-50,-50]))
lo=np.array([42.,-53.1,-38.7]);nx=np.ceil((np.array([57,-14.,-26])-lo)/h).astype(int)
def vox(m):
    g=np.zeros(nx,bool);from matplotlib.path import Path
    xy=np.stack(np.meshgrid(lo[0]+(np.arange(nx[0])+.5)*h,lo[1]+(np.arange(nx[1])+.5)*h,indexing='ij'),-1).reshape(-1,2)
    for k in range(nx[2]):
        a=np.zeros(len(xy),int)
        for c in m.slice(lo[2]+(k+.5)*h).to_polygons():a^=Path(np.vstack([c,c[:1]])).contains_points(xy).astype(int)
        g[:,:,k]=a.reshape(nx[0],nx[1])>0
    return g
d,r=vox(D),vox(R);d&=~r;from scipy import ndimage as nd
s=d|r;l,k=nd.label(s);s=l==np.argmax(np.bincount(l.ravel())[1:])+1;d&=s;r&=s
I=np.argwhere(s);E=np.where(r[s],60000.,1700.);nn=nx+1;idx=lambda a:a[...,0]*nn[1]*nn[2]+a[...,1]*nn[2]+a[...,2]
c8=np.array([[0,0,0],[1,0,0],[1,1,0],[0,1,0],[0,0,1],[1,0,1],[1,1,1],[0,1,1]]);el=idx(I[:,None]+c8);u,el=np.unique(el,return_inverse=True);el=el.reshape(-1,8);X=lo+np.stack(np.unravel_index(u,nn),-1)*h
nu=.36;Dm=np.zeros((6,6));Dm[:3,:3]=nu;Dm[range(3),range(3)]=1-nu;Dm[range(3,6),range(3,6)]=(1-2*nu)/2;Dm/=(1+nu)*(1-2*nu)
def Bm(p):
    q=c8*2-1;dN=np.array([[q[i,a]*np.prod([1+q[i,b]*p[b] for b in range(3) if b!=a])/8 for a in range(3)] for i in range(8)])*2/h;B=np.zeros((6,24))
    for i in range(8):
        x,y,z=dN[i];B[:,3*i:3*i+3]=[[x,0,0],[0,y,0],[0,0,z],[y,x,0],[0,z,y],[z,0,x]]
    return B
g=3**-.5;K=sum(Bm(p).T@Dm@Bm(p) for p in np.array(np.meshgrid([-g,g],[-g,g],[-g,g])).T.reshape(-1,3))*(h/2)**3
e3=(el[:,:,None]*3+np.arange(3)).reshape(-1,24);nd_=3*len(X)
A=sp.csr_matrix((np.outer(E,K.ravel()).ravel(),(np.repeat(e3,24,1).ravel(),np.tile(e3,(1,24)).ravel())),shape=(nd_,nd_))
rp=np.hypot(X[:,0]-H[0],X[:,1]-H[1]);pin=rp<2+h*.8
end=np.where((X[:,1]>-15.2)&(X[:,1]>X[:,1].max()-.01))[0]
ax=np.array([0,1.,0]);w=trimesh.load(C+LEG['boční tyč B']);w.apply_transform(M);V_=np.linalg.eigh(np.cov(w.vertices.T))[1][:,-1];ax=V_*np.sign(V_[1])
def F(v):b=np.zeros((len(X),3));b[end]=v/len(end);return b.ravel()
arm=(X[end,1].mean()-H[1])
B0=Bm([0,0,0]);out=[]
for nm,v,fix in(('tlak 500 N',-500*ax,pin&(X[:,1]>H[1]-.5)),('do strany 1 N·m',np.array([0,0,1000/arm]),pin),('ohyb ven 1 N·m',np.array([1000/arm,0,0]),pin),('ohyb dovnitř 1 N·m',np.array([-1000/arm,0,0]),pin)):
    fr=np.ones(nd_,bool);fr[(np.where(fix)[0][:,None]*3+np.arange(3)).ravel()]=False;b=F(v);U=np.zeros(nd_);U[fr]=pypardiso.spsolve(A[fr][:,fr].tocsr(),b[fr])
    S=(U[e3]@B0.T@Dm.T)*E[:,None];cx=X[el].mean(1);G=np.zeros((6,*nx));W=nd.uniform_filter(d.astype(float),3)
    for i in range(6):q=np.zeros(nx);q[s]=S[:,i];q[~d]=0;G[i]=nd.uniform_filter(q,3)/np.maximum(W,1e-9)
    vm=np.sqrt(.5*((G[0]-G[1])**2+(G[1]-G[2])**2+(G[2]-G[0])**2)+3*(G[3]**2+G[4]**2+G[5]**2))
    Y=lo[1]+(np.arange(nx[1])+.5)*h;xx=lo[0]+(np.arange(nx[0])+.5)*h;rr=np.hypot(*np.meshgrid(xx-H[0],Y-H[1],indexing='ij'))[:,:,None]
    kr=d&(rr>3.1)&(Y[None,:,None]<-37);al=lambda q,m:np.partition(q[m],-max(8,int(.002*m.sum())))[-max(8,int(.002*m.sum()))]
    print(n,nm,'krček: Mises %.1f, tah mezi vrstvami %.1f MPa; celý díl mimo díru %.1f'%(al(vm,kr),al(G[2],kr),al(vm,d&(rr>2.6))),'posun %.3f'%np.linalg.norm(U.reshape(-1,3)[end].mean(0)),flush=True)
print(n,'voxelů',d.sum(),'objem',d.sum()*h**3)

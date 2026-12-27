"""Lineární FEM (čtyřstěny T10) s oddělenou skořepinou a výplní. solve(...) vrací posuny a napětí v Gaussových bodech."""
import numpy as np,scipy.sparse as sp,pypardiso,trimesh,shapely,time
a_,b_=.5854101966249685,.1381966011250105
GP=np.full((4,4),b_);np.fill_diagonal(GP,a_)
ED=[(0,1),(1,2),(0,2),(0,3),(1,3),(2,3)]
def dN(L):                                    # derivace podle L (10x4)
    d=np.zeros((10,4))
    for i in range(4):d[i,i]=4*L[i]-1
    for k,(i,j) in enumerate(ED):d[4+k,i]=4*L[j];d[4+k,j]=4*L[i]
    return d
def load(nm):
    q=np.load(nm+'_mesh.npz');return q['X'],q['C'],q['T'],q['V']
def fill(P,mesh,per,sv=1.,lw=.65,ax=1,up=0):   # True = bod leží ve výplni; vrstvy kolmo na osu ax
    ys=np.arange(mesh.bounds[0][ax]+.1,mesh.bounds[1][ax],.5);n=np.eye(3)[ax];o=[i for i in range(3) if i!=ax];R=[]
    for y in ys:
        s=mesh.section(plane_origin=n*(y+1.3e-4),plane_normal=n);g=shapely.Polygon()
        if s is not None:
            for d in s.discrete:
                if len(d)>3:g=g.symmetric_difference(shapely.Polygon(d[:,o]).buffer(0))
        g=g.buffer(-per*lw);shapely.prepare(g);R.append(g)
    k=np.clip(np.round((P[:,ax]-ys[0])/.5).astype(int),0,len(ys)-1);res=np.ones(len(P),bool);m=int(round(sv/.5))
    for dk in range(-m,m+1):
        kk=k+dk;bad=(kk<0)|(kk>=len(ys));res[bad]=False
        for j in np.unique(kk[~bad]):
            i=np.where((kk==j)&res)[0]
            if len(i):res[i]=shapely.contains_xy(R[j],P[i][:,o[0]],P[i][:,o[1]])
    return res
def K(X,C,E,nu):
    ne=len(C);J=X[C[:,1:4]]-X[C[:,:1]];iJ=np.linalg.inv(J);V=abs(np.linalg.det(J))/6   # řádky J = dx/dL
    G=np.zeros((ne,4,3));G[:,1:]=np.swapaxes(iJ,1,2);G[:,0]=-G[:,1:].sum(1)
    lam=E*nu/((1+nu)*(1-2*nu));mu=E/(2*(1+nu));Ke=np.zeros((ne,30,30));Bs=[]
    for g in GP:
        B=np.einsum('ij,ejk->eik',dN(g),G);Bs.append(B);w=V/4
        A=np.einsum('eia,ejb->eiajb',B,B)
        k=(lam*w)[:,None,None,None,None]*A+(mu*w)[:,None,None,None,None]*np.einsum('eiajb->eibja',A)
        t=(mu*w)[:,None,None]*np.einsum('eia,eja->eij',B,B)
        for d in range(3):k[:,:,d,:,d]+=t
        Ke+=k.reshape(ne,30,30)
    D=(C[:,:,None]*3+np.arange(3)).reshape(ne,30)
    I=np.repeat(D,30,1).ravel();Jn=np.tile(D,(1,30)).ravel();n=3*len(X)
    return sp.csr_matrix((Ke.ravel(),(I,Jn)),shape=(n,n)),Bs,lam,mu,V
def solve(X,C,E,nu,fix,FF,extra=None):         # fix: indexy dof; FF: seznam vektorů sil; extra: matice přičtená ke K (vazby penaltou)
    t=time.time();A,Bs,lam,mu,V=K(X,C,E,nu)
    if extra is not None:A=A+extra
    n=A.shape[0];free=np.ones(n,bool);free[fix]=False;f=np.where(free)[0];Aff=sp.triu(A[f][:,f],format='csr');Aff.sort_indices()
    ps=pypardiso.PyPardisoSolver(mtype=2);b=np.array(FF).T[f];x=np.zeros((n,len(FF)));x[f]=pypardiso.spsolve(Aff,np.asfortranarray(b),solver=ps).reshape(b.shape);ps.free_memory(everything=True)
    print('  reseni',n,'dof',round(time.time()-t),'s',flush=True);out=[]
    for c in range(len(FF)):
        U=x[:,c].reshape(-1,3);S=np.zeros((len(C),4,3,3))
        for g,B in enumerate(Bs):
            H=np.einsum('eia,eib->eab',B,U[C]);e=(H+np.swapaxes(H,1,2))/2
            S[:,g]=2*mu[:,None,None]*e+(lam*np.trace(e,axis1=1,axis2=2))[:,None,None]*np.eye(3)
        out.append((U,S))
    return out,V
def plocha(X,T,sel):                           # stěny (T6), jejichž všechny rohy splní sel; vrací trojúhelníky a plochy
    m=sel[T[:,:3]].all(1);t=T[m];n=np.cross(X[t[:,1]]-X[t[:,0]],X[t[:,2]]-X[t[:,0]])/2;return t,np.linalg.norm(n,axis=1),n
def tlak(X,t,A,q):                             # konzistentní síly na T6: třetina na každý střed hrany; q = vektor na plochu (3) nebo (nt,3)
    f=np.zeros((len(X),3));q=np.broadcast_to(q,(len(t),3))
    for k in (3,4,5):np.add.at(f,t[:,k],q*(A/3)[:,None])
    return f.ravel()
def zprum(P,V,s,r,ids):                        # průměr napětí v kouli r kolem vybraných prvků (kritická vzdálenost)
    from scipy.spatial import cKDTree
    k=cKDTree(P);return np.array([np.average(s[j],axis=0,weights=V[j]) for j in k.query_ball_point(P[ids],r)])
def hodnot(P,V,S,inf,nm,ax=1,Rz=15.,Rx=30.,tz=12.,vf=.2,r=.8,mask=None):
    M=S.mean(1);sk=~inf
    if mask is not None:sk=sk&mask
    o=[i for i in range(3) if i!=ax];res={}
    def idx(M):
        n=np.maximum(M[:,ax,ax],0);t=np.hypot(M[:,ax,o[0]],M[:,ax,o[1]]);p=np.linalg.eigvalsh(M);return np.sqrt((n/Rz)**2+(t/tz)**2),np.maximum(p[:,2],0)/Rx,n,t,p[:,2]
    I=np.where(sk)[0];a=idx(M[I]);top=I[np.argsort(-np.maximum(a[0],a[1]))[:1500]]
    # průměr jen přes skořepinu
    Q=zprum(P[sk],V[sk],M[sk],r,np.searchsorted(np.where(sk)[0],top));b=idx(Q);j=b[0].argmax();k=b[1].argmax()
    out=dict(vrstvy=b[0][j],mist_v=P[top[j]].round(1).tolist(),syy=b[2].max(),tau=b[3].max(),plast=b[1][k],mist_p=P[top[k]].round(1).tolist(),spicka=a[2].max())
    ii=inf if mask is None else inf&mask
    if ii.any():
        m=M[ii];n=np.maximum(m[:,ax,ax],0);t=np.hypot(m[:,ax,o[0]],m[:,ax,o[1]]);v=np.sqrt((n/(Rz*vf*.5))**2+(t/(tz*vf*.5))**2);q=np.percentile(v,99.9);out['vypln']=q;out['mist_i']=P[ii][v.argmax()].round(1).tolist()
    print(f"  {nm}: mezi vrstvami {out['vrstvy']*100:.0f} % pevnosti (tah {out['syy']:.1f}, smyk {out['tau']:.1f} MPa, spicka bez prumeru {out['spicka']:.1f}) {out['mist_v']}; v materialu {out['plast']*100:.0f} % {out['mist_p']}"+(f"; vypln {out['vypln']*100:.0f} % {out['mist_i']}" if 'vypln' in out else ''),flush=True);return out

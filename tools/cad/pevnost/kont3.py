"""Čepy Ø5 jako tuhá tělesa v jednostranném kontaktu s dírou (tlačí jen tam, kde dosednou). kont.py nm per vf F [podil] [osa vrstev]"""
import sys,numpy as np,trimesh,scipy.sparse as sp,pypardiso;import solv;from solv import *
nm=sys.argv[1];per=float(sys.argv[2]);vf=float(sys.argv[3]);F=float(sys.argv[4]);pod=float(sys.argv[5]);ax=int(sys.argv[6]) if len(sys.argv)>6 else 1
X,C,T,V=load(nm);P=X[C[:,:4]].mean(1);ms=trimesh.load(nm+'.stl');n=len(X)
inf=fill(P,ms,per,ax=ax);E=np.where(inf,1700*vf**1.8,1700.)
i=2 if nm.startswith('ram') else 0;o=2-i;zb={'ram':27.}.get(nm[:3],32.);lim=(40.65 if nm=='ram2' else 38.95 if nm=='ram3' else 36.1) if i==2 else 47.55
rr=np.hypot(X[:,1],X[:,o]);pins=[]
for s in(1,-1):
    a=X[:,i]*s;t,A,nn=plocha(X,T,((rr<2.72)|((nm=='ram3')&(rr<5.2)&(rr>4.9)&(abs(X[:,2])>36.5)))&(a>30)&(a<lim+.02));w=np.zeros(n)
    for k in(3,4,5):np.add.at(w,t[:,k],A/3)
    for k in(0,1,2):np.add.at(w,t[:,k],A*1e-3)
    q=np.where(w>1e-6)[0];r=X[q].copy();rad=np.zeros((len(q),3));rad[:,1]=X[q,1];rad[:,o]=X[q,o];d=np.linalg.norm(rad,axis=1);rad/=d[:,None];pins.append((s,q,w[q],rad,np.maximum(d-np.where(d>4,5.,2.5),0)))
A0,Bs,lam,mu,V=K(X,C,E,np.full(len(C),.38))
if nm.startswith('ram'):fx=np.where((abs(np.hypot(X[:,1],X[:,2])-8.05)<.25)&(abs(X[:,0])>29.3)&(abs(X[:,0])<34.7)&(X[:,1]<-3))[0];fix=fx*3+1
else:fix=(np.where(X[:,1]>12.99)[0][:,None]*3+np.arange(3)).ravel()
N=3*n+12;A0=sp.block_diag([A0+sp.eye(3*n)*(5./n),sp.diags([1.,1.,1.,50.,50.,50.]*2)],format='csr')
def G_(p,j):                                  # řádky: posun čepu ve směru normály minus posun stěny
    s,q,w,rad,g=p;m=len(q);c=np.zeros(3);c[i]=s*zb;L=X[q]-c;R=np.cross(L,rad)
    r=np.arange(m);I=np.concatenate([np.repeat(r,3),np.repeat(r,6)]);J=np.concatenate([(q[:,None]*3+np.arange(3)).ravel(),np.tile(3*n+6*j+np.arange(6),m)]);v=np.concatenate([-rad.ravel(),np.hstack([rad,R]).ravel()])
    return sp.csr_matrix((v,(I,J)),shape=(m,N))
Gs=[G_(p,j) for j,p in enumerate(pins)];act=[(p[3][:,1]>.3) for p in pins]
free=np.ones(N,bool);free[fix]=False;f=np.where(free)[0]
for it in range(12):
    M=A0;b=np.zeros(N);b[3*n+1]=F*pod;b[3*n+7]=F*(1-pod)
    for g,p,a in zip(Gs,pins,act):k=2e4*p[2]*a;M=M+g.T@sp.diags(k)@g;b+=g.T@(k*p[4])
    At=sp.triu(M.tocsr()[f][:,f],format='csr');At.sort_indices();ps=pypardiso.PyPardisoSolver(mtype=2);u=np.zeros(N);u[f]=pypardiso.spsolve(At,b[f],solver=ps);ps.free_memory(everything=True)
    na=[(g@u-p[4])>0 for g,p in zip(Gs,pins)];ch=sum((x!=y).sum() for x,y in zip(na,act));act=na
    if ch<=6:break
U=u[:3*n].reshape(-1,3);S=np.zeros((len(C),4,3,3))
for g,B in enumerate(Bs):
    H=np.einsum('eia,eib->eab',B,U[C]);e=(H+np.swapaxes(H,1,2))/2;S[:,g]=2*mu[:,None,None]*e+(lam*np.trace(e,axis1=1,axis2=2))[:,None,None]*np.eye(3)
print(nm,'per',per,'vypln',vf,'F',F,'podil',pod,'vrstvy',"XYZ"[ax],'iteraci',it+1,'zmen',ch,'posun cepu',np.round(u[[3*n+1,3*n+7]],3),'naklon cepu st',np.round(np.degrees(u[[3*n+3+o,3*n+9+o]]),2),'tlak na stenu max',[round(float((2e4*np.maximum(g@u-p[4],0)).max()),1) for g,p in zip(Gs,pins)])
q=hodnot(P,V,S,inf,'  ',vf=vf,ax=ax)
M=np.hypot(P[:,1],P[:,o])>5;hodnot(P,V,S,inf,"  dal nez 5 mm od osy cepu",vf=vf,ax=ax,mask=M)

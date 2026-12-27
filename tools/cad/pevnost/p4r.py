import sys,numpy as np,trimesh;from solv import *
nm=sys.argv[1];per=float(sys.argv[2]);vf=float(sys.argv[3])
X,C,T,V=load(nm);P=X[C[:,:4]].mean(1);ms=trimesh.load(nm+'.stl')
inf=fill(P,ms,per) if vf<1 else np.zeros(len(P),bool);E=np.where(inf,1700*max(vf,.01)**1.8*1.0,1700.)
r=np.hypot(X[:,0],X[:,2]);fx=np.where(X[:,1]<600.05)[0];fix=(fx[:,None]*3+np.arange(3)).ravel()
t,A,n=plocha(X,T,(abs(X[:,1]-648)<.02)&(r>17.3)&(r<22.9));c=X[t[:,:3]].mean(1);rc=np.hypot(c[:,0],c[:,2])
m=rc>17.5;t,A,c=t[m],A[m],c[m]
ang=np.degrees(np.arctan2(c[:,2],c[:,0]));F0=300.
f1=tlak(X,t,A,(0,-F0/A.sum(),0));s=abs((ang-100+180)%360-180)<45
f2=tlak(X,t[s],A[s],(0,-F0/A[s].sum(),0))
(R,V)=solve(X,C,E,np.full(len(C),.38),fix,[f1,f2]);print(nm,'per',per,'vypln',vf,'objem vyplne %.1f z %.1f cm3'%(V[inf].sum()/1e3,V.sum()/1e3),'sila',f1.reshape(-1,3).sum(0).round(1))
msk=(P[:,1]>606)
for k,(U,S) in zip(('300 N rovnomerne','300 N jen na ctvrtine lemu'),R):
    print('  posun %.3f mm'%abs(U[np.unique(t),1]).max());hodnot(P,V,S,inf,k,vf=max(vf,.01),mask=msk)

"""Srovnání pevnosti patky v1 a v2 (vrstvy kolmo na žlábek): osový tlak hlavní tyče a boční páčení tyče."""
import sys,numpy as np,trimesh;from solv import *
i=sys.argv[1];X,C,T,V=load('pf'+i);e1=np.array([1,0,1])/2**.5;u=np.array([.332,.943]);u/=np.linalg.norm(u);Y=np.array([0,1.,0]);ea=u[1]*e1-u[0]*Y;es=u[0]*e1+u[1]*Y;E3=np.array([ea,np.cross(es,ea),es]);X=(X-(66.107*e1+np.array([0,333.06,0])))@E3.T
m=trimesh.load('tisk_patka_v%s.stl'%i);m.apply_translation([0,0,-19.5]);P=X[C[:,:4]].mean(1);inf=fill(P,m,4,ax=2);E=np.where(inf,1700*.4**1.8,1700.)
d=E3@(np.cos(np.radians(60))*Y+np.sin(np.radians(60))*e1);h=X@d;fix=(np.where(h>h.max()-1.5)[0][:,None]*3+np.arange(3)).ravel()
r=np.hypot(X[:,0],X[:,1]);n=len(X);F=[]
t,A,_=plocha(X,T,(abs(X[:,2]-29.5)<.02)&(r<5.7));F.append(tlak(X,t,A,np.array([0,0,500/A.sum()])));print('v'+i,'dno sedla',A.sum().round(1))
t,A,nn=plocha(X,T,(r<6.95)&(X[:,2]<-9));c=X[t[:,:3]].mean(1);k=(c[:,1]>2)&(c[:,2]<-9);F.append(tlak(X,t[k],A[k],np.array([0,100/A[k].sum(),0])))
t,A,nn=plocha(X,T,(r<6.95)&(X[:,2]<-9));k=X[t[:,:3]].mean(1)[:,0]>3;F.append(tlak(X,t[k],A[k],np.array([100/A[k].sum(),0,0])))
q=np.where((X[:,2]>0)&(X[:,2]<31)&(X[:,0]>-2))[0];bore=[]
out,V=solve(X,C,E,np.full(len(C),.38),fix,F[:1]);mk=h[C[:,:4]].mean(1)<h.max()-5;hodnot(P,V,out[0][1],inf,'osove 500 N',ax=2,vf=.4,mask=mk);print('   stlaceni',abs(out[0][0][:,2]).max().round(3))
fx=(np.where(X[:,2]>12)[0][:,None]*3+np.arange(3)).ravel()
out,V=solve(X,C,E,np.full(len(C),.38),fx,F[1:]);mk=P[:,2]<11
for o,nm in zip(out,('bocne 100 N','ven 100 N')):hodnot(P,V,o[1],inf,nm,ax=2,vf=.4,mask=mk)

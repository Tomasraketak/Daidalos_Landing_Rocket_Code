import sys,numpy as np,trimesh,scipy.sparse as sp;from solv import *
nm=sys.argv[1];per=float(sys.argv[2]);vf=float(sys.argv[3]);F=float(sys.argv[4]) if len(sys.argv)>4 else 300.
ax=int(sys.argv[5]) if len(sys.argv)>5 else 1;Ep=float(sys.argv[6]) if len(sys.argv)>6 else 200000.
X,C,T,V=load(nm);P=X[C[:,:4]].mean(1);ms=trimesh.load(nm+'.stl');x,y,z=X.T
inf=fill(P,ms,per,ax=ax) if vf<1 else np.zeros(len(P),bool);E0=2400. if nm=='drz' else 1700.
E=np.where(inf,E0*vf**1.8,E0);pin=np.zeros(len(P),bool);nu=np.full(len(P),.38)
if nm=='drz':
    r=np.hypot(x,z);t,A,_=plocha(X,T,abs(y-117.5)<.01);f=[tlak(X,t,A,(0,F/A.sum(),0))]
    c=X[t[:,:3]].mean(1);s=abs(np.degrees(np.arctan2(c[:,2],c[:,0])))<45;f.append(tlak(X,t[s],A[s],(0,F/A[s].sum(),0)))
    q=np.where((abs(np.hypot(x,y)-8.1)<.15)&(abs(z)>24.5)&(abs(z)<29.8)&(y<-3))[0];L=['rovnomerne','na ctvrtine lemu']
elif nm=='ram':
    pin=(np.hypot(P[:,0],P[:,1])<2.6)&(abs(P[:,2])>24.4)&(abs(P[:,2])<38.4);sel=(np.hypot(x,y)<2.6)&(abs(z)<29.7)&(abs(z)>24.4)
    f=[];L=['obe strany stejne','60:40']
    for k in(.5,.6):
        g=np.zeros((len(X),3));a=np.where(sel&(z>0))[0];b=np.where(sel&(z<0))[0];g[a,1]=F*k/len(a);g[b,1]=F*(1-k)/len(b);f.append(g.ravel())
    q=np.where((abs(np.hypot(y,z)-8.05)<.25)&(abs(x)>29.3)&(abs(x)<34.7)&(y<-3))[0]
else:
    pin=(np.hypot(P[:,2],P[:,1])<2.75)&(abs(P[:,0])>29.3)&(abs(P[:,0])<48);sel=(np.hypot(z,y)<2.75)&(abs(x)<34.7)&(abs(x)>29.3)
    f=[];L=['obe strany stejne','60:40']
    for k in(.5,.6):
        g=np.zeros((len(X),3));a=np.where(sel&(x>0))[0];b=np.where(sel&(x<0))[0];g[a,1]=F*k/len(a);g[b,1]=F*(1-k)/len(b);f.append(g.ravel())
    q=np.where(y>12.99)[0]
E[pin]=Ep;nu[pin]=.3;inf[pin]=False
fix=q*3+1 if nm in('drz','ram') else (q[:,None]*3+np.arange(3)).ravel()
n=3*len(X);(R,V)=solve(X,C,E,nu,fix,f,extra=sp.eye(n,format='csr')*(5./len(X)))
print(nm,'vazba uzlu',len(q),'plocha vyplne cm3 %.1f/%.1f'%(V[inf].sum()/1e3,V.sum()/1e3),'F',F,'vrstvy kolmo na osu','XYZ'[ax])
for k,(U,S) in zip(L,R):
    print('  posun %.3f mm'%abs(U[:,1]).max());hodnot(P,V,S,inf,k,vf=vf,mask=~pin,ax=ax)
    if pin.any():
        M=S.mean(1)[pin];i=np.abs(M[:,2,2] if nm=='ram' else M[:,0,0]).argmax();print('  cep: osove napeti max %.0f MPa'%np.abs(M[:,2,2] if nm=='ram' else M[:,0,0]).max(),P[pin][i].round(1))

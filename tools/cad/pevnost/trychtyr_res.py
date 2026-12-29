import sys,numpy as np,trimesh;from solv import *
nm=sys.argv[1];cr=float(sys.argv[2]) if len(sys.argv)>2 else 0
X,C,T,V=load(nm);P=X[C[:,:4]].mean(1);ms=trimesh.load(nm+'.stl');inf=fill(P,ms,3);E=np.where(inf,1700*.2**1.8,1700.)
r=np.hypot(X[:,0],X[:,2]);fix=(np.where(X[:,1]<575.05)[0][:,None]*3+np.arange(3)).ravel()
t,A,n=plocha(X,T,(abs(X[:,1]-648)<.02)&(r>17.3)&(r<22.9));c=X[t[:,:3]].mean(1);a=np.degrees(np.arctan2(c[:,2],c[:,0]));F=300.
s=abs((a-100+180)%360-180)<45;f=[tlak(X,t,A,(0,-F/A.sum(),0)),tlak(X,t[s],A[s],(0,-F/A[s].sum(),0))]
rp=np.hypot(P[:,0],P[:,2]);msk=(P[:,1]>590);kz=(rp>26.5)&(rp<49.4)&(P[:,1]>610)&(P[:,1]<680)
if not cr:
    (R,V)=solve(X,C,E,np.full(len(C),.38),fix,f)
    for k,(U,S) in zip(('cely lem','ctvrtina'),R):
        print(nm,k,'posun %.3f'%abs(U[np.unique(t),1]).max());hodnot(P,V,S,inf,'cele',mask=msk);hodnot(P,V,S,inf,'trychtyr',mask=msk&kz);s_=S.mean(1)[:,1,1][kz];print('   prumer napeti napric vrstvami v trychtyri %.2f MPa, podil objemu v tahu nad 0,5 MPa %.0f %%'%(np.average(s_,weights=V[kz]),100*V[kz][s_>.5].sum()/V[kz].sum()),flush=True)
else:                                             # odlepená vrstva: přenáší jen tlak
    L=np.where((P[:,1]>cr)&(P[:,1]<cr+1.2)&(rp<49.4)&(rp>0))[0]
    for k,g in zip(('cely lem','ctvrtina'),f):
        ot=np.zeros(len(C),bool)
        for it in range(4):
            e=E.copy();e[ot]*=1e-4;(R,V)=solve(X,C,e,np.full(len(C),.38),fix,[g]);U,S=R[0];eps=S.mean(1)[:,1,1];nw=np.zeros(len(C),bool);nw[L]=eps[L]>0
            nw|=ot&(eps>0);ch=(nw!=ot).sum();ot=nw
            if ch<.03*len(L):break
        print(nm,'odlepeno v y',cr,k,'otevreno %.0f %% vrstvy'%(100*V[ot].sum()/V[L].sum()),'posun %.3f'%abs(U[np.unique(t),1]).max());hodnot(P,V,S,inf,'zbytek',mask=msk&~((P[:,1]>cr-.3)&(P[:,1]<cr+1.5)))

import sys,numpy as np,trimesh;import solv;from solv import *
"""var.py nazev plne(0/1) [y vrstvy ...]  – bez vrstev zdravý díl"""
nm=sys.argv[1];pl=int(sys.argv[2]);LY=[float(v) for v in sys.argv[3:]]
X,C,T,V=load(nm);P=X[C[:,:4]].mean(1);ms=trimesh.load(nm+'.stl');inf=fill(P,ms,3);rp=np.hypot(P[:,0],P[:,2])
if pl:inf&=~((rp<30)&(P[:,1]>628)&(P[:,1]<656))
E=np.where(inf,1700*.2**1.8,1700.);r=np.hypot(X[:,0],X[:,2]);fix=(np.where(X[:,1]<570.05)[0][:,None]*3+np.arange(3)).ravel()
t,A,n=plocha(X,T,(abs(X[:,1]-648)<.02)&(r>17.3)&(r<22.9));c=X[t[:,:3]].mean(1);a=np.degrees(np.arctan2(c[:,2],c[:,0]));F=300.
f=[tlak(X,t,A,(0,-F/A.sum(),0))]
for u in (100,20) if not LY else (100,):s=abs((a-u+180)%360-180)<45;f.append(tlak(X,t[s],A[s],(0,-F/A[s].sum(),0)))
nu=np.full(len(C),.38);msk=P[:,1]>585;J=('cely lem','ctvrtina u okna','ctvrtina u zebra')
import io,contextlib
def ti(fn,*a,**k):
    with contextlib.redirect_stdout(io.StringIO()):return fn(*a,**k)
if not LY:
    (R,V)=ti(solve,X,C,E,nu,fix,f)
    for k,(U,S) in zip(J,R):
        o=ti(hodnot,P,V,S,inf,k,mask=msk);print(f"{nm} plne={pl} {k}: vrstvy {o['vrstvy']*100:.0f} % {o['mist_v']} material {o['plast']*100:.0f} % vypln {o.get('vypln',0)*100:.0f} % posun {abs(U[np.unique(t),1]).max():.3f}",flush=True)
for cr in LY:
    L=np.where((P[:,1]>cr)&(P[:,1]<cr+1.2)&(rp<49.4))[0];g=f[1];ot=np.zeros(len(C),bool)
    for it in range(4):
        e=E.copy();e[ot]*=1e-4;(R,_)=ti(solve,X,C,e,nu,fix,[g]);U,S=R[0];w=np.zeros(len(C),bool);w[L]=S.mean(1)[L,1,1]>0;ch=(w!=ot).sum();ot=w
        if ch<.04*len(L):break
    o=ti(hodnot,P,V,S,inf,'',mask=msk&~((P[:,1]>cr-.3)&(P[:,1]<cr+1.5)));print(f"{nm} plne={pl} odlepeno {cr}: rozevreno {100*V[ot].sum()/V[L].sum():.0f} %, zbytek vrstvy {o['vrstvy']*100:.0f} % {o['mist_v']} material {o['plast']*100:.0f} %",flush=True)

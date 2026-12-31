# nezávislá kontrola vzpříčení: N z rovnováhy, reakce vedení ve dvou rovinách
import numpy as np
r=6;xg0=45.21
def need(th,F,m,mc,oy=0.,tip0=51.21,xg0=45.21):
    t=np.radians(th);X=25.01+r*np.sin(t)-xg0;e=r-r*np.cos(t);L=min(50.5,tip0+r*np.sin(t))-xg0
    s=-1 if t>=0 else 1
    def g(N):
        Fz=s*mc*N;M=X*Fz-e*N      # moment kolem vnitřního kraje vedení
        Rb=-M/L;Ra=-Fz-Rb;Ry=oy*N/L
        return N-F-m*(np.hypot(Ra,Ry)+np.hypot(Rb,Ry))
    if g(1e5)<=0:return None
    a,b=0,1e5
    for _ in range(60):
        c=(a+b)/2
        if g(c)>0:b=c
        else:a=c
    return b
def tq(th,N,mc):t=np.radians(th);return N*r*(abs(np.cos(t))+mc*abs(np.sin(t)))/1000
def lim(F,mc=None,cap=.23,ths=range(50,-11,-5),**k):
    for m in np.arange(.05,1.5,.01):
        c=m if mc is None else mc
        for th in ths:
            n=need(th,F,m,c,**k)
            if n is None or tq(th,n,c)>cap:return round(m-.01,2),th
if __name__=='__main__':
    for F in(8,16,25):
        print('F',F,'dnes',lim(F),'ocel suchá .25',lim(F,.25,oy=1.3),'ocel s tukem .12',lim(F,.12,oy=1.3),'trubička .08',lim(F,.08,oy=1.3),'ložisko .02',lim(F,.02,oy=1.3))
    for x in(50,45,34,0,-10):print(x,[(m,round(need(x,8,m,.12,1.3) or -1,1)) for m in(.2,.3,.4)])
print('v2 (konec 52,01):')
for F in(8,16,25):print(F,'lozisko .03',lim(F,.03,oy=1.3,tip0=52.01),'dnes',lim(F))

import sys,time;from zaklad import *
rod=man(tm(STR['hlavní tyč']))
def cesta(foot,L=FREE,eps=1.,step=1.,do=124):
    out=[];b=None
    for ph in np.arange(0,do+.01,step):
        F=tr(foot,np.radians(ph),H);v=lambda x:(tr(rod,np.radians(x),S,L)^F).volume()
        if b is None: b=0.;
        g=b+(out[-1][1]-out[-2][1] if len(out)>1 else 0)
        # souvislá volná oblast: nejdřív najdi volný bod blízko, pak největší volné beta
        c=[x for x in g+np.r_[0,-np.arange(.25,8,.25)] if v(x)<eps]+[x for x in g+np.arange(.25,6,.25) if v(x)<eps]
        if not c: out.append((ph,np.nan,v(g)));print('neprůchozí',ph,round(v(g)),flush=True);return np.array(out)
        lo=c[0];hi=lo
        while v(hi+.25)<eps and hi-lo<12: hi+=.25
        a,d=hi,hi+.25
        for _ in range(5):
            m=(a+d)/2
            if v(m)<eps:a=m
            else:d=m
        b=a;out.append((ph,b,v(b)))
    return np.array(out)
if __name__=='__main__':   # uloží kin_s.npy, z něj čtou ostatní skripty
    K=cesta(leg('patka'),step=2.,eps=1.6);np.save('kin_s.npy',K);print(K[::5].round(1))

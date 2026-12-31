"""Náhodné odchylky tisku (40 kombinací): kolik N udrží západka v1, v3 a v4."""
from sim import *;import v4,json;from multiprocessing import Pool
json.dump(v4.prof(),open('v4.json','w'))
rng=np.random.default_rng(3);N=40
P=[dict(R=rng.uniform(.2,.4),d=rng.uniform(-.12,.12),vule=rng.uniform(.2,.65),ned=rng.uniform(0,.9),fr=rng.uniform(.05,.35),E=rng.uniform(1200,2000)) for _ in range(N)]
def J(a):
    n,v,pv,i=a
    try:return n,i,sim(v,pv,ns=60000,h=.33,**P[i])[0]
    except Exception as e:return n,i,repr(e)
if __name__=='__main__':
    with Pool(4) as p:r=p.map(J,[(n,v,q,i) for n,v,q in(('v1',1,1),('v3',3,5),('v4',4,6),('v4+pist v5',4,5)) for i in range(N)],chunksize=2)
    json.dump([P,r],open('mc.json','w'))
    for n in('v1','v3','v4','v4+pist v5'):
        a=[q[2] for q in r if q[0]==n];b=np.array([x if not isinstance(x,str) else np.nan for x in a]);print(n,'drzi 254 N:',(b>=254).sum(),'z',N,'min %.0f median %.0f'%(np.nanmin(b),np.nanmedian(b)),'chyby',np.isnan(b).sum(),[x for x in a if isinstance(x,str)][:2])

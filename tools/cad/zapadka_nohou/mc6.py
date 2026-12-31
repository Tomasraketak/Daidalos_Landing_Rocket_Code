"""Náhodné odchylky tisku pro pouzdro v6 a píst v7: python3 mc6.py semínko (50 kombinací, asi minuta)"""
import sys;from sim import *;import v4,json;from multiprocessing import Pool
import v6;v6.zapis()
rng=np.random.default_rng(int(sys.argv[1]));N=50
P=[dict(R=rng.uniform(.2,.4),d=rng.uniform(-.15,.15),vule=rng.uniform(.2,.65),ned=rng.uniform(0,1.),fr=rng.uniform(0.,.35),E=rng.uniform(1200,2000),sir=rng.uniform(-.3,0)) for _ in range(N)]
def J(a):
    n,v,pv,i=a
    try:return n,i,sim(v,pv,ns=60000,h=.33,**P[i])[0]
    except Exception as e:return n,i,repr(e)
if __name__=='__main__':
    with Pool(4) as p:r=p.map(J,[(n,v,q,i) for n,v,q in(('v6',4,6),) for i in range(N)],chunksize=2)
    json.dump([P,r],open('mc6_%s.json'%sys.argv[1],'w'))
    for n in('v6',):
        a=[q[2] for q in r if q[0]==n];b=np.array([x if not isinstance(x,str) else np.nan for x in a]);print(n,'drzi 254 N:',(b>=254).sum(),'z',N,'min %.0f median %.0f'%(np.nanmin(b),np.nanmedian(b)),'chyby',np.isnan(b).sum(),[x for x in a if isinstance(x,str)][:2])

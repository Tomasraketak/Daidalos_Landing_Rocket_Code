"""Síla pod háčkem potřebná k uvolnění, pouzdro v6."""
from sim import *;import v6;v6.zapis();from multiprocessing import Pool
def J(a):
    F,fr=a;r,o,x,T=sim(4,6,F=-F,fr=fr,ns=420000,h=.4,pry=(191.2,73.1),Fpry=250.);j=o[:,1]-o[0,1]>2.
    i=np.argmax(j) if j.any() else len(o)-1;return F,fr,o[i,5],bool(j.any())
if __name__=='__main__':
    with Pool(4) as p:
        for q in p.map(J,[(F,f) for F in(5,244) for f in(.1,.3)],chunksize=1):print('pružina %d N, tření %.2f: páčení %.0f N, povolilo %s'%q)

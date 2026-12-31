"""Kolik N je potřeba pod háčkem v4, aby západka povolila."""
from sim import *;import v4;from multiprocessing import Pool
# plynulé páčení: po fázi zatížení roste síla 0 -> 250 N po 5x delší dobu
def J(a):
    F,fr=a;r,o,x,T=sim(4,6,F=-F,fr=fr,ns=420000,h=.4,pry=(191.2,73.1),Fpry=250.);j=o[:,1]-o[0,1]>2.
    i=np.argmax(j) if j.any() else len(o)-1;return F,fr,o[i,5],bool(j.any()),o[max(i-40,0),2]
if __name__=='__main__':
    with Pool(4) as p:
        for q in p.map(J,[(F,f) for F in(5,50,100,244) for f in(.1,.3)],chunksize=1):print('pružina %d N, tření %.2f: páčení %.0f N, povolilo %s, zdvih %.1f'%q)

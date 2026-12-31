"""Zasunutí pružiny Ø14,5 do pouzdra: 1) volný průchod po celé délce, 2) 400 náhodných tisků a pružin.
python3 zasunuti.py pouzdro_v3.stl pouzdro_v4.stl pouzdro_v5.stl"""
import sys,numpy as np,trimesh,math
from shapely.geometry import Point,Polygon
from shapely.ops import unary_union
c=.5**.5;M=np.eye(4);M[:3,:3]=[[0,1,0],[c,0,c],[-c,0,c]]   # x podél, y radiálně, z napříč
XS=np.r_[111:234:1.,195.3:203.2:.3]
def rezy(f):
    m=trimesh.load(f);m.apply_transform(M);xm=m.bounds[1][0];o={}
    for x in XS:
        if x>xm-.2:continue
        s=m.section(plane_origin=[x,0,0],plane_normal=[1,0,0])
        if s is None:continue
        P=[Polygon(np.array(q)[:,[2,1]]) for q in s.discrete];P=[q.buffer(0) for q in P if len(q.exterior.coords)>3];g=None
        for q in sorted(P,key=lambda a:-a.area):g=q if g is None else g.symmetric_difference(q)
        o[x]=g
    return o
def volno(U):   # největší kružnice, která projde rovně celou délkou
    best=(0,None)
    for z in np.arange(-.8,.81,.04):
        for y in np.arange(60.4,62.3,.04):
            p=Point(z,y);d=0 if U.contains(p) else U.distance(p)
            if d>best[0]:best=(d,(round(z,2),round(y,2)))
    return best
if __name__=='__main__':
    rng=np.random.default_rng(7);N=400
    od=rng.normal(14.5,.08,N);smr=rng.uniform(0,.3,N);pru=rng.uniform(0,.35,N)  # Ø pružiny; stěny blíž o smr; průvěs stropu díry
    for f in sys.argv[1:]:
        o=rezy(f);U=unary_union(list(o.values()));a=volno(U);kde=min(o,key=lambda x:o[x].distance(Point(a[1])) if a[1] else 9) if a[1] else None
        bez=volno(unary_union([g for x,g in o.items() if not 194<x<208.2]))
        # stěny se posunou dovnitř o smr z každé strany; průvěs stropu pru zmenší průměr o polovinu, u zubu ho neomezuje (zub je na boku, strop je tam výš)
        ok=lambda D,q=1:2*D-2*smr-q*pru*.5>od
        vse=np.mean(ok(a[0],0)&ok(bez[0]))*100;pris=np.mean(ok(a[0]))*100
        print(f.split('/')[-1],'| projde Ø %.2f (mimo zub %.2f) nejužší u x=%s | náhodné tisky: projde volně %.1f %% (s průvěsem i u zubu %.1f %%)'%(2*a[0],2*bez[0],kde,vse,pris),flush=True)

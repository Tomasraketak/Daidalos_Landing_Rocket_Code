"""Parametrický model P4 kolem přepážky. python3 p4m.py varianta"""
import sys;sys.path.insert(0,'/home/user/w/tr');nm=sys.argv[1];sys.argv=['x']
import cadquery as cq,trupy_podpery as T
V=cq.Vector;S=cq.Solid;cy=T.cy
def zebro(P,t,a):return T.rot(T.hran(P,(0,-t/2),(1,0),(0,1),t),a)
def model(nm):
    w=cy(50.8,600,697).cut(cy(49.6,599,698)).fuse(cy(49.8,681.5,697).cut(cy(44.3,680,698)));w=w.fuse(T.toc([(49.7,673),(49.7,682),(44.3,682),(44.3,681)]))
    st=cy(25.8,640,656).cut(cy(22.8,648,657)).fuse(cy(10,633,641)).cut(cy(4.2,630,660)).cut(cy(7,630,640))
    if nm=='stara':
        b=w.fuse(st).fuse(cy(50,640,648).cut(cy(25,639,649)))
        for i in range(5):b=b.fuse(zebro([(7.2,633.),(9.,633.),(49.9,601.),(49.9,641.),(7.2,641.)],4.,72*i))
        for x0,x1,z0,z1 in((-22,-7,-35,-27),(16.5,34,-28,-21),(-16.9,6,27,37)):b=b.cut(T.box(x0,x1,630,650,z0,z1))
        return T.one(b)
    p=dict(T=2.4,rib=0,rt=2.,n=(),yw=615.,ro=25.8)
    for q in nm.split('_')[1:]:
        k,v=q.split('=');p[k]=float(v)
    RI=25.8;t=p['T']*2**.5;q=lambda r:656+(r-RI)
    k=T.toc([(RI-1,q(RI-1)),(RI,q(RI)),(50,q(50)),(50,q(50)-t-3),(46.6,q(46.6)-t),(RI+4,q(RI+4)-t),(RI,q(RI)-t-5),(RI-1,q(RI)-t-5)])
    b=w.fuse(st).fuse(k)
    if p['ro']>25.8:b=b.fuse(T.toc([(25.,640.),(p['ro'],640.),(p['ro'],q(p['ro'])-t+.5),(25.,q(25.)+0.)]))
    if p['rib']:
        A={5:(20,64,150,196,280),6:(340,20,60,140,205,280),7:(340,20,60,132,175,218,280),9:(338,2,26,50,74,130,165,200,280)}[int(p['rib'])]
        for a in A:b=b.fuse(zebro([(7.2,633.),(20.,633.),(25.,638.),(49.9,p['yw']),(49.9,q(49.9)-.5),(RI-.5,q(RI)-1.5),(RI-.5,640.5),(7.2,640.5)],p['rt'],a))
    for a,ww in((100.,23.),(245.,15.),(316.,17.5)):b=b.cut(T.rot(T.okno(ww).cut(cy(200,590,656.)) if 0 else T.okno(ww),a)) if not p['rib'] else b
    if p['rib']:
        for a,ww in((100.,23.),(245.,15.),(316.,17.5)):b=b.cut(T.rot(T.okno(ww),a))
    if 'cr' in p:b=b.cut(cy(49.55,p['cr'],p['cr']+.3))
    c=b.cut(T.toc([(22.,q(22.)),(RI,q(RI)),(RI,q(RI)+2),(22.,q(RI)+2)]))
    return max(c.Solids(),key=lambda s:s.Volume()) if 'cr' in p else T.one(c)
if __name__=='__main__':
    b=model(nm);b.exportBrep(nm+'.brep');b.exportStl(nm+'.stl',.02,.1);print(nm,'objem %.2f cm3 = %.1f g plne'%(b.Volume()/1e3,b.Volume()*1.24e-3),b.isValid())

"""P4 v8: trychtýř pod startovacím motorem obrácený, vychází z horní strany lůžka a rozšiřuje se ke špičce.
Motor tlačí k −y, takže ho stlačuje a vrstvy k sobě přitlačuje (ve v4 až v6 ho roztahoval napříč vrstvami).
Na lůžku stojí prstenec r 17 až 25,8 přímo nad zátkou, takže ho motor tlačí a neusmykuje. Lůžko drží do stran devět žeber
se spodní hranou 45°, ta ho při tisku (zadním koncem dolů) nesou, než trychtýř doroste ke stěně.
python trup_P4_trychtyr.py vstup_v3 vystup   (cesty bez přípony, čte i píše STEP a STL)"""
import sys,trimesh,cadquery as cq,trupy_podpery as T,trupy_zkoseni as Z
S=cq.Solid;V=cq.Vector;cy=T.cy;RI=25.8;YB=643.;RP=17.;TL=2.4*2**.5
UHLY=(345,15,45,72,128,158,188,218,275);OKNA=((100.,23.),(245.,15.),(316.,17.5))
q=lambda r:YB-(r-RI)                                                       # zadní plocha trychtýře
def okno(w):                                                               # rovné boky, ke stěně 45° do špičky, 5 mm rovně
    h=w/2;r0,r1=32.,37.;r2=r1+(h-2.5)/2**.5
    return S.extrudeLinear(cq.Wire.makePolygon([V(r0,600,-h),V(r0,600,h),V(r1,600,h),V(r2,600,2.5),V(r2,600,-2.5),V(r1,600,-h)],close=True),[],V(0,110,0))
def trychtyr(g=4.):                                                        # g = klín u stěny a prstenec na lůžku
    R=50.1;y=q(RI+2.5)-TL;k=T.toc([(RP,641.),(24.5,641.),(24.5,650.),(RI,650.),(RI,q(RI)),(R,q(R)),(R,q(49.6)-TL-g),(49.6,q(49.6)-TL-g),(49.6-g/1.5,q(49.6-g/1.5)-TL),(RI+2.5,y),(RP+3,y+1),(RP,y+4)])
    for a,w in OKNA:k=k.cut(T.rot(okno(w),a))
    return T.one(k)
def ctvrt(i):                                                              # síť po čtvrtinách, vcelku ji OCC do STEPu připojí jen zčásti
    return T.rot(S.makeBox(60,60,60,V(0,595,0)),90*i+15.)
def zebro(a,t=2.):
    d=lambda r:655.83+(r-RI)
    return T.rot(T.hran([(RI-1.1,q(RI)-1.3),(RI,q(RI)-1.3),(50.13,q(50.13)-1.3),(50.13,d(50.13)),(RI+.17,655.),(RI-1.1,655.)],(0,-t/2),(1,0),(0,1),t),a)
if __name__=='__main__':
    i,o=sys.argv[1:3];t=T.one(cq.importers.importStep(i+'.step').val());m=trimesh.load(i+'.stl')
    C=[cy(T.R0,598.5,649.).cut(cy(RI-.5,640.,650.)).cut(cy(10.05,590.,641.)),                         # stará přepážka a žebra pryč
       cy(RI+1.,655.,658.)]                                                                             # lem lůžka má rovný spodek, podepře se spolu s lůžkem
    sit=T.rot(t.intersect(cy(T.RM,546.,599.).cut(cy(45.,540,605))),60).translate(V(0,52,0))           # síť žeber se opakuje po 26 mm a 30°
    A=[sit,trychtyr()]+[zebro(a) for a in UHLY]+[Z.prsten(Z.Y0['P4'])]
    m=trimesh.boolean.difference([m]+[T.tm(k) for k in C],engine='manifold');m=trimesh.boolean.union([m]+[T.tm(k) for k in A],engine='manifold')
    m.merge_vertices();m=trimesh.util.concatenate([p for p in m.split(only_watertight=False) if abs(p.volume)>5]);m.export(o+'.stl');m=trimesh.load(o+'.stl')
    print('STL uzavrene',m.is_watertight,'casti',[round(float(p.volume)) for p in m.split(only_watertight=False)],m.bounds.round(2).tolist(),'%.1f g plne'%(m.volume*1.24e-3),flush=True)
    for k,plus in [(k,0) for k in C]+[(k,1) for k in A[1:]+[sit.intersect(ctvrt(i)) for i in range(4)]]:
        for tol in(None,1e-3,1e-4,1e-2,5e-3):
            try:n=t.fuse(k,tol=tol) if plus else t.cut(k,tol=tol)
            except Exception:continue
            d=n.Volume()-t.Volume()                                        # po odříznutí přepážky je lůžko chvíli zvlášť, díl proto zůstává složený
            if n.isValid() and ((.02*k.Volume()<d<=k.Volume()*1.01+1) if plus else (-k.Volume()*1.01-1<=d<-1)):t=n;break
        else:print('STEP: nepovedl se nastroj',round(k.Volume()),k.Center().toTuple(),flush=True)
    L=sorted(t.Solids(),key=lambda x:-x.Volume());print('STEP telesa',[round(x.Volume()) for x in L]);t=L[0]
    print('STEP platny',t.isValid(),'vadnych plosek',Z.vadne(t),'%.1f g plne'%(t.Volume()*1.24e-3))
    a=cq.Assembly();a.add(t,name=o.split('/')[-1],color=cq.Color(.72,.75,.8));a.export(o+'.step')

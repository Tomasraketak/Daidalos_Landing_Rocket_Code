"""P4 v9: díra a lůžko pro magnetický pogo konektor pupeční šňůry (4 piny, 2,54 mm, uši s dírami Ø1,5 po 20,44 mm).
Konektor se vkládá zvenku, uši drží dva samořezné šroubky M1,4 × 5 a čelo kouká 0,2 mm z trupu. Lůžko je na straně −X (dvířka Ariadny).
Rozměry konektoru: výkres A0468-SPIN0540, https://www.laskakit.cz/user/related_files/4pin-2-54_female_holes.pdf
python trup_P4_pupecni.py vstup_v8 vystup [zkouska.stl]   (cesty bez přípony, čte i píše STEP a STL; třetí je malý výřez na zkušební tisk)"""
import sys,trimesh,cadquery as cq,trupy_podpery as T,trupy_zkoseni as Z
S=cq.Solid;V=cq.Vector
UHEL=180.;Y0=540.                                                       # strana −X, 25 mm za spojem s P3
CELO=51.;UCHO=CELO-3.;DNO=UCHO-1.4;VNITREK=43.                             # x: čelo, dosedací plocha uší, police za tělem (0,4 mm vůle), vnitřek lůžka
W=4.8;W2=14.;LU,LT,LD=24.2,18.4,13.                                       # šířka drážky a lůžka; délka pro uši, tělo a dráty
def ovca(l,w,x0,x1):                                                    # podélná drážka se zaoblenými konci, osa podél rakety
    return cq.Workplane('YZ').center(Y0,0).slot2D(l,w).extrude(x1-x0).val().translate(V(x0,0,0))
def luzko():                                                           # náběhy 45°, tisk koncem ke křidélkům dolů pod ním nepotřebuje podpěry
    h=14.;d=T.RM+1-VNITREK
    b=T.hran([(VNITREK,Y0-h),(VNITREK,Y0+h),(T.RM+1,Y0+h+d),(T.RM+1,Y0-h-d)],(0,-W2/2),(1,0),(0,1),W2)
    return T.one(b.intersect(T.cy(T.RM,Y0-40,Y0+40)))
def dira():
    k=ovca(LU,W,UCHO,60).fuse(ovca(LT,W,DNO,UCHO+.5),ovca(LD,W,VNITREK-5,DNO+.5))
    for s in(-1,1):k=k.fuse(S.makeCylinder(.6,4.1,V(UCHO-4.,Y0+s*10.22,0),V(1,0,0)))     # předvrtání Ø1,2, po tisku projet vrtákem
    return T.one(k)
def konektor():
    k=ovca(17.54,4.,CELO-4,CELO).fuse(ovca(23.34,4.,UCHO,UCHO+1))
    for s in(-1,1):k=k.cut(S.makeCylinder(.75,9,V(44,Y0+s*10.22,0),V(1,0,0)))
    for i in range(4):k=k.fuse(S.makeCylinder(1.1,11.,V(CELO-15,Y0+(i-1.5)*2.54,0),V(1,0,0)))     # pájené vývody ve smršťovačce
    return k
if __name__=='__main__':
    i,o=sys.argv[1:3];A,C=[T.rot(k,UHEL) for k in(luzko(),dira())]
    m=trimesh.load(i+'.stl');v=m.volume;m=trimesh.boolean.union([m,T.tm(A)],engine='manifold');m=trimesh.boolean.difference([m,T.tm(C)],engine='manifold')
    m.merge_vertices();m=trimesh.util.concatenate([p for p in m.split(only_watertight=False) if abs(p.volume)>5]);m.export(o+'.stl');m=trimesh.load(o+'.stl')
    print('STL uzavrene',m.is_watertight,'casti',[round(float(p.volume)) for p in m.split(only_watertight=False)],m.bounds.round(2).tolist(),'%+.1f g plne'%((m.volume-v)*1.24e-3),flush=True)
    if len(sys.argv)>3:
        b=trimesh.creation.box((14,46,30));b.apply_translation((-46,Y0+3,0));z=trimesh.boolean.intersection([m,b],engine='manifold');z.export(sys.argv[3]);print('zkouska',z.is_watertight,'%.1f g'%(z.volume*1.24e-3),flush=True)
    t=T.one(cq.importers.importStep(i+'.step').val());w=Z.vadne(t);v0=t.Volume()
    for k,plus in((A,1),(C,0)):
        for tol in(None,1e-3,1e-4,1e-2,5e-3):
            try:n=t.fuse(k,tol=tol) if plus else t.cut(k,tol=tol)
            except Exception:continue
            d=n.Volume()-t.Volume()
            if len(n.Solids())==1 and((.3*k.Volume()<d<k.Volume()) if plus else(-k.Volume()<d<-300)):t=n;break
        else:raise SystemExit('STEP: nepovedl se nastroj')
    t=T.one(t);print('STEP platny',t.isValid(),'vadnych plosek',Z.vadne(t),'(predtim',w,') %+.1f g plne'%((t.Volume()-v0)*1.24e-3))
    a=cq.Assembly();a.add(t,name=o.split('/')[-1],color=cq.Color(.72,.75,.8));a.export(o+'.step')

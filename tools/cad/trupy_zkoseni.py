"""Vrátí spodku osazení na vložce trupu plynulé zkosení 45°, jako bylo v původním STEPu.
Zmenšení vložky o 0,15 mm (trupy_diry_sroubu.py) odřízlo i začátek zkosení a nechalo tam rovný schod 0,65 mm.
python trupy_zkoseni.py P2|P3|P4 vstup vystup   (cesty bez přípony, čte i píše STEP a STL)"""
import sys,numpy as np,trimesh,cadquery as cq
from OCP.BRepCheck import BRepCheck_Analyzer
Y0={'P2':134.,'P3':316.5,'P4':499.}                                      # začátek vložky − 1 mm; zkosení v původním CADu začíná v Y0+14,4 na r 49,6
def prsten(y0):
    a=y0+14.25                                                           # přímka zkosení protne zmenšenou vložku (r 49,45) tady
    return cq.Workplane('XY').polyline([(48.6,a),(49.45,a),(50.10,a+.65),(50.10,a+.95),(48.6,a+.95)]).close().revolve(360,(0,0,0),(0,1,0)).val()
def vadne(s):                                                             # P2 v5 má ve STEPu dvě vadné plošky s nulovou plochou, nové přibýt nesmí
    A=BRepCheck_Analyzer(s.wrapped);return sum(not A.IsValid(f.wrapped) for f in s.Faces())
if __name__=='__main__':
    d,i,o=sys.argv[1:4];k=prsten(Y0[d]);t=max(cq.importers.importStep(i+'.step').val().Solids(),key=lambda q:q.Volume())
    p,f=k.tessellate(.002,.03);g=trimesh.Trimesh([q.toTuple() for q in p],f);g.merge_vertices();assert g.is_watertight
    if g.volume<0:g.invert()
    m=trimesh.load(i+'.stl');v=m.volume;m=trimesh.boolean.union([m,g],engine='manifold');m.export(o+'.stl');m=trimesh.load(o+'.stl')
    L=[q for q in m.split(only_watertight=False) if abs(q.volume)>1]
    print(d,'STL uzavrene',m.is_watertight,'casti',len(L),'pribylo mm3 %.1f'%(m.volume-v))
    v=t.Volume();w=vadne(t)
    for tol in(None,1e-3,1e-4,5e-3):
        n=t.fuse(k,tol=tol);s=sorted(n.Solids(),key=lambda q:-q.Volume());dv=s[0].Volume()-v
        if vadne(s[0])<=w and len(s)==1 and 50<dv<90:break
    else:raise SystemExit('STEP: sjednoceni selhalo')
    print(d,'STEP teles',len(s),'vadnych plosek',vadne(s[0]),'(predtim',w,')','pribylo mm3 %.1f'%dv,'tol',tol)
    a=cq.Assembly();a.add(s[0],name=o.split('/')[-1],color=cq.Color(.72,.75,.8));a.export(o+'.step')

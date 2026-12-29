"""Špička k tisku: opravy, které vyšly z kontroly sestavy 29. 12. 2026.

  horni_spicka_v4            vedle ucha čepu páky je zase místo na zasunutí čepu Ø3 (lem z v2 ho zakryl), díra v bloku do x = 12
  dolni_spicka_v4            zasouvací prstenec do P1 Ø99,6 (vůle 0,2 mm na stranu, dřív 0,05), jazýček 0,25 mm od dvířek, díry na M4 Ø4,6
  horni_spicka_dvirka_v4     náběh 45° na patkách magnetů, tisk bez podpěr
  odjisteni_servo_packa_v3*  skutečné drážkování 25T místo hladké díry Ø6, dno se šroubem M3; tři vůle jako točítko nohou

Souřadnice jsou z CADu sestavy: y = osa rakety (hrot záporně), +z = směr odhozu.
Použití: python3 tools/cad/spicka_tisk_dily.py [výstupní složka]   (cadquery, trimesh, gmsh)
"""
import sys,os,numpy as np,cadquery as cq,trimesh
from cadquery import Vector as V
sys.path.insert(0,os.path.dirname(os.path.abspath(__file__)))
from spicka_odhoz_v3 import stl,kvadr
CAD=os.environ.get('CAD',os.path.join(os.path.dirname(os.path.abspath(__file__)),'..','..','CAD','Daidalos_V2'))+'/'
def nacti(n):
    for d in('k_vyrobe','nepouzivat'):
        f=CAD+'01_spicka/'+d+'/'+n+'.step'
        if os.path.exists(f):return cq.importers.importStep(f).val().Solids()[0]
    raise FileNotFoundError(n)
osa=(V(0,0,0),V(0,1,0))
def valec(r,y0,y1):return cq.Solid.makeCylinder(r,y1-y0,V(0,y0,0),V(0,1,0))
def horni():
    s=nacti('horni_spicka_v3')
    # kapsa vlevo od ucha, stěna v ní 2,4 mm; strop směrem ke hrotu má 45°, aby se vytiskl bez podpěr
    R,yp=48.6,-81.6
    k=valec(R,yp,-70).fuse(cq.Solid.makeCone(R-8,R,8,V(0,yp-8,0),V(0,1,0))).intersect(kvadr(-26,-7,-95,-70,30,60))
    s=s.cut(k).cut(cq.Solid.makeCylinder(1.75,7.8,V(4.2,-79.5,43),V(1,0,0)))
    return s
def dolni():
    s=nacti('dolni_spicka_v3')
    s=s.cut(valec(52,-55.68,-40).cut(valec(49.8,-60,-30)))                   # jen prstenec, osazení na čelo P1 zůstává
    s=s.cut(kvadr(-4,4,-81,-74.72,-52,-48.5))
    for q in(1,-1):s=s.cut(cq.Solid.makeCylinder(2.3,14,V(q*36,-49.55,q*36*24.73/42.82),V(q*.866,0,q*.5)))   # šrouby M4, Ø4,6 jako v trupech
    return s
def dvirka():
    s=nacti('horni_spicka_dvirka_v3')
    # patky magnetů u dolní špičky dostanou náběh 45°, dvířka se pak tisknou horní hranou dolů bez podpěr
    for x in(-1,1):
        p=[f for f in s.Faces() if f.geomType()=='PLANE' and abs(f.normalAt().y+1)<1e-3 and abs(f.Center().y+80.7)<.2 and f.Center().x*x>20]
        assert len(p)==1,[(f.Center().toTuple(),f.Area()) for f in p]
        b=p[0].BoundingBox();w=cq.Workplane('YZ',origin=(b.xmin,0,0)).polyline([(b.ymin+.01,b.zmax),(b.ymin+.01,-43),(b.ymin-(b.zmax+43),-43)]).close().extrude(b.xlen).val()
        # klín jen dovnitř od vnější stěny
        sk=cq.Solid.revolve(cq.Wire.makePolygon([V(0,-100,0),V(0,-70,0),V(50,-70,0),V(49,-85,0),V(47.6,-100,0)],close=True),[],360.,V(0,0,0),V(0,1,0))
        s=s.fuse(w.intersect(sk))
    return s.clean()
C0,N=V(27.96,-30.4,-30.18),V(.788,0,.616).normalized()
def ozubeni(vule,h0,h1):
    """25 zubů, profil z CADu točítka nohou Ø5,49/6,01 rozšířený o vůli na každou stranu (stejně jako odjisteni_tocitko_v4)"""
    m=trimesh.load(next(f for f in(CAD+'05_nohy/%s/odjisteni_tocitko%s.stl'%q for q in(('nepouzivat','_v1'),('k_vyrobe',''),('k_vyrobe','_v1'))) if os.path.exists(f))).section([0,1,0],[0,347,0])
    q=min((d[:-1,[0,2]]-[25.01,1.05] for d in m.discrete),key=lambda d:np.linalg.norm(d,axis=1).max())
    q=q*(1+vule/np.linalg.norm(q,axis=1))[:,None]
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon([V(a,b,h0) for a,b in q],close=True),[],V(0,0,h1-h0))
def cyl(r,h0,h1,x=0,y=0):return cq.Solid.makeCylinder(r,h1-h0,V(x,y,h0),V(0,0,1))
def packa(vule=.14,znacky=2,poloha='sestava'):
    DNO,ST,HO=-1.5,1.65,3.1                              # spodek (1,5 mm nad servem), konec drážkování (hřídel končí v 1,5), vršek
    ram=(cq.Workplane('XY',origin=(0,0,DNO)).polyline([(0,-3.0),(3.6,-2.4),(11,-1.6),(11,1.6),(3.6,2.4),(0,3.0)]).close().extrude(3)
         .union(cq.Workplane('XY',origin=(11,0,DNO)).circle(1.6).extrude(3))).val()     # rameno jako v2
    s=cyl(5.5,DNO,HO).fuse(ram).clean()
    s=s.cut(ozubeni(vule,DNO-.1,ST)).cut(cq.Solid.makeCone(3.6,3.0,.6,V(0,0,DNO),V(0,0,1)))
    s=s.cut(cyl(1.6,ST+.4,HO+1))                         # nad drážkováním blána 0,4 mm, propíchne ji šroub serva
    for i in range(znacky):
        a=np.radians(180+32*(i-(znacky-1)/2));s=s.cut(cyl(.65,HO-.6,HO+1,4.1*np.cos(a),4.1*np.sin(a)))
    s=max(s.Solids(),key=lambda q:q.Volume())
    if poloha=='tisk':return s.moved(cq.Location(V(0,0,-DNO)))
    return s.transformShape(cq.Plane(origin=C0.toTuple(),xDir=(0,1,0),normal=N.toTuple()).rG)
def uloz(s,ven,n):
    t=sorted(s.Solids(),key=lambda q:-q.Volume());assert all(q.Volume()<1 for q in t[1:]),[q.Volume() for q in t];s=t[0]
    a=cq.Assembly();a.add(s,name=n,color=cq.Color(.72,.75,.8));f=os.path.join(ven,n);a.export(f+'.step')
    for i in range(3):
        if i==0:
            try:stl(f+'.step',f+'.stl')
            except Exception as e:print(n,'gmsh',e);continue
        else:s.exportStl(f+'.stl',.01 if i==1 else .004,.1)
        m=trimesh.load(f+'.stl');m.merge_vertices()
        if m.is_watertight:break
    print(n,'platny',s.isValid(),'objem %.1f / stl %.1f'%(s.Volume(),m.volume),'uzavrene',m.is_watertight,'teles',m.body_count,m.extents.round(2),flush=True)
if __name__=='__main__':
    ven=sys.argv[1] if len(sys.argv)>1 else CAD+'01_spicka/k_vyrobe';os.makedirs(ven,exist_ok=True)
    co=sys.argv[2] if len(sys.argv)>2 else 'hdvp'
    if 'h' in co:uloz(horni(),ven,'horni_spicka_v4')
    if 'd' in co:uloz(dolni(),ven,'dolni_spicka_v4')
    if 'v' in co:uloz(dvirka(),ven,'horni_spicka_dvirka_v4')
    if 'p' in co:
        uloz(packa(),ven,'odjisteni_servo_packa_v3')
        for v,z,n in((.08,1,'1_tecka'),(.14,2,'2_tecky'),(.20,3,'3_tecky')):uloz(packa(v,z,'tisk'),ven,'odjisteni_servo_packa_v3_%s_poloha_tisku'%n)

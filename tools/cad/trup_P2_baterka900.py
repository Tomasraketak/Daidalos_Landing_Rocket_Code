"""trup_P2_v3: držák baterky 2S 900 mAh (30 x 15,5 x 51 mm + 5 mm vývody) místo 2200 mAh. Z trup_P2_v2.
Osy CADu [mm]: +Y míří k P3 (k ocasu), odtud se baterka zasouvá a tam ji drží zip tie.
Použití: python3 trup_P2_baterka900.py trup_P2_v2.step výstupní_složka"""
import cadquery as cq, sys
src, out = sys.argv[1:3]; V = cq.Vector
def box(x0, x1, y0, y1, z0, z1): return cq.Solid.makeBox(x1-x0, y1-y0, z1-z0, V(x0, y0, z0))
CX, CZ = 25.7, 1.43            # střed okna v zadním rámu a střed původní baterky
BX, BZ, BL, BV = 15.5, 30.0, 51.0, 5.0
VULE, ST = 0.5, 2.0            # vůle na stranu, stěna
ix0, ix1, iz0, iz1 = CX-BX/2-VULE, CX+BX/2+VULE, CZ-BZ/2-VULE, CZ+BZ/2+VULE
ox0, ox1, oz0, oz1 = ix0-ST, ix1+ST, iz0-ST, iz1+ST
p = cq.importers.importStep(src).val().Solids()[0]; v0 = p.Volume()
# spodek střední příčky (díl se tiskne stranou P1 dolů): dno vany s ním lícuje, pod příčku nic nepřesahuje
YP = min(f.BoundingBox().ymin for f in p.Faces() if f.geomType() == 'PLANE' and abs(abs(f.normalAt().y)-1) < 1e-6 and 230 < f.Center().y < 246 and f.Center().x > 10)
DNO = 1.6; Y0 = YP+DNO; YT = Y0+BL+BV      # dno baterky a konec vývodů; drážka na zip tie je 296,1 až 298,9
print('spodek příčky', YP, 'baterka', Y0, YT)
# staré lůžko pryč, zůstane rám držící Ariadnu
p = p.cut(box(17.15, 36.3, 180, 200, -23.68, 23.98), box(14, 17.16, 191.61, 200, -23, 23.5)); v1 = p.Volume()
print('staré lůžko %.1f g' % ((v0-v1)*1.27e-3), len(p.Solids()), p.isValid())
YS, YR, YF = Y0+16, 285.5, 292.8   # konec plné vany, konec rohů, překryv se zadním rámem
van = box(ox0, ox1, YP, YS, oz0, oz1)
R = 7.0                        # délka ramene rohu
rohy = box(ox0, ox1, YS-1, YR, oz0, oz1).cut(box(ox0-1, ox1+1, YS-2, YR+1, oz0+R, oz1-R), box(ox0+R, ox1-R, YS-2, YR+1, oz0-1, oz1+1))
# nad rohy už jen ploché pásky zarovnané s oknem rámu: vývody mají volno 17,1 x 47 mm
pasky = [box(a, b, YR-1, YF, c, c+R) for a, b in ((ox0, 17.15), (34.3, ox1)) for c in (oz0, oz1-R)]
new = van.fuse(rohy, *pasky).cut(box(ix0, ix1, Y0, YF+1, iz0, iz1))
new = new.cut(box(CX-5, CX+5, YP-3, Y0+3, CZ-5, CZ+5))   # hranatá díra 10 x 10 na vytlačení baterky
for tol in (None, 1e-4, 1e-3, 5e-3):      # OCC u lícujících ploch občas tiše vrátí nesmysl, proto kontrola objemu
    r = p.fuse(new, tol=tol) if tol else p.fuse(new)
    print(tol, len(r.Solids()), r.Volume()-v1)
    if len(r.Solids()) == 1 and r.isValid() and 4000 < r.Volume()-v1 < 9000: break
else: raise SystemExit("vana se nespojila")
# sražení hrany vstupu do rohů a prostor pro baterku i ve střední příčce
r = r.cut(box(ix0, ix1, Y0, YR+1, iz0, iz1))
nabeh = cq.Workplane('XZ', origin=(CX, YR, CZ)).rect(ix1-ix0+2, iz1-iz0+2).workplane(offset=2).rect(ix1-ix0, iz1-iz0).loft().val()
r = r.cut(nabeh)
s = r.Solids(); print('těles', len(s), [round(x.Volume()) for x in s], 'platný', r.isValid(), 'nové lůžko %.1f g, celkem proti v2 %+.1f g' % ((r.Volume()-v1)*1.27e-3, (r.Volume()-v0)*1.27e-3))
r = max(s, key=lambda x: x.Volume())
bat = box(CX-BX/2, CX+BX/2, Y0, Y0+BL, CZ-BZ/2, CZ+BZ/2).fuse(box(CX-BX/2, CX+BX/2, Y0+BL, YT, CZ-BZ/2-3, CZ+BZ/2+3)).clean()
for o, n in ((r, 'trup_P2_v3'), (bat, 'baterka_2S_900mAh')):
    a = cq.Assembly(); a.add(o, name=n, color=cq.Color(.72, .75, .8)); a.export(f'{out}/{n}.step')
    z = cq.importers.importStep(f'{out}/{n}.step').val(); print(n, 'zpět', len(z.Solids()), z.isValid())
    cq.exporters.export(cq.Workplane(obj=o), f'{out}/{n}.stl', tolerance=.03, angularTolerance=.15)
print('vana y', YP, Y0, YS, 'vnitřek', ix0, ix1, iz0, iz1, 'průnik s baterkou', r.intersect(bat).Volume())

"""dvirka_ariadna_v4: dvířka v3 s rovnou lištou podél obou dlouhých hran, aby šla tisknout naležato vnější stranou nahoru.
Osy CADu [mm]: +Y míří k P3, dvířka jsou na straně -X. Rovina X = PODL leží při tisku na podložce.
Použití: python3 dvirka_ariadna_v4.py dvirka_ariadna_v3.step výstupní_složka"""
import cadquery as cq, sys
from shapely.geometry import box as R, Point
from shapely.ops import unary_union
src, out = sys.argv[1:3]
VULE, PODL, SIRKA, HRANA = 0.35, -35.0, 5.0, 0.5
# stejný otvor v trupu P2 jako v dvirka_ariadna.py, jen bez jazýčků
Z0, Z1, Y0, Y1, RR = -33.68, 34.8, 181.6, 302.2, 8.787
SZ, SY = (-24.99, 26.01), (190.0, 296.0)
otvor = unary_union([R(SZ[0], Y0-1, SZ[1], Y1+3), R(Z0-1, SY[0], Z1+1, SY[1])] + [Point(z, y).buffer(RR, 256) for z in SZ for y in SY]).intersection(R(Z0, Y0, Z1, Y1))
obrys = otvor.buffer(-VULE, join_style=2).simplify(.004)
V = cq.Vector
def hranol(p, x0, x1):
    pl = cq.Plane(origin=(x0, 0, 0), xDir=(0, 0, 1), normal=(-1, 0, 0))   # místní x = Z, y = Y
    return cq.Workplane(pl).polyline(list(p.exterior.coords)[:-1]).close().extrude(x0-x1).val()
d = cq.importers.importStep(src).val().Solids()[0]; v0 = d.Volume()
d = d.intersect(cq.Solid.makeBox(40, 200, 120, V(PODL-40, 150, -60)))      # konce žeber u hran zarovnat do roviny podložky
prsten = obrys.difference(obrys.buffer(-SIRKA))
valec = cq.Solid.makeCylinder(50.2, 200, V(0, 150, 0), V(0, 1, 0))
for p in (R(SZ[1], 170, 34.3, 320), R(-40, 170, SZ[0], 320)):
    a = prsten.intersection(p); b = a.buffer(0)
    l = hranol(a, PODL, -50).intersect(valec)
    # sražená vnější hrana u podložky: sloní noha a zbytek límce se nedotknou trupu
    s = a.difference(obrys.buffer(-HRANA)); s = max(getattr(s, 'geoms', [s]), key=lambda q: q.area)
    d = d.fuse(l).cut(hranol(s.buffer(.001), PODL+1, PODL-HRANA))
d = d.clean(); s = d.Solids(); print('těles', [round(x.Volume(), 2) for x in s], d.isValid())
d = max(s, key=lambda x: x.Volume())
a = cq.Assembly(); a.add(d, name='dvirka_ariadna_v4', color=cq.Color(.72, .75, .8)); a.export(f'{out}/dvirka_ariadna_v4.step')
z = cq.importers.importStep(f'{out}/dvirka_ariadna_v4.step').val(); print('zpět', len(z.Solids()), z.isValid(), 'objem', round(v0), '->', round(d.Volume()))
print('plocha na podložce mm2', round(sum(f.Area() for f in d.Faces() if f.geomType() == 'PLANE' and abs(f.Center().x-PODL) < .001)))
cq.exporters.export(cq.Workplane(obj=d), f'{out}/dvirka_ariadna_v4.stl', tolerance=.02, angularTolerance=.1)

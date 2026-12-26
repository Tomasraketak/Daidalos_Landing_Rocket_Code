"""dvirka_ariadna_v3: dvířka Ariadny s vůlí 0,35 mm pro PETG a trysku 0,6 mm. Z dvirka_ariadna_v2, trup P2 se nemění.
Osy CADu [mm]: +Y míří k P3, dvířka jsou na straně -X a nasazují se rovně podél X.
Použití: python3 dvirka_ariadna.py dvirka_ariadna_v2.step výstupní_složka"""
import cadquery as cq, sys
from shapely.geometry import box as R, Point
from shapely.ops import unary_union
src, out = sys.argv[1:3]
VULE = 0.35
# otvor v trupu P2 v rovině Z-Y: obdélník s oblouky r 8,787 a čtyři kapsy pro jazýčky
Z0, Z1, Y0, Y1, RR = -33.68, 34.8, 181.6, 302.2, 8.787
SZ, SY = (-24.99, 26.01), (190.0, 296.0)
otvor = unary_union([R(SZ[0], Y0-1, SZ[1], Y1+3), R(Z0-1, SY[0], Z1+1, SY[1])] + [Point(z, y).buffer(RR, 256) for z in SZ for y in SY]).intersection(R(Z0, Y0, Z1, Y1))
jaz = [R(a, 171.6, b, 312.2) for a, b in ((-23.68, -13.68), (13.98, 23.98))]
obrys = unary_union([otvor] + jaz).buffer(-VULE, join_style=2).simplify(.004)
d = cq.importers.importStep(src).val().Solids()[0]; v0 = d.Volume()
pl = cq.Plane(origin=(-60, 0, 0), xDir=(0, 0, 1), normal=(-1, 0, 0))   # místní x = Z, y = Y
r = cq.Workplane(pl).polyline(list(obrys.exterior.coords)[:-1]).close().extrude(-40).val()
d = d.intersect(r); print('obrys', len(obrys.exterior.coords), len(d.Solids()), d.isValid(), round(d.Volume()-v0, 1))
# konce žeber, které zasahovaly pod trup do drážek na matky
for a, b in ((Y1-VULE, 316), (168, Y0+VULE)):
    d = d.cut(cq.Solid.makeCylinder(49.59, b-a, cq.Vector(0, a, 0), cq.Vector(0, 1, 0)))
# rovné dosedací plochy pro hlavy M3 (Ø do 5,7): dřív Ø4,7 jen do poloviny a zbytek na šikmé stěně
XS, RH = -47.9, 3.1
for y in (176.35, 307.45):
    for z in (-18.5, 18.5):
        V = cq.Vector; val = lambda rr, x0, x1: cq.Solid.makeCylinder(rr, x1-x0, V(x0, y, z), V(1, 0, 0))
        podl = val(RH, XS, -44).cut(cq.Solid.makeCylinder(50.2, 20, V(0, y-10, 0), V(0, 1, 0)))
        d = d.fuse(podl).cut(val(RH, -54, XS)).cut(val(1.7, -54, -40))
s = d.Solids(); print('těles', [round(x.Volume(), 2) for x in s], d.isValid())
d = max(s, key=lambda x: x.Volume())
a = cq.Assembly(); a.add(d, name='dvirka_ariadna_v3', color=cq.Color(.72, .75, .8)); a.export(f'{out}/dvirka_ariadna_v3.step')
z = cq.importers.importStep(f'{out}/dvirka_ariadna_v3.step').val(); print('zpět', len(z.Solids()), z.isValid(), 'změna objemu', round(d.Volume()-v0, 1))
cq.exporters.export(cq.Workplane(obj=d), f'{out}/dvirka_ariadna_v3.stl', tolerance=.02, angularTolerance=.1)

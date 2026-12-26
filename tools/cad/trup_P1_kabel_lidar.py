"""Trup P1 v3: v2 + díra 4,5 × 13 mm na kabel k lidaru, vedle ucha vzpěry u azimutu 45°.

Použití: python3 trup_P1_kabel_lidar.py trup_P1_v2.step vystupni_slozka
"""
import math, sys, cadquery as cq
SRC, OUT = sys.argv[1:3]
AZ, YC, SIR, DEL = 13.0, 112.0, 4.5, 13.0     # azimut, střed podél osy, šířka po obvodu, délka podél osy
RI, LEM = 49.6, 1.8                           # vnitřní poloměr stěny, výška lemu dovnitř
O, Y = cq.Vector(0, 0, 0), cq.Vector(0, 1, 0)


def drazka(w, l, r0, r1):
    """Hranol podél +x se zaoblenými konci, takže se tiskne bez podpěr."""
    return cq.Workplane('YZ', origin=(r0, 0, 0)).center(YC, 0).slot2D(l, w).extrude(r1 - r0).val()


p = cq.importers.importStep(SRC).val(); v0 = p.Volume()
rot = lambda s: s.rotate(O, Y, -AZ)           # +x -> azimut AZ (od +x k +z)
# lem zevnitř: obě čela pod 45°, ať se vytiskne v obou polohách
lem = cq.Workplane('YZ', origin=(RI - LEM, 0, 0)).center(YC, 0).rect(DEL + 5, SIR + 5).workplane(offset=LEM + 1.0).rect(DEL + 5 + 2 * LEM + 2, SIR + 5 + 2 * LEM + 2).loft().val()
lem = lem.intersect(cq.Solid.makeCylinder(50.2, 60, cq.Vector(0, YC - 30, 0), Y))
q = p.fuse(rot(lem)); print('lem', len(q.Solids()), q.isValid(), round(q.Volume() - v0, 1))
q = q.cut(rot(drazka(SIR, DEL, 40, 60))); s = q.Solids()[0]
print('po díře', len(q.Solids()), q.isValid(), round(s.Volume() - v0, 1))
a = cq.Assembly(); a.add(s, name='trup_P1_v3', color=cq.Color(.72, .75, .8)); a.export(OUT + '/trup_P1_v3.step')
z = cq.importers.importStep(OUT + '/trup_P1_v3.step').val(); print('zpět', z.isValid(), len(z.Solids()), round(z.Volume() - v0, 1))

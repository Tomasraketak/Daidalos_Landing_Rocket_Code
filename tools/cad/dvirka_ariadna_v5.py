"""dvirka_ariadna_v5: dvířka v3 s rovnou přírubou podél dlouhé hrany -Z, aby se tiskla postavená na téhle hraně.
Příruba stojí rovnoběžně se stěnou výřezu v P2, takže při nasazování klouže podél ní a nic nezavazí.
Osy CADu [mm]: +Y míří k P3, dvířka jsou na straně -X. Rovina Z = ZP leží při tisku na podložce.
Použití: python3 dvirka_ariadna_v5.py dvirka_ariadna_v3.step výstupní_složka"""
import cadquery as cq, sys
src, out = sys.argv[1:3]
ZP, TL, HL, Y0, Y1 = -33.33, 2.0, -24.0, 190.0, 296.0     # rovina podložky, tloušťka, kam až sahá dovnitř, rovná část hrany
V = cq.Vector
d = cq.importers.importStep(src).val().Solids()[0]; v0 = d.Volume(); b = d.BoundingBox(); print('hrana v3 z', b.zmin)
p = cq.Workplane('XY').box(HL+52, Y1-Y0, TL, centered=False).edges('|Z and >X').chamfer(4).val().translate(V(-52, Y0, ZP))
p = p.intersect(cq.Solid.makeCylinder(50.2, 200, V(0, 150, 0), V(0, 1, 0)))
d = d.fuse(p).clean(); s = d.Solids(); print('těles', len(s), d.isValid()); d = s[0]
a = cq.Assembly(); a.add(d, name='dvirka_ariadna_v5', color=cq.Color(.72, .75, .8)); a.export(f'{out}/dvirka_ariadna_v5.step')
z = cq.importers.importStep(f'{out}/dvirka_ariadna_v5.step').val(); print('zpět', len(z.Solids()), z.isValid(), 'objem', round(v0), '->', round(d.Volume()))
print('plocha na podložce mm2', round(sum(f.Area() for f in d.Faces() if f.geomType() == 'PLANE' and abs(f.Center().z-ZP) < .02 and abs(f.normalAt().z) > .99)))
cq.exporters.export(cq.Workplane(obj=d), f'{out}/dvirka_ariadna_v5.stl', tolerance=.02, angularTolerance=.1)

"""Zvětší díry na šrouby a kapsy na matky v trupech P1 až P4 a v trupu křidélek (K) pro PETG a trysku 0,6 mm. Jiný tvar se nemění.
Spoje trupů: M4 z Ø4,2 na Ø4,6, kapsa na matku z 7,25 na 7,4 mm. Dvířka: M3 z Ø3,3 na Ø3,6, kapsa z 5,72 x 2,8 na 5,9 x 3,0 mm.
Sloupky Ariadny: M3 z Ø3,16 na Ø3,5. Šrouby aerokrytu: M3 z Ø3,3 na Ø3,6. Vložky P2, P3, P4 a K zmenší o 0,15 mm na stranu a na P2 uvolní i dosednutí P3. Víc kapsy zvětšit nejde, matka by se v nich protáčela.
Použití: python3 trupy_diry_sroubu.py P1|P2|P3|P4|K vstup.step výstup_bez_přípony"""
import cadquery as cq, math, sys
kdo, src, out = sys.argv[1:4]; V = cq.Vector
def valec(r, p, d, a, b): d = V(*d).normalized(); return cq.Solid.makeCylinder(r, b-a, V(*p)+d*a, d)
def kapsa(sirka, p, d, a, b, kam, delka):
    """šestihran s drážkou ve směru +Y nebo -Y (kam), osa d, hloubka od a do b"""
    d = V(*d).normalized(); u = V(0, kam, 0); w = u.cross(d); h = sirka/2; R = h/math.cos(math.pi/6)
    b0 = [(-h, delka), (h, delka), (h, -R/2), (0, -R), (-h, -R/2)]
    pts = [V(*p)+d*a+w*x+u*y for x, y in b0]
    return cq.Solid.extrudeLinear(cq.Wire.makePolygon(pts, close=True), [], d*(b-a))
S = [(.7893, 0, .6140), (.1371, 0, -.9906), (.9264, 0, -.3765)]
nuz = []
def spoj(y, matky):
    for s in S:
        for z in (1, -1):
            d = tuple(z*k for k in s); nuz.append(valec(2.3, (0, y, 0), d, 42.6, 52))
            if matky: nuz.append(kapsa(7.4, (0, y, 0), d, 42.5, 46.0, 1, 7))
if kdo == 'P1': spoj(144.5, True)
if kdo == 'P2': spoj(144.5, False); spoj(327, True)
if kdo == 'P3': spoj(327, False); spoj(509.5, True)
if kdo == 'P4': spoj(509.5, False); spoj(692, True)
if kdo == 'K':
    spoj(692, False)
    for d in ((1, 0, 1), (-1, 0, -1), (1, 0, -1), (-1, 0, 1)): nuz.append(valec(1.8, (0, 884.5, 0), d, 48, 52))
if kdo == 'P2':
    for z in (-18.5, 18.5):
        for y, kam in ((176.35, 1), (307.45, -1)):
            nuz += [valec(1.8, (0, y, z), (-1, 0, 0), 35, 52), kapsa(5.9, (0, y, z), (-1, 0, 0), 39.0, 42.0, kam, 5.4)]
    for y in (188, 298):
        for z in (-27, 28): nuz.append(valec(1.75, (0, y, z), (1, 0, 0), 5, 15.15))
if kdo == 'P2':   # bloky šroubů dvířek přečnívaly 2,7 mm do drážky pro vložku P3, ta pak nedosedla o 1,7 mm
    o, y = V(0, 316.5, 0), V(0, 1, 0)
    for z in (12, -25): nuz.append(cq.Solid.makeCylinder(49.6, 2.8, o, y).cut(cq.Solid.makeCylinder(46.7, 2.8, o, y)).intersect(cq.Solid.makeBox(20, 2.8, 13, V(-55, 316.5, z))))
if kdo in ('P2', 'P3', 'P4', 'K'):   # vložka i objímka měly přesně Ø99,2 mm, vložka je teď o 0,15 mm na stranu menší
    y0 = {'P2': 134.0, 'P3': 316.5, 'P4': 499.0, 'K': 681.5}[kdo]
    # POZOR: řez končí o 0,5 mm výš, než začíná zkosení 45°, a nechá tam rovný schod; opravuje ho trupy_zkoseni.py
    for a, b in ((49.45, 51.5),): nuz.append(cq.Solid.makeCylinder(b, 14.9, V(0, y0, 0), V(0, 1, 0)).cut(cq.Solid.makeCylinder(a, 14.9, V(0, y0, 0), V(0, 1, 0))))
if __name__ == '__main__':
    t = cq.importers.importStep(src).val().Solids()[0]; v0 = t.Volume(); r = t
    for i, n in enumerate(nuz):
        q = r.cut(n); d = r.Volume()-q.Volume(); print(i, round(d, 1), end='  ')
        if not 0 <= d < 900 or len(q.Solids()) != 1: raise SystemExit(f'řez {i} selhal')
        r = q.Solids()[0]
    print('\n', kdo, 'platný', r.isValid(), 'úbytek mm3', round(v0-r.Volume(), 1))
    a = cq.Assembly(); a.add(r, name=out.split('/')[-1], color=cq.Color(.72, .75, .8)); a.export(out+'.step')
    z = cq.importers.importStep(out+'.step').val(); print('zpět', len(z.Solids()), z.isValid())
    # STL se řeže přímo ze vstupního STL (manifold3d), síť z OCC mívá na trupech díry
    import manifold3d as m, numpy as np, trimesh
    def man(x):
        x.merge_vertices(); g = m.Mesh(np.asarray(x.vertices, np.float32), np.asarray(x.faces, np.uint32)); g.merge(); return m.Manifold(g)
    k = man(trimesh.load(src.replace('.step', '.stl')))
    for n in nuz:
        p, f = n.tessellate(.005, .05); k = k-man(trimesh.Trimesh([q.toTuple() for q in p], f))
    g = k.to_mesh(); x = trimesh.Trimesh(g.vert_properties[:, :3], g.tri_verts); x.export(out+'.stl')
    y = trimesh.load(out+'.stl'); print('STL uzavřené', y.is_watertight, 'těles', len(k.decompose()), 'objem STL', round(k.volume(), 1), 'STEP', round(r.Volume(), 1))

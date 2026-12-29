"""Odjištění nohou: točítko v4 s ložiskem 3x6x2,5 na šroubu M3x8 a pin v2 s drážkou na ložisko. Trup P3 beze změny.

    pip install cadquery trimesh manifold3d
    python3 tools/cad/odjisteni_nohou_v2.py CAD/Daidalos_V2

Osa serva x 25.01, z 1.05, podél y. Klika r = 6 mm, poloha jako v CADu (klika k -z)."""
import os, sys, numpy as np, cadquery as cq, trimesh
C = sys.argv[1] + '/05_nohy/'
AX, AZ, R = 25.01, 1.05, 6.0
PX, PZ = AX, AZ - R
V, S = cq.Vector, cq.Solid
cyl = lambda x, z, r, y0, y1: S.makeCylinder(r, y1 - y0, V(x, y0, z), V(0, 1, 0))
box = lambda x0, x1, y0, y1, z0, z1: S.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))

def ozubeni(vule, y0=345.0, y1=349.0):
    # hřídel serva má 25 zubů (typ Futaba, asi Ø5,9). Profil z CADu Ø5,49/6,01 rozšířený o vůli na každou stranu
    m = trimesh.load(C + 'nepouzivat/odjisteni_tocitko_v1.stl').section([0, 1, 0], [0, 347, 0])
    q = min((d[:-1, [0, 2]] - [AX, AZ] for d in m.discrete), key=lambda d: np.linalg.norm(d, axis=1).max())
    q = q * (1 + vule / np.linalg.norm(q, axis=1))[:, None] + [AX, AZ]
    w = cq.Wire.makePolygon([V(a, y0, b) for a, b in q], close=True)
    return S.extrudeLinear(w, [], V(0, y1 - y0, 0))

def tocitko(vule=.14, znacky=0):
    f = C + 'nepouzivat/odjisteni_tocitko_v1.step'
    if not os.path.exists(f): f = C + 'k_vyrobe/odjisteni_tocitko.step'
    o = cq.importers.importStep(f).val()
    s = o.intersect(cyl(AX, AZ, 5.95, 345.10, 360))                    # drážkování serva zůstává, starý výstupek se opíral o P3
    s = s.fuse(cyl(AX, AZ, 6, 343.19, 345.1).cut(cyl(AX, AZ, 1.5, 340, 346)).cut(cyl(AX, AZ, 3.05 + vule, 344.65, 346)))
    rameno = cyl(PX, PZ, 4, 343.19, 347.0).fuse(box(PX - 4, PX + 4, 343.19, 347.0, PZ, AZ - 3.6)).cut(cyl(AX, AZ, 4.2, 340, 350))
    s = s.fuse(rameno)
    s = s.fuse(S.makeCone(2.1, 3.0, 1.2, V(PX, 341.15, PZ), V(0, 1, 0))).fuse(cyl(PX, PZ, 3.0, 342.35, 343.3))
    s = s.fuse(cyl(AX, AZ, 1.6, 344.25, 344.65))                       # blána 0,4 mm, ať se strop drážkování přemostí; propíchne ji šroub
    s = s.cut(ozubeni(vule)).cut(S.makeCone(3.0, 3.6, .6, V(AX, 347.84, AZ), V(0, 1, 0)))   # vůle a náběh na hřídel serva
    for i in range(znacky):                                            # tečky nahoře rozliší velikosti
        a = np.radians(90 + 32 * (i - (znacky - 1) / 2)); s = s.cut(cyl(AX + 4.5 * np.cos(a), AZ + 4.5 * np.sin(a), .65, 343, 343.6))
    # M3 se do plastu zařízne: Ø2,8 skrz, nahoře 1 mm Ø3,3, kam se šroub volně postaví rovně, a náběh do závitu
    s = s.cut(cyl(PX, PZ, 1.4, 340, 348))
    return s.cut(cyl(PX, PZ, 1.65, 340, 342.15)).cut(S.makeCone(1.65, 1.4, .8, V(PX, 342.15, PZ), V(0, 1, 0)))

def pin():
    y0, ym, y1 = 338.74, 341.10, 343.64
    ob = lambda r: cyl(PX, PZ, r, y0, ym).fuse(cyl(PX, AZ, r, y0, ym)).fuse(box(PX - r, PX + r, y0, ym, PZ, AZ))
    s = ob(5.65).fuse(box(PX + 3, 52.01, y0, ym, PZ - 2.15, PZ + 2.15))
    dr = cq.Workplane('XY', origin=(0, 0, PZ - 2.15)).polyline([(38.5, ym - .01), (52.01, ym - .01), (52.01, y1), (38.5 + y1 - ym, y1)]).close().extrude(4.3).val()
    s = s.fuse(dr).cut(ob(3.15)).clean()
    return cq.Workplane(obj=s).faces('>X').edges().chamfer(.5).val()

def uloz(s, n, up, jen_tisk=False):
    D = C + 'k_vyrobe/'; s = max(s.Solids(), key=lambda q: q.Volume()); assert s.isValid()
    a = cq.Assembly(); a.add(s, name=n); a.export(D + n + '.step')
    for t in ((.01, .1), (.005, .05), (.02, .2), (.003, .1), (.03, .3)):     # jemnost, při které je síť uzavřená
        s.exportStl(D + n + '.stl', *t)
        if trimesh.load(D + n + '.stl').is_watertight: break
    p = s.rotate(V(0, 0, 0), V(1, 0, 0), 90 * up); p.exportStl(D + n + '_poloha_tisku.stl', *t)
    for q in ('', '_poloha_tisku'):
        m = trimesh.load(D + n + q + '.stl')
        if q: m.apply_translation(-m.bounds[0]); m.export(D + n + q + '.stl')
        print(n + q, 'uzavrene', m.is_watertight, 'tela', m.body_count, m.extents.round(1), '%.2f g' % (m.volume * 1.24e-3))
    if jen_tisk: [os.remove(D + n + e) for e in ('.step', '.stl')]

if __name__ == '__main__':
    uloz(tocitko(.14, 2), 'odjisteni_tocitko_v4', -1)    # otvorem na servo na podložku
    uloz(tocitko(.08, 1), 'odjisteni_tocitko_v4_tesnejsi', -1, jen_tisk=True)     # další dvě velikosti na vyzkoušení, jen STL k tisku
    uloz(tocitko(.20, 3), 'odjisteni_tocitko_v4_volnejsi', -1, jen_tisk=True)
    uloz(pin(), 'odjisteni_pin_v2', 1)             # naplocho

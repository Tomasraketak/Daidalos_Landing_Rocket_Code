"""Trup P1 v6: v5 + vybrání zevnitř, aby kardan došel na ±5° (vnější plášť se nemění).
python trup_P1_tvc5.py vstup vystup   (cesty bez přípony, čte i píše STEP a STL)"""
import sys, numpy as np, trimesh, cadquery as cq
V = cq.Vector; S = cq.Solid; Y = V(0, 1, 0)
cyl = lambda r, a, b: S.makeCylinder(r, b - a, V(0, a, 0), Y)
box = lambda x0, x1, y0, y1, z0, z1: S.makeBox(x1 - x0, y1 - y0, z1 - z0, V(x0, y0, z0))
rot = lambda s, a: s.rotate(V(0, 0, 0), V(0, 1, 0), a)                     # úhel od +Z k +X
toc = lambda p: cq.Workplane('XY').polyline(p).close().revolve(360, (0, 0, 0), (0, 1, 0)).val()

def nastroje():
    # 1) páka a servo X: z límce spoje s P2 je ubraný jen tvar páky v4 při TVC Y = +5° zvětšený o 0,9 mm,
    #    do stran sražený, takže límec se ztenčuje plynule a u dna drážky zůstává celý dokola
    p = [(1, 28.0), (5.5, 30.9), (15.7, 30.9), (22.0, 28.12), (28, 21.8), (28, 18), (1, 18)]
    lim = cq.Workplane('XZ', origin=(0, 118, 0)).polyline(p).close().extrude(-37).val()
    lim = lim.fuse(S.makeCylinder(3.65, 5, V(14, 146.02, 25.9))).clean().rotate(V(0, 0, 0), V(1, 0, 0), 5)       # hrana hlavy šroubu páky
    lim = lim.intersect(cyl(46.72, 110, 160)).intersect(box(0, 28, 112, 152, 30, 50))
    # 2) roh rámu kardanu: vybrání do r 48,9 ve výztuze za uchem, čela 45°
    ram = toc([(40, 109), (47.0, 109), (48.9, 110.9), (48.9, 125.5), (46.9, 127.5), (40, 127.5)])
    klin = cq.Workplane('XZ', origin=(0, 100, 0)).polyline([(0, 0), (60 * np.sin(np.radians(-46)), 60 * np.cos(np.radians(-46))), (60 * np.sin(np.radians(-31)), 60 * np.cos(np.radians(-31)))]).close().extrude(-40).val()
    # 3) páka serva Y: bok lůžka serva z x = 12 na 11,3
    bok = box(11.3, 13.0, -48.2, -18.3, 41.3, 46.2).fuse(box(11.3, 13.0, -20.0, -18.3, 27, 42))
    # 4) lem držáku motoru: špička sloupku na šroub serva Y o 0,6 mm kratší
    sl = box(-4, 7, -16.5, -12.5, 26, 29.2)
    return dict(limec=lim, ram=ram.intersect(klin), bok_serva_Y=bok, sloupek=sl)

def pridavky():
    # pod vybráním: stěna 49,6 zesílená dovnitř na r 46,7 od podélného žebra po výztuhu za uchem, náběh 45° na tisk
    vys = lambda a, b: cq.Workplane('XZ', origin=(0, 160, 0)).polyline([(0, 0)] + [(70 * np.sin(np.radians(q)), 70 * np.cos(np.radians(q))) for q in (a, (a + b) / 2, b)]).close().extrude(60).val()
    pol = toc([(49.8, 108.8), (46.7, 111.9), (46.7, 131.5), (49.8, 134.0 - .05)]).intersect(vys(.5, 31))
    return dict(polstar=pol)

def sit(k):
    v, f = k.tessellate(.01, .1); q = trimesh.Trimesh([p.toTuple() for p in v], f); q.merge_vertices()
    if q.volume < 0: q.invert()
    assert q.is_watertight; return q

if __name__ == '__main__':
    i, o = sys.argv[1:3]
    m = trimesh.load(i + '.stl'); v0 = m.volume; N = nastroje(); D = pridavky()
    for n, k in D.items():
        a = m.volume; m = trimesh.boolean.union([m, sit(k)], engine='manifold'); print(n, 'přidáno %.0f mm3' % (m.volume - a))
    for n, k in N.items():
        a = m.volume; m = trimesh.boolean.difference([m, sit(k)], engine='manifold'); print(n, 'ubráno %.0f mm3' % (a - m.volume))
    L = [p for p in m.split(only_watertight=False) if abs(p.volume) > 5]; print('částí', len(L)); m = L[0] if len(L) == 1 else trimesh.util.concatenate(L)
    m.export(o + '.stl'); m = trimesh.load(o + '.stl'); print('STL uzavřené', m.is_watertight, m.extents.round(2), 'změna %.2f g' % ((m.volume - v0) * 1.24e-3), flush=True)
    t = max(cq.importers.importStep(i + '.step').val().Solids(), key=lambda q: q.Volume()); a0 = t.Volume()
    for n, k in D.items():
        for tol in (None, 1e-3, 1e-4, 1e-2):
            q = t.fuse(k, tol=tol); q = max(q.Solids(), key=lambda s: s.Volume()); d = q.Volume() - t.Volume()
            if q.isValid() and 0 < d < k.Volume() + 1: break
        else: sys.exit('STEP: nepovedl se ' + n)
        print('STEP', n, 'přidáno %.0f mm3' % d, flush=True); t = q
    for n, k in N.items():
        for tol in (None, 1e-3, 1e-4, 1e-2):
            q = t.cut(k, tol=tol); q = max(q.Solids(), key=lambda s: s.Volume()); d = t.Volume() - q.Volume()
            if q.isValid() and 0 < d < k.Volume() + 1: break
        else: sys.exit('STEP: nepovedl se ' + n)
        print('STEP', n, 'ubráno %.0f mm3' % d, flush=True); t = q
    a = cq.Assembly(); a.add(t, name=o.split('/')[-1], color=cq.Color(.72, .75, .8)); a.export(o + '.step')
    z = cq.importers.importStep(o + '.step').val(); print('STEP zpět', z.isValid(), len(z.Solids()), 'rozdíl proti STL %.1f mm3' % (z.Volume() - m.volume))

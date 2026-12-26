"""TF-Luna na přistávací noze: držák boční tyče s lůžkem na lidar + model TF-Luna podle fotek.

Lidar leží vedle gumičky těsně nad trupem, hned u závěsu nohy (noha u azimutu 45°). Složená noha: výhled
je natočený 26,5° ven od kolmice k trupu, směrem k zádi. Vyklopená o 116,5°: paprsek míří přesně dolů.
Použití: python3 lidar_na_nohu.py drzak_vzpery_A.step vystupni_slozka
"""
import math, sys, cadquery as cq
V = cq.Vector
SRC, OUT = sys.argv[1:3]
FI = math.radians(116.5)                   # vyklopení bočních tyčí (kin.py)
B = (math.sin(FI), -math.cos(FI))          # směr paprsku ve složeném stavu (r, y)
I = (-math.cos(FI), -math.sin(FI))         # kolmo na paprsek, k přídi
LX, LY, LZ = 35.0, 21.25, 13.5             # TF-Luna přes ouška, přes kryt konektoru, s čočkami
ZC = -26.0                                 # střed lidaru bočně; vnitřní okraj nechává místo gumičce
C = (54.3, 13.0)                           # zadní hrana lidaru u konektoru (r, y)
T = 2.6                                    # tloušťka desky pod lidarem
OUSKO, ROZTEC = 12.1, 32.0                 # poloha oušek (z fotek), díry jsou proto protáhlé
TYC_P, TYC_D = (48.433, -20.0, -32.085), (0.07609512, 0.99543739, 0.05756672)   # osa karbonové tyče


def pt(i, b): return (C[0] + I[0] * i + B[0] * b, C[1] + I[1] * i + B[1] * b)


def prism(pts, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()


def rect(i0, i1, b0, b1, z0, z1):
    return prism([pt(i0, b0), pt(i1, b0), pt(i1, b1), pt(i0, b1)], z0, z1)


def valec(r, i, z, b0, b1):
    p = pt(i, b0)
    return cq.Solid.makeCylinder(r, b1 - b0, V(p[0], p[1], z), V(B[0], B[1], 0))


def luna():
    """Rozměry výrobce, detaily odečtené z fotek: tělo asi 28 mm, ouška u zadní hrany, konektor na boku."""
    t = rect(1.9, LY, 0, 12.3, ZC - 13.9, ZC + 13.9)
    d = V(B[0], B[1], 0)
    t = cq.Workplane(t).edges(cq.selectors.ParallelDirSelector(d)).fillet(4.5).val()
    t = t.fuse(rect(0, 4, 0, 7, ZC - 9.5, ZC + 9.5))
    for s in (-1, 1):
        z = ZC + s * ROZTEC / 2
        t = t.fuse(valec(1.5 + (LX - ROZTEC) / 2 - 1.5, OUSKO, z, 0, 2), rect(OUSKO - 1.5, OUSKO + 1.5, 0, 2, min(z, ZC + s * 13), max(z, ZC + s * 13)))
        t = t.fuse(valec(5.6, 12.7, ZC + s * 5.95, 12, LZ))
    for s in (-1, 1): t = t.cut(valec(1.05, OUSKO, ZC + s * ROZTEC / 2, -1, 3))
    return t.cut(rect(-1, 3, 1, 5.5, ZC - 5.5, ZC + 5.5)).clean()


def luzko():
    z0, z1 = ZC - LX / 2 - .3, ZC + LX / 2 + .3
    t = rect(-.5, LY + .4, -T, 0, z0, z1)                                     # deska
    klin = [(52.6, -31.0), (54.0, -31.0), pt(LY + 2.4, 11.0), pt(LY + .4, 11.0), pt(LY + .4, -T), (54.5, -12.0)]
    klin = cq.Workplane(prism(klin, z0, z1))                                   # náběh do proudu, drží i přední hranu
    n = pt(LY + 2.4, 11.0); n = V(n[0] - 54.0, n[1] + 31.0, 0)
    t = t.fuse(klin.edges(cq.selectors.ParallelDirSelector(n)).fillet(5).val())
    t = t.fuse(prism([(48.5, -33.0), (54.5, -31.0), pt(LY, -T + .5), (54.5, -15.0), (49, -17.5)], -36.0, -29.5))   # spojení s objímkou tyče
    for s in (-1, 1):                                                          # protáhlé díry na M2, rozteč 30,5 až 33,5
        z = ZC + s * ROZTEC / 2; a = rect(OUSKO - 1.2, OUSKO + 1.2, -T - 1, 1, z - .75, z + .75)
        t = t.cut(a.fuse(valec(1.2, OUSKO, z - .75, -T - 1, 1), valec(1.2, OUSKO, z + .75, -T - 1, 1)))
    return t


if __name__ == '__main__':
    O, Y = V(0, 0, 0), V(0, 1, 0)
    dom = lambda s: s.rotate(O, Y, -45)
    p = cq.importers.importStep(SRC).val().rotate(O, Y, 45)
    tyc = lambda r, a: cq.Solid.makeCylinder(r, 90, V(*TYC_P) - V(*TYC_D) * a, V(*TYC_D))
    k = luzko().cut(tyc(3.2, 21.3)); l = luna(); s = None
    for tol in (None, 1e-3, 1e-2):
        s = p.fuse(k, tol=tol) if tol else p.fuse(k)
        err = s.Volume() - (p.Volume() + k.Volume() - p.intersect(k).Volume())
        print('spojení', tol, len(s.Solids()), s.isValid(), 'chyba objemu %.2f' % err)
        if len(s.Solids()) == 1 and s.isValid() and abs(err) < 1: break
    s = s.Solids()[0]
    print('objem původní %.0f, nový %.0f mm3' % (p.Volume(), s.Volume()), 'lůžko ∩ lidar %.3f' % l.intersect(s).Volume(), 'lidar těles', len(l.Solids()), l.isValid())
    for n, b in (('drzak_vzpery_A_lidar', s), ('lidar_tf_luna', l)):
        a = cq.Assembly(); a.add(dom(b), name=n, color=cq.Color(.85, .5, .18) if n[0] == 'd' else cq.Color(.15, .15, .15))
        a.export(f'{OUT}/{n}.step'); z = cq.importers.importStep(f'{OUT}/{n}.step').val(); q = b.BoundingBox()
        print(n, 'zpět', z.isValid(), round(z.Volume(), 1), [round(w, 1) for w in (q.xmin, q.xmax, q.ymin, q.ymax, q.zmin, q.zmax)])

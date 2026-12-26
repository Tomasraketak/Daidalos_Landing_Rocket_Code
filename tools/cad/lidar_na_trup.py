"""Lidar TF-Luna na boku trupu P1: držák, model lidaru a P1 s otvory (azimut 0°, mezi dvěma nohama).

Paprsek je odkloněný o 6° od osy rakety ven, aby minul závěsy nohou.
Použití: python3 lidar_na_trup.py trup_P1_v2.step vystupni_slozka
"""
import math, sys, cadquery as cq
V = cq.Vector
SRC, OUT = sys.argv[1:3]
NAKLON = math.radians(6)
B = (math.sin(NAKLON), -math.cos(NAKLON))  # směr paprsku (r, y), příď je -y
I = (math.cos(NAKLON), math.sin(NAKLON))   # od trupu ven
LX, LY, LZ = 35.0, 21.25, 13.5             # TF-Luna přes ouška, přes kryt konektoru, s čočkami
C = (52.0, 105.0)                          # zadní hrana lidaru u trupu (r, y), konektor míří do stěny
T = 3.0                                    # deska pod lidarem
OUSKO, ROZTEC = 12.1, 32.0                 # poloha oušek (z fotek), díry jsou proto protáhlé
RO, RI = 50.8, 49.6                        # stěna P1
SROUBY = (113.5, 126.5)                    # M3 zevnitř P1 (y)
O, Y = V(0, 0, 0), V(0, 1, 0)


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
    t = rect(1.9, LY, 0, 12.3, -13.9, 13.9)
    t = cq.Workplane(t).edges(cq.selectors.ParallelDirSelector(V(B[0], B[1], 0))).fillet(4.5).val()
    t = t.fuse(rect(0, 4, 0, 7, -9.5, 9.5))
    for s in (-1, 1):
        z = s * ROZTEC / 2
        t = t.fuse(valec((LX - ROZTEC) / 2, OUSKO, z, 0, 2), rect(OUSKO - 1.5, OUSKO + 1.5, 0, 2, min(z, s * 13), max(z, s * 13)))
        t = t.fuse(valec(5.6, 12.7, s * 5.95, 12, LZ))
    for s in (-1, 1): t = t.cut(valec(1.05, OUSKO, s * ROZTEC / 2, -1, 3))
    return t.cut(rect(-1, 3, 1, 5.5, -5.5, 5.5)).clean()


def drzak():
    d = cq.selectors.ParallelDirSelector(V(B[0], B[1], 0))
    t = cq.Workplane(rect(-4, LY, -T, 0, -LX / 2 - .5, LX / 2 + .5)).edges(d).fillet(4).val()      # deska
    zad = prism([(45, C[1] + .5), pt(LY, -T + .1), pt(LY, -T - 2), (52.0, 149.0), (45, 149.0)], -11, 11)   # zadní náběh k trupu
    n = pt(LY, -T - 2); n = V(52.0 - n[0], 149.0 - n[1], 0)
    t = t.fuse(cq.Workplane(zad).edges(cq.selectors.ParallelDirSelector(n)).fillet(5).val())
    t = t.cut(cq.Solid.makeCylinder(RO + .15, 200, V(0, 0, 0), Y))                                  # dosedá na trup
    for y in SROUBY: t = t.cut(cq.Solid.makeCylinder(1.4, 60 - 45 if y == SROUBY[0] else 13.0, V(45, y, 0), V(1, 0, 0)))
    for s in (-1, 1):                                                                              # protáhlé díry na M2
        z = s * ROZTEC / 2; a = rect(OUSKO - 1.2, OUSKO + 1.2, -T - 1, 1, z - .75, z + .75)
        t = t.cut(a.fuse(valec(1.2, OUSKO, z - .75, -T - 1, 1), valec(1.2, OUSKO, z + .75, -T - 1, 1)))
    return t


def trup(p):
    """P1 v2 + díra 13 × 6 mm na kabel, dvě díry na M3 a výztuha zevnitř s náběhy 45°."""
    yk = pt(0, 3.2)[1]; y0, y1, w = yk - 7, 131.0, 10.0
    pad = cq.Workplane('YZ', origin=(47.6, 0, 0)).center((y0 + y1) / 2, 0).rect(y1 - y0, 2 * w).workplane(offset=3.0).rect(y1 - y0 + 6, 2 * w + 6).loft().val()
    pad = pad.intersect(cq.Solid.makeCylinder(50.2, 80, V(0, y0 - 10, 0), Y))
    q = p.fuse(pad)
    q = q.cut(cq.Workplane('YZ', origin=(40, 0, 0)).center(yk, 0).slot2D(13, 6, 90).extrude(20).val())
    for y in SROUBY: q = q.cut(cq.Solid.makeCylinder(1.7, 20, V(40, y, 0), V(1, 0, 0)))
    return q


if __name__ == '__main__':
    p = cq.importers.importStep(SRC).val(); q = trup(p); d = drzak(); l = luna()
    print('P1 těles', len(q.Solids()), q.isValid(), 'objem +%.0f' % (q.Volume() - p.Volume()))
    print('držák', len(d.Solids()), d.isValid(), round(d.Volume()), 'lidar', len(l.Solids()), l.isValid(), 'průnik držák/lidar %.3f' % d.intersect(l).Volume())
    for n, b, c in (('trup_P1_v3', q.Solids()[0], (.72, .75, .8)), ('drzak_lidaru', d.Solids()[0], (.85, .5, .18)), ('lidar_tf_luna', l.Solids()[0], (.15, .15, .15))):
        a = cq.Assembly(); a.add(b, name=n, color=cq.Color(*c)); a.export(f'{OUT}/{n}.step')
        z = cq.importers.importStep(f'{OUT}/{n}.step').val(); k = b.BoundingBox()
        print(n, 'zpět', z.isValid(), round(z.Volume(), 1), [round(w, 1) for w in (k.xmin, k.xmax, k.ymin, k.ymax, k.zmin, k.zmax)])

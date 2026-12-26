"""Lidar TF-Luna na boční tyči přistávací nohy: držák s krytem na karbonovou tyč Ø6 a model lidaru podle fotek.

Lidar leží vedle tyče, v mezeře mezi dvěma nohama (noha u azimutu -45°, tyč blíž k azimutu 0°), aby
nezakrýval díru na kabel v P1 u azimutu 13°. Počítá se v rovině nohy u 45° a na konci se zrcadlí.
Po vyklopení tyče o 116,5° míří paprsek svisle dolů. Použití: python3 lidar_na_tyc.py vystupni_slozka
"""
import math, sys, cadquery as cq
V = cq.Vector
OUT = sys.argv[1]
FI = math.radians(116.5)                   # vyklopení bočních tyčí (kin.py)
B = (math.sin(FI), -math.cos(FI))          # paprsek ve složeném stavu (r, y)
U = (math.cos(FI), math.sin(FI))           # podél dlouhé strany lidaru, k zádi
LX, LY, LZ = 35.0, 21.25, 13.5             # TF-Luna přes ouška, přes kryt konektoru, s čočkami
C = (54.6, 122.0)                          # střed zadní strany lidaru (r, y)
Z0 = -50.6                                 # strana s konektorem, míří od nohy
T = 2.6                                    # deska pod lidarem
OUSKO, ROZTEC = 12.1, 32.0                 # poloha oušek (z fotek), díry jsou proto protáhlé
TYC_P, TYC_D = (48.005, -20.0, -32.027), (0.0768624, 0.9952714, 0.0593893)   # osa karbonové tyče
R_TYC, R_OBJ = 3.1, 5.6                    # vybrání pro tyč Ø6 a vnější poloměr objímky

R_MAX, R_TRUP = 87.0, 52.2                 # obálka krytu
ZAOBLENI = 4.0
STENA = 1.6                                # boční stěna krytu
Y_SPICKA, Y_KONEC = 76.0, 146.0            # začátek a konec krytu podél rakety


def pt(u, b): return (C[0] + U[0] * u + B[0] * b, C[1] + U[1] * u + B[1] * b)


def prism(pts, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()


def rect(u0, u1, b0, b1, v0, v1):
    return prism([pt(u0, b0), pt(u1, b0), pt(u1, b1), pt(u0, b1)], Z0 + v0, Z0 + v1)


def valec(r, u, v, b0, b1):
    p = pt(u, b0)
    return cq.Solid.makeCylinder(r, b1 - b0, V(p[0], p[1], Z0 + v), V(B[0], B[1], 0))


def tyc(y):
    """Bod na ose tyče ve výšce y."""
    return V(*TYC_P) + V(*TYC_D) * ((y - TYC_P[1]) / TYC_D[1])


def podel(r, y0, y1): return cq.Solid.makeCylinder(r, (tyc(y1) - tyc(y0)).Length, tyc(y0), V(*TYC_D))


def luna():
    """Rozměry výrobce, detaily z fotek: tělo asi 28 mm, ouška u zadní hrany, konektor na boku."""
    t = cq.Workplane(rect(-13.9, 13.9, 0, 12.3, 1.9, LY)).edges(cq.selectors.ParallelDirSelector(V(B[0], B[1], 0))).fillet(4.5).val()
    t = t.fuse(rect(-9.5, 9.5, 0, 7, 0, 4))
    for s in (-1, 1):
        u = s * ROZTEC / 2
        t = t.fuse(valec((LX - ROZTEC) / 2, u, OUSKO, 0, 2), rect(min(u, s * 13), max(u, s * 13), 0, 2, OUSKO - 1.5, OUSKO + 1.5))
        t = t.fuse(valec(5.6, s * 5.95, 12.7, 12, LZ))
    for s in (-1, 1): t = t.cut(valec(1.05, s * ROZTEC / 2, OUSKO, -1, 3))
    return t.cut(rect(-5.5, 5.5, 1, 5.5, -1, 3)).clean()


def telo():
    """Průnik bočního obrysu (r, y) a půdorysu (z, y): krátká zaoblená špička, tenké boky, zaoblený zadní roh."""
    y0 = Y_SPICKA; q0 = tyc(y0); d = LX / 2 + .4
    p1, p2, p3, p4 = pt(-d - 1.2, 11.6), pt(d + 1.4, 11.6), pt(d + 1.4, -T), pt(-d, -T)
    zv, zt, ya, yb = Z0 - STENA, tyc(C[1]).z + 1, p1[1], p2[1]
    bok = (cq.Workplane('XY', origin=(0, 0, -70)).moveTo(q0.x + 3, y0)
           .spline([p1], tangents=[(1, .9), U], includeCurrent=True).lineTo(*p2)
           .lineTo(*p3).lineTo(*p4).lineTo(q0.x - 4, y0).close().extrude(60))
    pud = (cq.Workplane('YZ', origin=(30, 0, 0)).moveTo(y0, zt).lineTo(y0, q0.z - 4)
           .spline([(ya, zv)], tangents=[(1, -.9), (1, 0)], includeCurrent=True).lineTo(yb - 9, zv)
           .spline([(yb + .5, zv + 12)], tangents=[(1, 0), (0, 1)], includeCurrent=True).lineTo(yb + .5, zt).close().extrude(70))
    t = bok.intersect(pud)

    def nahore(h):                         # vnější hrana horní plochy
        q = h.positionAt(.5)
        return h.Length() > 15 and q.z < -34 and math.hypot(q.x, q.z) > 72
    return t.newObject([h for h in t.edges().vals() if nahore(h)])


def drzak():
    y0, y1 = Y_SPICKA, Y_KONEC
    d = LX / 2 + .4
    t = telo()
    for f in (ZAOBLENI, 3.0, 2.0):
        try:
            z = t.fillet(f).val()
            if z.isValid(): break
        except Exception: z = None
    t = z or t.end().val()
    t = t.fuse(podel(R_OBJ, y0, y1))
    # vůle k trupu a největší poloměr
    t = t.intersect(cq.Solid.makeCylinder(R_MAX, 300, V(0, 0, 0), V(0, 1, 0)))
    t = t.cut(cq.Solid.makeCylinder(R_TRUP, 300, V(0, 0, 0), V(0, 1, 0)))
    # tyč se vkládá ze strany od osy nohy
    t = t.cut(podel(R_TYC, y0 - 5, y1 + 5))
    e = V(*TYC_D).cross(V(0, 0, 1)).normalized()
    pl = cq.Plane(origin=tyc(y0 - 5), xDir=e, normal=V(*TYC_D)); sg = 1 if pl.yDir.z > 0 else -1
    t = t.cut(cq.Workplane(pl).center(0, sg * 6).rect(2 * R_TYC - .3, 12).extrude(y1 - y0 + 12).val())
    # kapsa: tělo lidaru, ouška a okno pro konektor; nad lidarem je volno
    osa = cq.selectors.ParallelDirSelector(V(B[0], B[1], 0))
    t = t.cut(cq.Workplane(rect(-14.3, 14.3, 0, 40, -.2, LY + .4)).edges(osa).fillet(3.5).val())
    t = t.cut(rect(-d - .5, d + .5, 0, 40, OUSKO - 2.2, OUSKO + 2.2), rect(-8, 8, -.01, 7.5, -8, 2))
    # drážky na dva zip tie 2,5 mm
    for y in (y0 + 7, y1 - 5):
        t = t.cut(podel(R_OBJ + 1.2, y - 1.7, y + 1.7).cut(podel(R_OBJ - .7, y - 3, y + 3)))
    for s in (-1, 1):                      # protáhlé díry na M2, rozteč 30,5 až 33,5
        u = s * ROZTEC / 2; q = rect(u - .75, u + .75, -9, 1, OUSKO - 1.2, OUSKO + 1.2)
        t = t.cut(q.fuse(valec(1.2, u - .75, OUSKO, -9, 1), valec(1.2, u + .75, OUSKO, -9, 1)))
        t = t.cut(valec(2.6, u, OUSKO, -30, -T))        # hlava nebo matice
    return t


if __name__ == '__main__':
    O, Y = V(0, 0, 0), V(0, 1, 0)
    d, l = drzak(), luna()
    print('držák', len(d.Solids()), [round(s.Volume()) for s in d.Solids()], d.isValid(), 'lidar', len(l.Solids()), l.isValid(), 'průnik %.3f' % d.intersect(l).Volume())
    for n, b in (('drzak_lidaru_na_tyc', max(d.Solids(), key=lambda s: s.Volume())), ('lidar_tf_luna', l.Solids()[0])):
        a = cq.Assembly(); a.add(b.rotate(O, Y, -45).mirror('XY'), name=n, color=cq.Color(.85, .5, .18) if n[0] == 'd' else cq.Color(.15, .15, .15))
        a.export(f'{OUT}/{n}.step'); z = cq.importers.importStep(f'{OUT}/{n}.step').val(); q = b.BoundingBox()
        print(n, 'zpět', z.isValid(), round(z.Volume(), 1), [round(w, 1) for w in (q.xmin, q.xmax, q.ymin, q.ymax, q.zmin, q.zmax)])

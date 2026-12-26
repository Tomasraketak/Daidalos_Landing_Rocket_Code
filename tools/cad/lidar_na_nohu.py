"""TF-Luna na přistávací noze: pouzdro pružiny s kapsou na lidar + zjednodušený model TF-Luna.

Kapsa je na pouzdru pružiny (noha u azimutu 45°), tedy na straně trupu od pružiny. Ve složeném stavu
míří lidar 44,5° od osy rakety, po vyklopení vzpěry o 135,5° míří přesně dolů.
Použití: python3 lidar_na_nohu.py pouzdro_pruziny_v2.step vystupni_slozka
"""
import math, sys, cadquery as cq
V = cq.Vector
SRC, OUT = sys.argv[1:3]
BETA = math.radians(135.5)                 # úhel vzpěry po vyklopení (kin.py)
B = (math.sin(BETA), -math.cos(BETA))      # směr paprsku ve složeném stavu (r, y)
I = (-math.cos(BETA), -math.sin(BETA))     # směr, který po vyklopení míří k ose rakety
LX, LY, LZ, LENS = 35.0, 21.25, 12.5, 1.0  # TF-Luna: délka, šířka, výška těla, čočky navíc
VUL = 0.25                                 # vůle na stranu
PENA = 1.2                                 # pěna za lidarem
T, LIP, LIPT = 1.8, 1.3, 1.4               # stěna kapsy, přesah a tloušťka předních lišt
C = (82.0, 197.5)                          # roh kapsy (r, y); mezi ním a západkou zbývá 3 mm
W, D = LX + 2 * VUL, LZ + PENA + 0.2       # vnitřní délka a hloubka kapsy
Z1 = 10.0                                  # rovina, na které díl leží při tisku
ZS = Z1 - 2.4                              # doraz lidaru, zvenku je v něm drážka na pásku
Z0 = ZS - LY - 2 * VUL                     # otevřená strana kapsy; dál než 15,8 mm by vadila vzpěra
PB = 6.5                                   # osa stahovací pásky 4,8 × 1,3 mm


def pt(i, b): return (C[0] + I[0] * i + B[0] * b, C[1] + I[1] * i + B[1] * b)


def prism(pts, z0, z1):
    return cq.Workplane('XY', origin=(0, 0, z0)).polyline(pts).close().extrude(z1 - z0).val()


def rect(i0, i1, b0, b1, z0, z1):
    return prism([pt(i0, b0), pt(i1, b0), pt(i1, b1), pt(i0, b1)], z0, z1)


def kapsa():
    t = rect(-T, W + T, -T, D + LIPT, Z0, Z1)
    t = t.cut(rect(0, W, 0, D, Z0 - 1, ZS))                              # místo na lidar
    t = t.cut(rect(LIP, W - LIP, D - .1, D + LIPT + 1, Z0 - 1, ZS))      # volný výhled čoček
    t = t.cut(rect(5, W - 5, -T - 1, 1, Z0 + 3, ZS - 3))                 # okno vzadu na konektor
    t = t.cut(rect(-T - 1, W + T + 1, PB - 3.5, PB + 3.5, Z0 + 6, ZS - 3))   # okna na koncích na konektor
    t = t.cut(rect(-T - 1, W + T + 1, PB - 2.8, PB + 2.8, Z0 - 1, Z0 + 1.0))  # páska: zářezy na otevřené straně
    t = t.cut(rect(-T - 1, W + T + 1, PB - 2.8, PB + 2.8, Z1 - 1.4, Z1 + 1))  # a drážka pod dorazem
    a, b = pt(W + T, -T + .05), pt(-T, -T + .05)                         # dvě bočnice, mezi nimi je volná západka
    for z in ((7.4, 10.0), (-10.0, -7.4)):
        t = t.fuse(prism([(70.0, 171.0), a, b, (70.0, 209.0)], *z))
    return t.clean()


def luna():
    """Lidar v kapse: tělo + dvě čočky. Polohu čoček, konektor a díry jsem v kótách výrobce neověřil."""
    b0 = PENA; z1 = ZS - VUL; z0 = z1 - LY
    t = rect(VUL, VUL + LX, b0, b0 + LZ, z0, z1); d = V(B[0], B[1], 0)
    for s in (-1, 1):
        c = pt(VUL + LX / 2 + s * 8, b0 + LZ - .5)
        t = t.fuse(cq.Solid.makeCylinder(6.5, LENS + .5, V(c[0], c[1], (z0 + z1) / 2), d))
    return t


if __name__ == '__main__':
    O, Y = V(0, 0, 0), V(0, 1, 0)
    dom = lambda s: s.rotate(O, Y, -45)      # noha: +x = ven, zpět na azimut 45° rakety
    p = cq.importers.importStep(SRC).val().rotate(O, Y, 45)
    k = kapsa(); s = None
    for tol in (None, 1e-3, 1e-2):
        s = p.fuse(k, tol=tol) if tol else p.fuse(k)
        ov = p.intersect(k).Volume(); err = s.Volume() - (p.Volume() + k.Volume() - ov)
        print('spojení', tol, len(s.Solids()), s.isValid(), 'chyba objemu %.2f' % err)
        if len(s.Solids()) == 1 and s.isValid() and abs(err) < 1: break
    s = s.Solids()[0]; l = luna()
    print('objem původní %.0f, nový %.0f mm3' % (p.Volume(), s.Volume()), 'kapsa ∩ luna %.3f' % l.intersect(s).Volume())
    for n, b in (('pouzdro_pruziny_v3_lidar', s), ('lidar_tf_luna', l)):
        a = cq.Assembly(); a.add(dom(b), name=n, color=cq.Color(.85, .5, .18) if n[0] == 'p' else cq.Color(.15, .15, .15))
        a.export(f'{OUT}/{n}.step'); z = cq.importers.importStep(f'{OUT}/{n}.step').val()
        print(n, 'zpět', z.isValid(), round(z.Volume(), 1), [round(q, 1) for q in (b.BoundingBox().xmin, b.BoundingBox().xmax, b.BoundingBox().ymin, b.BoundingBox().ymax, b.BoundingBox().zmin, b.BoundingBox().zmax)])

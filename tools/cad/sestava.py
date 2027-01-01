#!/usr/bin/env python3
"""Složí platné díly z CAD/Daidalos_V2 do jednoho STEPu celé rakety (pro Fusion 360).

    pip install "cadquery-ocp<8"
    python3 tools/cad/sestava.py CAD/Daidalos_V2 Daidalos_V2_sestava.step [složka s novějšími díly]
    python3 tools/cad/sestava.py CAD/Daidalos_V2 Daidalos_V2_pristani.step --pristani
    python3 tools/cad/sestava.py CAD/Daidalos_V2 sestava_stl --stl          (podklad pro CAD/rendery/skripty/build.py)

Každý díl je samostatná pojmenovaná komponenta, díly jsou v podsestavách podle částí rakety a
stejné kusy (nohy, křidélka) sdílejí jeden model. Soubor ze složky s novějšími díly má přednost.

Poloha: na rampě, nohy složené, klapky zavřené, TVC a křidélka v nule. Osa rakety je Y, hrot v záporném Y.
S --pristani jsou nohy vyklopené a zaklapnuté, klapky otevřené na 17° (plný tah) a horní špička s dvířky a odjišťovací pákou i pojistka RBF jsou pryč.
Proti původnímu STEPu z Fusionu je opravené:
- přistávací motor s klapkami je otočený o 180° kolem osy rakety
- servo X s pákou je narovnané o 5°
- osa křidélek je na y = 807 (trup_kridelek_v11), servo, páky a táhla jsou posunuté s ní
- čtvrté servo a ložisko křidélka, druhý čep X, pružiny a tlumiče všech nohou
- oka držáků vzpěr leží na čepech v P1 (v CADu byla o 1,2 až 1,6 mm vedle)
- pružina nohy je volná (71 mm) a píst s hlavní tyčí o 37,5 mm (pět zubů západky) dál; stlačená je až po dosednutí
Šrouby, matice, kabely a palivo v sestavě nejsou, ani podlozka_bocnice (v CADu leží mimo své místo).
"""
import glob, json, math, os, sys
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepBuilderAPI import BRepBuilderAPI_MakeEdge, BRepBuilderAPI_MakeFace, BRepBuilderAPI_MakeWire
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.BRepOffsetAPI import BRepOffsetAPI_MakePipe
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.GeomAPI import GeomAPI_PointsToBSpline
from OCP.GeomFill import GeomFill_IsCorrectedFrenet
from OCP.gp import gp_Ax1, gp_Ax2, gp_Circ, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TColgp import TColgp_Array1OfPnt
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDocStd import TDocStd_Document
from OCP.TopLoc import TopLoc_Location
from OCP.XCAFDoc import XCAFDoc_ColorType, XCAFDoc_DocumentTool

# ---------------------------------------------------------------- polohy
def rot(deg, d, p=(0, 0, 0)):
    t = gp_Trsf(); t.SetRotation(gp_Ax1(gp_Pnt(*p), gp_Dir(*d)), math.radians(deg)); return t
def pos(x, y, z):
    t = gp_Trsf(); t.SetTranslation(gp_Vec(x, y, z)); return t
def po(*ts):
    """po(a, b, c): nejdřív a, pak b, pak c."""
    r = gp_Trsf()
    for t in ts: r = t.Multiplied(r)
    return r
I = gp_Trsf()
Ry = lambda a: rot(a, (0, 1, 0))
CTYRI = [Ry(90 * k) for k in range(4)]
PUL = Ry(180)

# Klapky: osy ramen v rovině (y, z), klapka A otevřená o phi (0 = zavřeno, 17 = plný tah). B a servo se dopočítají z délky táhel.
OA, OB, SERVO = (-104., 7.), (-104., -7.), (-96.13, 29.15)
CEP_A, CEP_B, CEP_T = (-109.60, 1.87), (-95.99, -4.47), (-114.48, 14.29)     # díry spojky v A a B, čep táhla od serva
L_SPOJKA, L_TAHLO, R_PAKA = 15.09, 11.8, 12.0
def otoc(p, o, deg):
    a = math.radians(deg); y, z = p[0] - o[0], p[1] - o[1]
    return o[0] + y * math.cos(a) - z * math.sin(a), o[1] + y * math.sin(a) + z * math.cos(a)
def uhel(a, b): return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
def klapky(phi):
    a = otoc(CEP_A, OA, -phi)
    f = lambda q: math.dist(otoc(CEP_B, OB, q), a) - L_SPOJKA
    lo, hi = phi - 3, phi + 3
    assert f(lo) * f(hi) < 0
    for _ in range(60):
        m = (lo + hi) / 2
        if f(lo) * f(m) <= 0: hi = m
        else: lo = m
    b, t = otoc(CEP_B, OB, lo), otoc(CEP_T, OA, -phi)
    d = math.dist(SERVO, t)
    s = uhel(SERVO, t) - math.degrees(math.acos((R_PAKA ** 2 + d * d - L_TAHLO ** 2) / (2 * R_PAKA * d)))
    p = SERVO[0] + R_PAKA * math.cos(math.radians(s)), SERVO[1] + R_PAKA * math.sin(math.radians(s))
    return lo, a, b, t, p, s
X = (1, 0, 0)

# Noha: oka držáků na čepy v P1; posun radiálně a podél osy pro nohu ve směru +X+Z (viz kolize_nohou/zaklad.py)
c = math.sqrt(.5)
rad = lambda r, y: pos(r * c, y, r * c)
DA, DB = rad(.83, -.92), rad(1.28, -1.0)
DP = rad(1.055, -.96)
D_LIDAR = po(DB, Ry(90))                       # lidar je na tyči druhé nohy
LID = po(Ry(-90), D_LIDAR)
VOLNA = 37.5                                  # posun pístu s tyčí proti CADu, kde je pružina stlačená
PIST = pos(0, VOLNA, 0)
# vyklopení nohy ve směru +X+Z: spodek s patkou kolem čepu držáků, vzpěra s pružinou kolem čepu pouzdra
NOHA_DOLU = rot(-116.5, (-c, 0, c), (47.2 * c, -48, 47.2 * c))
VZPERA_DOLU = rot(-135.7, (-c, 0, c), (58 * c, 97, 58 * c))

FIN = pos(0, -35.5, 0)                         # osa křidélek z y 842,5 na 807
FIN_P = pos(0, -35.59, 0)                      # páka na křidélku má v CADu osu na 842,59
SX = rot(-5, X)

def lozisko(ri, ro, p, d, h):
    a = gp_Ax2(gp_Pnt(*p), gp_Dir(*d))
    return BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(a, ro, h).Shape(), BRepPrimAPI_MakeCylinder(a, ri, h).Shape()).Shape()
def pruzina(L=71., y0=110., R=61.3, d=2., D=12.5, zavity=12.2):
    """Tlačná pružina 14,5 × 2,0 mm volně v pouzdře nohy ve směru +X+Z, konce mají po jednom sevřeném závitu."""
    n, h = zavity + 2, L - d; p = (h - 2 * d) / zavity; N = round(n * 24)
    bod = lambda t: (y0 + d / 2 + (t * d if t < 1 else h - (n - t) * d if t > n - 1 else d + (t - 1) * p), 2 * math.pi * t)
    b = TColgp_Array1OfPnt(1, N + 1)
    for i in range(N + 1):
        y, a = bod(n * i / N); u, v = R + D / 2 * math.cos(a), D / 2 * math.sin(a)
        b.SetValue(i + 1, gp_Pnt((u - v) * c, y, (u + v) * c))
    k = GeomAPI_PointsToBSpline(b, 3, 8).Curve(); s, t = gp_Pnt(), gp_Vec(); k.D1(k.FirstParameter(), s, t)
    kruh = BRepBuilderAPI_MakeEdge(gp_Circ(gp_Ax2(s, gp_Dir(t)), d / 2)).Edge()
    f = BRepBuilderAPI_MakeFace(BRepBuilderAPI_MakeWire(kruh).Wire()).Face()
    return BRepOffsetAPI_MakePipe(BRepBuilderAPI_MakeWire(BRepBuilderAPI_MakeEdge(k).Edge()).Wire(), f, GeomFill_IsCorrectedFrenet).Shape()
L3x6 = lambda: lozisko(1.5, 3, (0, 0, 0), X, 2.5)
L10x22 = lambda: lozisko(5, 11, (42.3, 807, 0), X, 6)
v_ose = lambda x, yz: pos(x, *yz)

TISK, KOV, KARBON, KOUP, DESKA, OCEL = '#d9dce1', '#b9a36b', '#2b2d31', '#5b6270', '#2f7d4f', '#8d949e'
ODHOZ, POHYB = '#e8873a', '#4f86c6'

def klapky_dily(phi):
    qb, sp_a, sp_b, tah, paka, uhel_paky = klapky(phi)
    return [
  ('klapka_A_v6_v_sestave', OCEL, [po(rot(-phi, X, (0, *OA)), PUL)]),
  ('klapka_B_v6_v_sestave', OCEL, [po(rot(qb, X, (0, *OB)), PUL)]),
  ('tahlo_mezi_klapkami_15_1mm', KOV, [po(rot(uhel(sp_a, sp_b) - 90, X), v_ose(31, sp_a), PUL)]),
  ('pripojeni_k_motoru_1', KOV, [PUL]), ('pripojeni_k_motoru_2', KOV, [PUL]), ('servo_klapek', KOUP, [PUL]),
  ('servo_paka_v3_12mm', POHYB, [po(rot(uhel_paky - 180, X, (0, -97, 29)), pos(0, SERVO[0] + 97, SERVO[1] - 29), PUL)]),
  ('servo_tahlo_v3_11_8mm', KOV, [po(rot(uhel(paka, tah) - 180, X), v_ose(0, paka), PUL)]),
  ('servo_vlozka_na_sroub', KOV, [po(pos(0, paka[0] + 109, paka[1] - 29), PUL)]),
  (('lozisko_klapek_3x6x2_5', L3x6), KOUP, [po(v_ose(x, o), PUL) for o in (OA, OB) for x in (25.9, -28.4)]
      + [po(v_ose(31, p), PUL) for p in (sp_a, sp_b)] + [po(v_ose(-24.6, tah), PUL)])]

# (díl, barva, [polohy]); díl je jméno souboru bez .step, nebo (jméno, funkce) u jednoduchých ložisek
S = {
 '01_spicka': [
  ('horni_spicka_v4', ODHOZ, [I]), ('horni_spicka_dvirka_v4', ODHOZ, [I]), ('dolni_spicka_v4', TISK, [I]),
  ('odjisteni_paka_v2', POHYB, [I]), ('01_spicka/nakoupene/odjisteni_servo', KOUP, [I]), ('odjisteni_servo_packa_v3', POHYB, [I])],
 '02_klapky': klapky_dily(0),
 '03_tvc_a_motor_pristani': [
  ('tvc_ram_osy_Y_v3', TISK, [I]), ('tvc_drzak_motoru_v3', POHYB, [I]),
  ('motor_pristani_trubka', TISK, [PUL]), ('motor_pristani_zatka', OCEL, [PUL]), ('motor_pristani_tryska', OCEL, [PUL]),
  ('servo_X', KOUP, [SX]), ('servo_X_paka_v5', POHYB, [SX]), ('servo_X_tahlo_v2', POHYB, [I]),
  ('servo_Y', KOUP, [I]), ('servo_Y_paka_v2', POHYB, [I]), ('servo_Y_tahlo_v2', POHYB, [I]),
  ('krytka_tahla_M3_v2', TISK, [pos(-5, 95, 31.3), pos(9, 95, 31.3), po(rot(90, (0, 1, 0)), pos(36.4, -26, 0)), po(rot(90, (0, 1, 0)), pos(23.1, -26, 34.9))]),
  ('cep_X', KOV, [I, PUL]), ('cep_Y', KOV, [I, PUL]), ('drzak_loziska_X', TISK, [I, PUL]), ('drzak_loziska_Y', TISK, [I, PUL]),
  ('lozisko_X', KOUP, [I, PUL]), ('lozisko_Y1', KOUP, [I]), ('lozisko_Y2', KOUP, [I])],
 '04_trup_P1': [('trup_P1_v6', TISK, [I])],
 '05_nohy': [
  ('pouzdro_pruziny_v6', TISK, CTYRI), ('pist_v7', TISK, [po(PIST, t) for t in CTYRI]), ('tyc_hlavni_karbon', KARBON, [po(PIST, t) for t in CTYRI]),
  (('pruzina_volna_71mm', pruzina), OCEL, CTYRI), ('tlumic_pruziny', KOUP, CTYRI),
  ('patka_v2', TISK, [po(DP, t) for t in CTYRI]),
  ('drzak_vzpery_A_v5', TISK, [po(DA, t) for t in CTYRI]), ('tyc_vzpera_B_karbon', KARBON, [po(DA, t) for t in CTYRI]),
  ('drzak_vzpery_B_v5', TISK, [po(DB, t) for t in CTYRI]), ('tyc_vzpera_A_karbon', KARBON, [po(DB, t) for t in CTYRI]),
  ('drzak_lidaru_na_tyc', TISK, [LID]), ('lidar_tf_luna', KOUP, [LID]),
  ('05_nohy/nakoupene/odjisteni_servo', KOUP, [I]), ('odjisteni_pin*', POHYB, [I]), ('odjisteni_tocitko*', POHYB, [I]),
  (('lozisko_odjisteni_3x6x2_5', L3x6), KOUP, [po(rot(90, (0, 0, 1)), pos(25.01, 338.65, -4.95))])],
 '06_trup_P2_ariadna': [
  ('trup_P2_v6', TISK, [I]), ('dvirka_ariadna_v5', ODHOZ, [I]), ('dvirka_usb_c_1', TISK, [I]), ('dvirka_usb_c_2', TISK, [I]),
  ('dvirka_micro_usb', TISK, [I]), ('rbf_kryt', TISK, [I]), ('rbf_pin', ODHOZ, [I]), ('ariadna_deska', DESKA, [I]),
  ('ariadna_konektor', KOUP, [pos(0, y, 0) for y in [round((k - 3) * 5.08, 2) for k in range(10)]]), ('baterka_2S_900mAh', POHYB, [I])],
 '07_trup_P3_uwb': [('trup_P3_v5', TISK, [I]), ('uwb_deska', DESKA, [I])],
 '08_trup_P4_a_motor_start': [('trup_P4_v9', TISK, [I]), ('motor_start_trubka', TISK, [I]), ('motor_start_zatka', OCEL, [I]), ('motor_start_tryska', OCEL, [I])],
 '09_kridelka_a_aerokryt': [
  ('trup_kridelek_v11', TISK, [I]), ('aerokryt_v*', TISK, [I]), ('kridelko_v2', ODHOZ, CTYRI),
  ('kridelko_v2_rozperka_vnejsi_3_15mm', TISK, CTYRI), ('kridelko_v2_rozperka_vnitrni_2_6mm', TISK, CTYRI),
  (('lozisko_kridelka_10x22x6', L10x22), KOUP, CTYRI), ('servo_kridelka', KOUP, [po(FIN, t) for t in CTYRI]),
  ('paka_na_kridelku', POHYB, [po(FIN_P, t) for t in CTYRI]), ('servo_paka_v2', POHYB, [po(FIN_P, t) for t in CTYRI]),
  ('tahlo_kridelka', POHYB, [po(FIN_P, t) for t in CTYRI])],
}

ODHOZENE = ('horni_spicka', 'odjisteni_paka', 'rbf_pin')   # před přistáním odletí horní špička, dvířka a páka; pojistka RBF se vytáhne už před startem
NA_VZPERE = ('pouzdro_pruziny', 'pist', 'tyc_hlavni', 'pruzina', 'tlumic')
NA_NOZE = ('patka', 'drzak_vzpery', 'tyc_vzpera', 'drzak_lidaru', 'lidar')
def pristani(s):
    """Sestava v poloze pro přistání. Poloha dílu nohy je (něco) a pak otočení na k-tou nohu, vyklopení patří mezi ně."""
    v = {k: [x for x in d if not str(x[0]).startswith(ODHOZENE)] for k, d in s.items()}
    def vyklop(x):
        n, barva, p = x; j = n[0] if isinstance(n, tuple) else n
        t = VZPERA_DOLU if j.startswith(NA_VZPERE) else NOHA_DOLU if j.startswith(NA_NOZE) else None
        if not t: return x
        o = [Ry(90)] if 'lidar' in j else CTYRI
        return n, barva, [po(q, k.Inverted(), t, k) for q, k in zip(p, o)]
    v['05_nohy'] = [vyklop(x) for x in v['05_nohy']]
    v['02_klapky'] = klapky_dily(17)
    return v

def najdi(koren, cast, n, nove=None):
    """Cesta ke STEPu: nejdřív novější díly, pak platné složky části."""
    if '/' in n: return f'{koren}/{n}.step'
    for d in ([nove] if nove else []) + [f'{koren}/{cast}/{s}' for s in ('k_vyrobe', 'nakoupene', 'dalsi_kusy')]:
        r = sorted(glob.glob(f'{d}/{n}.step'))
        if len(r) > 1: sys.exit(f'nejasné: {r}')
        if r: return r[0]
    sys.exit(f'chybí {cast}/{n}')

def nacti(f):
    r = STEPControl_Reader()
    if r.ReadFile(f) != IFSelect_RetDone: sys.exit('nejde načíst ' + f)
    r.TransferRoots(); return r.OneShape()

def tvary(koren, nove=None, s=S):
    """Všechny díly: (část, jméno, barva, tvar, polohy)."""
    for cast, dily in s.items():
        for n, barva, polohy in dily:
            if isinstance(n, tuple): yield cast, n[0], barva, n[1](), polohy; continue
            f = najdi(koren, cast, n, nove)
            yield cast, os.path.basename(f)[:-5] + (('_spicky' if cast.startswith('01') else '_nohou') if '/' in n else ''), barva, nacti(f), polohy

def stl(koren, slozka, nove=None):
    """STL každého dílu a sestava.json s polohami na rampě a při přistání (matice 3 × 4)."""
    os.makedirs(slozka, exist_ok=True); w = StlAPI_Writer(); w.ASCIIMode = False; d = []; v = pristani(S)
    mat = lambda t: [[t.Value(i, j) for j in range(1, 5)] for i in range(1, 4)]
    kde = {(k, str(x[0])): x[2] for k, y in v.items() for x in y}
    klice = [(k, str(x[0])) for k, y in S.items() for x in y]
    for kl, (cast, n, _, sh, p) in zip(klice, tvary(koren, nove)):
        BRepMesh_IncrementalMesh(sh, .05, False, .25, True); w.Write(sh, f'{slozka}/{n}.stl')
        d.append(dict(cast=cast, dil=n, rampa=[mat(t) for t in p], pristani=[mat(t) for t in kde.get(kl, [])]))
    json.dump(d, open(f'{slozka}/sestava.json', 'w')); print(f'{slozka}: {len(d)} různých dílů')

def main(koren, vystup, nove=None, s=S):
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    st, ct = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    jm = lambda l, n: TDataStd_Name.Set_s(l, TCollection_ExtendedString(n))
    koren_l = st.NewShape(); jm(koren_l, 'Daidalos_V2'); kusu = 0
    pody = {}
    for cast, nazev, barva, sh, polohy in tvary(koren, nove, s):
        if cast not in pody: pody[cast] = st.NewShape(); jm(pody[cast], cast)
        l = st.AddShape(sh, False); jm(l, nazev)
        q = Quantity_Color(*[int(barva[i:i + 2], 16) / 255 for i in (1, 3, 5)], Quantity_TOC_sRGB)
        ct.SetColor(l, q, XCAFDoc_ColorType.XCAFDoc_ColorGen); ct.SetColor(l, q, XCAFDoc_ColorType.XCAFDoc_ColorSurf)
        for k, t in enumerate(polohy, 1):
            jm(st.AddComponent(pody[cast], l, TopLoc_Location(t)), nazev if len(polohy) == 1 else f'{nazev}_{k}'); kusu += 1
    for cast, pod in pody.items(): jm(st.AddComponent(koren_l, pod, TopLoc_Location()), cast)
    st.UpdateAssemblies()
    Interface_Static.SetIVal_s('write.surfacecurve.mode', 0)          # bez křivek v parametrech ploch, soubor je menší
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS')
    w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True)
    if not w.Transfer(doc, STEPControl_AsIs) or w.Write(vystup) != IFSelect_RetDone: sys.exit('zápis selhal')
    print(f'{vystup}: {kusu} dílů, {os.path.getsize(vystup) / 1e6:.0f} MB')

if __name__ == '__main__':
    a = [x for x in sys.argv[1:] if not x.startswith('--')]
    if '--stl' in sys.argv: stl(*a)
    else: main(*a, **(dict(s=pristani(S)) if '--pristani' in sys.argv else {}))

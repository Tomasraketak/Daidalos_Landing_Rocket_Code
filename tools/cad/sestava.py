#!/usr/bin/env python3
"""Složí platné díly z CAD/Daidalos_V2 do jednoho STEPu celé rakety (pro Fusion 360).

    pip install "cadquery-ocp<8"
    python3 tools/cad/sestava.py CAD/Daidalos_V2 Daidalos_V2_sestava.step [složka s novějšími díly]

Každý díl je samostatná pojmenovaná komponenta, díly jsou v podsestavách podle částí rakety a
stejné kusy (nohy, křidélka) sdílejí jeden model. Soubor ze složky s novějšími díly má přednost.

Poloha: na rampě, nohy složené, klapky zavřené, TVC a křidélka v nule. Osa rakety je Y, hrot v záporném Y.
Proti původnímu STEPu z Fusionu je opravené:
- přistávací motor s klapkami je otočený o 180° kolem osy rakety
- servo X s pákou je narovnané o 5°
- osa křidélek je na y = 807 (trup_kridelek_v11), servo, páky a táhla jsou posunuté s ní
- čtvrté servo a ložisko křidélka, druhý čep X, pružiny a tlumiče všech nohou
- oka držáků vzpěr leží na čepech v P1 (v CADu byla o 1,2 až 1,6 mm vedle)
Šrouby, matice, kabely a palivo v sestavě nejsou, ani podlozka_bocnice (v CADu leží mimo své místo).
"""
import glob, math, os, sys
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCylinder
from OCP.gp import gp_Ax1, gp_Ax2, gp_Dir, gp_Pnt, gp_Trsf, gp_Vec
from OCP.IFSelect import IFSelect_RetDone
from OCP.Interface import Interface_Static
from OCP.Quantity import Quantity_Color, Quantity_TOC_sRGB
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs, STEPControl_Reader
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

# Klapky: osy ramen v rovině (y, z), klapka A otevřená o PHI (0 = zavřeno). B a servo se dopočítají z délky táhel.
PHI = 0.0
OA, OB, SERVO = (-104., 7.), (-104., -7.), (-96.13, 29.15)
CEP_A, CEP_B, CEP_T = (-109.60, 1.87), (-95.99, -4.47), (-114.48, 14.29)     # díry spojky v A a B, čep táhla od serva
L_SPOJKA, L_TAHLO, R_PAKA = 15.09, 11.8, 12.0
def otoc(p, o, deg):
    a = math.radians(deg); y, z = p[0] - o[0], p[1] - o[1]
    return o[0] + y * math.cos(a) - z * math.sin(a), o[1] + y * math.sin(a) + z * math.cos(a)
def uhel(a, b): return math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))
def klapky():
    a = otoc(CEP_A, OA, -PHI)
    f = lambda q: math.dist(otoc(CEP_B, OB, q), a) - L_SPOJKA
    lo, hi = PHI - 3, PHI + 3
    assert f(lo) * f(hi) < 0
    for _ in range(60):
        m = (lo + hi) / 2
        if f(lo) * f(m) <= 0: hi = m
        else: lo = m
    b, t = otoc(CEP_B, OB, lo), otoc(CEP_T, OA, -PHI)
    d = math.dist(SERVO, t)
    s = uhel(SERVO, t) - math.degrees(math.acos((R_PAKA ** 2 + d * d - L_TAHLO ** 2) / (2 * R_PAKA * d)))
    p = SERVO[0] + R_PAKA * math.cos(math.radians(s)), SERVO[1] + R_PAKA * math.sin(math.radians(s))
    return lo, a, b, t, p, s
QB, SP_A, SP_B, TAH, PAKA, UHEL_PAKY = klapky()
X = (1, 0, 0)

# Noha: oka držáků na čepy v P1; posun radiálně a podél osy pro nohu ve směru +X+Z (viz kolize_nohou/zaklad.py)
c = math.sqrt(.5)
rad = lambda r, y: pos(r * c, y, r * c)
DA, DB = rad(.83, -.92), rad(1.28, -1.0)
DP = rad(1.055, -.96)
D_LIDAR = po(DB, Ry(90))                       # lidar je na tyči druhé nohy
LID = po(Ry(-90), D_LIDAR)

FIN = pos(0, -35.5, 0)                         # osa křidélek z y 842,5 na 807
FIN_P = pos(0, -35.59, 0)                      # páka na křidélku má v CADu osu na 842,59
SX = rot(-5, X)

def lozisko(ri, ro, p, d, h):
    a = gp_Ax2(gp_Pnt(*p), gp_Dir(*d))
    return BRepAlgoAPI_Cut(BRepPrimAPI_MakeCylinder(a, ro, h).Shape(), BRepPrimAPI_MakeCylinder(a, ri, h).Shape()).Shape()
L3x6 = lambda: lozisko(1.5, 3, (0, 0, 0), X, 2.5)
L10x22 = lambda: lozisko(5, 11, (42.3, 807, 0), X, 6)
v_ose = lambda x, yz: pos(x, *yz)

TISK, KOV, KARBON, KOUP, DESKA, OCEL = '#d9dce1', '#b9a36b', '#2b2d31', '#5b6270', '#2f7d4f', '#8d949e'
ODHOZ, POHYB = '#e8873a', '#4f86c6'

# (díl, barva, [polohy]); díl je jméno souboru bez .step, nebo (jméno, funkce) u jednoduchých ložisek
S = {
 '01_spicka': [
  ('horni_spicka_v3', ODHOZ, [I]), ('horni_spicka_dvirka_v3', ODHOZ, [I]), ('dolni_spicka_v2_drazky25', TISK, [I]),
  ('odjisteni_paka_v2', POHYB, [I]), ('01_spicka/nakoupene/odjisteni_servo', KOUP, [I]), ('odjisteni_servo_packa_v2', POHYB, [I])],
 '02_klapky': [
  ('klapka_A_v6_v_sestave', OCEL, [po(rot(-PHI, X, (0, *OA)), PUL)]),
  ('klapka_B_v6_v_sestave', OCEL, [po(rot(QB, X, (0, *OB)), PUL)]),
  ('tahlo_mezi_klapkami_15_1mm', KOV, [po(rot(uhel(SP_A, SP_B) - 90, X), v_ose(31, SP_A), PUL)]),
  ('pripojeni_k_motoru_1', KOV, [PUL]), ('pripojeni_k_motoru_2', KOV, [PUL]), ('servo_klapek', KOUP, [PUL]),
  ('servo_paka_v3_12mm', POHYB, [po(rot(UHEL_PAKY - 180, X, (0, -97, 29)), pos(0, SERVO[0] + 97, SERVO[1] - 29), PUL)]),
  ('servo_tahlo_v3_11_8mm', KOV, [po(rot(uhel(PAKA, TAH) - 180, X), v_ose(0, PAKA), PUL)]),
  ('servo_vlozka_na_sroub', KOV, [po(pos(0, PAKA[0] + 109, PAKA[1] - 29), PUL)]),
  (('lozisko_klapek_3x6x2_5', L3x6), KOUP, [po(v_ose(x, o), PUL) for o in (OA, OB) for x in (25.9, -28.4)]
      + [po(v_ose(31, p), PUL) for p in (SP_A, SP_B)] + [po(v_ose(-24.6, TAH), PUL)])],
 '03_tvc_a_motor_pristani': [
  ('tvc_ram_osy_Y_v3', TISK, [I]), ('tvc_drzak_motoru_v2', POHYB, [I]),
  ('motor_pristani_trubka', TISK, [PUL]), ('motor_pristani_zatka', OCEL, [PUL]), ('motor_pristani_tryska', OCEL, [PUL]),
  ('servo_X', KOUP, [SX]), ('servo_X_paka_v4', POHYB, [SX]), ('servo_X_tahlo', POHYB, [I]),
  ('servo_Y', KOUP, [I]), ('servo_Y_paka_v2', POHYB, [I]), ('servo_Y_tahlo_v2', POHYB, [I]),
  ('krytka_tahla_M3_v2', TISK, [pos(0, 95, 32.3), pos(14, 95, 32.3), po(rot(90, (0, 1, 0)), pos(36.4, -26, 0)), po(rot(90, (0, 1, 0)), pos(23.1, -26, 34.9))]),
  ('cep_X', KOV, [I, PUL]), ('cep_Y', KOV, [I, PUL]), ('drzak_loziska_X', TISK, [I, PUL]), ('drzak_loziska_Y', TISK, [I, PUL]),
  ('lozisko_X', KOUP, [I, PUL]), ('lozisko_Y1', KOUP, [I]), ('lozisko_Y2', KOUP, [I])],
 '04_trup_P1': [('trup_P1_v6', TISK, [I])],
 '05_nohy': [
  ('pouzdro_pruziny_v3', TISK, CTYRI), ('pist_v5', TISK, CTYRI), ('tyc_hlavni_karbon', KARBON, CTYRI),
  ('pruzina_stlacena', OCEL, CTYRI), ('tlumic_pruziny', KOUP, CTYRI),
  ('patka_v2', TISK, [po(DP, t) for t in CTYRI]),
  ('drzak_vzpery_A_v5', TISK, [po(DA, t) for t in CTYRI]), ('tyc_vzpera_B_karbon', KARBON, [po(DA, t) for t in CTYRI]),
  ('drzak_vzpery_B_v5', TISK, [po(DB, t) for t in CTYRI]), ('tyc_vzpera_A_karbon', KARBON, [po(DB, t) for t in CTYRI]),
  ('drzak_lidaru_na_tyc', TISK, [LID]), ('lidar_tf_luna', KOUP, [LID]),
  ('05_nohy/nakoupene/odjisteni_servo', KOUP, [I]), ('odjisteni_pin*', POHYB, [I]), ('odjisteni_tocitko*', POHYB, [I]),
  (('lozisko_odjisteni_3x6x2_5', L3x6), KOUP, [po(rot(90, (0, 0, 1)), pos(25.01, 338.65, -4.95))])],
 '06_trup_P2_ariadna': [
  ('trup_P2_v5', TISK, [I]), ('dvirka_ariadna_v3', ODHOZ, [I]), ('dvirka_usb_c_1', TISK, [I]), ('dvirka_usb_c_2', TISK, [I]),
  ('dvirka_micro_usb', TISK, [I]), ('rbf_kryt', TISK, [I]), ('rbf_pin', ODHOZ, [I]), ('ariadna_deska', DESKA, [I]),
  ('ariadna_konektor', KOUP, [pos(0, y, 0) for y in [round((k - 3) * 5.08, 2) for k in range(10)]]), ('baterka_2S_900mAh', POHYB, [I])],
 '07_trup_P3_uwb': [('trup_P3_v4', TISK, [I]), ('uwb_deska', DESKA, [I])],
 '08_trup_P4_a_motor_start': [('trup_P4_v5', TISK, [I]), ('motor_start_trubka', TISK, [I]), ('motor_start_zatka', OCEL, [I]), ('motor_start_tryska', OCEL, [I])],
 '09_kridelka_a_aerokryt': [
  ('trup_kridelek_v11', TISK, [I]), ('aerokryt_v*', TISK, [I]), ('kridelko_v2', ODHOZ, CTYRI),
  ('kridelko_v2_rozperka_vnejsi_3_15mm', TISK, CTYRI), ('kridelko_v2_rozperka_vnitrni_2_6mm', TISK, CTYRI),
  (('lozisko_kridelka_10x22x6', L10x22), KOUP, CTYRI), ('servo_kridelka', KOUP, [po(FIN, t) for t in CTYRI]),
  ('paka_na_kridelku', POHYB, [po(FIN_P, t) for t in CTYRI]), ('servo_paka_v2', POHYB, [po(FIN_P, t) for t in CTYRI]),
  ('tahlo_kridelka', POHYB, [po(FIN_P, t) for t in CTYRI])],
}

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

def main(koren, vystup, nove=None):
    doc = TDocStd_Document(TCollection_ExtendedString('MDTV-XCAF'))
    st, ct = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main()), XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    jm = lambda l, n: TDataStd_Name.Set_s(l, TCollection_ExtendedString(n))
    koren_l = st.NewShape(); jm(koren_l, 'Daidalos_V2'); kusu = 0
    for cast, dily in S.items():
        pod = st.NewShape(); jm(pod, cast)
        for n, barva, polohy in dily:
            if isinstance(n, tuple): nazev, sh = n[0], n[1]()
            else:
                f = najdi(koren, cast, n, nove); nazev, sh = os.path.basename(f)[:-5], nacti(f)
                if '/' in n: nazev += '_spicky' if cast.startswith('01') else '_nohou'
            l = st.AddShape(sh, False); jm(l, nazev)
            q = Quantity_Color(*[int(barva[i:i + 2], 16) / 255 for i in (1, 3, 5)], Quantity_TOC_sRGB)
            ct.SetColor(l, q, XCAFDoc_ColorType.XCAFDoc_ColorGen); ct.SetColor(l, q, XCAFDoc_ColorType.XCAFDoc_ColorSurf)
            for k, t in enumerate(polohy, 1):
                jm(st.AddComponent(pod, l, TopLoc_Location(t)), nazev if len(polohy) == 1 else f'{nazev}_{k}'); kusu += 1
        jm(st.AddComponent(koren_l, pod, TopLoc_Location()), cast)
    st.UpdateAssemblies()
    Interface_Static.SetIVal_s('write.surfacecurve.mode', 0)          # bez křivek v parametrech ploch, soubor je menší
    Interface_Static.SetCVal_s('write.step.schema', 'AP214IS')
    w = STEPCAFControl_Writer(); w.SetNameMode(True); w.SetColorMode(True)
    if not w.Transfer(doc, STEPControl_AsIs) or w.Write(vystup) != IFSelect_RetDone: sys.exit('zápis selhal')
    print(f'{vystup}: {kusu} dílů, {os.path.getsize(vystup) / 1e6:.0f} MB')

if __name__ == '__main__':
    main(*sys.argv[1:])

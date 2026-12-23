# Doporučené CFD simulace pro Daidalos

Co spočítat, v jakém pořadí, a kam výsledek zapsat, aby ho použila simulace i raketa.

**Co dnes z CFD máme:** jedno samotné křidélko, 20 a 40 m/s, úhly 0 / 3 / 7 / 10° (tabulka
`FIN_CFD_*` v `LandSim_Light/tvc_sim.py`). **Všechno ostatní je odhad:** pád vztlaku křidélka při
22°, trup (Cd 0,35, sklon normálové síly 2,0 /rad, působiště 0,60 m od těžiště směrem ke špičce),
účinek aerobrzdy, interference trupu s křidélky, tlumení a celé chování bokem k proudu.

## Přehled a pořadí

| pořadí | co | případů | proč | dopad |
|---|---|---|---|---|
| **1** | [Celá raketa 0–180°](#1-celá-raketa-od-0-do-180) | ~14 | obrat v apogeu a pád | největší neznámá letu |
| **2** | [Křidélko 12–90°](#2-křidélko-za-hranicí-10) | ~8 | pád vztlaku, brzda, obrat | dnes extrapolace |
| **3** | [Pět letových konfigurací](#3-pět-letových-konfigurací-cp-a-cd) | ~15 | CP a Cd po odhození krytu a vyklopení nohou | dnes jedna sada čísel |
| **4** | [Klapka v paprsku motoru](#4-klapka-v-paprsku-motoru) | ~5 | tah a **boční síla** přivřené klapky | měkkost dosednutí |
| 5 | [Aerobrzda na celé raketě](#5-aerobrzda-a-křidélka-na-trupu) | ~6 | odpor v pádu, zbytkový roll | výška zážehu |
| 6 | [Paprsek proti proudu](#6-paprsek-motoru-proti-proudu) | ~4 | křidélka a odpor při hoření | poslední 2 s |
| 7 | [Vliv země](#7-vliv-země) | ~4 | sání pod raketou, ohřev nohou | poslední metr |
| 8 | [Tlumení](#8-tlumení-klopení-a-rotace) | ~3 | rychlost obratu | malý |

Když budeš dělat jen něco, udělej **1, 2 a 3**. Klapku (4) raději **změř na statickém zážehu**
dvousložkovou vahou; CFD jí dá jen první odhad.

## Společná pravidla

* **Souřadnice a momenty:** momenty počítej ke **špičce**, ne k těžišti (těžiště se za letu
  posouvá). Osa x od špičky k ocasu. Ke každému běhu zapiš použitou vztažnou plochu a délku.
  V projektu je plocha **trupu** A = 0,00866 m² (průměr 105 mm), u křidélka jeho půdorys 0,0064 m².
* **Úhel náběhu α:** 0° = vzduch přichází **na špičku**, 180° = vzduch přichází na ocas.
* **Rychlosti:** 10, 20 a 40 m/s. Reynoldsovo číslo na průměr je 0,7–2,8 × 10⁵, tedy právě tam, kde
  se u válce bokem k proudu mění odtržení. Proto **každý případ nad 30° spočítej při dvou
  rychlostech**; když se koeficient liší o víc než 15 %, je to skutečný jev, ne chyba.
* **Model:** do ~15° stacionární RANS, k-ω SST s přechodem (γ-Reθ). Nad ~20° **nestacionární**
  (URANS, lépe DES); výsledek = průměr z aspoň 10 period odtrhávání, zapiš i rozkmit.
* **Síť:** y⁺ ≈ 1, aspoň 15 vrstev v mezní vrstvě, oblast 20 délek. U jednoho případu udělej tři
  hustoty; rozdíl mezi dvěma nejjemnějšími má být < 3 %.
* **Kontrola:** nejdřív zopakuj křidélko při 7° a 20 m/s. Máme CL = 0,222 a CD = 0,072. Když to
  nevyjde do 5 %, nemá smysl pokračovat.

## 1. Celá raketa od 0 do 180°

Konfigurace **po vyhoření startovacího motoru**, kryt špičky nasazený, nohy složené, křidélka na 0°.

* α = 0, 5, 10, 15, 25, 40, 60, **90**, 120, 140, 155, 165, 172, 180°
* rychlost 20 m/s; při 40, 90 a 140° navíc 10 a 40 m/s
* natočení kolem osy: křidélka „+“; při 40, 90 a 140° i „×“ (o 45°)

**Výstup:** osová síla CA, normálová síla CN, klopivý moment ke špičce Cm a z nich
**působiště x_CP = −Cm · d / CN**. Odděleně trup, každé křidélko a zbytek.

**Na co odpovídá:**
* Při jakém úhlu je klopivý moment kolem těžiště nulový. Tam se raketa může „zaseknout“ bokem.
* Jaký moment ji v apogeu otáčí. Model obratu to dnes odhaduje jako rovnou desku a válec.
* Jestli je při pádu špičkou dolů (α blízko 0°) stabilní bez řízení.

Těsně kolem apogea (pod ~8 m/s) je proud tak slabý, že o obratu rozhoduje rychlost otáčení získaná
**před** apogeem. Přesnost tam nehoň; nejdůležitější je 10–25 m/s.

## 2. Křidélko za hranicí 10°

Totéž křidélko a totéž nastavení jako dosud, jen dál:

* α = **12, 15, 18, 22**, 30, 45, 60, 90°; rychlost 20 m/s, u 15 a 22° i 40 m/s
* **výstup:** CL, CD a moment kolem **osy serva** (potřebný moment serva)

15° je aerobrzda, 18–22° určí, kde vztlak spadne. Zákon řízení dnes nikdy nepřekročí 20,5°
(22° − 1,5° rezerva). Jestli křidélko padá už při 14–16°, je mez `DG_FIN_STALL_DEG` = 22° nastavená **nebezpečně**
vysoko: sniž ji v LandSim (`FIN_ALPHA_STALL`) a přegeneruj tabulky rakety.

## 3. Pět letových konfigurací: CP a Cd

Tady se kříží **aerodynamika** (CP, Cd – z CFD) a **hmotnost** (CG, momenty – z váhy a CADu).

| # | fáze | co se mění v CFD | α | co změřit na váze |
|---|---|---|---|---|
| A | rampa a stoupání | kryt nasazen, nohy složené, motor startu v ocasu | 0, 5, 10° | hmotnost, CG, plný startovací motor |
| B | po vyhoření startovacího motoru | totéž jako A | (z části 1) | hmotnost, CG |
| C | po odhození krytu špičky | **otevřená špička s tryskou a klapkou** | 0, 5, 10° | bez krytu |
| D | nohy vyklopené | C + nohy ven | 0, 5, 10° | bez krytu, nohy ven |
| E | přistávací motor vyhořelý | jako D | – | bez krytu, nohy ven, prázdný motor |

Rychlosti 20 a 40 m/s pro C a D. **Výstup:** Cd, sklon CN, x_CP; u D i s větrem ze strany mezi nohama
a proti noze (0° a 45°).

Nejdůležitější je **C a D**: kryt odchází 0,6 s před zážehem a nohy 1,7 s před dosednutím. Obojí
mění odpor i CP přesně ve chvíli, kdy se počítá přistání, a dnes to nikde zahrnuto není.

## 4. Klapka v paprsku motoru

Stlačitelný proud, horký plyn, klapka na 10, 25, 50, 75 a 100 % tahu, plný tlak v komoře.

* **výstup:** osový tah, **boční síla** a její působiště, moment na hřídeli klapky, teplota povrchu
* **otázka:** o kolik stupňů přivřená klapka vychýlí tah. Simulace počítá s chybou osy tahu
  0,25°. Když klapka přidá 2°, je to víc než celý rozpočet TVC při nízkém tahu, a patří to do modelu.

## 5. Aerobrzda a křidélka na trupu

Celá raketa (konfigurace B), α = 0 a 5°, 20 a 40 m/s:

* křidélka +15 / −15 / +15 / −15° (brzda): celkový **Cd** (odhad 0,80) a **zbytkový moment roll** (má být 0)
* dvě protilehlá křidélka na 7° (řízení): síla na křidélkách **i na trupu**. Poměr k samotnému křidélku
  je interference; dnes se bere 1,43.

## 6. Paprsek motoru proti proudu

Raketa padá špičkou dolů a motor ve špičce fouká **proti** letu. Paprsek před sebou vytlačí vzduch.

* 40 m/s s tahem 120 N, 20 m/s se 60 N, 10 m/s s 25 N a jeden případ bez tahu pro srovnání
* **výstup:** odpor trupu a tlak v místě křidélek

U podobných konfigurací odpor při brzdění tahem klesá, často téměř k nule, a křidélka jsou v úplavu.
Plánovač klapky přitom s odporem při hoření počítá (Cd 0,49). Bez něj bude raketa dosedat rychleji.

## 7. Vliv země

Konfigurace D nad deskou, výška trysky 1,0 / 0,5 / 0,3 m a skutečná výška na nohách, tah 30 N.

* **výstup:** svislá síla (sání pod dnem snižuje tah), teplota a tlak na nohách a dně
* klapka se při dosednutí zavře na minimum; ověř i **zavřenou klapku na zemi** – kam jde horký plyn,
  který klapka vychýlí do stran, a jestli nemíří na nohy, kabely nebo lidar.

## 8. Tlumení klopení a rotace

Vynucené kývání ±5° při 2 Hz a ustálená rotace 180 °/s, 20 m/s, α = 0 a 90°. Výstup: Cmq a Clp.

## Kam výsledky zapsat

| číslo | kde |
|---|---|
| CL, CD křidélka | `LandSim_Light/tvc_sim.py`: `FIN_CFD_AOA`, `FIN_CFD_FX/FZ/D`, pád vztlaku `FIN_ALPHA_STALL` |
| Cd, sklon CN a CP trupu | tamtéž `CD_AXIAL`, `C_N_ALPHA`, `L_CP` (vzdálenost CP – těžiště, záporná = ke špičce) |
| aerodynamika 0–180° | `test/flight_sim.cpp`, síly na trup a křidélka |
| hmotnost, CG, CP a moment pěti fází | `test/flight_sim.cpp`, tabulka `STAGES` |

Pak `python3 tools/update_motor.py` (bez `--curve` jen přegeneruje tabulky rakety), `cd test && make check`
a `./flight_sim mc 400 1 wind=3`.

## Co raději změřit než počítat

* **CG a hmotnost všech pěti fází:** posuvná hrana a váha, půl hodiny (`CALIBRATION_MANUAL.md` 8.3).
* **Tah a boční síla s klapkou:** statický zážeh.
* **Obrat:** let bez přistávacího motoru, s padákem a záznamem. Ověří část 1 naráz.

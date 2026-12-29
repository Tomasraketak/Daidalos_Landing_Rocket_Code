# Daidalos / Ariadna V2 — uživatelský manuál

Tento manuál je pro člověka, který **nemá kód nastudovaný** a potřebuje:

* pochopit, co která část rakety a softwaru dělá a proč,
* zkontrolovat, že to dělá správně,
* raketu připravit, ovládat a po letu vyhodnotit.

Kde je potřeba jít do hloubky, odkazuje manuál přímo na soubor a funkci. Čísla v textu jsou
výchozí hodnoty; skoro všechna se dají změnit v diagnostickém GUI (kapitola 9) bez
přeprogramování.

> 📏 **Kalibrace** — jak získat každou kalibrační hodnotu (serva, senzory, lidar, UWB,
> hmotnost, setrvačnost, Cd, aerobrzda, motor, data z letu): [`CALIBRATION_MANUAL.md`](CALIBRATION_MANUAL.md).

> ✅ **Co zbývá** (software, testy na hardwaru, kalibrace): [`TODO.md`](TODO.md).

> ⚠️ **Software je nelétaný.** Je ověřený v simulaci a na stole proti simulaci, ne v letu.
> Kapitola 12 (předletové testy) není doporučení, je to podmínka.

---

## Obsah

1. [Co Daidalos dělá — let v jednom odstavci](#1-co-daidalos-dělá)
2. [Hardware: desky, piny, kanály](#2-hardware)
3. [Časová osa letu a události](#3-časová-osa-letu)
4. [Kde raketa je: odhad polohy a orientace](#4-odhad-polohy-a-orientace)
5. [Navedení a řízení (algoritmus z LandSim_Light)](#5-navedení-a-řízení)
6. [Křidélka a jejich adaptace za letu](#6-křidélka)
7. [Sekvence událostí: aerokryt, roznět, záložní roznět, nohy](#7-sekvence-událostí)
8. [Bezpečnost: zastrčení, pojistky, co se stane když…](#8-bezpečnost)
9. [Diagnostická konzole (USB)](#9-diagnostická-konzole)
10. [Pozemní stanice a vizualizace (LoRa)](#10-pozemní-stanice-a-vizualizace)
11. [Parametry — kompletní seznam](#11-parametry)
12. [Předletové testy a postup na rampě](#12-předletové-testy)
13. [Sestavení, nahrání, testy na počítači](#13-sestavení-a-testy)
14. [Co je a co není ověřeno](#14-co-je-ověřeno)
15. [Řešení problémů](#15-řešení-problémů)
16. [Audit výpočetní vytíženosti a časování (všechny 3 MCU)](#16-audit-výpočetní-vytíženosti)
17. [Vibrační analýza za letu (0,5–500 Hz)](#17-vibrační-analýza-za-letu)
18. [Kinematika TVC a klapky kamerou (ACTID)](#18-kinematika-tvc-a-klapky-kamerou-actid)
19. [Předváděčka pohybu pro natáčení (SHOW)](#19-předváděčka-pohybu-pro-natáčení-show-fw-345)
20. [Varování na zkrat](#20-varování-na-zkrat-fw-345)

---

## 1. Co Daidalos dělá

Raketa vzlétne na hlavním motoru, ve vrcholu dráhy (apogeu) se díky křidélkům otočí špičkou
dolů a padá. Pod špičkou je **přistávací motor** (tuhé palivo, nejde vypnout ani
přiškrtit — jen **odklonit část tahu klapkou**, „clamp“). Software v apogeu podle výšky a
driftu vybere **výšku zážehu**, během pádu drží raketu křidélky svisle a brzdí jimi.
**0,6 s před zážehem** odjistí aerokryt, v pravou chvíli zapálí roznět (PYRO1), a když do
150 ms necítí nárůst zrychlení, zapálí záložní roznět (PYRO2). Během hoření řídí směr tahu
(TVC, dvě serva trysky), křidélka a klapku tak, aby raketa dosedla svisle, s nulovou
vodorovnou rychlostí a pod 4 m/s. **1,7 s před plánovaným dosednutím** pootočí **servo
přistávacích nohou** (na Masteru, kanál 13) do polohy *vysunuto* a nohy se vyklopí.

Celou dobu posílá telemetrii přes LoRa na pozemní stanici, kde ji ukazuje vizualizace.

---

## 2. Hardware

Přesné zapojení každého pinu je v [`Ariadna_V2/PINOUT.md`](Ariadna_V2/PINOUT.md). Zde
přehled:

| deska | MCU | co dělá | firmware |
|---|---|---|---|
| **Master** | Raspberry Pi Pico 2 W | stav mise, **všechna serva** (PCA9685), flash log, LoRa, zastrčení, tabulka parametrů, USB diagnostika | `Ariadna_V2/Master_MCU` |
| **Position** | Seeed XIAO RP2350 | **TriSense Pro** (IMU, barometr, magnetometr), GPS, UWB tag, **TF-Luna lidar**, odhad polohy a orientace | `Ariadna_V2/Position_MCU` |
| **Navigation** | Seeed XIAO RP2350 | navedení, řízení, **všechny tři pyro kanály**, sekvence událostí | `Ariadna_V2/Navigation_MCU` |
| UWB tag | XIAO RP2350 + DWM1000 | měří vzdálenost ke kotvám | `Ariadna_V2/Uwb_Tag` |
| UWB kotva ×4 | XIAO RP2350 + DWM1000 | pozemní majáky kolem rampy | `Ariadna_V2/Uwb_Anchor` |
| Pozemní stanice | Raspberry Pi Pico 2 | příjem LoRa, OLED, USB do počítače | `Ariadna_V2/Ground_Station` |

### Kanály serv (PCA9685 na Masteru, 339 Hz, **jen digitální serva**)

| kanál | co | poznámka |
|---|---|---|
| 5 | TVC osa 1 (X) | znaménko `srv.tvc_x_sign` |
| 6 | TVC osa 2 (Y) | znaménko `srv.tvc_y_sign` |
| 7 | klapka (clamp) | `srv.clamp_closed_us` … `srv.clamp_open_us` |
| 8 | **aerokryt** | `srv.cover_lock_us` / `srv.cover_unlock_us` |
| 15–12 (zásuvky S9–S12) | křidélka 1–4 | křidélko 1 leží na tělesové ose 1 (strana serva TVC X), další po 90° |
| 11 (zásuvka S13) | **přistávací nohy** | `srv.legs_stow_us` (složeno, nohy drží) / `srv.legs_deploy_us` (vysunuto); od fw 3.37, dřív PYRO3 |
| 0–4, 9–10 | volné | letový software je nepoužívá; v GUI karta *Volné výstupy* (TEST režim) |

Výchozí od fw 3.28 (dřív 0–7), nohy od fw 3.37. **Kanál každého serva je parametr** (`srv.ch_*`,
pro nohy `srv.ch_legs`) a mění se z diagnostického GUI: záložka *Aktuátory* → tabulka
*Přiřazení kanálů a limity serv* → **Zapsat do rakety** (uloží trvale do flash Masteru; stejně
i Min/Max, střed = trim, reverz = znaménko, µs/°, polohy aerokrytu a nohou). Devět letových
serv musí mít různé kanály, jinak Master použije výchozí zapojení a hlásí chybu serv (nelze
zastrčit). Od layoutu parametrů 16 jsou křidélka 1–4 v zásuvkách S9–S12 a nohy v S13; Master si starou
výchozí mapu (9–12 a 13) z flash převede sám. V GUI se zadávají čísla zásuvek podle potisku desky,
parametry `srv.ch_*` drží kanály PCA9685.
Servo nohou nemá vlastní Min/Max — Master ho nikdy nepustí mimo rozsah
*složeno–vysunuto* (± 60 µs pro kontrolu serv). Kanály 9–13 napájí stejná větev jako
křidélka (**2S**), takže i servo nohou musí být **digitální HV** (339 Hz, až 8,4 V). Master zapisuje jedním I²C přenosem rozsah od
nejnižšího po nejvyšší použitý kanál — serva vedle sebe = nejkratší zpoždění.

**Popisek konektoru na desce není u S9–S15 číslo kanálu — pořadí je obrácené:**

| konektor na desce | S5 | S6 | S7 | S8 | S9 | S10 | S11 | S12 | S13 | S14 | S15 | S16 |
|---|---|---|---|---|---|---|---|---|---|---|---|---|
| kanál (`srv.ch_*`) | 5 | 6 | 7 | 8 | **15** | **14** | **13** | **12** | **11** | **10** | **9** | GP22 |
| výchozí použití | TVC X | TVC Y | klapka | aerokryt | křidélko 1 | křidélko 2 | křidélko 3 | křidélko 4 | nohy | volné | volné | volné |

S1–S4 = kanály 1–4, kanál 0 není vyvedený. Napájení S1–S4 volí pájecí propojky `J2S` (2S) / `J5V` (5 V):
spojit **právě jednu**, obě najednou zkratují 2S na 5 V.

### Pyro kanály (Navigation MCU)

| kanál | pin | co | kontinuita |
|---|---|---|---|
| PYRO1 | D3 | **hlavní roznět** přistávacího motoru | D0 (A0) |
| PYRO2 | D8 | **záložní roznět** téhož motoru | D1 (A1) |
| PYRO3 | D9 | **rezerva** (do fw 3.36 přepálení gumičky nohou; teď nohy ovládá servo) | D2 (A2) |

### I²C sběrnice Position MCU (D4/D5, 400 kHz)

BMP580 a AK09918C (na TriSense), UWB tag (0x2A), **TF-Luna lidar (0x10)**. IMU ICM42688P
je na SPI (D8–D10, CS D3) — **sběrnice patří jen TriSense**, nic dalšího na ni nepřipojovat.

---

## 3. Časová osa letu

Stav mise vede Master (`ariadna_state_t`), fáze navedení vede Navigation MCU (`dg_phase_t`).

```
 Master:  BOOT → IDLE → ARMED → ASCENT → APOGEE → DESCENT → GUIDANCE → LANDED → RECOVERY
 Navig.:  IDLE ─────────────── ASCENT ──────── DESCENT ── IGNITING → BURN ── DONE
                                                  │           │        │
            aerokryt odjištěn  t_ign − 0,6 s ─────┘           │        │
            PYRO1 hlavní roznět  = příkaz k zážehu ───────────┘        │
            PYRO2 záložní, když do 150 ms žádný skok zrychlení         │
            servo nohou → vysunuto  t_dosed − 1,7 s ───────────────────┘
```

| okamžik | kdo rozhoduje | podle čeho |
|---|---|---|
| start (ASCENT) | Master | přetržený breakwire (jen když byl zapojený už při zastrčení), NEBO zrychlení > `mst.launch_g` (3 g), NEBO výška > 15 m |
| apogeum (DESCENT) | Navigation MCU | klesá rychleji než 3 m/s a je 1,5 m pod maximem; maximum ≥ `seq.apogee_min_m` |
| výška zážehu | Navigation MCU, v apogeu a pak **10× za s během pádu** | pásmo z LandSim + pád s **naměřeným odporem**, kap. 5.1 |
| aerokryt | sekvencer | odpočet do zážehu ≤ `seq.cover_lead_s` (0,6 s) |
| zážeh (IGNITING) | navedení | výška ≤ výška zážehu, padá > 3 m/s, osa tahu nahoru |
| tah cítit (BURN) | navedení | osové zrychlení vzroste o ≥ `g.onset_bump` (4 m/s²) dva vzorky po sobě |
| záložní roznět | sekvencer | po `seq.backup_win_s` (150 ms) od příkazu stále žádný tah |
| nohy (servo) | sekvencer → Master | odpočet do dosednutí ≤ `seq.legs_lead_s` (1,7 s), výška ≤ `seq.legs_h_max_m`; Master servo pootočí jen za letu (ASCENT…GUIDANCE) |
| GUIDANCE (Master) | Master | Navigation hlásí fázi ≥ IGNITING (záložně výška < 60 m) — od té chvíle Position MCU nevěří barometru |
| LANDED | Master | výška < 3 m a **1 s nepřetržitě** stojí, nebo Navigation hlásí DONE |

---

## 4. Odhad polohy a orientace

Vše dělá **Position MCU**. Výsledek (`ariadna_nav_state_t`, 240× za sekundu) jde přes
Mastera do Navigation MCU.

### 4.1 Orientace — TriSenseINSLIB (výchozí)

Přepínač `ARIADNA_USE_INSLIB` na začátku `Position_MCU.ino` (výchozí 1).

* **Proč ne běžný komplementární filtr.** Ten se „vyrovnává“ podle akcelerometru za
  předpokladu, že měří gravitaci. Při volném pádu měří odpor vzduchu, při hoření tah —
  **v ne-1g prostředí** by orientaci systematicky kazil.
* **INSLIB** (15stavový error-state Kalmanův filtr, knihovna
  [TriSenseINSLIB](https://github.com/Tomasraketak/TriSenseINSLIB)) integruje gyro a chyby
  orientace opravuje přes **rychlost z GPS** — při zrychlování se chyba náklonu projeví
  jako chyba rychlosti, a tu GPS vidí. Bez GPS běží jako AHRS.
* Orientace se přebírá **jako matice**, ne jako Eulerovy úhly → žádná singularita.
  Převod rámců INSLIB (FRD/NED) na rámec rakety (TriSense/ENU rampy) je pevná permutace
  `ins_to_pad()`, kterou **při každém startu kontroluje self-test** (kap. 14).
* Na rampě INSLIB sám pozná klid (ZUPT). **Od startu je automatický ZUPT vypnutý** —
  raketa v ustálené terminální rychlosti „vypadá“ jako stojící.
* ⚠️ Licence: INSLIB je **AGPL-3.0** → firmware Position MCU s ním je také AGPL.

Alternativa (`ARIADNA_USE_INSLIB 0`): fúze z knihovny Voltino TriSense; za letu se pak
korekce z akcelerometru/magnetometru vypnou (`pos.att_gyro_only = 1`).

### 4.2 Poloha a rychlost — tři Kalmanovy filtry

`common/ariadna_kf.h`, třída `Estimator` v `Position_MCU.ino`. Pro každou osu (východ,
sever, nahoru) jeden filtr se stavy **poloha, rychlost, bias akcelerometru**. Predikce
240 Hz ze zrychlení (bez gravitace, v rámci rampy), korekce:

| zdroj | osa | poznámka |
|---|---|---|
| barometr (50 Hz) | svislá | vztaženo k tlaku na rampě; **při zážehu se mu přestane věřit** (plamen). Od fw 3.36 se výška počítá s **teplotou vzduchu na rampě** (barometr ji změří ve chvíli reference): `h = (T/0,0065)·(1 − (p/p₀)^0,1903)`. Dřív pevných 15 °C dávalo chybu 5 % na každých 15 K (v 0 °C zážeh o ~2,7 m níž). Raketa na rampě nemá ležet na přímém slunci — ohřátý barometr hlásí vyšší teplotu |
| GPS (poloha + rychlost) | vodorovné | **zpoždění `pos.gps_latency_ms` (50 ms)**: fix se porovná s tím, kde raketa *byla* |
| UWB (0–4 kotvy) | vodorovné (+ svislá při 4 kotvách) | kap. 4.3 |
| **lidar TF-Luna** | svislá | kap. 4.4 |
| ZUPT | všechny | jen na rampě, jen když Master říká, že je na rampě |
| slabý prior rychlosti | vodorovné | 1× za s, když není GPS — drží vodorovnou rychlost v rozumných mezích |

**Co když vypadne GPS:** vodorovný kanál pokračuje mrtvým výpočtem, jeho nejistota
(`σ`, vidět v diagnostice) poctivě roste. Navedení řídí **rychlost** k nule, ne polohu
k bodu, takže krátký výpadek GPS let neohrozí. Platnost navigace (`VALID`) GPS
nevyžaduje — let se řídí z barometru, IMU a lidaru.

### 4.3 UWB — a co když kotvy vypadnou

`common/ariadna_uwb.h`. Řešení se **degraduje po krocích, neselže**:

| kotev | výsledek |
|---|---|
| 4 | plná 3-D poloha (výška jen pokud ji geometrie opravdu vidí) |
| 3 | 3-D nebo 2-D |
| 2 | vodorovná poloha, výška z filtru; nejistota protáhlá ve směru nejednoznačnosti |
| 1 | jen vzdálenost ke kotvě → stále brzdí vodorovný drift |
| 0 | jako bez UWB |

Každý režim dává stejný tvar: poloha + nejistota na osu. Filtr tedy nemá žádnou logiku
„kolik kotev“ — špatná geometrie má prostě velkou nejistotu a malou váhu. Kotva, která
přestane odpovídat, sama „zestárne“. Vzdálenosti se před řešením přepočítají na stejný
okamžik (raketa se pohybuje), odražené signály chytí test reziduálu.

### 4.4 Lidar TF-Luna (na vyklápěcí noze)

Pod ~7 m je barometr v plamenu motoru a ukazuje až o metr vedle. Lidar vidí zem přímo.
**Lidar je na noze**, takže dokud noha není vyklopená, míří kamkoli (do trupu, do boku).

* **Hradlo nohou.** Navigation MCU ve chvíli, kdy požádá o vysunutí nohou (servo), nastaví
  událost `LEGS`; Master ji okamžitě přepošle Position MCU (`master_state.nav_events`). Lidar se
  do fúze započítá až **`pos.lidar_delay_ms` (500 ms) po příkazu k vysunutí** — servo se musí
  otočit a noha stihnout dopadnout do dorazu (změřte, kap. „Zpoždění nohy“ v kalibračním manuálu). V diagnostice svítí příznak **LIDAR povolen**.
* Čte se 50× za s po vyklopení nohou (5× za s jinak, jen aby bylo vidět, že žije).
* **Vymaxovaná hodnota se ignoruje**: měření na stropu rozsahu senzoru (≥ 7,8 m), mimo
  rozsah signálu nebo nad `pos.lidar_max_m` (7,5 m) se nezapočte — „max“ neznamená
  „jsem 8 m nad zemí“, ale „nic nevidím“.
* **Korekce náklonu.** Směr paprsku se počítá v tělesových osách ze **statické montážní
  odchylky** lidaru `pos.lidar_tilt_x_deg` / `pos.lidar_tilt_y_deg` (±20°, nastavuje se
  v diagnostice) a otočí se aktuální orientací rakety:
  `d = R · (sin ty·cos tx, −sin tx, cos ty·cos tx)`.
  Výška = vzdálenost × cos(úhel paprsku od svislice) + `pos.lidar_offset_m`. Paprsek
  odkloněný od svislice o víc než 25° se nepoužije.
* Další podmínky: Master hlásí DESCENT/GUIDANCE, `pos.lidar_enable = 1`.
* **Jak změřit montážní odchylku:** raketa svisle (špička dolů nad zemí, nebo vodováhou),
  nohu vyklopit, v záložce Poloha a senzory porovnat vzdálenost lidaru se známou výškou
  při náklonu rakety o ±10° v obou osách. Odchylka je úhel, o který je paprsek odkloněný
  od podélné osy rakety: kladná `tilt_x` = otočení kolem tělesové +X (paprsek k −Z),
  kladná `tilt_y` = kolem +Z (paprsek k +X).
* **Lidar má autoritu**: když filtr jeho měření 3× po sobě odmítne, výška se na lidar
  přenastaví skokem (simulace ukázala, že skok je lepší než pozvolné „dotažení“).
* Jakmile lidar vidí zem, navedení zahodí bezpečnostní rezervu výšky `g.alt_pad_m`
  (kap. 5.3) a v telemetrii se rozsvítí událost **Lidar**.

---

## 5. Navedení a řízení

Algoritmus je port z simulace
[LandSim_Light](https://github.com/Tomasraketak/LandSim_Light) (`tvc_sim.py`, kapitola
README „The flight algorithm, step by step“). Kód: `Ariadna_V2/common/guidance.cpp`.
**Tabulky (motor, zisky, výška zážehu) se generují ze simulace** nástrojem
`tools/gen_guidance_tables.py` → `common/guidance_tables.h`, a test
`test/guid_test.cpp` porovnává `guidance.cpp` s čísly, která spočítá sama simulace.

### 5.1 Výška zážehu (pásmo z LandSim, výpočet v letu z naměřeného odporu)

Hmotnost, Cd ani tah nejsou předem přesně známé, proto výška zážehu **není pevná
tabulka podle apogea**. Je rozdělená na dvě části:

**a) Pásmo proveditelnosti — počítá LandSim na počítači.** Pro každou rychlost pádu `|vz|`
(4, 6, 8 … 66 m/s) simulace najde pásmo výšek `h_min(|vz|) … h_max(|vz|)`, ze kterých
přistávací motor ještě dovede raketu na zem (funkce `project_rh` z `tvc_sim.py`). Pásmo
závisí na hmotnosti, motoru a odporu, **ne na apogeu**. Tabulka (2× 32 čísel) je
v parametrech (`tbl.*`), takže se po změně rakety jen přepočítá v diagnostice a nahraje —
bez přeprogramování (kap. 9, záložka *Zážeh a LandSim*).

**b) Kde raketa do pásma vletí — počítá raketa 10× za sekundu.** Na druhém jádře
Navigation MCU se z **aktuální** výšky, svislé a vodorovné rychlosti nasimuluje volný pád
(2-D, s odporem, krok 5 ms) a hledá se bod, kde výška klesne pod

```
h_cmd = min(h_min(|vz|) + pad, h_max(|vz|))       pad = |vz| · g.ign_delay_pad_s (0,2 s) + g.h_ign_bias_m (+3,5 m)
```

Zapálit **výš** se dá opravit přiškrcením, zapálit **níž** nejde opravit vůbec — proto se
rezerva počítá na nejhorší zpoždění roznětu. Typicky ~50 m pro apogeum 150 m.

**c) Odpor se měří za letu — i s aerobrzdou křidélek.** Při pádu jsou křidélka roztažená
jako aerobrzda (+,−,+,−, `fin.max_deg`), což zhruba zdvojnásobí odpor. Odpor křidélek je ve
dvou parametrech jako přírůstek k Cd trupu: `g.fin_dcd_zero` (neutrál, hoření) a
`g.fin_dcd_brake` (brzda, pád); oba počítá LandSim. Brzda dostává jen výchylku, kterou
nepotřebuje řízení — firmware proto sleduje, kolik brzdy křidélka skutečně mají (střídavý
součet čtyř výchylek, filtr 0,5 s), a model odporu i pád do pásma počítá s tímto roztažením
(Cd ∝ druhé mocnině).  Během pádu (|v| > 15 m/s, osa rakety do 18° od směru
proudění) se z osového zrychlení spočítá `K = a / v²` a porovná s modelem
(`g.cd_body`, průměr `g.diameter_m`, brzda křidélek). Poměr (`drag_scale`, „Odpor měřený
/ model“ v diagnostice) se filtruje s časovou konstantou 1 s a omezí na 0,4–2,5. Tím se
opraví jak špatně odhadnuté Cd, tak hmotnost (`a = F/m` — těžší raketa vypadá jako menší
odpor). Pád i plánovač hoření pak počítají s tímto naměřeným odporem (při hoření omezeno
0,6–1,6). `g.drag_adapt = 0` adaptaci vypne.

Výška zážehu i odpočet „ZÁŽEH za …“ se tak **přepočítávají průběžně** celý sestup; v
diagnostice a telemetrii je vidět i aktuální pásmo (`Pásmo zážehu`). V testu (`make guid`)
odpovídá výpočet rakety přímému hledání v simulaci (`find_ignition`) do 0,8 m a raketa
s odporem o 30 % menším nebo o 40 % větším, než čeká model, ho za letu změří (0,71 / 1,36)
a přistane.

> ⚠️ **Obálka.** Od fw 3.44 kód počítá s raketou 3,88 kg při zážehu (4,26 kg na rampě, ocelové klapky) a s **odhadem** motoru
> Mithos V2. Celý let je v simulaci ověřený pro apogea **82–171 m**. Po Fire 4 se tabulky musí
> přepočítat (`CALIBRATION_MANUAL.md` 9.1a). Diagnostika (záložka *Zážeh a LandSim*) ukáže
> obálku pro zadanou hmotnost. `g.h_ign_bias_m` posune výšku zážehu, ale vždy jen uvnitř pásma
> (do fw 3.41 se se zápornou hodnotou motor zapálil až v 5 m), `g.h_ign_override_m` ji přepíše
> (jen pro zkoušky).

### 5.2 Kam mířit — zákon navedení (200 Hz)

```
t_go = 2·h / |vz|                         (zbývající čas)
a = ( −vx/t_go , −vy/t_go , |vz|/t_go + g ) + kredit za odpor vzduchu
u = a / |a|                               (požadovaný směr tahu)
```

Požadavek „zastav vodorovnou i svislou rychlost do t_go“ — tím se raketa celý let snaží
držet **nulovou vodorovnou rychlost**. Náklon je omezen kuželem `1,5°/m · h + 1,5°`,
nejvýš 20° — u země skoro svisle, protože náklon stojí svislý tah.

### 5.3 Rezerva výšky

Dokud lidar nevidí zem, navedení počítá, jako by raketa byla o `g.alt_pad_m` (1 m)
**níž**, než ukazuje výškoměr. Brzdí tedy dřív. V simulaci to zvedlo úspěšnost z 90 % na
99 %; po zachycení lidarem se rezerva zahodí.

### 5.4 Natáčení trysky — smyčka náklonu (200 Hz)

1. **Chyba** jako rotační vektor `e = asin|b×u| · (b×u)/|b×u|` (b = osa rakety). Žádné
   úhly, žádné přetékání přes 360°.
2. **Roll se oddělí** — tryska kolem podélné osy točit neumí.
3. **Dvě vnořené P smyčky** (úhel → úhlová rychlost → úhlové zrychlení), šířka pásma
   `g.wn_tvc`, tlumení `g.zeta_tvc` (fitováno v simulaci), škálované podle skutečného tahu.
4. **Integrátor** `g.att_ki` — vyrovná vychýlenou osu tahu nebo těžiště mimo osu
   (v simulaci +26 bodů úspěšnosti).
5. **Dopředná kompenzace** aerodynamického momentu a gyroskopické vazby od rotace.
6. **Dynamická inverze** `s = (b × τ)/(T·L)` — moment → úhel trysky, přesně. Proto jeden
   zisk platí od 12 N do 120 N tahu.
7. **Předfiltr povelu trysky** (od fw 3.38) — osa gimbalu není v těžišti motoru, takže
   rychlý pohyb trysky raketu odstrčí opačně a nad frekvencí `ω_twd = √(T·L/K)` tryska
   točí raketou obráceně. Povel proto prochází filtrem 2. řádu s šířkou pásma
   `gim.wf_ratio · ω_twd` (strop `gim.wf_max_rads`), přepočítanou každý takt podle tahu
   a změřených `gim.s_*`, `gim.j_*`. Fyzika, simulace a měření:
   [`docs/TVC_GIMBAL_REAKCE.md`](docs/TVC_GIMBAL_REAKCE.md).

Rychlosti se berou **přímo z gyra**, nikdy derivací orientace (to by šum nasytil serva).

### 5.5 Kolik tahu — plánovač klapky (10 Hz, druhé jádro)

Každých 100 ms simuluje zbytek letu dopředu (svisle, krok 20 ms) a hledá **nejnižší
konstantní otevření klapky**, které dovede raketu na zem rychlostí −0,5 m/s
(`g.plan_target_mps`). Úroveň platí `g.plan_hold_s` (0,3 s), pak plánovač počítá s plným
tahem. Zbytek tahu „zahodí“ (palivo hoří stejně, klapka jen odkloní proud).

* Klapka je **při zážehu naplno otevřená**, dokud motor nedosáhne 30 % špičkového tahu.
* **Odhad tahu z akcelerometru:** `T = a_osové · m − odpor`. Poměr ke katalogové
  křivce (`Tah / tabulka` v diagnostice) jde do plánovače — motor slabší o 10 % se pozná
  za 0,2 s. Plánovač navíc počítá jen s 97 % odhadu (`g.plan_margin`).
* **Předpověď tahu** (LandSim, druhý audit): odchylka tahu od tabulky se nebere jako
  vlastnost motoru, ale jako výkyv, který odezní — plánovač počítá s tím, že se odhad vrací
  k tabulce s časovou konstantou `g.plan_ts_tau_s` (0,7 s). Dřív silná první půlsekunda
  vedla k zahození tahu a pak k tvrdému dosednutí, když se výkyv otočil.
* **Koncový zákon** pod 3 m (když je motor ještě silný): sleduje profil
  `vz_ref = −√(16·h)` omezený 0,8–2,5 m/s.

### 5.6 Odpočty

Navedení počítá **čas do příkazu k zážehu** (z pádu s naměřeným odporem, 10× za s) a **čas
do dosednutí** (před zážehem jednou za sekundu odhadem; během hoření 10× za s simulací
zbytku letu stejným plánovačem, jakým se řídí — včetně přeplánování každých 0,3 s a
výškové rezervy). Z nich sekvencer časuje aerokryt a nohy; oba jdou i do telemetrie.

Přesnost v testu (celá obálka, poruchy tahu, odporu, zpoždění roznětu): aerokryt
0,6 ± 0,08 s před zážehem; nohy **1,6–2,1 s** před skutečným dosednutím (cíl 1,7 s, odchylka
téměř vždy na bezpečnou stranu — dřív). Noha s lidarem má tedy vždy ≥ 1 s na vyklopení a
500 ms hradlo lidaru.

---

## 6. Křidélka

Čtyři celopohyblivá křidélka 0,5 m za těžištěm, ±19° (`fin.max_deg`). Směšovač (`dg_fin_mix()`):

```
výchylka_i = roll + A·cos(φ_i) + B·sin(φ_i) + příčný_proud_i + brzda·(+,−,+,−)
```

| úloha | kdy |
|---|---|
| **řízení náklonu** — moment, který neudělá tryska (celý, když motor nehoří) | po apogeu; před apogeem dle `fin.ascent_mode` |
| **tlumení rotace** kolem podélné osy (tryska to neumí) | celý let |
| **aerodynamická brzda** — roztažení +,−,+,− (žádný moment, jen odpor ×2) | volný pád, zasunuto při zážehu |
| **zrušení vlastního příčného proudění** — aby výchylka = úhel náběhu | vždy, když se řídí |
| **omezovač pádu vztlaku** — úhel náběhu nikdy přes pád − 1,5° | vždy |

Ve volném pádu křidélka drží raketu **svisle**, volitelně mírně nakloněnou proti driftu
(`fin.drift_gain`), aby trup sám brzdil vodorovnou rychlost. 40 m nad zážehem
(`fin.ctrl_lead_m`) přebírá zákon navedení. Pod 8 m/s (`fin.min_airspeed`) křidélka nemají
účinek a neřídí se.

### 6.0 Stoupání se startovacím motorem (fw 3.42)

Osa tahu nikdy neprochází přesně těžištěm a její moment raketu za rampou naklání dřív, než mají
křidélka sílu. Dokud startovací motor hoří (zrychlení nad 5 m/s²), firmware proto:

| co | parametr | výchozí | 0 znamená |
|---|---|---|---|
| raketu pomalu točí kolem osy, takže se moment vyruší | `fin.boost_spin` | 6 rad/s (asi 1 otáčka/s) | bez rotace |
| pustí křidélka dál | `fin.boost_max_deg` | 19° | platí `fin.max_deg` |
| řídí náklon rychleji | `fin.boost_wn` | 5 rad/s | běžné `g.wn_fin` |
| dá rotaci víc výchylky, celé stoupání | `fin.ascent_roll_max_deg` | 10° | `g.roll_max_deg` |
| rotaci rychle roztočí a **po dohoření zastaví** | `fin.ascent_roll_gain` | 6 rad/s | `g.roll_gain` |

Se všemi pěti na 0 stoupá raketa jako ve fw 3.41. Simulace (`make flight`): při ose tahu o 0,75° vedle
se nakloní o 10° místo 38°.

**Roll při přistávacím zážehu.** Spaliny foukají proti pádu, raketu obalí a křidélkům nechají asi 35–65 % síly
v neklidném proudu. Vyklopené nohy navíc zvětší moment setrvačnosti kolem podélné osy asi 5× (z CADu 0,0365 kg·m²).
Dokud přistávací motor hoří, počítá proto firmware s oběma vlivy a řídí roll 18 rad/s s nejvýš 10° výchylky
(`DG_BURN_ROLL_GAIN`, `DG_BURN_ROLL_MAX_DEG`, `DG_BURN_IA_PER_KG`, `DG_BURN_FIN_Q` v `guidance.h`, nejsou to parametry
v GUI; zisk 0 = běžné `g.roll_gain` a `g.roll_max_deg`). Pod `fin.min_airspeed` (8 m/s) křidélka neřídí.
Když se nohy nevyklopí, je zisk moc velký a raketa rollem kmitá (v simulaci do ~300 °/s), náklon ale tryska udrží.

⚠️ Před letem ověřte v TEST režimu **znaménka křidélek**. Rotace sama nevadí ani opačným směrem, ale
křidélko s opačným znaménkem raketu za rampou převrátí.

### 6.1 Adaptace na skutečnou sílu křidélek

Simulace bere vztlak z CFD. Skutečná křidélka budou jiná (jiný sklon vztlakové čáry,
převod táhla, servo nasazené o zub vedle). Proto navedení **za letu měří, co křidélka
opravdu dělají** (`fin_adapt_step()` v `guidance.cpp`):

```
y = κ · (zadaná výchylka) + offset
```

* `y` je výchylka, která by podle modelu vysvětlila **naměřené úhlové zrychlení z gyra**
  (po odečtení modelovaných momentů trupu, tlumení a gyroskopické vazby);
* **κ** (účinnost, 1 = jak CFD) se učí jen ze **změn** signálu, **offset** (3 hodnoty:
  dvě osy + roll) jen ze středních hodnot — konstantní porucha se tak nemůže tvářit jako
  zesílení;
* obě strany mají stejný filtr a příkaz je zpožděný o latenci serva, aby se porovnávalo
  srovnatelné;
* κ je omezeno na 0,4–2,0, offsety na ±4°; běží **jen bez tahu motoru** (tryska by
  regresi přebila), při zážehu se zmrazí a dál se používají.

Směšovač pak dělí příkaz κ a odečítá offset. V testu s křidélky o 40 % slabšími a s 1,5°
a 0,8° offsetem odhad došel na κ ≈ 0,67 a raketa přistála; bez adaptace přistála také, ale
s rotací až 257 °/s (s adaptací 76 °/s). Vypnout: `fin.adapt = 0`.

### 6.2 Odhad větru za letu (fw 3.39)

Raketa měří rychlost vůči **zemi**, křidélka ale cítí rychlost vůči **vzduchu**. Ve volném
pádu proto navedení z gyra odhaduje vodorovný vítr (`fin.wind_obs`, výchozí zapnuto; učí se nad
15 m/s, při zážehu se zmrazí) a počítá s ním úhel náběhu křidélek. V simulaci skutečného letového
kódu (2000 letů, vítr 2–4 m/s) to zvedlo úspěšnost ze 72 % na 86 %. V 6 m/s už nepomůže:
**létejte do 2–3 m/s u země.**

Od fw 3.40 se vítr odhaduje i při doletu nahoru po vyhoření startovacího motoru, protože podle něj
se volí směr obratu.

### 6.3 Klapka po dosednutí (fw 3.40)

V okamžiku dosednutí se klapka **zavře na minimum (asi 8 % tahu) a zůstane zavřená**. Dosednutí se
pozná podle nárazu nohou (zrychlení o > 15 m/s² nad tah motoru, výška < 0,4 m, dva takty = 10 ms),
záložně podle toho, že raketa stojí (0,1 s). Vlastní pohyb klapky z plného otevření trvá ~70 ms.

Klapku znovu otevře až **odjištění / vypnutí a zapnutí** nebo *serva do parkovací polohy*. K raketě
nechoďte, dokud motor nedohoří a není zasunutý RBF.

### 6.4 Obrat špičkou dolů v apogeu (fw 3.40)

Dřív raketa stoupala svisle, v apogeu stála špičkou nahoru bez proudění kolem křidélek a otočila se,
až když začala padat ocasem napřed. V simulaci to trvalo ~5 s a ~90 m výšky.

Teď se překlápí, **dokud ještě stoupá**: při 23 m/s stoupání (`fin.apo_vz`, asi 2,3 s před apogeem)
začnou křidélka otáčet špičku tak, aby v apogeu byla **85° od svislice** (`fin.apo_tilt_deg`), a
otáčení pokračuje dolů. V simulaci má v apogeu ≥ 45° asi 96–99 % letů a špičkou dolů je
~2,2 s a ~20 m po apogeu. Směr obratu se volí **proti proudění vzduchu**, které na raketu v apogeu
působí (jinak by ji vítr vracel); při slabém proudění k rampě. `fin.apo_tilt_deg = 0` obrat vypne.

### 6.5 Návrat k rampě (fw 3.40)

Při doletu a volném pádu se raketa smí naklonit nejvýš o **8°** k rampě (`nav.home_tilt_deg`) a
driftovat k ní nejvýš 3 m/s (`nav.home_vmax`). Jen s platnou polohou z GPS nebo UWB. **Při hoření
obou motorů nikdy** – tam má přednost měkké dosednutí. Vypnout: `nav.home_en = 0`.

| simulace letového kódu, apogeum 150 m, 400 letů | měkce | medián od rampy | 95 % letů do |
|---|---|---|---|
| vítr 1–2 m/s, fw 3.39 (bez obratu a návratu) | 12 % | 25 m | 41 m |
| vítr 1–2 m/s, obrat bez návratu | 99 % | 20 m | 44 m |
| vítr 1–2 m/s, **fw 3.40** | **98 %** | **10 m** | **27 m** |
| vítr 3 m/s | 96 % | 6 m | 27 m |
| vítr 4 m/s | 86 % | 7 m | 39 m |
| vítr 5 m/s | 59 % | 13 m | 50 m |

Vítr v 10 m nad zemí. Čísla jsou z `test/flight_sim.cpp`; chování bokem k proudu je v něm
**odhad z učebnice** a hmotnosti jednotlivých fází také (viz [`docs/CFD_DOPORUCENI.md`](docs/CFD_DOPORUCENI.md)).
Berte je jako porovnání variant, ne jako slib.

---

## 7. Sekvence událostí

Kód `common/ariadna_seq.h` (bez Arduina, testovaný v `test/seq_test.cpp`).

| událost | pravidlo | parametr |
|---|---|---|
| **Aerokryt** | odjistí se `seq.cover_lead_s` (0,6 s) **před příkazem k zážehu**; když odpočet nikdy neplatil, nejpozději s příkazem. Je to **servo** (kanál 8), Master ho po odjištění drží odjištěný až do přistání. | `seq.cover_lead_s`, `seq.cover_enable`, `srv.cover_*_us` |
| **PYRO1** hlavní roznět | v okamžiku příkazu k zážehu | `seq.ign_pulse_s` (0,6 s) |
| **PYRO2** záložní roznět | jen když **v okamžiku příkazu ani do `seq.backup_win_s` (150 ms) po něm** palubní počítač necítí skok osového zrychlení ≥ `g.onset_bump` | `seq.backup_win_s`, `seq.backup_enable` |
| **Nohy** (servo) | `seq.legs_lead_s` (1,7 s) **před plánovaným dosednutím** Navigation MCU požádá Master (`ARIADNA_ACT_LEGS_OPEN`) a ten pootočí servo nohou (kanál 13) ze *složeno* do *vysunuto*; nikdy nad `seq.legs_h_max_m`; když během hoření odpočet není platný, nohy jdou pod 10 m. Jako aerokryt **není za pyro povolením** (vysunou se i po odvolání zastrčení), ale Master je pustí **jen za letu** (ASCENT…GUIDANCE) a pak je drží vysunuté přes přistání až do vypnutí. | `seq.legs_*`, `srv.ch_legs`, `srv.legs_stow_us`, `srv.legs_deploy_us` |
| PYRO3 | **rezerva** — sekvencer ho nikdy nepálí (do fw 3.36 přepaloval gumičku nohou); ručně jde sepnout jen v TEST režimu | — |

Každý pyro kanál vystřelí **nejvýš jednou** za let, aerokryt i nohy se pohnou jednou a zůstanou. Když motor necítí ani po
`g.onset_timeout_s`, navedení **předpokládá** zážeh (`g.onset_assumed_s`) a letí dál
(lepší řídit naslepo než neřídit); pozdější skok zrychlení hodiny hoření přesynchronizuje.

---

## 8. Bezpečnost

### Zastrčení (ARMED)

Master zastrčí jen když: **RBF vytažený**, navigace platná, raketa stojí na rampě (výška
< 5 m, |vz| < 2 m/s), **obě desky drží stejnou tabulku parametrů** (CRC)
a buď `mst.auto_arm = 1`, nebo přišla žádost „Zastrčit“ z diagnostiky.
V okamžiku zastrčení se zachytí referenční tlak a počátek polohy.

**Breakwire je nepovinný.** Drát mezi piny `TRH1` (nebo `TRH2`) zapojte **před vytažením RBF** a v diagnostice
zkontrolujte *Breakwire: zapojený*. Master ho pak po zastrčení hlídá a jeho přetržení bere jako start. Bez drátu se
raketa zastrčí také a start pozná podle zrychlení nebo výšky. Drát zapojený až po zastrčení se ignoruje.
Ručně ho odpojujte **jen se zasunutým RBF**, jinak to Master vyhodnotí jako start.

### Pyro výstup sepne jen když platí všechno

* Master je slyšet (zpráva < 0,5 s stará), hlásí ARMED, nehlásí TEST ani ABORT;
* sekvencer o to žádá (let: fáze DESCENT…BURN);
* povolení se kontroluje **přímo na výstupu** každý takt — odebrání zastrčení **přeruší
  proud** i uprostřed pulzu.

V **TEST režimu** (jen na zemi, jen s RBF venku) jdou pyro kanály odpálit ručně z
diagnostiky — pravidla jako v Actuator Console: aktivace s potvrzením, vyprší za 60 s,
odpálení držením tlačítka 1,2 s, pulz 20–1000 ms, ztráta spojení s GUI → odjištění.

### Co se stane, když…

| porucha | reakce |
|---|---|
| navigační stav přestane chodit < 60 ms | navedení jede dál na posledním stavu |
| 60–250 ms | mrtvý výpočet z posledního zrychlení |
| > 250 ms | tryska a křidélka do neutrálu, **klapka zamrzne** (zavřít ji při hoření = jistý pád) |
| vypadne GPS | vodorovně mrtvý výpočet + UWB, nejistota roste; let pokračuje |
| vypadnou UWB kotvy | degradace podle počtu kotev (kap. 4.3) |
| lidar nevidí zem | rezerva výšky zůstane, přistání na barometru (kalibrovaném přes UWB) |
| motor nezapálí | 150 ms → záložní roznět |
| akcelerometr nevidí zážeh | po 0,5 s předpokládaný zážeh, let pokračuje |
| Navigation MCU se restartuje ve vzduchu | apogeum odhadne z energie (vždy spíš výš → zážeh spíš výš = bezpečná strana) |
| USB kabel | žádný vliv: bez připojeného počítače se diagnostika neposílá vůbec |

### LED a bzučák — co která říká

Na rampě není notebook, takže každá deska svítí a **každá odpovídá na jinou otázku**. Čtěte je společně:
Master říká *co dělá mise*, Position *ví raketa, kde je*, Navigation *je připravena zapálit*.
Jas je 60/255 (UWB tag 25/255, protože je napájený tenkým kabelem). Fault se nekóduje odstínem, ale
**počtem záblesků** (n × 120 ms, pauza, celý cyklus 1,6 s — spočítá se i zpoza čáry).

Vzory: **trvale** = svítí pořád · **pomalu** = 1 Hz · **rychle** = 5 Hz · **pulzuje** = plynule 2 s ·
**n× blik** = n záblesků a pauza.

**Master MCU** (SK6812, GP2) — stav mise, jedna barva na stav:

| LED | stav |
|---|---|
| modrá trvale | BOOT |
| zelená pomalu | IDLE — na zemi, bezpečno |
| **červená rychle** | **ARMED** — zastrčeno, stát za čárou (bzučák 1× za s: krátké pípnutí 1,8 kHz / 40 ms; všechny zvuky viz „Bzučák“ níže) |
| oranžová trvale | ASCENT |
| žlutá trvale | APOGEE |
| fialová trvale | DESCENT |
| **bílá trvale** | GUIDANCE — řízení převzala Navigation MCU |
| zelená trvale | LANDED |
| zelená pomalu + bzučák | RECOVERY — maják 2,7 kHz / 150 ms 1× za s, aby se raketa našla v trávě |
| oranžová rychle | ABORT |
| modrá pomalu | TEST (pyra zablokovaná) |
| oranžová rychle + pípání | TEST a Navigation hlásí **ozbrojené** bench pyro |
| červená trvale | TEST a pyro kanál právě **pálí** |
| červená trvale | ERROR (nejčastěji POST selhal; také neznámý stav) |
| plný jas, rychle se měnící barvy | **ACTID** — identifikace TVC / klapky kamerou běží (kap. 18): bílá synchronizace, purpurová hlavička, modrá střed, zelená +, červená −, žlutá/azurová rampa |

IDLE a RECOVERY svítí stejně (zelená pomalu) — rozliší je bzučák. Za letu bzučák mlčí (zbytečně žere baterii).
**Master LED nehlásí poruchy spojů, flash, serv ani slabé baterie** — ty jsou v diagnostické konzoli
(horní lišta, karta Master) a v chybovém kódu telemetrie.

**Position MCU** (vestavěná WS2812 XIAO) — navigační řešení. Platí první splněná řádka shora:

| LED | význam |
|---|---|
| modrá trvale | start |
| červená 1× blik | POST selhal nebo IMU nemluví |
| červená 2× blik | chybí barometr (vertikální kanál nemá absolutní referenci) |
| oranžová pomalu | žije, ale **bez reference rampy** — polohy `px/py/pz` zatím nic neznamenají |
| **žlutá 3× blik** | baro trim na mezi → UWB kotvy špatně zaměřené (opravit **před** startem) |
| **zelená trvale** | UWB měření **přijímá filtr** — **na tuhle počkat před zastrčením** |
| zelená pulzuje | navigace na GPS, UWB kotvy žijí, ale filtr je (ještě) nepřijímá |
| azurová pomalu | navigace na GPS |
| fialová pomalu | reference rampy je, ale ani GPS, ani UWB — jen mrtvý výpočet |

**Navigation MCU** (vestavěná WS2812 XIAO) — pyro a navedení. Platí první splněná řádka shora:

| LED | význam |
|---|---|
| červená trvale | POST selhal — **nezastrkávat** |
| bílá trvale | pyro kanál právě pálí |
| oranžová rychle | TEST, bench pyro **ozbrojeno** |
| fialová rychle | navigační stav zastaral, tryska a křidélka zaparkované |
| zelená rychle | běží přistávací zážeh |
| azurová rychle | pád, zážeh ozbrojen (čeká se na zážeh) |
| **červená 2× blik** | ozbrojeno, ale **PYRO1 bez kontinuity** |
| **červená 3× blik** | ozbrojeno, ale tabulka parametrů nedorazila celá |
| modrá pomalu | žije, čeká na navigační stav |
| zelená pomalu | ozbrojeno, stav chodí, kontinuita v pořádku |
| oranžová pomalu | stav chodí, neozbrojeno |

**UWB kotvy a tag** (XIAO; kotvy na zemi, tag v raketě): červená trvale = DWM1000 nenaběhl ·
modrá pomalu = běží, nikdo se neozval · **zelená pulzuje = měří** (takhle mají svítit všechny čtyři při odpočtu) ·
oranžová rychle = měřilo, ale 5 s ticho. Tag navíc: **žlutá pulzuje** = měří, ale Position MCU ho nečte po I²C.

### Bzučák — jaká melodie nebo tón co znamená

Bzučák je **jen jeden, na Masteru** (GP3). Pozor, aby se nepletly: **melodie po zapnutí** (stoupá) a **zvuky za provozu**
(pípání) jsou jiné věci.

**Po zapnutí (každé zapnutí Masteru):**

| zvuk | délka | význam |
|---|---|---|
| **čtyři stoupající tóny** (1047 → 1319 → 1568 → 2093 Hz, poslední delší) | 1,6 s | „Master žije, startuje.“ Hraje hned po zapnutí. |
| **dva stoupající tóny a dlouhý vysoký** (1568 → 2093 → 2637 Hz) | 1,0 s | ✅ **start v pořádku** — celá raketa dokončila start |
| **tři klesající hluboké tóny** s mezerami (440 → 330 → 220 Hz) | 1,0 s | ❌ **něco selhalo** — viz níže, **nezastrkávat** |

*Start v pořádku* znamená, že platí všechno naráz: POST Masteru, serva (PCA9685 a mapa kanálů), flash; **Position MCU**
hlásí senzory (IMU, barometr) a má **hotovou kalibraci gyra** při startu; Navigation MCU hlásí; **tabulka parametrů sedí na
všech třech deskách**. Pak hned zazní melodie „OK“. Selhání POST, serv nebo flash se ohlásí hned po první melodii, ostatní
(Position, Navigation, parametry) má raketa **30 s** na to, aby naběhla — kdo se do 30 s nezvedne, spustí „selhání“.
Melodie se přehraje **jednou za zapnutí**. Důvod selhání je v konzoli: Přehled → Master MCU → **Kontrola po startu**
(např. „Position: senzory / kalibrace gyra“) a v USB logu (`# startup check FAIL … mask 0x..`).
Po restartu Masteru za letu se úvodní melodie ani verdikt nehrají.

**Za provozu:**

| zvuk | délka / opakování | význam |
|---|---|---|
| **krátké vysoké pípnutí** 1,8 kHz | 40 ms, 1× za s | **ARMED** — raketa je ostrá, stát za čárou (pípá i TEST s ozbrojeným bench pyro) |
| **delší střední tón** 2,7 kHz | 150 ms, 1× za s | **RECOVERY** — maják po přistání, podle něj se raketa najde |
| ticho | | IDLE, TEST bez pyro, celý let (ASCENT až LANDED) — za letu bzučák zbytečně žere baterii |

Jinak bzučák **nepíská** — ani při slabé baterii, ani při chybě za provozu. Ty jsou v konzoli, na telemetrii a v LED.
**Ztlumení:** v diagnostické konzoli v horní liště odškrtněte **Bzučák** (po spuštění je zaškrtnutý = zapnuto).
Ztlumí všechny zvuky Masteru, i výstražné pípání při ARMED. Platí jen po dobu připojení konzole: po odpojení USB
bzučák znovu zvučí, takže maják po přistání funguje. Po restartu desky se může ozvat úvodní melodie, než se konzole
znovu připojí. Potřebuje nahrát aktuální Master_MCU. Bzučáku na rampě se netýká.

Za provozu se zvuky nepřekrývají s úvodní melodií: dokud hraje melodie po zapnutí a verdikt, jsou ostatní zvuky potlačené.

**Před zastrčením má platit:** Master zelená pomalu · Position **zelená trvale** · Navigation **zelená pomalu**
(po vytažení RBF) — a žádný červený záblesk.

---

## 9. Diagnostická konzole

`Ariadna_V2/Diagnostics/daidalos_diag.py`. **Master připojený USB kabelem k počítači.**

```bat
cd Daidalos_Landing_Rocket_Code\Ariadna_V2\Diagnostics
python -m pip install -r requirements.txt
python daidalos_diag.py              :: vybrat port v okně
python daidalos_diag.py --demo       :: bez hardwaru, simulovaná raketa
```

**Windows — zástupce na ploše s automatickou aktualizací** (jednou, v `cmd`):

```bat
powershell -NoProfile -ExecutionPolicy Bypass -Command "irm https://raw.githubusercontent.com/Tomasraketak/Daidalos_Landing_Rocket_Code/main/tools/windows/daidalos_setup.ps1 | iex"
```

Doinstaluje Git a Python 3.12 (winget), stáhne celé repo jako git klon do
`Plocha\Daidalos code` (stávající složka, která není klon, se jen přejmenuje na „stara kopie“)
a vedle něj `LandSim_Light`, a vytvoří zástupce **Daidalos diagnostika** s ikonou rakety.
Zástupce při každém spuštění aktualizuje obě repa na nejnovější `main` (vlastní úpravy
sledovaných souborů odloží do `git stash`), jednou denně Python, vždy všechny balíčky
(vlastní prostředí v `%LOCALAPPDATA%\Daidalos\venv`) a pak otevře diagnostiku. Bez internetu
spustí, co je na disku. Záznam: `%LOCALAPPDATA%\Daidalos\launch.log`. Skripty:
`tools/windows/`.

**Vaše soubory jsou mimo složku s kódem:** nastavení serv (`actuator_config.json`),
nahrávky CSV, exporty parametrů, `vehicle.json` a mapové dlaždice pozemní vizualizace se
ukládají do **`Dokumenty\Daidalos`** (jinam: proměnná prostředí `DAIDALOS_DATA`). Aktualizace
složky s kódem je tedy nikdy nesmaže. Starý `actuator_config.json` ze složky s kódem (nebo ze
„stara kopie“) se při prvním spuštění převezme sám.

![Diagnostická konzole](Ariadna_V2/Diagnostics/screenshot.png)

### Baterie: nabití a výdrž do 20 %

V kartě **Master MCU** na záložce Přehled jsou dva řádky, které počítá přímo Master
(`common/ariadna_batt.h`, jednou za minutu z pětiminutového průměru):

* **Nabití baterie** — stav nabití v % a čím se k němu došlo (napětí naprázdno, teplota vzduchu,
  kapacita, kterou model počítá jako využitelnou);
* **Výdrž do limitu** — za jak dlouho při **současné zátěži** klesne nabití na limit (výchozí 20 %,
  `batt.cutoff_pct`). Zelená nad 60 min, **oranžová pod 60 min**, **červená pod 20 min** (času nad limitem) nebo už pod limitem.

Vstupy jsou napětí z děliče, proud z ACS712 a **teplota** z barometru Position MCU (když Position
neposílá, počítá se s 20 °C). Proud a napětí se měří **200×/s** (každý průchod smyčky Masteru) a do odhadu jde jejich průměr za sekundu; teplota se čte
**jednou za 30 s**. Master vzorkuje 1×/s do okna 300 s, první odhad je po 10 s dat
(v řádku je vidět „okno N z 300 s“), pak se obnovuje každou minutu.

Jak se číslo dělá:

1. **Pokles napětí pod zátěží.** Změřené napětí není nabití — baterie pod proudem „sedne“ o `I · R`.
   Model proto přičte zpět `I · R(T)` a dostane napětí naprázdno. Odpor `R(T) = batt.r25_mohm · e^(0,03·(25−T))`
   — při 0 °C je zhruba dvojnásobný.
2. **Napětí článku → %.** Z tabulky napětí naprázdno běžného LiPo (4,20 V = 100 %, 3,73 V = 20 %, 3,27 V = 0 %).
3. **Skutečná kapacita je menší než štítek:**
   `C = batt.cap_mah · batt.health · f(teplota) · f(proud)`.
   `batt.health` je ruční korekce pro starší/levnou baterii (0,90 výchozí = baterie dá 90 % štítku);
   `f(teplota)` = 1,00 od 25 °C a výš, pak −1 % na stupeň (0,75 při 0 °C, nejméně 0,5);
   `f(proud)` = ztráta při velkém odběru (Peukert 1,05 nad 1C = 2,2 A, nejvýš −20 %) a nikdy bonus pro malý odběr.
4. **Výdrž** = (nabití − limit) · C / průměrný proud, nejvýš 999 min. Pod 0,1 A je zátěž na odhad příliš malá
   (šum ACS712 je ~0,1 A): řádek ukáže „> 999 min“ a nabití v % platí dál.

5. **Samo-oprava zdraví.** Master počítá náboj, který z baterie skutečně odešel (proud × čas), a porovnává ho s tím, o kolik
   klesla procenta. Když za ≥ 20 min a ≥ 10 procentních bodů vyjde, že baterie dává méně, než model čeká (čas ubývá rychleji než
   1 min za 1 min), sníží se `batt.learn` (násobek `batt.health`, 0,6–1,0; v GUI se u nabití objeví „zdraví se samo snížilo na ×0,87“).
   Když ubývá pomaleji, vrací se zpět k 1,0, nikdy nad zdraví, které jste zadali. Slabé nebo rušené úseky (zátěž pod 0,3 A,
   nabíjení, změna teploty o víc než 10 °C) se zahazují. Naučená hodnota se po vyhodnocení uloží do flash (jen na zemi v IDLE,
   nejvýš jednou za 10 min), takže přežije vypnutí. **Po výměně baterie nastavte `batt.learn` = 1,00.**

**Ladění na vaši baterii** (doporučeno, hodnoty jsou obecné): nabijte ji naplno, zapojte stálou zátěž (např. serva
v TEST režimu) a změřte, za jak dlouho klesne na limit. Poměr skutečné a ukázané výdrže vynásobte do `batt.health`.
Pokud nabití při plné baterii neukazuje ~100 %, pravděpodobně nesedí dělič napětí (`VBAT_DIVIDER`) nebo je
jiný vnitřní odpor — upravte `batt.r25_mohm` (2S 2200 mAh: 40–80 mΩ včetně kabelů).

Odhad je **při současné zátěži**: na rampě (serva stojí, ~0,2–0,5 A) vyjde výdrž dlouhá, za letu bude odběr
řádově vyšší. Číslo na rampě tedy říká „kolik ještě vydrží na stole“, ne „kolik vydrží let“.

### Proč nezdržuje let

Master posílá diagnostiku **jen když má port otevřený počítač**. Text jde do RAM bufferu a
do USB se předá jen tolik, kolik USB právě vezme — kód nikdy na počítač nečeká. Bez kabelu
(v letu) je celá diagnostika dvě porovnání za takt. Plný buffer zahodí celý řádek (čítač
„USB zahozeno“).

### Záložky

| záložka | co ukazuje |
|---|---|
| **Přehled** | tři desky (online, **verze firmwaru**, POST, spoje, čítače chyb), **3-D model rakety** v rámci rampy (orientace, výchylka křidélek, plamen), **terč náklonu** (kam se naklání vršek, kruhy 5/10/20°, zelená = 4° brána přistání), údaje navedení (výška zážehu, odpočty, tah, škrcení, účinnost křidélek), události, a **seznam chyb a varování** seřazený podle závažnosti |
| **Poloha a senzory** | poloha vůči rampě s nejistotou a stopou, rychlost, zrychlení, příznaky navigace; GPS, UWB (kotvy, režim, reziduál), baro trim, lidar, INSLIB režim |
| **Grafy** | výška, rychlosti, náklon vs. příkaz, úhlové rychlosti, TVC + klapka, křidélka, napájení, doba smyčky Navigation MCU; okno 10–300 s, pauza |
| **Surová data IMU** | po zapnutí tlačítkem (příkaz `RAW 1`, jen na zemi) posílá Position MCU ~25×/s akcelerometr [g], gyro [°/s], magnetometr surový i kalibrovaný [µT], tlak a teplotu — v osách desky TriSense, jak jsou natištěné; tabulka + grafy. Na rampě v klidu: akcelerometr ≈ (0, −1, 0) g, \|a\| ≈ 1,00, \|ω\| < 1 °/s. Řádky `R` se ukládají i do CSV při „Nahrávat“ |
| **Kalibrace** | gyro (`CAL GYRO`; offset se sám uloží jako `imu.gyr_off_*` a slouží jako záloha, když se raketa při zapnutí hýbala); akcelerometr z 6+ libovolných poloh v klidu (offset + škála); magnetometr hard + soft iron z otáčení (s ukazatelem pokrytí směrů); **Rampa = tady** (10 s průměr GPS → `pos.pad_lat_deg/_lon_deg`, počátek navigace je pak pevně na rampě); **kontrola serv** — Master pohne každým servem o 5° a zpět a podle nárůstu proudu pozná, jestli je připojené (spouští se i po vytažení RBF, `mst.servo_check_on_rbf`, zastrčení počká; práh `mst.servo_check_ma`). Vše se ukládá jako parametry do flash |
| **Aktuátory a pyro** | **celá původní Actuator Console**, beze změny funkcí: TVC pad, křidélka (i společně a test pohybu), klapka, aerokryt (zajistit/odjistit/uložit polohy), **přistávací nohy** (složit/vysunout/uložit polohy, fw 3.37), pyro (aktivace, podržení k odpálení), konfigurace serv, záznam a ruční příkazy; **volné výstupy** (kanály PCA9685 0–4 a 13–15, které letový software nepoužívá) |
| **Parametry a časování** | celá tabulka parametrů s popisem, **rozdělená do skupin** (sekvence a pyro, raketa a motor, zážeh, TVC, křidélka, serva, Master, kalibrace senzorů a rampa, poloha a senzory); hledání v názvu i popisu, přepínač „Jen změněné“, hodnota se upravuje klepnutím; úprava, odeslání, uložení do flash, výchozí hodnoty, export/import profilu (včetně montážní odchylky lidaru `pos.lidar_tilt_*`) |
| **Zážeh a LandSim** | parametry rakety (hmotnost, palivo, Cd, průměr, škála tahu, rezerva na zpoždění, brzda křidélek), výpočet pásma zážehu simulací LandSim_Light, graf pásma s křivkou pádu, náhled výšky zážehu pro apogea 80–240 m, odeslání do rakety a uložení do flash |
| **LandSim simulace** | celý LandSim_Light z diagnostiky: kampaň Monte Carlo, jeden let s grafem, ladění zisků, 1-D okno zážehu, apogeum ze země, stabilita s houpajícím se motorem, kontrola fyziky; vozidlo načtené z rakety jedním tlačítkem, vyladěné zisky zpět do rakety, grafy a předchozí běhy |
| **Kinematika TVC** | identifikace TVC X / TVC Y / klapky kamerou (příkaz `ACTID`, kap. 18): Master projede jednu osu pevným programem (skoky, rampy, sinusy, náhodný telegraf), barva LED říká, co dělá, a řádky s časy se ukládají do souboru `.actid` pro analýzu videa |

Horní lišta: stav mise, verze firmwaru všech tří desek (žlutě, když nesouhlasí), shoda
parametrů (CRC), počet chyb, tlačítka **TEST režim**, **Pad reference**, **Kalibrace
gyra**, **Zastrčit/Odstrčit**, **Nahrávat** (každý řádek do CSV).

### TEST režim

Ruční ovládání serv a pyro funguje **jen v TEST režimu** (tlačítko). Vstup jen na zemi;
ze stavu ARMED vyjme (odstrčí). V TEST režimu Master přestane brát povely serv od
navedení a výstupy ovládá konzole; při odchodu z TEST se vrátí letový PWM 339 Hz a
neutrální polohy. Konzole po vstupu do TEST sama pošle PWM, uspávání a meze serv.

**„Serva se nehýbou“ / `ERR TEST not on the ground (state 3)`:** raketa si myslí, že odstartovala.
S vytaženým RBF se na stole sama odjistí (ARMED) a náraz nad `mst.launch_g` (3 g) nebo vytažení zapojeného
breakwire pak bere jako start; příčinu vypíše řádek `# launch detected: …`. Nechte ji **3 s v klidu**
a klikněte na TEST znovu (stavy ASCENT a APOGEE; Master musí mít platná data z Position MCU). Jinak
vypnout a zapnout napájení. Při práci na stole nechávejte **RBF zastrčené**: serva v TESTu fungují
i s ním. Rampa ani pozemní stanice k tomu potřeba nejsou.

### Úprava časování a parametrů

1. **Načíst z desky** (dělá se i samo po připojení).
2. Upravit hodnotu (žluté pozadí = neodesláno; modré = liší se od výchozí).
3. **Odeslat změny** → Master je uloží do RAM a během pár sekund rozešle oběma deskám.
4. **Uložit do flash** (jinak se po restartu vrátí původní).
5. Zkontrolovat v horní liště „Parametry: synchronní“.

**Návrat na výchozí hodnoty** (sloupec *výchozí*) je pod tlačítkem **Výchozí hodnoty**, nebo pod pravým
tlačítkem myši na řádku či na názvu skupiny:

| volba | co vrátí |
|---|---|
| Vybrané řádky | označené řádky (víc najednou s Ctrl nebo Shift) |
| Celá skupina | třeba jen *Houpající se motor (TVC)* |
| Všechny kromě kalibrace | všechno mimo `srv.*`, `imu.*`, `batt.*`, polohu rampy a odchylku lidaru |
| Úplně všechny (i kalibrace)… | celou tabulku hned v Masteru; kalibraci senzorů a serv je pak nutné udělat znovu |

První tři volby hodnoty jen označí žlutě, dál platí kroky 3 a 4. Výchozí hodnoty posílá připojená raketa,
takže odpovídají firmwaru, který v ní právě je.

Měnit jde jen v IDLE nebo TEST. Za letu Master tabulku neposílá a desky ji nepřijímají.

**Kam se parametry ukládají.** RP2350 **nemá EEPROM**. Knihovna `EEPROM` v arduino-pico ji
jen emuluje v programové flash a při zápisu zastaví obě jádra (i XIP) — proto se
nepoužívá. Parametry jsou na **externím čipu W25Q128** (ten, kam se zapisuje i letový
záznam):

| sektor | adresa | obsah |
|---|---|---|
| 0 | 0x0000 | kopie A tabulky parametrů |
| 1 | 0x1000 | kopie B tabulky parametrů |
| 2–… | 0x2000+ | letový záznam (začíná za parametry) |

Každá kopie nese značku `DAI2`, pořadové číslo, verzi rozložení a CRC. Uloží se vždy do
**starší** kopie a hned se přečte zpět a ověří — výpadek napájení při zápisu tedy nikdy
nezničí obě. Při startu se načte platná kopie s vyšším pořadovým číslem; když žádná není
(nový čip, jiné rozložení parametrů), použijí se výchozí hodnoty. Zápis i čtení dělá
druhé jádro Mastera (vlastní flash), konzole dostane `OK PARAM SAVE …` / `OK PARAM LOAD
flash …`. Smazání letového záznamu (`LOG ERASE`) parametry nesmaže.

**Letový záznam.** Master zapisuje na flash **200× za s za letu** (ASCENT…LANDED) a
**10× za s na zemi** (záznam ze země se zastaví, když na čipu zbývají poslední 2 MB, aby
let měl vždy místo; 16 MB ≈ 14 min letu). Záložka **Letový záznam** v diagnostice:
*Zjistit obsah* → *Najít lety* (Master projde flash sám a vrátí seznam letů) → zaškrtnout →
*Stáhnout vybrané lety* (jen let + 3 s okolí) nebo *Stáhnout vše*; pak filtr (jen let /
let s okolím / vše, číslo letu, časové okno), grafy (výška, rychlost, náklon, TVC a klapka,
tah, kalibrační poměry, napájení, stav) a *Exportovat CSV*. Uložené CSV jde znovu otevřít.
Totéž z příkazové řádky: nástroj `tools/daidalos_log.py` (CSV + souhrn kalibračních
čísel, viz [`CALIBRATION_MANUAL.md`](CALIBRATION_MANUAL.md) kap. 10). Příkazy konzole:
`LOG INFO`, `LOG FLIGHTS` (řádky `LOGF`), `LOG DUMP [od [počet]]` (řádky `LOGR <n> <96 bajtů hex>`), `LOG STOP`, `LOG ERASE` — jen
když raketa nezapisuje (ne ARMED…LANDED).

### Zážeh a LandSim — postup po změně rakety

1. Do pole *LandSim_Light* zadat složku s klonem simulace (pamatuje se).
2. Vyplnit **hmotnost** (vzletová, s přistávacím motorem), **hmotnost paliva**, **Cd
   trupu**, **průměr**, **škálu tahu** (1,0 = katalog; podle statického zážehu), rezervu
   na zpoždění roznětu, brzdu křidélek.
3. **Spočítat v LandSim** — spustí `tools/gen_guidance_tables.py --vehicle … --table-json …`
   (Python s numpy, pár sekund). Graf ukáže pásmo `h_min … h_max` podle rychlosti pádu,
   tabulka pod ním výšku zážehu a dopadovou rychlost pro apogea 80–240 m (červeně mimo
   obálku).
4. **Odeslat vozidlo + tabulku do rakety** (Master musí být v IDLE nebo TEST) → pak
   **Uložit do flash**.
5. Po `PARAM LIST` záložka sama načte, co v raketě opravdu je, a graf překreslí.

Cd stačí odhadnout — raketa si odpor za letu změří (kap. 5.1 c). Pásmo ale závisí na
hmotnosti a motoru, takže **po každé změně hmotnosti přepočítat**. Zisky regulátorů se
při změně hmotnosti nepřefitují (jen setrvačnost se škáluje poměrem hmotností); při
změně o víc než ~20 % je potřeba přegenerovat celé tabulky (`make tables`). Křivka tahu
motoru a geometrie křidélek jsou zatím v `guidance_tables.h` (generované z LandSim).

### Nová tahová křivka přistávacího motoru

```bash
python3 tools/update_motor.py --curve krivka.csv --propellant 0.32 --gross 3.81
```

Vezme .csv, .txt, .eng, .rse nebo .json (čas, tah), nainstaluje křivku do LandSim_Light
(`motors/nominal.json` – od té chvíle je výchozím motorem všech simulací) i do `tools/vehicle_daidalos.json`
(raketa, pro kterou se tabulky počítají) a přegeneruje tabulku motoru,
pásmo zážehu, HIL simulátor, výchozí parametry i testovací vektory. Pak:

1. *(doporučeno)* v LandSim_Light `python tvc_sim.py --tune` a znovu `update_motor.py` bez `--curve`,
2. `cd test && make check`, sestavit a nahrát **Master i Navigation**,
3. v diagnostice zkontrolovat záložku *Zážeh a LandSim* a **Uložit do flash**,
4. v obou repozitářích commitnout.

Master po startu pozná, že tabulka ve flash patří ke starému motoru (`g.motor_ns`), a pásmo zážehu,
palivo, škálu tahu a zisky trysky vezme z nového firmwaru; trimy a kalibrace nechá. Když má nový
firmware jen jedna z desek, nejde raketa odjistit („parametry nesouhlasí“).

Pole *Tahová křivka* v záložce *Zážeh a LandSim* je jen na zkoušení: mění pásmo, ne motor v raketě.
Když v záložce *LandSim simulace* zůstal z dřívějška vybraný motor `long`, přepněte ho na `nominal`.

### LandSim simulace — simulace bez přepínání do LandSimu

Záložka spouští LandSim_Light ze stejné složky jako *Zážeh a LandSim* (simulace zůstává ve
svém repozitáři, diagnostika je jen ovládání). Pole a režimy si záložka bere přímo
z LandSimu (`landsim_api.py describe`), takže nové pole v simulaci se tu objeví samo.

1. **Načíst** — zeptá se LandSimu na pole; ukáže verzi a jestli je nainstalovaná numba
   (bez ní je kampaň ~40× pomalejší) a matplotlib (grafy).
2. **Úloha** — vyberte, co spočítat. Pod výběrem je popis; zobrazí se jen skupiny polí,
   které úloha čte:
   * *Kampaň Monte Carlo* — úspěšnost přes celou mřížku vstupů, pět grafů (obálka,
     rozptyl dosednutí, ukázkový let, zážeh, brány);
   * *Jeden let + graf* — telemetrie jednoho letu (výška, rychlost, tah a klapka, náklon a
     serva TVC, křidélka, rotace);
   * *Ladění zisků smyček* — po doběhnutí nabídne přepsat zisky ve formuláři;
   * *1-D okno zážehu*, *Apogeum ze země*;
   * *Stabilita s houpajícím se motorem* — tabulka rezerv a Bodeho graf
     ([`docs/TVC_GIMBAL_REAKCE.md`](docs/TVC_GIMBAL_REAKCE.md));
   * *Kontrola fyziky simulátoru*, *Kontrola vozidla*.
3. **Načíst z rakety** — přepíše pole, která zná raketa (hmotnost, palivo, průměr, Cd,
   škála tahu, rezerva na zpoždění, zisky, kužel náklonu, `gim.*`, křidélka zapnutá a
   brzda), a setrvačnost a rameno křidélek ze záložky *Zážeh a LandSim*. Ostatní pole
   (servo, rozptyly, vítr…) zůstanou, jak jsou.
4. **Spustit** — log běží v pravé části, ukazatel průběhu ukazuje zbývající čas.
   **Zastavit** doletí rozpracované buňky a skončí; výsledek se uloží i tak.
5. **Zisky do rakety** — pošle zisky z formuláře (`g.wn_tvc`, `g.zeta_tvc`, `g.sched_tvc`,
   `g.wn_fin`, `g.zeta_fin`, `g.sched_fin`, `g.roll_gain`, `g.att_ki`) po potvrzení jako
   `PARAM SET`; trvale je uloží **Uložit do flash** v záložce Parametry. Před tím je ověřte
   kampaní.

Každý běh má vlastní složku (`…/landsim_runs/<datum>_<úloha>/`: `spec.json`, `result.json`,
grafy, u kampaně `campaign.npz`); v rozbalovacím seznamu *Běh* jsou předchozí běhy.
*Uložit sadu / Načíst sadu* uloží všechna pole do .json. Prohlížeč letu ve 3-D a import
OpenRocket (.ork) jsou jen v GUI LandSimu – tlačítko *Otevřít GUI LandSimu*.

### Protokol (pro terminál nebo vlastní skripty, 115200, řádky)

| příkaz | význam |
|---|---|
| `HELLO` | `I ACTCON 1 16` a `I DAIDALOS <fw> FLIGHT guidance <ver> params <n>` |
| `TEST 1` / `TEST 0` | TEST režim |
| `PARAM LIST` | řádky `PRM <id> <klíč> <hodnota> <výchozí> <min> <max> <jednotka> <deska>`, pak `OK PARAM LIST <n> <crc>` |
| `PARAM SET <id\|klíč> <hodnota>` / `SAVE` / `LOAD` / `DEFAULTS` | úprava tabulky |
| `PADREF`, `CAL GYRO`, `FLIGHTARM 1\|0`, `HB` | viz výše |
| `PWM`, `LIM`, `SET`, `OFF`, `IDLE`, `ARM`, `DISARM`, `FIRE` | Actuator Console, jen v TEST |
| `SHOW 1 [maska 1 TVC, 2 křidélka, 4 klapky] [s 2..30]` / `SHOW 0` / `SHOW` | předváděčka pro natáčení (kap. 19); TEST režim, nebo IDLE se zastrčeným RBF |
| `ACTID <X\|Y\|C> [maska] [prodleva_ms] [rozsah_°]` / `ACTID 0` / `ACTID STATUS` | identifikace aktuátoru kamerou (kap. 18); jen IDLE, RBF zastrčený; řádky `KH`/`KS`/`KE`/`KD` |

Master posílá každých 100 ms pět řádků JSON: `T` (aktuátory, stejný formát jako Actuator
Console), `M` (Master), `N` (navigační stav), `P` (Position MCU), `G` (Navigation MCU).
Popis polí je v `Master_MCU.ino`, sekce 13, funkce `diag_emit()`.

---

## 10. Pozemní stanice a vizualizace

### Rádio

LoRa 433 MHz, SF7, 250 kHz, 10 Hz, paket 50 bajtů (48,8 ms na vzduchu). Parametry jsou na
jednom místě v `common/ariadna_link.h` a obě strany je čtou odtud.

> ⚠️ 10 Hz je 49 % vysílacího času — nad limit 10 % pro pásmo 433 MHz v EU. Před letem
> zkontrolujte pravidla soutěže; `ARIADNA_TLM_HZ` na 2 Hz = 10 %.

Paket (`ariadna_tlm_t`, verze 4) nese: polohu (lat/lon), výšku, rychlosti, zrychlení,
**orientaci jako kvaternion**, TVC, klapku, tah, **odpočet** (do zážehu, po příkazu do
dosednutí), **události sekvenceru**, čas letu, posun od rampy v metrech, stav, fázi,
baterii, proud, GPS, pyro kontinuitu/odpálení, zdraví desek, UWB.

### Pozemní stanice (Pico 2 + OLED)

Ukazuje výšku, stav, rychlosti, baterii, během pádu odpočet do zážehu, během hoření TVC a
klapku, a řádek A/R/P/N/V/F/S (zastrčeno / RBF / spoj Position / spoj Navigation / platná
navigace / flash / serva). Tlačítka zapínají testovací data (bez rakety).

### Vizualizace (`Ground_Visualizer/ground_visualizer.py`)

```bat
python -m pip install pyserial PyQt6 PyQt6-WebEngine pyqtgraph haversine
python Ground_Visualizer\ground_visualizer.py
```

* **Vzhled pro venek** (navrženo na Dell Vostro 7500: 15,6" FHD, matný panel ~300 nitů,
  Windows 125 %): výchozí světlý kontrastní motiv **VENKU** (černý text na bílé — tmavé UI
  na slunci splývá s odlesky), tlačítkem **☾ NOC / ☀ VENKU** vpravo nahoře se přepne na
  tmavý motiv na soumrak; volba se pamatuje. Okno se otevře maximalizované.
* **„Tmavý kokpit“**: zdravá hodnota = neutrální dlaždice se **zeleným pruhem** vlevo;
  **varování = celá dlaždice žlutá**, **alarm = celá červená**. Křičí jen to, co je špatně.
* **Nahoře vždy vidět** (na všech záložkách): **stav mise**, **hodiny** (T− odpočet ze
  synchronizovaného odpočtu rakety ⚡ nebo z místního odpočtu, za letu T+ čas letu),
  kvalita spoje LoRa (při výpadku „x s bez paketu“), upozornění SIMULACE / ZTRÁTA SIGNÁLU
  a tlačítko **ABORT**. U záložek ZÁZNAM (klávesa R), **🔊 HLAS** (narátor) a přepínač motivu.
* **Tři záložky** (F1 / F2 / F3; při vzletu se samo přepne na LET):
  1. **LET** — velké dlaždice výška, svislá rychlost, další událost s odpočtem (do ZÁŽEHU /
     do PŘISTÁNÍ), náklon, fáze navedení, vodorovná rychlost; lišta událostí letu;
     **naklápěcí 3-D model rakety** (oranžová = přistávací motor/špička, zelené = křidélko 1,
     křidélka očíslovaná 1–4, plamen s výchylkou trysky); pod ním malým písmem **„poslední paket před x s · průměrně
     každých y ms (z Hz) · doručeno %“** (žlutě > 1 s, červeně > 3 s); mapa, graf výšky a
     výškoměr s čarou zážehu.
  2. **START** — **kontrola před startem** (spoj, subsystémy, chyba, baterie, GPS, UWB,
     pyro C1/C2, ARM/RBF, svislost, rampa) s pruhem **GO / GO s výhradou / NO-GO**;
     **předstartovní procedura** (viz níže); RX okno, stav rampy, ACK a terč svislosti.
  3. **DIAGNOSTIKA** — grafy zrychlení / svislé rychlosti / TVC, podrobné dlaždice, lišty
     subsystémů a pyro, TVC s klapkou; připojení (port, PŘIPOJIT), ladicí příkazy PADREF a
     RESTART, vlastní odpočet (libovolné sekundy, mimo proceduru) a stažení mapy.
* **Předstartovní procedura — start za 30 s** (záložka START). Tlačítko **▶ ODESLAT: START
  ZA 30 s** se odemkne, až jsou splněny všechny kroky:
  1. spojení čerstvé (paket < 1 s, ≥ 90 % doručeno) — automaticky,
  2. kontrola před startem bez NO-GO a **raketa ARMED** (RBF vytažen) — automaticky. Od fw 3.36
     raketa **odmítne odpočet, když není ARMED** (dřív ho přijala i v IDLE a rampa by zapálila
     motor rakety, která pak neřídí let ani nezažehne přistávací motor),
  3. **PŘÍPRAVA** odeslána (tlačítko ODESLAT u kroku) **a potvrzena raketou** (ACK OK); s ní
     odejde i zvolený **kanál rozbušky rampy** (1–3), aby rampa kontrolovala kontinuitu
     rozbušky, která opravdu odpálí (fw 3.36; dřív šlo v praxi použít jen kanál 1),
  4. rampa READY, klíč zapnut, kontinuita zvoleného kanálu — automaticky z LoRa sync,
  5. záznam telemetrie běží (tlačítko ZAPNOUT u kroku),
  6. až 8. ruční zaškrtnutí: prostor vyklizen · RBF vytažen a klíč rampy zapnut · souhlas
     vedoucího startu.

  Po stisku se otevře potvrzovací okno — **odeslat jde jen po napsání `START`**. Program pak
  pošle `CMD:CD:30:1` a čeká na **potvrzení od rakety** v nejbližším RX okně (ACK v sync
  paketu): „✔ POTVRZENO RAKETOU – odpočet běží“, nebo „✖ RAKETA ODMÍTLA: důvod“ (let,
  stav, rampa, token), nebo po 25 s „⚠ nepotvrdila“. ABORT proceduru zruší; po vzletu se
  zaškrtnutí vynulují.
* **Narátor (🔊 HLAS, anglicky)**: odpočet „T minus ten · five · three · Start!“, „Countdown
  confirmed / rejected“, „Liftoff“, události letu („Apogee. 161 meters“ — výška nad
  rampou, „Cover released“, „Ignition“, „Thrust confirmed“, „Backup ignition“, „Landing legs
  deployed“, „Lidar lock“, „Touchdown“), „Abort“, „Signal lost / regained“. Používá hlasy
  Windows (Qt TextToSpeech, nic se neinstaluje); kvůli angličtině přidejte ve Windows
  *Nastavení → Čas a jazyk → Řeč* anglický hlas — jinak mluví českým hlasem s přízvukem.
  Zapnutí se pamatuje.
* **Mapa** (fw 3.28): letecký snímek **ČÚZK ortofoto, 15 cm/px** (zoom 20; mimo ČR Google).
  Při startu se stáhne do `Dokumenty/Daidalos/map_cache/aerial` kolem rampy (~60 MB) a pak
  funguje bez internetu; s internetem se navíc dočítá živě. Tlačítko **MAPA ⭳** stáhne mapu
  kolem aktuální rampy znovu. **Rampa** se bere z rakety: GPS poloha minus posun od rampy
  (`px/py`), průměrovaná na zemi (IDLE/ARMED), a ukládá se do `Dokumenty/Daidalos/pad.json`
  — příště se mapa stáhne rovnou tam. V rohu mapy: souřadnice rampy (zdroj), rakety a
  vzdálenost; dole měřítko.

---

## 11. Parametry

Úplný seznam s rozsahy je v `Ariadna_V2/common/ariadna_params.h` a v záložce Parametry
(sloupec „co dělá“). Skupiny:

| skupina | čte ji | obsah |
|---|---|---|
| `seq.*` | Navigation | **časování událostí**: předstih aerokrytu, okno záložního roznětu, předstih nohou, délka pulzu roznětu, povolení, výškové meze (`seq.legs_pulse_s` od fw 3.37 neexistuje) |
| `g.*` | Navigation | hmotnost, palivo, **Cd trupu, průměr, škála tahu, rezerva na zpoždění roznětu, adaptace odporu, odpor křidélek (neutrál / aerobrzda), předpověď tahu**, zisky smyček (fitované v simulaci), kužel náklonu, rezerva výšky, posun/přepis výšky zážehu, plánovač, detekce zážehu |
| `tbl.*` | Navigation | pásmo zážehu z LandSim (`tbl.vz0`, `tbl.dvz`, `tbl.hmin_00…31`, `tbl.hmax_00…31`); v záložce Parametry skryté, upravuje se v záložce *Zážeh a LandSim* |
| `fin.*` | Navigation | křidélka: povolení, mez, brzda, režim při stoupání, drift, adaptace |
| `gim.*` | Navigation | **kývající se motor na gimbalu** (fw 3.38): statický moment a setrvačnost motoru k ose gimbalu nabitý/prázdný, předfiltr povelu trysky; měření v [`docs/TVC_GIMBAL_REAKCE.md`](docs/TVC_GIMBAL_REAKCE.md) |
| `srv.*` | Master | kalibrace serv: střed, µs/°, **znaménka**, klapka, aerokryt, **nohy** (`srv.ch_legs`, `srv.legs_stow_us`, `srv.legs_deploy_us`, fw 3.37); od fw 3.41 jsou µs/° na stupeň **serva**, převod pákami počítá raketa a `srv.tvc_outer` říká, které servo hýbe vnějším rámem ([`docs/KINEMATIKA_SERV.md`](docs/KINEMATIKA_SERV.md)); od fw 3.28 i **kanál každého serva** (`srv.ch_*`) a **tvrdé min/max pulzu** (`srv.*_min_us/_max_us`) — nejsnáz z tabulky serv v záložce *Aktuátory* tlačítky **Načíst z rakety** / **Zapsat do rakety** (PARAM SET + SAVE, trvale ve flash) |
| `mst.*` | Master | práh detekce startu, automatické zastrčení |
| `batt.*` | Master | model baterie pro odhad nabití a výdrže (kap. 9, „Baterie“): štítková kapacita, zdraví, vnitřní odpor, limit |
| `pos.*` | Position | **zpoždění GPS**, lidar (povolení, offset, dosah, **zpoždění po vyklopení nohou**, **montážní odchylka X/Y**), orientace jen z gyra, UWB |

Tabulka se ukládá na flash čip W25Q128 (kap. 9); rozložení verze 3 (164 hodnot; verze 3
vynutila nové zisky přefitované v LandSim po druhém auditu). Po
nahrání firmwaru s jiným rozložením se načtou výchozí hodnoty — uložené profily
(export z konzole) jde znovu importovat. Výjimka: **rozložení 8 (fw 3.37)** načte uložená data
verzí 3–7 a jen servo nohou (`srv.ch_legs`, `srv.legs_*_us`) začne na výchozích hodnotách —
po nahrání fw 3.37 je proto nastavte a uložte (kap. 12, bod 7b). **Rozložení 15 (fw 3.44)** z tabulky uložené
starším firmwarem samo vrátí na výchozí hmotnost `g.mass_gross_kg`, posun zážehu `g.h_ign_bias_m`, pásmo zážehu `tbl.*` a `gim.s_*`, `gim.j_*`
(ocelové klapky); trimy, kalibrace a pulzy klapek nechá. Pak stačí **Uložit do flash**.

Výchozí hodnoty v `ariadna_params.h` jsou **stejné jako v navedení** — test `make seq` to
kontroluje, takže nemůže dojít k tomu, že by raketa letěla s jinými zisky, než jaké byly
ověřené.

---

## 12. Předletové testy

Pořadí. Žádný krok nevynechávat.

1. **Každá deska zvlášť** — USB konzole, POST PASS. Navigation MCU s LED místo roznětů.
2. **Spoje** — diagnostika: všechny tři desky online, stejná verze firmwaru,
   „Parametry: synchronní“, žádné rx chyby.
3. **⚠️ Znaménka TVC** — tryska se v letovém firmwaru hýbe jen během hoření, proto se
   znaménka ověřují **staticky** z definic rámců. Tělesové osy jsou osy senzoru TriSense
   (Position MCU), od fw 3.24 podle skutečné montáže: **−Y ke špičce** (na rampě nahoru,
   při přistání dolů), +X = osa 1 (`BODY_SERVO1_AXIS`), osa tahu b = **+Y**.
   Kladný příkaz osy 1 (`tvc_x_deg > 0`) vychýlí **vektor tahu k tělesové +X**, tedy
   **výstup trysky (výtokový proud) míří k tělesové −X**. Kladný příkaz osy 2 vychýlí tah
   k **b × u1 = −Z**, výstup trysky míří k **+Z**.
   Postup: TEST režim, záložka Aktuátory, serva na střed; posunout TVC X o +50 µs ×
   `srv.tvc_x_sign` od `srv.tvc_x_trim_us` (se znaménkem +1 tedy vyšší pulz). Výtok trysky
   se musí vychýlit k −X. Jinak `srv.tvc_x_sign = −1`. Totéž osa Y (výtok k +Z).
   **Tento test chytá nejnebezpečnější chybu v celém projektu** (kladná zpětná vazba → pád
   do 1 s). Obě osy, nikdy jen jednu.
4. **⚠️ Znaménka křidélek** — křidélko i sedí na r_i (1: +X, 2: −Z, 3: −X, 4: +Z, vše
   v osách TriSense, b = +Y). Kladná výchylka musí dát sílu ve směru n_i = b × r_i, tj. při proudění od
   špičky k ocasu se **náběžná hrana (strana ke špičce) natočí** k:

   | křidélko | kanál | r_i | náběžná hrana při kladné výchylce k |
   |---|---|---|---|
   | 1 | 9 | +X | −Z |
   | 2 | 10 | −Z | −X |
   | 3 | 11 | −X | +Z |
   | 4 | 12 | +Z | +X |

   V TEST režimu: pulz `srv.finN_trim_us` + 50 µs × `srv.finN_sign` → zkontrolovat
   směr; opačně = `srv.finN_sign = −1`. Kontrola navíc: všechna čtyři stejně kladně →
   moment kolem osy b (kladný roll); roll damper pak musí rotaci tlumit, ne budit.
5. **Orientace** — 3-D model v diagnostice: špička nahoru ↔ „špička NAHORU“; naklonit k
   severu → terč ukazuje sever. Otočit raketu kolem osy → roll se mění, náklon ne.
6. **Kontinuita** — změřte ADC s dobrým roznětem a bez (záložka Aktuátory) a nastavte
   `CONT_THRESHOLD` v `Navigation_MCU.ino`.
7. **Aerokryt** — TEST: Zajistit/Odjistit, uložit polohy (`srv.cover_lock_us`,
   `srv.cover_unlock_us`).
7b. **Nohy** — servo nohou na kanálu 13 (nebo jiném volném 14–15, pak `srv.ch_legs`). TEST,
   karta *Přistávací nohy*: **Složit** → nohy zajistit; **Vysunout** → nohy se musí spolehlivě
   uvolnit a vyklopit (i s raketou na boku a s přidaným odporem — za letu proti nim jde vzduch).
   Jemně doladit a uložit polohy *složeno* / *vysunuto*, pak **Zapsat do rakety**
   (`srv.legs_stow_us`, `srv.legs_deploy_us`). Ověřit, že **kontrola serv** po vytažení RBF hlásí
   u nohou „připojeno ✓“ — servo se při ní posune o ~50 µs **hlouběji do složené polohy**, nic se
   neuvolní. Změřit dobu od *Vysunout* do ustálení nohy a podle ní `pos.lidar_delay_ms`.
8. **UWB** — raketa na změřeném bodě, poloha souhlasí, reziduál < 20 cm; vytáhnout jednu,
   pak druhou kotvu — navigace musí zůstat platná.
9. **Lidar** — noha vyklopená, držet nad zemí špičkou dolů: v záložce Senzory vzdálenost
   odpovídá. Změřit a nastavit montážní odchylku `pos.lidar_tilt_x/y_deg` (kap. 4.4).
   Ověřit, že se lidar do fúze **nezapočte**, dokud nohy nedostaly příkaz k vysunutí (příznak
   „LIDAR povolen“ zhasnutý).
10. **Parametry rakety** — zvážit raketu, v záložce *Zážeh a LandSim* přepočítat pásmo,
    odeslat, uložit do flash; po restartu zkontrolovat, že se načetlo z flash.
11. **Statický zážeh** s klapkou a zamčeným TVC — kalibrovat `srv.clamp_*_us` podle
    změřeného tahu; poměr k katalogu zadat jako `g.thrust_scale` a přepočítat pásmo.
12. **Dosah rádia** na skutečnou vzdálenost se skutečnými anténami.

### Na rampě

1. Raketa na rampě, RBF zasunutý, zapnout. Počkat na POST (Master pomalu zeleně).
2. Diagnostika (pokud je kabel): 0 chyb, parametry synchronní, GPS fix, UWB pevně zeleně
   (LED Position MCU **svítí zeleně** = UWB přijímáno filtrem).
3. Odpojit USB kabel.
4. Vytáhnout RBF → zastrčení (Master rychle červeně + pípání).
5. Na pozemní stanici: Stav ARMED, P1/P2 kontinuita (P3 je rezerva), baterie > 7,4 V.
   Nohy musí být **složené** (diagnostika, Master: „Nohy: složené“).

---

## 13. Sestavení a testy

Arduino IDE 2, deska **arduino-pico** (earlephilhower).

| sketch | deska | knihovny |
|---|---|---|
| `Master_MCU` | Raspberry Pi Pico 2 W | LoRa (sandeepmistry), Adafruit_NeoPixel |
| `Position_MCU` | Seeed XIAO RP2350 | [Voltino_TriSense](https://github.com/Tomasraketak/Voltino_TriSense_Library) **≥ 1.7.1** (1.7.0: `setSampleTap()` pro vibrační analýzu, kap. 17; 1.7.1: kalibrace gyra a čtení FIFO při 2 kHz – starší kalibrovala gyro na nesmysl kolem −150 °/s. Se starší knihovnou se vše přeloží, IMU ale zůstane na 1 kHz), [TriSenseINSLIB](https://github.com/Tomasraketak/TriSenseINSLIB) (+ TinyGPSPlus), [TFLuna_I2C](https://github.com/Tomasraketak/TF-Luna-I2C-Library) ≥ 1.1.0, Adafruit_NeoPixel |
| `Navigation_MCU` | Seeed XIAO RP2350 | Adafruit_NeoPixel |
| `Ground_Station` | Raspberry Pi Pico 2 | LoRa, Adafruit_GFX, Adafruit_SSD1306 |

Lidar TF-Luna jede přes knihovnu
[TF-Luna-I2C-Library](https://github.com/Tomasraketak/TF-Luna-I2C-Library) **≥ 1.1.0**
(ta bere sběrnici jako `TwoWire&`, takže běží na senzorové sběrnici `Wire1` bez
přenastavení pinů; 1.0.0 měla špatný registr frame rate a nepřeloží se). Firmware při
startu nastaví 250 Hz a měření fúzuje jen při novém snímku (podle časové značky senzoru).

Každá složka sketche nese kopie hlaviček z `common/` (Arduino jinak nevidí mimo složku).
Upravujte **originály v `common/`** a pak `cd test && make sync-fix`.

### Testy na počítači

```
cd test
make check        # všechno níže
make guid         # navedení vs. simulace + let v uzavřené smyčce (6-DOF)
make seq          # sekvencer událostí a tabulka parametrů
make est / uwb    # Kalmanův filtr, UWB
make link / pyfmt # protokol, Python dekodér
make batt         # nabití a výdrž baterie: tabulka, pokles napětí, teplota, okno 5 min
make actid        # program ACTID: rozsah, hrany LED, rozvrh, shoda C a Pythonu
make vib          # vibrační spektrum: tóny, Parseval, ztráty vzorků, 1 kHz, chyba hodin, dekódování logu
make syntax       # překlad sketchů proti náhradním hlavičkám
make tables SIM=../../LandSim_Light   # přegenerovat tabulky ze simulace
```

`make syntax` přeloží i Position MCU proti skutečným knihovnám, když jsou vedle repozitáře
(`TRISENSE=… INSLIB=…`). Před nahráním **vždy přeložte i v Arduino IDE / arduino-cli** —
náhradní hlavičky neověří vše.

---

## 14. Co je ověřeno

| | jak | výsledek |
|---|---|---|
| navedení = simulace | `make guid`, čísla přímo z `tvc_sim.py` | směr navedení do 1e-7, plánovač shodně, motor, koncový zákon, výška zážehu do 0,8 m od `find_ignition` |
| odpor za letu | `make guid`: model s odporem ×0,7 a ×1,4 | odhad 0,71 / 1,36, obě přistanou |
| odpočty | `make guid`, každý let obálky | aerokryt 0,6 ± 0,08 s; nohy 1,62–2,11 s před dosednutím |
| hradlo lidaru | kód Position MCU (`legs_ms`, `LIDAR_CEILING_M`) | ⚠️ jen kontrola kódu, ne test na počítači |
| uložení parametrů | kód Mastera (A/B sektory, zpětné čtení) | ⚠️ ověřit na desce: SAVE → restart → LOAD |
| navedení v letu | 6-DOF model v `guid_test.cpp`: 140–180 m, drift, zpoždění roznětu 0–300 ms, tah ±8 %, rotace ±90 °/s, vítr, chybná osa tahu, ±1 m chyba výškoměru, slabá/silná/nesouosá křidélka, bez křidélek, mrtvý akcelerometr | všechny přistanou pod 4 m/s, vh < 0,5 m/s, náklon < 3° |
| sekvencer | `make seq`: časy aerokrytu/roznětů/nohou, záloha, ztráta povolení, nohy i bez povolení, PYRO3 nikdy, výchozí mapa 9 serv | 967 kontrol (spolu s parametry) |
| parametry | výchozí = navedení, rozsahy, CRC | v `make seq` |
| převod rámců INSLIB | self-test Position MCU při každém startu | — |
| protokol, Kalman, UWB | `make link/est/uwb` | beze změny |
| **co NEní ověřeno** | skutečný hardware, znaménka serv a křidélek, montáž TriSense, INSLIB na reálných datech, adaptace křidélek na reálné aerodynamice, DMA, obálka nad 190 m | **kap. 12** |

---

## 15. Řešení problémů

| příznak | příčina / řešení |
|---|---|
| „Parametry: NESOUHLASÍ“ | desky ještě nedostaly celou tabulku (pár s) nebo mají jiný firmware; restart; stejná verze všude |
| Firmware žlutě | různé verze na deskách — nahrát stejnou |
| „needs TEST mode“ | ruční ovládání jen v TEST režimu |
| nejde zastrčit | RBF, navigace nevalidní, raketa se hýbe, parametry nesouhlasí, `mst.auto_arm = 0` bez tlačítka |
| Navigation LED červeně 3× | zastrčeno, ale tabulka parametrů nedorazila |
| Navigation LED červeně 2× | zastrčeno, PYRO1 bez kontinuity |
| Position LED žlutě 3× | baro trim na mezi → špatně zaměřené UWB kotvy |
| „Baro trim na mezi“ | přeměřit polohy kotev (`s_uwb_anchors[]`) |
| lidar „neodpovídá“ | adresa 0x10, kabel, napájení; `pos.lidar_enable` |
| lidar měří, ale výška se nepřebírá | nohy ještě nedostaly příkaz k vysunutí / neuplynulo `pos.lidar_delay_ms`; hodnota na stropu (nic nevidí); paprsek > 25° od svislice — zkontrolovat `pos.lidar_tilt_*` |
| po restartu výchozí parametry | flash bez platné kopie (nový čip, změna rozložení) — nahrát profil a Uložit do flash |
| záložka Zážeh: „V … není tvc_sim.py“ | cesta ke klonu LandSim_Light; Python s numpy |
| „Odpor měřený / model“ daleko od 1 | Cd nebo hmotnost v parametrech neodpovídá — opravit a přepočítat pásmo |
| vizualizace hlásí „DROPPED“ | jiná verze paketu (stará pozemní stanice) — nahrát stejný firmware |
| po letu: kde je záznam | flash na Masteru (200 Hz za letu / 10 Hz na zemi), případně CSV z vizualizace / diagnostiky |

---

## 16. Audit výpočetní vytíženosti

Podrobný rozbor reálného zatížení a časování všech tří palubních mikrokontrolérů
(**fw 3.33**). Všechny tři desky běží na čipu **RP2350** (dvoujádrový ARM Cortex-M33
@ **150 MHz**, hardwarová single-precision FPU `FPv5-SP-D16`, 520 KB SRAM, 16kanálové DMA).
Veškerá matematika v řídicí a odhadové cestě používá nativní `float` (kompilováno s
`-Wdouble-promotion`), takže se nikde neplatí emulace `double`.

### 16.1 Souhrnná tabulka vytížení

| MCU (deska) | Jádro | Perioda / frekvence | Průměrné vytížení | Špička (WCET) v jednom slotu | Stíhá včas? | Hlavní odběratel času |
|---|---|---|---:|---:|---|---|
| **Position MCU** (XIAO RP2350) | **Core 0** | `4 167 µs` (240 Hz) | **13–19 %** *(čisté CPU ~8–12 %)* | **~32 %** (`~1,33 ms`) | **Ano** (rezerva > 65 %) | `s_uwb.poll()` (`~0,79 ms` I2C @ 25 Hz, 34 B fast rámec), INSLIB/TriSense |
| **Position MCU** (XIAO RP2350) | **Core 1** | průběžně (UART) | **~2–4 %** *(fw 3.35: + vibrační analýza ~1–1,5 %)* | **< 5 %** (1 sada 6 FFT ≈ 0,6 ms na průchod) | **Ano** (obrovská rezerva) | GPS NMEA 115 200 baud (5 Hz) + RX z Masteru + vibrační spektrum (kap. 17) |
| **Navigation MCU** (XIAO RP2350) | **Core 0** | `5 000 µs` (200 Hz) | **2–4 %** (`~100–200 µs`) | **5–7 %** (`~250–350 µs`) | **Ano** (rezerva > 93 %) | `dg_step_control()`, sekvencer, 3× ADC kontinuity |
| **Navigation MCU** (XIAO RP2350) | **Core 1** | `100 000 µs` (10 Hz) | **5–10 %** (pád) / **30–55 %** (začátek zážehu) | **~55 %** (`~55 ms`, nominální zážeh) | **Ano** *(Core 0 nikdy neblokuje)* | `dg_solve_plan()` + vnořené replany v `touchdown_time()` |
| **Master MCU** (Pico 2 W) | **Core 0** | `5 000 µs` (200 Hz) | **18–32 %** *(čisté CPU ~2–3 %)* | **25–40 %** (`~1,2–2,0 ms`, s USB) | **Ano** (rezerva > 60 %) | I2C zápis PCA9685 @ 400 kHz (`~0,8–1,5 ms`) |
| **Master MCU** (Pico 2 W) | **Core 1** | asynchronní | **2–5 % CPU** *(flash BUSY ~25–35 %)* | neblokující | **Ano** (32 KB RAM ring = 1,7 s) | W25Q128 SPI1 log (19,2 KB/s) + async LoRa SPI0 |

> **Závěr auditu:** **Všechny 3 mikrokontroléry stíhají své výpočty i komunikaci včas s velkou rezervou (> 60 % na všech Core 0 smyčkách).**
> Hlavní zátěží na Core 0 u Position a Master MCU není aritmetika CPU, ale **blokující I2C přenosy** (UWB tag na Position MCU, PCA9685 na Master MCU). Od **fw 3.33** používá Position MCU kompaktní 34B UWB rámec a prokládání I2C senzorů, čímž špička na Core 0 klesla z ~69 % (`2,86 ms`) na **~32 % (`1,33 ms`)** bez jakéhokoli dopadu na přesnost polohy. Všechny dlouhé operace (plánovač, W25Q128 flash erase/write, LoRa TX, GPS NMEA) běží na Core 1 přes neblokující seqlocky nebo DMA ring buffery.

---

### 16.2 Position MCU (`Ariadna_V2/Position_MCU/Position_MCU.ino`)

- **Core 0 (`240 Hz`, rozpočet `4 167 µs` na tick):**
  - *Idle cesta (každý průchod smyčkou):*
    - `attitude_update()` — TriSense SPI @ 10 MHz (`~20–30 µs`) + INSLIB MEKF epocha (`~150–300 µs` na FPU, 200–240 Hz).
    - `ariadna_uart_tx_service()` — obsluha DMA ringu (`< 2 µs`, přenos po UART probíhá bez CPU).
    - `ariadna_rgb_service()` — `0 µs` při neměnné barvě; `~30 µs` (zakázaná IRQ na 1 NeoPixel) jen při změně stavu.
  - *Periodický 240 Hz krok (prokládání I2C — max. 1 I2C periferie za tick):*
    - `s_est.predict()` (3× nezávislý 1D Kalman 3×3, `float`): `~15–25 µs`.
    - Barometr BMP580 (`50 Hz`): I2C @ 400 kHz `~180–250 µs` + `fuse_baro()` `~10 µs`.
    - TF-Luna Lidar (`5 Hz` na rampě, `50 Hz` po otevření nohou): I2C @ 400 kHz (9 B) `~250–300 µs` + `fuse_range()` `~15 µs`.
    - **UWB tag + multilaterace (`25 Hz`, každých 40 ms):**
      - Od **fw 3.33** přepne Position MCU tag jednobajtovým zápisem (`ARIADNA_UWB_REG_FAST = 0x01`) do **kompaktního 34B rychlého rámce** (`ARIADNA_UWB_FAST_MAGIC = 0xA8`: 4 B hlavička + 4 sloty × 7 B + 2 B CRC-16). Čtení `s_uwb.poll()` při 400 kHz trvá jen **`~790 µs`** (zrychlení 2,15× oproti původnímu 74B rámci za `1,69 ms`).
      - **Nulový dopad na přesnost polohy:** rychlý rámec zachovává 1 cm rozlišení vzdálenosti (`range_cm`), 1 dBm `rxp_dbm` (pro NLOS škálování sigmy v `accept()`) i stáří měření v krocích 2 ms až do 510 ms (nad limitem `UWB_RANGE_MAX_AGE_MS = 500 ms`; max. kvantizační chyba ±1 ms = 4 cm při 40 m/s oproti šumu UWB 25 cm). Starý 74B rámec (`0xA7` / `0x00`) zůstává na tagu zpětně kompatibilní.
      - `ariadna_uwb_solve()` (max 8 Gauss-Newton iterací 3×3, FPU): `~80–150 µs` + `fuse_uwb()` `~15 µs`.
    - **Prokládání I2C senzorů (`i2c_used`):** v jednom 240Hz ticku proběhne nejvýše jeden I2C přenos (Baro, Lidar nebo UWB); případný další senzor se obslouží hned v následujícím ticku (+4,17 ms, u 25–50 Hz senzorů zanedbatelné).
    - GPS fúze (`5 Hz`): `fuse_gps()` + `ins.feedGnss()` `~60–120 µs`.
    - Odeslání `ariadna_nav_state_t` (94 B @ 240 Hz), `pos_status` (102 B @ 20 Hz) a per-anchor UWB diagnostiky `ariadna_uwb_diag_t` (50 B @ 2 Hz, bez I2C přenosu — čte data z RAM) do DMA: `~15–25 µs`.
  - **Souběh v nejhorším ticku (WCET):** IMU + UWB fast (34 B) + solve + GPS v jednom slotu ≈ **`1,33 ms` z `4,17 ms` (~32 %)** (sníženo z `2,86 ms` / 69 %).
- **Core 1 (GPS + RX z Masteru + vibrace):**
  - Čtení GPS UART (115 200 baud, 5 Hz, omezeno na max 64 B/průchod) + `link_poll()` z Masteru (10 Hz). Vytížení **< 2 %**.
  - **fw 3.35 — vibrační spektrum** (`vib_service()`, kap. 17): 2× 6. řád Butterworth na vzorek + ~106 reálných FFT/s (256/128 bodů) ≈ **1–1,5 %**, nejvýš jedna sada šesti FFT (~0,6 ms) na průchod `loop1()`, takže GPS parser nikdy nečeká déle. RAM ~33 kB.
- **fw 3.35 — IMU na 2 kHz** (bylo 1 kHz): čtení FIFO na Core 0 se zdvojnásobí na ~32 kB/s SPI @ 10 MHz ≈ **+1,3 %** Core 0; vibrační *tap* (kopie 12 B do kruhového bufferu) ≈ 0,03 %. FIFO (128 paketů) vydrží 64 ms proti nejdelší blokující I2C transakci 10 ms.
- **Diagnostika UWB kotev v GUI (fw 3.33):**
  - Position MCU odesílá 2× za sekundu paket `ARIADNA_PKT_UWB_DIAG` (`0x13`, 44 B payload), který Master MCU přeposílá po USB jako JSON řádek `U {...}`. Na záložce **Poloha a senzory** v `daidalos_diag.py` jsou přímo vidět stav UWB tagu (rádio, I2C chyby, odmítnuté rozsahy) a jednotlivé řádky **Kotva 1–4** se stavem (`OK` / `SLABÝ` / `VELMI SLABÝ` / `OFFLINE`), vzdáleností (m), RSSI (dBm), stářím (ms) a účastí v multilateračním řešení.

---

### 16.3 Navigation MCU (`Ariadna_V2/Navigation_MCU/Navigation_MCU.ino`, `guidance.cpp`)

- **Core 0 (`200 Hz`, rozpočet `5 000 µs` na tick):**
  - *Každý průchod:* `ariadna_uart_tx_service()` + `link_poll()` (`~5–15 µs`).
  - *Periodický 200 Hz krok:*
    - `nav_from_state()`, `nav_publish()` (seqlock), `phase_logic()`: `~10 µs`.
    - `dg_step_control()` (navedení, `dg_gimbal_basis()`, dynamická inverze TVC, adaptace křidélek, `dg_fin_mix()`, `dg_terminal_throttle()`): vše fixní `float` bez velkých cyklů → **`~40–90 µs`**.
    - `ariadna_seq_step()` + `pyro_write()` + `pyro_scan_continuity()` (3× `analogRead`): `~20 µs`.
    - `link_send(ACTUATOR)` (42 B DMA) + `NAV_STATUS` (20 Hz, 98 B DMA) + RGB: `~15–45 µs`.
  - **Celkem Core 0:** typicky **`100–200 µs` (2–4 %)**, WCET **`~350 µs` (7 %)** → **rezerva > 93 %**. Deska navíc měří `loop_max_us` a `overruns` přímo v reálném čase a posílá je do diagnostické konzole.
- **Core 1 (`10 Hz`, rozpočet `100 000 µs` na slot — `dg_step_planner()`):**
  - **Pád (`DG_PHASE_DESCENT`):**
    - 10 Hz `dg_ign_compute()` (2D integrace pádu s odporem, typicky 300–1 500 kroků, strop 8 000): `~0,5–3 ms` (WCET ~10 ms).
    - 1 Hz výpočet odpočtu nohou (`dg_solve_plan()` + `touchdown_time()`): `~25–50 ms` jednou za sekundu.
  - **Zážeh (`DG_PHASE_IGNITING` / `DG_PHASE_BURN`):**
    - 10 Hz volání `dg_solve_plan()` (až 34 projekcí po ~150–250 krocích `dt = 0,02 s`) **a následně `touchdown_time()`**, které simuluje zbytek hoření a každých `0,3 s` simulovaného času **znovu volá `dg_solve_plan()`** (~10–13× na začátku hoření).
    - Na začátku hoření (~3–4 s do dosednutí) to představuje ~30 000–55 000 kroků `project_core()` (včetně `expf` v `ts_forecast()`), tedy **`~30–55 ms` v 100ms slotu (30–55 %)**. S klesající výškou výpočet rychle klesá pod 5 %.
  - **Bezpečnostní izolace:** I kdyby v extrémním poruchovém scénáři (např. motor nezažehl ve velké výšce) výpočet `touchdown_time()` přetekl 100 ms, Core 1 pouze vynechá další 10Hz slot — **200Hz řídicí smyčka na Core 0 nikdy nečeká** (komunikuje přes neblokující seqlock).

---

### 16.4 Master MCU (`Ariadna_V2/Master_MCU/Master_MCU.ino`)

- **Core 0 (`200 Hz`, rozpočet `5 000 µs` na tick):**
  - *Každý průchod (nejvyšší priorita, bez čekání na 5ms tick):*
    - `tx_service_all()` (DMA pro oba UARTy): `< 3 µs`.
    - `poll_position()` → okamžité přeposlání `nav_state` (94 B) do Navigation přes DMA: `~15 µs`.
    - `poll_navigation()` → okamžitý zápis serv na **PCA9685 přes I2C @ 400 kHz** (`servos_write()`):
      - 1 byte po I2C @ 400 kHz trvá `22,5 µs` (9 bitů vč. ACK).
      - 8 souvislých kanálů (33 B) = **`~0,76 ms`**; 16 kanálů (65 B) = **`~1,48 ms`**.
      - *(Pozn.: komentář v hlavičce `Master_MCU.ino` odhadoval `~0,3 ms`; reálný čas I2C je `0,8–1,5 ms`, což ale stále zabírá jen 16–30 % z 5 ms periody.)*
  - *Periodický 200 Hz krok:*
    - `read_analogue()` (2× `analogRead`), `batt_service()`, `state_machine()`, `params_stream()`, `annunciate()`, `build_telemetry()`, `log_push()` (96 B do RAM ringu): `~50–80 µs`.
    - `usb_service()` + `diag_emit()`: za letu `0 µs` (bez USB hosta), na zemi s GUI `~80–200 µs`.
  - **Celkem Core 0:** za letu **18–32 %** (téměř vše je I2C na PCA9685; čisté CPU ~2–3 %), na zemi s USB diagnostikou **25–40 %**.
- **Core 1 (W25Q128 Flash log + LoRa SX1278):**
  - **W25Q128 Flash (SPI1 @ 20 MHz):**
    - Za letu zapisuje `200 Hz × 96 B = 19,2 KB/s` (~75 stránek po 256 B za sekundu).
    - SPI přenos jedné stránky (256 B @ 20 MHz) trvá jen `~110 µs`; čip následně programuje `~0,7–3 ms` a maže 4 KB sektor (1× za 213 ms, lookahead 64 KB) typicky `~45 ms` (max `400 ms` dle datasheetu).
    - `flash_drain()` a `flash_erase_ahead()` **nikdy nečekají v blokující smyčce** (pouze polluje `flash_busy()`).
    - **32 KB RAM ring buffer (`LOG_RING_SZ = 32768`)** absorbuje **1,70 s** nepřetržitého 200Hz záznamu, tedy více než 4× nejhorší dobu mazání sektoru (400 ms) — **žádná data se neztrácí a Core 0 nikdy nečeká**.
  - **LoRa Ra-02 / SX1278 (SPI0, 10 Hz, 50 B, SF7 / BW 250 kHz / CR 4/5):**
    - Přenos je **asynchronní** (`LoRa.endPacket(true)`), takže CPU na Core 1 stráví v driveru jen `~100–200 µs` (10×/s).
    - Samotný čas na vzduchu (*airtime*) je **`48,8 ms`**, tedy **48,8 % duty cycle rádia** (překračuje EU limit 10 % pro 433 MHz ISM — pro legální provoz na 433 MHz je nutné snížit `ARIADNA_TLM_HZ` z 10 Hz na 2 Hz, jak upozorňuje `ariadna_link.h`).
  - **Celkem Core 1:** čisté CPU **2–5 %**, vytížení flash čipu (BUSY) **25–35 %**.

---

### 16.5 Komunikační sběrnice a celková latence řetězce

Změřené vytížení mezičipových UART linek (`921 600 baud`, DMA TX, ověřeno `make -C test link`):

| Linka | Provoz | Vytížení linky | Rezerva |
|---|---|---:|---:|
| Position → Master | `nav_state` (94 B @ 240 Hz) + `pos_status` (102 B @ 20 Hz) + `uwb_diag` (50 B @ 2 Hz) + `vib` (2× 94 B @ 1,95 Hz, fw 3.35) | **29,7 %** | 70,3 % |
| Master → Navigation | `nav_state` (94 B @ 240 Hz) + `master_state` (22 B @ 10 Hz) | **24,5 %** | 75,5 % |
| Navigation → Master | `actuator` (42 B @ 200 Hz) + `nav_status` (98 B @ 20 Hz) | **11,2 %** | 88,8 % |

**Celková latence řetězce (fyzický pohyb → nová PWM šířka na servu):**

1. Position MCU (240 Hz vzorkování + filtr): `~2,1 ms` průměr (`4,2 ms` max)
2. UART Position → Master (94 B @ 921 600 baud): `~1,0 ms`
3. Master přeposlání + UART Master → Navigation: `~1,1 ms`
4. Navigation MCU (200 Hz tick + `dg_step_control`): `~2,6 ms` průměr (`5,2 ms` max)
5. UART Navigation → Master (42 B @ 921 600 baud): `~0,46 ms`
6. Master → PCA9685 I2C zápis (`~0,8–1,5 ms`) + PWM perioda 339 Hz (`~1,5 ms` průměr, `2,95 ms` max)

- **Výsledná latence end-to-end:** **~9–11 ms typicky** (nejhorší souběh **~15 ms**).
- Při šířce pásma řídicí smyčky TVC `~9 rad/s` (~1,4 Hz) odpovídá 10 ms zpoždění fázovému zpoždění jen **~5°**, což je pro stabilizaci přistání s velkou rezervou vyhovující.

---

## 17. Vibrační analýza za letu

**fw 3.35.** Position MCU za letu průběžně počítá, **na jakých frekvencích raketa vibruje
a kmitá** (0,5–500 Hz), Master to ukládá do flash logu a po letu z toho
`tools/daidalos_log.py` vypíše dominantní frekvence pro každou fázi letu a nakreslí
spektrogram.

### 17.1 Co se měří

Čtyři kanály ze stejného IMU (ICM-42688), které používá odhad orientace:

| kanál | co je to | jednotka | typicky ukáže |
|---|---|---|---|
| **osa** | zrychlení podél osy tahu (TriSense +Y) | g | podélné kmity konstrukce, „chuffing“ motoru, nárazy |
| **bočně** | boční zrychlení (výkonový součet X + Z, nezávisí na rotaci) | g | ohybové módy trupu, nohy, flutter |
| **náklon** | úhlová rychlost klopení + zatáčení (výkonový součet) | °/s | kmitání řízení TVC (limitní cyklus), aerodynamické kmity |
| **rotace** | úhlová rychlost kolem osy tahu | °/s | rotace, kmity křidélek kolem podélné osy |

Výstup každých **0,512 s**: 31 třetinooktávových pásem (ISO 266: 0,5 · 0,63 · 0,8 · 1 …
400 · 500 Hz) jako RMS v pásmu, **3 nejsilnější tóny** s frekvencí (interpolovanou mezi
biny) a RMS a celkové RMS 0,45–561 Hz.

### 17.2 Jak to funguje (a proč to MCU nezatíží)

- **IMU běží na 2 kHz** (dřív 1 kHz). Pro 500 Hz je to nutnost — 500 Hz je Nyquistova
  frekvence 1 kHz streamu. Pomůže to i orientaci: antialiasingový filtr gyra (585 Hz) byl
  při 1 kHz *nad* Nyquistem a vibrace se mohly „sklápět“ do pásma, které INSLIB integruje.
  Přepínač `ARIADNA_IMU_ODR_2K` v `Position_MCU.ino` (0 = zpět 1 kHz, spektrum pak končí
  na 450 Hz a hlásí `LOWRATE`).
- **Vzorky se neberou z FIFO podruhé** (to byla chyba fw 3.21 — kradlo to vzorky INSLIBu).
  Driver Voltino_TriSense zavolá pro každý vzorek, který INSLIB přečte, malý *tap*, a ten
  jen zkopíruje 12 bajtů do kruhového bufferu (Core 0, ~0,03 %). Tap
  (`ICM42688P::setSampleTap()`) je v knihovně **Voltino_TriSense od verze 1.7.0**.
  Se starší verzí se firmware přeloží i poletí normálně — jen při startu vypíše
  `# vibration: Voltino_TriSense has no setSampleTap()` a konzole ukáže „žádná spektra“.
- **Všechno počítání běží na Core 1** Position MCU (jinak jen GPS, < 2 %), metodou
  víceúrovňového Welchova průměrování — jinak se 0,5 Hz a 500 Hz do jednoho rozpočtu
  nevejdou:

  | stupeň | vzorkování | FFT | rozlišení | okno | pásma |
  |---|---|---|---|---|---|
  | 0 | 2000 Hz | 256 b., Hann, 50 % překryv | 7,8 Hz | 0,128 s | 63–500 Hz |
  | 1 | 250 Hz (6. řád Butterworth 80 Hz, ÷8) | 256 b. | 0,98 Hz | 1,02 s | 5–50 Hz |
  | 2 | 31,25 Hz (6. řád Butterworth 10 Hz, ÷8) | 128 b. | 0,24 Hz | 4,1 s | 0,5–4 Hz |

  Každé okno se zbaví průměru a lineárního trendu (gravitace a náběh tahu nejsou vibrace).
  Výkony binů jsou normované tak, že dávají rozptyl signálu (Parseval): hodnota pásma je
  skutečné RMS v pásmu, tón je součet tří binů hlavního laloku Hannova okna. Skutečná
  vzorkovací frekvence IMU (vnitřní oscilátor ±2 %) se měří proti krystalu MCU a frekvence
  tónů se podle ní opraví.
- **Rozpočet:** Core 1 ~1–1,5 %, Core 0 +1,3 % (2 kHz SPI) a ~0,03 % (tap), RAM ~33 kB,
  UART Position → Master +0,4 %, **flash +375 B/s (2 % logu)** — za letu každý snímek,
  na zemi každý čtvrtý (0,5 Hz), takže i klepací test na stole skončí v logu.

### 17.3 Fyzikální omezení (nejsou to chyby)

- **Rozlišení pod 1 Hz:** rozlišit 0,5 Hz od 0,63 Hz chce ~8 s signálu. Nejnižší stupeň má
  okno 4,1 s (biny 0,24 Hz): pod 1 Hz jsou pásma užší než bin a jejich úroveň je
  interpolace; frekvence tónu je přesto dobrá na ~0,05 Hz.
- **Zpoždění:** spektrum 63–500 Hz popisuje posledních ~0,6 s, 5–50 Hz poslední ~1 s
  a 0,5–4 Hz poslední ~4 s (obnova každé ~2 s). Nástroj to při rozdělení na fáze letu
  zohledňuje: snímek se do fáze započítá pro danou frekvenci až tehdy, když jeho okno leží
  ve fázi. Fáze kratší než ~4 s proto nemusí mít nic pod 4,5 Hz.
- **500 Hz pásmo** je na hraně výstupního filtru IMU (při 2 kHz ~500 Hz, −3 dB): úrovně
  nad ~400 Hz jsou mírně podhodnocené.

### 17.4 Kde to uvidíte

- **Diagnostická konzole**, záložka *Poloha a senzory*, karta **Vibrace**: živě RMS
  a 3 nejsilnější tóny každého kanálu a vzorkovací frekvence IMU. Hodí se k **poklepovému
  testu**: raketu postavte na rampu, poklepejte na trup / nohu / motorovou sekci a čtěte
  vlastní frekvence konstrukce dřív, než je najde řízení.
- **Záložka Letový záznam**: pod grafy shrnutí dominantních tónů po fázích letu.
- **Po letu**:

  ```
  python tools/daidalos_log.py --port COM5 --flights-only --out let.csv --vib-plot vib.png
  ```

  zapíše `let_vib.csv` (jeden řádek = jeden snímek a kanál: 31 pásem, 3 tóny, RMS),
  vypíše pro každou fázi (rampa, výstup, vrchol + pád, přistávací zážeh, po dosednutí)
  dominantní tóny (průměrná a maximální úroveň) a nejhlasitější pásma a nakreslí
  spektrogram všech čtyř kanálů se značkami změn stavu (`--vib-plot`, potřebuje matplotlib).

### 17.5 Jak výsledek číst

- **Úzký silný tón v ose během zážehu** → nestabilita hoření / rezonance motorové sekce.
- **Tón v kanálu *náklon* 0,5–5 Hz, který roste s časem zážehu** → kmitání smyčky TVC
  (příliš velké zesílení nebo zpoždění; srv. kap. 5.4 a audit latence 16.5).
- **Stejná frekvence v *bočně* na rampě (poklepový test) i za letu** → ohybový mód trupu;
  pokud leží blízko šířky pásma řízení nebo jejích násobků, je čas na notch filtr nebo
  tužší konstrukci.
- **`LOWRATE`** v souhrnu → IMU neběželo na 2 kHz (pásma nad 450 Hz chybí);
  **`ztracené vzorky` / overrun** → Core 1 nestíhal (nemělo by se stát; zkontrolujte
  `imu_hz` a `imu_overflow` v surových datech).

### 17.6 Formát (pro vlastní skripty)

- Paket `ARIADNA_PKT_VIB` (0x15), struktura `ariadna_vib_t` (88 B, `common/ariadna_link.h`),
  dvě části na snímek (kanály 0–1 a 2–3). Úrovně jsou 8bitové dB kódy po 0,5 dB:
  zrychlení `kód = 2·(dB re 1 g + 100)`, úhlová rychlost `kód = 2·(dB re 1 °/s + 70)`,
  0 = nic. Frekvence tónů v 0,01 Hz.
- Ve flash logu je každá část jedním 96B záznamem (`VibLogRecord`: `t_ms`, 88 B
  `ariadna_vib_t`, 3 B výplň, `flags` s bitem 7 = vibrační záznam). `LOG FLIGHTS` je
  počítá do letu, ale nemění podle nich začátek/konec ani výšku.
- USB řádek `V <t_ms> <hex 88 B>` — stejné bajty jako v logu.
- Implementace: `common/ariadna_vib.h` (bez závislosti na Arduinu), test `make -C test vib`
  (113 kontrol: tóny ve všech třech stupních na ±¼ binu a ±1 dB, bílý šum ±0,8 dB na pásmo,
  celkové RMS ±0,6 dB, ztráta vzorků, IMU 1 kHz, hodiny IMU o 1,5 % pomalejší, detekce
  patche driveru) + `check_vib_log.py` (snímky → 96B záznamy → dekodér).


---

## 18. Kinematika TVC a klapky kamerou (ACTID)

K čemu: zjistit, jak se TVC (obě osy) a klapka **skutečně** hýbou — mrtvý čas, maximální
rychlost a zrychlení, překmit, ustálení, vůle, šířka pásma, nesymetrie +/− — a těmi
čísly zpřesnit model aktuátoru v simulacích (LandSim_Light, HIL) a parametry
`gim.servo_wn_rads`, `gim.lag_s`, rychlost klapky (`DG_CLAMP_RATE`) a strmost/střed serv.

### 18.1 Jak to funguje

Na pohyblivé díly nalepíte kruhové terče (černobílé kvadranty), natáčíte je kamerou při
100 fps a v diagnostice (záložka **Kinematika TVC**) spustíte běh. Master pak hýbe
**jen jednou osou** (TVC X, TVC Y nebo klapka) pevným programem a jeho RGB LED v každém
okamžiku ukazuje, co dělá. **Každá změna příkazu je změna barvy LED ve stejném 5 ms
taktu** a Master ji pošle po USB s časem `micros()`. Analyzační program pak z hran LED ve
videu spočítá převod času kamery na čas Masteru (stovky hran → přesnost pod 1 ms, i drift
hodin) a ke každému snímku zná přesný příkaz.

Program (`common/ariadna_actid.h`; „u“ = −1…+1 je plný rozsah osy):

| skupina | co dělá | LED |
|---|---|---|
| synchronizace (začátek i konec) | 1 s tma, 5 bílých záblesků 100/100 ms | bílá / zhasnuto |
| hlavička skupiny n | n purpurových záblesků 150/150 ms, pak 0,7 s modrá | purpurová |
| 1 skoky | pro A = 0,05 0,1 0,2 0,4 0,6 0,8 1,0: +A, 0, −A, 0, každé `prodleva` (1 s); pak přeběhy −A, +A, −A, 0 pro A ≥ 0,2 | zelená +, modrá střed, červená − |
| 2 rampy | rychlosti 1 2 4 10 20 40 100 u/s: 0 → −1, −1 → +1, +1 → 0, mezi nimi 0,5 s stání | žlutá rampa k +, azurová rampa k − |
| 3 sinus malý | A = 0,2; 0,5 1 2 3 5 7 10 14 20 Hz, vždy ≥ 3 periody a ≥ 3 s | zelená kladná půlvlna, červená záporná (barva se mění přesně v průchodu nulou) |
| 4 sinus velký | totéž s A = 0,8 (omezení rychlostí a proudem) | dtto |
| 5 náhodný telegraf (PRBS) | ±0,5, výdrže 20/40/80/160/320 ms náhodně (pevné semínko), 20 s | zelená / červená |

Jednotky: **TVC** `u · rozsah` ve **stupních trysky** (výchozí rozsah 4,5°, volný v obou
osách; nejvýš X 7,75°, Y 4,5°);
pulz = `srv.tvc_*_trim_us + znaménko · úhel serva(úhel trysky) · srv.tvc_us_per_deg` podle pák dané osy (`docs/KINEMATIKA_SERV.md`), jako za
letu. **Klapka** `k = 0,54 + 0,46 u` (k = 0,08 zavřeno … 1,00 otevřeno), pulz lineárně mezi
`srv.clamp_closed_us` a `srv.clamp_open_us`. Pulz prochází stejnými mezemi `srv.*_min/_max_us`
a stejným PCA9685 při 339 Hz jako za letu — zpoždění 0–2,95 ms od zápisu do PCA k
dalšímu pulzu je proto součástí změřeného mrtvého času, stejně jako je součástí letu.
Celý program trvá asi 3 minuty na osu; zaškrtávátky skupin ho zkrátíte.

Podmínky: stav **IDLE**, **RBF zastrčený** (pyro bezpečné, nic se nezastrčí), mimo TEST /
HIL / POLARITY / kontrolu serv. Ostatní serva stojí v neutrálu, povely navedení se po dobu
běhu ignorují. Běh se zastaví sám po konci programu, tlačítkem Stop (`ACTID 0`), vytažením
RBF, změnou stavu, nebo když diagnostika přestane komunikovat (> 1,5 s).

### 18.2 Postup natáčení

1. **Terče**: kruh s kvadranty, na každý pohyblivý díl dva (nebo jeden co nejdál od osy
   otáčení), na pevný rám aspoň jeden jako referenci. Poznamenejte si průměr terče a
   vzdálenost od osy otáčení (měřítko).
2. **Kamera** (Sony a6300): stativ, osa objektivu kolmo na rovinu pohybu měřené osy. 100p
   (XAVC S HD 100p nebo HFR), závěrka 1/1000 s nebo kratší, ruční ostření a expozice,
   stabilizace vypnutá, hodně světla. Obraz s terči i **LED Masteru**; LED nesmí být
   přepálená do bíla (barvy se musí rozlišit) — po dobu běhu svítí plným jasem.
   LED a terče pokud možno ve stejné výšce obrazu (rolling shutter posouvá čas po řádcích).
3. Spusťte nahrávání, v diagnostice zvolte osu a **Start**. Nahrávejte od prvních do
   posledních bílých záblesků.
4. Výsledek: video + soubor `actid_<osa>_<datum>.actid` (výchozí složka
   `~/Daidalos_ACTID`). Pro každou osu zvlášť; TVC osu Y natočte z boku kolmého na osu X.

### 18.3 Formát záznamu `.actid` (pro analyzátor)

Textový soubor: hlavička `# daidalos ACTID log 1`, `# host_start <čas>`,
`# gui_params {srv.* a gim.* parametry}`, pak každý řádek Masteru jako
`<host_monotonic_s> <řádek>`:

| řádek | obsah |
|---|---|
| `KH {json}` | jednou na začátku: `axis` (X/Y/C), `ch`, `unit` (`deg_nozzle` / `k`), `phys0`, `phys_per_u` (fyz. = phys0 + u · phys_per_u), `us0`, `us_per_u` (pulz = us0 + u · us_per_u před mezemi), `us_lo`/`us_hi`, `tvc_ratio`, `us_per_deg`, `pwm_hz`, `tick_us`, `mask`, `hold_ms`, `nseg`, `total_ms`, `fw`, `t0_us` |
| `KS seq t_nom_us t_us idx skupina typ u0 u1 f_hz dur_ms` | začátek úseku: nominální čas začátku (rozvrh se neposouvá), čas taktu, kdy se poprvé použil; typ `hold` (skok na u1), `ramp` (u0 → u1), `sine` (u0 + u1 · sin 2πf(t − t_nom)) |
| `KE seq t_led_us t_cmd_us barva u us fyz` | změna barvy LED: čas po rozsvícení LED, čas po zápisu do PCA9685, příkaz u, skutečně zapsaný pulz (po mezích a kvantování), fyzikální hodnota |
| `KD seq t_us důvod` | konec: `done`, `user`, `gui`, `rbf`, `state`, `mode`, `servocheck` |

`seq` roste o 1 s každým řádkem — mezera znamená ztracený řádek (USB); plán se dá vždy
znovu sestavit z `mask` a `hold_ms` (`Diagnostics/diag_actid.py`, `build_plan()`, totožné
s firmwarem — hlídá `make actid`). Časy jsou `micros()` Masteru (32 bit, přetéká po 71 min).

Zadání pro analyzační program (prompt k jeho výrobě): [`docs/ACTID_ANALYZATOR_PROMPT.md`](docs/ACTID_ANALYZATOR_PROMPT.md).

## 19. Předváděčka pohybu pro natáčení (SHOW, fw 3.45)

Totéž co `Examples/Servo_RGB_Demo`, ale přímo v letovém firmwaru, takže není potřeba nic
přehrávat. TVC (obě osy spolu, ±4° trysky), křidélka (±`fin.max_deg`) a klapky (zavřeno /
otevřeno) jedou spolu z kraje A do kraje B:

rychle na B → 5 s → rychle na A → 3 s → pomalu na B → 3 s → pomalu na A → 5 s → znovu.

Spouští se v diagnostické konzoli na záložce **Aktuátory a pyro**, karta **Natáčení**
(zaškrtávátka TVC / Křidélka / Klapky, délka pomalého přejezdu 2–30 s, výchozí 6 s), nebo
příkazem `SHOW 1 [maska] [s]`. Stačí zapnout **TEST režim** (RBF může být zastrčený i
vytažený); bez TEST režimu jede jen v IDLE se zastrčeným RBF. Kryt a nohy se nehýbou.
Zastaví se tlačítkem (`SHOW 0`), vypnutím TEST režimu, ručním pohybem serva, změnou stavu
nebo když konzole přestane komunikovat (> 1,5 s).

| LED | co se děje |
|---|---|
| červená rychle bliká | rychlý pohyb |
| modrá → zelená → červená | pomalý pohyb (barva sleduje polohu) |
| zelená dýchá | čeká |
| žlutá bliká | do sekundy vyjede |

## 20. Varování na zkrat (fw 3.45)

Master na zemi (IDLE, ARMED, TEST, ERROR) hlídá ampérmetr, když se 1,5 s nehýbe žádné servo
a nepálí pyro. Proud se průměruje po 150 ms; **tři okna nad 0,8 A během 10 s** znamenají
podezření na zkrat: LED střídá **červenou a modrou**, bzučák **kvílí dvěma tóny** a konzole
ukáže chybu. Po 15 s bez dalšího překročení varování zmizí.

Je to jen varování: neblokuje zastrčení ani start. Během odpočtu a letu nepípá.


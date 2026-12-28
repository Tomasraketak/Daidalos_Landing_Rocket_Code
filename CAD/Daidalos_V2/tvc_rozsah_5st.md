# TVC ±5° na obou osách

Platí pro `trup_P1_v6`, `servo_X_paka_v4` a `krytka_tahla_M3_v2`. Všechny tři patří k sobě. Je to výpočet z CADu, nic z toho není vytištěné.

![Trup P1 v5 a v6 při náklonu +5°](tvc_rozsah_5st.png)

## Co se změnilo

- **P1 v6:** zevnitř ubraný tvar páky serva X v límci spoje s P2, roh rámu kardanu za uchem nohy (z 2,8 mm zbývá 1,9 mm), bok lůžka serva Y (0,7 mm) a špička sloupku u serva Y (0,6 mm). Pod límcem je stěna naopak zesílená dovnitř. Vnější plášť je stejný a nikde nevznikla díra. Hmotnost +0,3 g, tisk a podpěry stejné jako u v5.
- **Páka serva X v4:** šroub serva je zápustný M3 (DIN 7991) a sedí v rovině páky. Nad drážkováním serva je u sražené hrany asi 0,8 mm místo 0,1 mm. S vyčnívající hlavou šroubu by páka při +5° narazila až do P2.
- **Krytka táhla v2:** sražená vnější hrana 1,3 mm, jinak stejná.

## Vůle při 5°

| Místo | Nejmenší vůle |
|---|---|
| P1 proti čemukoli | 0,74 mm |
| páka serva X proti držáku motoru (X −5°) | 0,44 mm, stejné jako dřív |
| **ouško serva Y proti lemu držáku motoru (Y +5°)** | **0,14 mm**, v P1 to opravit nejde |

Platí pro každou osu zvlášť i pro celkový náklon 5° do libovolného směru. Hranu ouška serva Y srovnej pilníkem asi o 0,5 mm.

## Obě osy naplno najednou

V jednom rohu, X záporné a Y kladné, celý čtverec ±5° volný není. Naráží tam krytka, táhlo X a servo klapek, a v P1 by to chtělo ubrat ucho nohy až skrz plášť. Vůle aspoň 0,4 mm (kromě ouška serva Y):

| TVC Y | TVC X |
|---|---|
| −5 až 0° | −7,5 až +7,5° |
| +2° | −6,75 až +7,5° |
| +3° | −5,5 až +7,5° |
| +3,5° | −4,75 až +7,5° |
| +4° | −3,75 až +7,5° |
| +4,5° | −3 až +7,25° |
| +5° | −2,25 až +6,25° |

**Firmware tomu zatím neodpovídá.** `dg_tvc_limit` v `guidance.h` pouští Y jen do +4,5° a při Y nad +3,75° dovolí X až −4,75°, kde krytka na páce X narazí do P1. Mapa v něm je z doby před krytkami.

## Pevnost proti v5

Lineární výpočet horní části P1 (PETG, plný materiál), napětí mezi vrstvami u vybrání v MPa:

| Zatížení | v5 | v6 |
|---|---|---|
| ohyb spoje, tlak 1000 N přes čelo pláště | 11,0 | 9,5 |
| tah 300 N na každý šroub spoje | 10,1 | 8,8 |
| vzpěry noh, 500 N na každé horní ucho | 6,6 | 4,4 |
| roh rámu za uchem nohy, vzpěry 500 N | 10,8 | 10,3 |
| boční síla 300 N na každý šroub, bez opory v P2 | 5,5 | 26 |

Poslední řádek je horší: tenký konec límce by samotnou boční sílu šroubů neunesl. Ve složené raketě ji přebírá jazyk P2 v drážce, to ale ve výpočtu není.

## Skripty

- `tools/cad/trup_P1_tvc5.py` udělá v6 z v5
- `tools/cad/tvc_paka_X_v4.py` udělá páku a krytku
- `tools/cad/kolize_tvc.py` spočítá vůle a tabulku rozsahů

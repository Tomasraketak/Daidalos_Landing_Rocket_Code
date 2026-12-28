# TVC ±5° na obou osách, v libovolné kombinaci

Platí pro `trup_P1_v6`, `servo_X_paka_v5`, `servo_X_tahlo_v2`, `tvc_drzak_motoru_v3`, `krytka_tahla_M3_v2` a `dolni_spicka_v3`. Všechny patří k sobě. Je to výpočet z CADu, nic z toho není vytištěné.

![Nejhorší roh před úpravou a po ní](tvc_ctverec_5st.png)

## Proč to dřív nešlo

Táhlo X je dlouhé 14 mm a mělo jeden konec v ose motoru a druhý 14 mm vedle. V rohu X −5°, Y +5° se ten vzdálenější konec posunul o dalších 8 mm do strany a 8 mm ven a narazil do pláště P1. Na opačné straně přitom bylo místa dost.

## Co se změnilo

- **Držák motoru v3:** čep táhla je 5 mm na druhou stranu od osy a je o 1 mm nižší. Hrana lůžka ložiska X je sražená, takže nenaráží do serva Y. Servo se nemusí pilovat.
- **Páka serva X v5:** je zahnutá, její čep je 9 mm od osy místo 14. Šroub na servo je zápustný M3 (DIN 7991) v rovině páky.
- **Táhlo X v2:** o 1 mm nižší, délka stejná.
- **Dolní špička v3:** zevnitř oblé vybrání pro roh serva klapek, ze stěny 3,3 mm tam zbývá 1,7 mm.
- **Trup P1 v6:** zevnitř ubraný tvar páky serva X v límci spoje s P2, roh rámu za uchem nohy (z 2,8 mm zbývá 1,9 mm), bok lůžka serva Y (0,7 mm) a špička sloupku u serva Y (0,6 mm). Pod límcem je stěna zesílená dovnitř. Vnější plášť je stejný a nikde nevznikla díra.
- **Krytka táhla v2:** sražená vnější hrana 1,3 mm.

Rám kardanu v3, serva i hotové čepy zůstávají.

**Šrouby krytek:** na obou čepech táhla X patří M3×8. S M3×10 by šroub z páky narazil do držáku motoru. Na táhle Y zůstává M3×10.

## Vůle

Nejmenší vzdálenost v celém čtverci X a Y od −5 do +5°, po 1°:

| Místo | Vůle | Kde |
|---|---|---|
| P1 proti páce serva X | 0,5 mm | X −5°, Y +5° |
| držák motoru proti páce serva X | 0,7 mm | X −5° |
| rám proti držáku motoru | 0,7 mm | X +5° |
| dolní špička proti servu klapek | 0,7 mm | X −5°, Y +5° |
| P1 proti páce serva Y | 0,8 mm | Y −5° |
| všechno ostatní | aspoň 0,9 mm | |

Ve čtverci ±4,5° je všude aspoň 0,7 mm. První dotyk přijde na samotné ose Y až v +5,3° a −5,95°, na ose X v +5,65° a −8,75° a v rozích od 5,2°.

## Firmware

**Zatím tomu neodpovídá.** `dg_tvc_limit` v `guidance.h` pouští Y jen do +4,5° a X omezuje podle staré mapy. S těmito díly může být mez obdélník ±5°. Převod serva X se skoro nezměnil: na ±5° motoru potřebuje servo 9,3 a 9,6°, kód počítá 9,3°, chyba je na kraji asi 0,15° motoru.

## Pevnost

### Nové díly

| Díl | Zatížení | dřív | teď |
|---|---|---|---|
| páka serva X | 12 N na čepu (asi 6 kg·cm serva) | 6,3 MPa, průhyb 0,71 mm | 8,7 MPa, průhyb 0,64 mm |
| držák motoru u ložisek X | tah motoru 300 N, mezi vrstvami | 7,2 MPa | 7,3 MPa |

Napětí páky je největší místní tah, u držáku hodnota, kterou překročí jen 0,1 % bodů. Nad drážkováním serva má páka 0,8 mm.

### Trup P1 v6 proti v5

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

- `tools/cad/tvc_ctverec_5st.py` udělá páku, táhlo, držák motoru a dolní špičku
- `tools/cad/trup_P1_tvc5.py` udělá P1 v6 z v5
- `tools/cad/tvc_paka_X_v4.py` udělá krytku a páku v4, ze které má v5 hlavu
- `tools/cad/kolize_tvc.py` spočítá vůle v celém čtverci a první dotyk

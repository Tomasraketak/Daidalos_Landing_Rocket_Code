# Špička: tisk a složení

![Hlavní změny](spicka_tisk_zmeny.png)

Projekty jsou pro PrusaSlicer, MK4 (input shaper), tryska 0,6 mm, PETG. Automatické podpěry jsou vypnuté, tiskne se jen to, co je v projektu namalované modře. Polohu dílů neměň. Zatím nic z toho není vytištěné.

| Projekt | Co v něm je | Čas | PETG s podpěrami |
|---|---|---|---|
| `1_horni_spicka.3mf` | horní špička v4, hrotem nahoru | 3 h 5 min | 99 g |
| `2_dolni_spicka_paka_packy.3mf` | dolní špička v4, páka v2, páčka serva ve třech velikostech | 2 h | 70 g |
| `3_dvirka.3mf` | dvířka v4, bez podpěr | 45 min | 12 g |

## Co bylo proti původnímu CADu špatně

| Díl | Chyba | Oprava |
|---|---|---|
| horní špička v2, v3 | vnitřní vyztužovací lem zakryl místo vedle ucha, čep páky by šel zasunout jen 6 mm dlouhý (v původní 16 mm) | v lemu je vybrání, projde čep do 19 mm; stěna v něm má 2,4 mm místo 3,4 mm |
| páčka serva v1, v2 | hladká díra Ø6 už v původním CADu, na servu by se protočila | drážkování 25 zubů, dno a díra na šroub serva |
| dolní špička v1 až v3 | do P1 vůle jen 0,05 mm na stranu | 0,2 mm na stranu, spodní hrana sražená kvůli sloní noze |
| dolní špička v1 až v3 | jazýček zasahoval 0,17 mm do dvířek | mezera 0,25 mm |
| dolní špička v1 až v3 | díry na M4 jen Ø4,3 | Ø4,6 jako na trupech |

Dvířka mají navíc náběh 45° u spodních magnetů, aby nepotřebovala podpěry. Vnější tvar zůstal stejný.

## Složení

1. Límce a podpěry odřízni úplně, hlavně na kolejničkách a na konci dolní špičky, který jde do P1.
2. Páčka serva: vezmi stejný počet teček, jaký sedne u točítka nohou (1 = 0,08 mm, 2 = 0,14 mm, 3 = 0,20 mm vůle na stranu). Šroub serva si udělá díru blánou 0,4 mm ve dně.
3. Páka: čep Ø3 mm dlouhý 16 až 18 mm zasuň zleva přes ucho a páku do bloku. Díry jsou Ø3,5, páka se musí volně otáčet. Levý konec čepu zajisti kapkou lepidla, nic jiného ho nedrží.
4. Magnety Ø4 × 2 mm: 4 do špičky a 4 do dvířek proti nim. Dvě kapsy v dvířkách blíž ke středu (13 mm od osy) protějšek nemají, nech je prázdné. Před lepením zkontroluj polaritu.
5. Kolejničky přejeď brusným papírem a namaž, špička po nich musí jet volně. Vůle je 0,2 mm na stranu.
6. Před letem vyzkoušej odhoz na zemi, postup je v [odhoz_spicky.md](odhoz_spicky.md).

## Co je zkontrolované

- Průniky celé sestavy, šrouby M4, otáčení páčky 60 až 210° (nejméně 0,97 mm od P1), TVC ±5° s novými díly (nejméně 0,5 mm jako předtím).
- Vrstvy z PrusaSliceru: mosty, tenké stěny u magnetů, drážkování i podpěry.
- Pevnost vybrání v horní špičce spočítaná není.
- Servo TVC X v CADu zasahuje do lůžka v P1 o 1,5 mm³ (rozměr asi 6 × 1,5 mm). Je to tak už v původním CADu, možná bude potřeba lůžko trochu zapilovat.

Díly dělá `tools/cad/spicka_tisk_dily.py`, projekty `tools/cad/spicka_tisk.py`.

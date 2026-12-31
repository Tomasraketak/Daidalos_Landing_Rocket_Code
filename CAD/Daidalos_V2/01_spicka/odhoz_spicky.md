# Odhoz špičky: jak funguje a jak ho složit

Platné díly a tisk jsou v [spicka_tisk_navod.md](spicka_tisk_navod.md).

![Zajištěno, odjištěno, odjezd](odhoz_spicky.png)

- Motor s klapkami je otočený o 180° proti STEPu, klapky jsou při odhozu zavřené a TVC do 1° od středu (na 1,5° už páka i špička o klapky zavadí).
- Páka se musí zvednout o 31,5°. Klapky i jejich servo míjí nejméně o 2,1 mm, do stěny špičky narazí až při 62° (dřív to bylo 48° a zub se mohl odrazit zpět na nosník). Špička míjí klapky nejméně o 2,0 mm.
- Gumičku navlékni zevnitř na háček páky a druhý konec na páčku serva. Na páce má táhnout aspoň 6 až 7 N, návrh je 12 N (spočítáno, nezkoušeno). U kanálku pružiny v dolní špičce se o něj asi 1 mm opírá.
- Páčka serva: 0° = míří od páky dozadu. Zajištěno asi 80°, odjištěno asi 140°, otáčí se stranou ke středu rakety. To odpovídá 60° ve firmwaru (kanál 8, 1200 až 1800 µs). Jistější je zajistit na 40°. Mezi 165 a 195° vadí ucho serva, mezi 225 a 315° trup P1.
- Dvířka drží magnety Ø4 × 2 mm. Kolejničky namaž a odhoz nejdřív vyzkoušej na zemi.

Poloha 90 a 270° nevyšla: servo klapek naráží do dolní špičky a při TVC ±5° by z ní bylo potřeba vybrat asi 1 cm³ přímo ve vedení kolejničky a pružiny.

Tvar pro odhoz dělá `tools/cad/spicka_odhoz_v3.py`, poslední úpravy `tools/cad/spicka_tisk_dily.py`.

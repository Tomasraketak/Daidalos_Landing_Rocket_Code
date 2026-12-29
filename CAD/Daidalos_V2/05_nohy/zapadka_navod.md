# Západka pružiny v noze: pouzdro v4 a píst v6

[Zpět na díly](README.md). Je to výpočet a kontrola ve sliceru, vytištěné to zatím není.

![Původní a nová západka](zapadka_v3_v4.png)

## Proč se v3 sama uvolňovala
- Zub se opíral jen o 1,1 mm vysoké čelo a nad ním měl píst v5 sraženou hranu 50°. Když zub nedosedl o pouhých 0,3 mm, dostal se na tu hranu a sklouzl ven.
- Nedosedal snadno: píst měl v pouzdře vůli 0,4 mm místo 0,1 až 0,2 mm a zub byl v kapse jen s 0,2 mm místa na stranu.
- Rameno bylo v tahu, takže ho síla pružiny odkláněla ven.

Simulace kontaktu (2D, velké posuvy, tření, zaoblení rohů od trysky 0,6 mm):

| Zub nedosedl o | v1 povolí při | v3 povolí při | v4 s pístem v6 |
|---|---|---|---|
| 0 mm | 329 N | drží přes 400 N | drží přes 400 N |
| 0,3 mm | drží přes 400 N | 75 N | drží přes 400 N |
| 0,6 mm | 370 N | 69 N | drží přes 400 N |
| 0,9 mm | 67 N | 66 N | drží přes 400 N |

Tření 0,2, vůle 0,4 mm. V4 je počítaná s nedosednutím 0,4 / 0,8 / 1,0 mm. Pružina dá na posledním použitém zubu asi 244 N.
Při 40 náhodných kombinacích odchylek tisku (obrys ±0,12 mm, rohy 0,2 až 0,4 mm, vůle, nedosednutí do 0,9 mm, tření 0,05 až 0,35, měkčí plast) udržela 254 N v1 ve 20, v3 ve 4 a v4 ve všech 40 případech. V4 drží i bez tření.

## Co je jinak
- Rameno je otočené: kořen má u ústí a zub na volném konci. Pružina ho tlačí na vzpěr, a tím do kapsy. Čím větší síla, tím pevněji sedí.
- Zub pístu v6 má čelo na celou výšku, bez sražené hrany. Kapsa má 11 mm a zub 8,8 mm, takže se nezasekne o převislé vrstvy.
- Zub je v klidu o 0,4 mm níž než dno kapsy, takže vůli pístu dotlačí sám.
- Pouzdro je o 24 mm delší a asi o 3 g těžší. Zuby jsou po 7,5 mm jako dřív, volná pružina má píst na 2. kapse od zasunutého konce a stlačená (34,5 mm) na 7.

Pouzdro v4 a píst v6 patří k sobě. Se starým pístem v5 v4 při nepřesném tisku taky povolí (v jednom ze 40 případů).

## Uvolnění
Zasuň plochý šroubovák (čepel do 1,2 mm, šířka 5 až 6 mm) pod háček a pootoč. Podle simulace je potřeba pod háčkem 40 až 50 N bez pružiny a 100 až 150 N s pružinou stlačenou naplno. Když píst nejdřív trochu přitlačíš dovnitř, jde to lehčeji. Háček nezvedej víc než asi o 3 mm. Píst při uvolnění vystřelí, miř jím od sebe.

## Tisk
`zapadka_zkusebni_par.3mf` je jedno pouzdro a jeden píst (1 h 17 min, 47 g), `zapadka_4_nohy.3mf` celá sada (5 h 9 min, 189 g). MK4 s tryskou 0,6 mm, PETG, vrstva 0,32 mm, nastavení i podpěry jsou uvnitř. Díly leží na boku. Pod ramenem a zubem jsou vynucené podpěry. Než západku poprvé zkusíš, vylom je všechny, i ze štěrbiny pod ramenem, a ověř, že se rameno volně hýbe.

## Zkouška
1. Bez pružiny zacvakni píst na každý zub a zkus ho vytáhnout rukou.
2. S pružinou ho ve svěráku stlačuj zub po zubu a na každém ho nech chvíli stát. Stůj mimo osu pístu.
3. Na posledním zubu ho nech aspoň hodinu. PETG pod stálou silou povoluje, a to výpočet neobsahuje.

Píst nepouštěj najednou z polohy mezi zuby. Západka ho zachytí o nejbližší zub, ale náraz vychází přes 1000 N a na ten pevnost spočítaná není.

## Pevnost a kolize
MKP při 254 N: zub asi 28 MPa, kořen ramene 25 MPa (průměr v 0,75 mm kolem špičky), PETG vydrží odhadem 45 MPa. Pouzdro při vyklápění nenaráží do ničeho nového, mezery k trupu a bočním tyčím jsou stejné jako u v3 (0,7 a 3,8 mm). Pod pouzdrem platí dál červík místo šroubu s hlavou, viz [nohy_navod.md](nohy_navod.md).

Díly dělá `tools/cad/nohy_zapadka_v4.py`, projekty `nohy_zapadka_projekt.py`, simulace jsou v `tools/cad/zapadka_nohou/`.

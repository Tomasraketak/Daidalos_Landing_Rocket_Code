# Západka pružiny v noze: pouzdro v6 a píst v7

[Zpět na díly](README.md). Je to výpočet a kontrola ve sliceru, vytištěné to zatím není. Píst v7 patří k pouzdru v6 (pasuje i do v5), píst v6 do nich nepasuje.

![Pouzdro v5 a v6, řez zubem](zapadka_v5_v6.png)

## Proč v6: silnější rohy zubu
Zub drží píst jen za dva rohy. Ve v5 by na jediném rohu vyšlo 54 MPa, víc než odhad pevnosti PETG (45 MPa). Ve v6 má každý roh o 35 % větší opěrnou plochu (9,2 místo 6,8 mm²): oblouk nad pružinou je níž a pružina leží v mělkém žlábku ve dně. Píst v7 se nezměnil.

| Při 254 N | v5 | v6 |
|---|---|---|
| Zub, drží oba rohy | 31 MPa | 26 MPa |
| Zub, drží jen jeden roh | 54 MPa | 41 MPa |
| Rameno, drží jen jeden roh | 43 MPa | 37 MPa |
| Píst v7, oba rohy / jeden roh | nepočítáno | 21 / 42 MPa |
| Pružina projde volně, 400 náhodných tisků | 100 % | 99 až 100 % |

Žlábek ztenčil stěnu pod drážkou na vnější straně (184 mm) z 0,85 na 0,58 mm, v pruhu širokém asi 4 mm.

![Pouzdro v4 a v5, řez zubem](zapadka_v4_v5.png)

## Proč do v4 nešla zasunout pružina
Zub západky zasahoval 2,3 mm do dráhy pružiny (u v3 1,7 mm). Každý závit musel tuhé rameno zvednout a zub pak zapadl mezi závity. Kolem zubu prošel jen válec Ø11,7, pružina má Ø14,5.

## Co je jinak od v5
- Zub drží píst jen za rohy a střed má vybraný do oblouku. Pružina projde, aniž se západka pohne.
- Ústí a hrana stropu mají zkosený náběh, kulatá díra na konci má průměr 15,8 mm a nad ní větší rezervu na průvěs mostu.
- Rameno je širší a tenčí (14,6 × 3,9 mm), takže se zvedá asi stejnou silou jako dřív. Klíny u ústí zmenšují napětí v kořeni.
- Píst v7 má kapsy přes celou šířku. Princip západky, rozteč zubů 7,5 mm i uvolnění zůstaly z v4.

## Co vyšlo v simulacích
| Zkouška | v4 | v6 s pístem v7 |
|---|---|---|
| Největší válec, který projde (pružina Ø14,5) | Ø11,7 | Ø15,2 |
| Pružina projde volně, 400 náhodných tisků a pružin | 0 % | 99 až 100 % |
| Průchod podle drah trysky ze sliceru | nepočítáno | Ø15,1 projde |
| Drží 254 N, náhodné odchylky tisku | 40 ze 40 | 200 z 200 |
| Obrys ze sliceru bez tření, zub nedosedl o 1 mm | drží přes 400 N | drží přes 400 N |
| Páčení pod háčkem: volná / stlačená pružina | 40 až 50 / 100 až 150 N | 53 / 100 až 147 N |
| Napětí v zubu / kořeni ramene při 254 N | 28 / 25 MPa | 26 / 14 MPa |

Odchylky pro v6 byly tvrdší než u v4: obrys ±0,15 mm, rohy 0,2 až 0,4 mm, vůle pístu 0,2 až 0,65 mm, zub nedosedlý až o 1 mm, tření 0 až 0,35. PETG vydrží odhadem 45 MPa.

**Rezerva:** i když sílu nese jen jeden roh, vychází zub a píst na 41 a 42 MPa, tedy pod 45 MPa, ale jen těsně. Těch 45 MPa je odhad, ne měření tvého výtisku. Po prvních stlačeních se na oba rohy podívej.

## Uvolnění
Zasuň plochý šroubovák (čepel do 1,2 mm, šířka 5 až 6 mm) pod háček a pootoč. Když píst nejdřív trochu přitlačíš dovnitř, jde to lehčeji. Háček nezvedej víc než asi o 3 mm. Píst při uvolnění vystřelí, miř jím od sebe.

## Tisk
`zapadka_zkusebni_par.3mf` je jedno pouzdro a jeden píst (1 h 16 min, 46 g), `zapadka_4_nohy.3mf` celá sada (5 h 5 min, 185 g). MK4 s tryskou 0,6 mm, PETG, vrstva 0,32 mm, nastavení i podpěry jsou uvnitř. Díly leží na boku. Podpěry pod ramenem a zubem stojí rovnou na podložce, malá je i v mezeře u ústí. Než západku zkusíš, vylom je všechny a ověř, že se rameno volně hýbe.

## Zkouška
1. Zasuň do pouzdra samotnou pružinu. Má dojet až na konec bez páčení a zase vypadnout.
2. Bez pružiny zacvakni píst na každý zub a zkus ho vytáhnout rukou.
3. S pružinou ho ve svěráku stlačuj zub po zubu a na každém ho nech chvíli stát. Stůj mimo osu pístu.
4. Na posledním zubu ho nech aspoň hodinu. PETG pod stálou silou povoluje, a to výpočet neobsahuje.

Píst nepouštěj najednou z polohy mezi zuby. Západka ho většinou zachytí o další zub, ale náraz vychází přes 1000 N a na ten pevnost spočítaná není. Samotný píst (22 g) puštěný 16 mm před zubem v simulaci přeskočil všechny zuby (počítáno pro v4 a v5).

## Kolize
Mezery pouzdra a pístu k trupu a bočním tyčím jsou při vyklápění stejné jako u v4 (0,7 a 3,8 mm). Pod pouzdrem platí dál červík místo šroubu s hlavou, viz [nohy_navod.md](nohy_navod.md).

Díly dělá `tools/cad/nohy_zapadka_v6.py`, projekty `nohy_zapadka_projekt.py`, simulace jsou v `tools/cad/zapadka_nohou/`.

---

# Historie: pouzdro v4 a píst v6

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

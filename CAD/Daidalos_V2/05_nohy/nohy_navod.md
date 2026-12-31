# Nohy: tisk a zkouška pouzdra s pístem

[Zpět na díly](README.md). **Pouzdro v3 a píst v5 popsané níž už neplatí, vytištěné se samy uvolňovaly. Nahrazují je pouzdro v6 a píst v7: [zapadka_navod.md](zapadka_navod.md).**

 Všechno je to jen výpočet, vytištěné ani vyzkoušené to zatím není.

## Co se změnilo proti v1
Pružina stlačená na 33 mm tlačí silou 254 N. U původního pouzdra by se západka pod touto silou bez tření odklonila asi o 4,5 mm, zub má ale jen 2 mm. Pouzdro v2 má proto silnější západku a zuby s podkosem 10°, které se silou vtahují do sebe. Nejslabší zůstává kořen zubu, vychází asi 33 MPa, tedy zhruba 1,5násobná rezerva.

Verze v3 má stejnou západku i zuby, jen díra na pružinu a na tyč má nahoře šikmý strop místo kulatého, takže uvnitř nejsou podpěry. Pevnost v3 jsem znovu nepočítal, nad dírou zbývá 1,6 až 1,7 mm stěny. Pouzdro v3 a píst v5 patří k sobě, s díly v1 je nemíchej.

Píst v5 má osm stejných zubů jako v3 a po stranách plné lemy. U v3 lemy přerušovaly zářezy na horní a dolní hraně, ty jsou zaplněné. Podle MKP má píst při 800 N v pružině 14,7 MPa (v3 17,6, v4 bez lemů 18,1) a při 254 N v západce 14,0 MPa. Lemy nad zuby jsou mosty do 6 mm, blokátor podpěr v projektu 3MF je pokrývá taky.

![Píst v3 a v5](pist_v3_v5.png)

![Původní a upravené pouzdro](pouzdro_a_pist_v2.png)

## Tisk
Nejjednodušší je otevřít v PrusaSliceru hotové projekty ze složky `k_vyrobe`. Díly jsou rozmístěné a perimetry, výplň, podpěry i límce mají nastavené. Vyber k nim profil tiskárny MK4 s tryskou 0,6 mm, PETG a vrstvu 0,32 mm.

| Projekt | Co na něm je | Čas | PETG |
|---|---|---|---|
| `nohy_podlozka_1.3mf` | 4 pouzdra, 4 písty, 8 držáků bočních tyčí, drobné díly odjištění | 5 h 41 min | 202 g |
| `nohy_podlozka_2_patky.3mf` | 4 patky | 2 h 49 min | 84 g |
| `nohy_podlozka_3_lidar.3mf` | držák lidaru | 53 min | 14 g |

Dohromady asi 9 h 30 min a 300 g, z toho podpěry 9 g (dřív asi 11 h, 346 g a 55 g podpěr). Projekty dělá `tools/cad/nohy_tisk_podlozky.py`.

Kdo chce díly skládat sám, má je otočené v `*_poloha_tisku.stl`:

| Díl | Kusů | Poloha | Perimetry / výplň | Podpěry | Plocha na podložce |
|---|---|---|---|---|---|
| Pouzdro pružiny v3 | 4 | na boku, zub je vidět z profilu | 5 / 100 % | jen vně: pod okem, háčkem a západkou, uvnitř je zablokuj | 2018 mm² |
| Píst v5 | 4 | na boku | 5 / 100 % | jen pod kulatým čepem (0,2 g), v díře a v zubech je zablokuj | 1147 mm² |
| Držák boční tyče A a B v5 | 4 + 4 | na boku, díra na šroub nahoru | 4 / 100 % | ne, límec 2 mm | asi 265 mm² (dřív 50) |
| Patka v2 | 4 | nastojato, otvory na tyče dole | 4 / 40 % gyroid | ne, límec 5 mm | 152 mm² + límec |
| Drobné díly odjištění a podložka | po 1 | naplocho | 4 / 100 % | podle sliceru, límec 2 mm | |
| Držák lidaru | 1 | nastojato, špičkou nahoru | 2 / 5 % | ne, límec 5 mm | |

PrusaSlicer u patek a držáku lidaru nabídne zapnutí podpěr. U patky jde o krátké můstky 2 až 10 mm v otvorech na tyče, podpěry tam nejsou třeba. Nastojato by se západka pouzdra mohla utrhnout mezi vrstvami.

Patka při 500 N v hlavní tyči využije 42 % pevnosti mezi vrstvami. Když pružina dosedne na závity, síla skočí asi na 800 N a využití vychází na 67 %.

![Jak díly položit na podložku](tisk_poloha.png)

## Patka v2
Dutiny na tyče a otvory na pásku jsou na stejných místech jako u v1. Vnější tvar je hladký, objímky bočních tyčí jsou schované v těle a zadní konec je zaoblený. Čelní plocha ve směru letu je 728 místo 819 mm², tupých plošek proti proudu je o 22 % míň. Odpor vzduchu jsem nepočítal. Pevnost vyšla skoro stejná jako u v1.

![Patka v1 a v2](patka_v1_v2.png)

## Délky tyčí podle CADu
| Tyč | Průměr | Délka | Kusů |
|---|---|---|---|
| Hlavní, uhlíková trubka | 10/8 mm | 375 mm | 4 |
| Boční (A i B jsou stejné) | 6 mm | 405 mm | 8 |

Boční tyče jdou asi 42 mm do patky a 24 mm do držáku u trupu. Tyč B měla v CADu do 27. 12. 2026 omylem 369 mm a v patce by držela jen 5 mm, teď je opravená.

## Montáž a zkouška
1. Pod pružinu dej ocelovou podložku.
2. Karbonová tyč má v CADu v pístu pod sebou 24 mm prázdna, sílu by tak drželo jen lepidlo. Dej tam vložku, nebo tyč zasuň až na dno a nech ji o 24 mm delší.
3. Před letem stlač pružinu v pouzdru ve svěráku a nech ji zajištěnou aspoň hodinu. Stůj mimo osu pístu.
4. Nohy skládej s volnou pružinou. Se stlačenou je tyč asi o 41 mm krátká a nedosedne do patky.

## Kolize při vyklápění
Prošel jsem pohyb všech čtyř nohou od složení po zaklapnutí proti trupům P1 až P4, dvířkům, dolní špičce, motoru s klapkami (vychýlenému o ±5°), gumičce, lidaru a sousední noze v jiném úhlu. Je to výpočet z CADu, ne zkouška.

- **Držáky bočních tyčí:** v1 i v2 narazily do spodní hrany P1 už asi při 118°, hlavní tyč ale zapadne do patky až kolem 120°. V5 je hladký jako v1, jen má trubku o 0,4 mm tenčí, posunutou o 0,5 mm od hrany P1, a oko o 0,5 mm menší v poloměru. Při 120° má od P1 0,17 mm, dotkne se ho asi při 123°.
- **Pevnost krčku** (MKP s vlepenou karbonovou tyčí, PETG plná výplň, špička napětí v MPa):

| Zatížení | Původní v1 | v3 (neplatí) | v5 |
|---|---|---|---|
| Tlak v tyči 500 N | 16 | 33 | 19 |
| Páčení do strany 1 N·m | 10 | 16 | 11 |
| Ohyb ve směru vyklápění 1 N·m | 9 | 19 | 12 |

Nejmenší průřez krčku je 48 mm², u v1 skoro 50 mm², u v3 byl 39 mm². PETG vydrží ve vrstvě odhadem 45 MPa. Tyč proto zalep epoxidem až na dno díry.

![Držák v1, v4 a v5](drzak_v1_v4_v5.png)

![Držák v2 a v5 při zaklapnutí](drzak_v2_v5.png)

- **V CADu sedí oka držáků asi 1,2 až 1,6 mm vedle děr v P1.** Výpočet počítá s oky na čepu, jak budou ve skutečnosti.
- **Šrouby spoje P1 a P2:** pod složeným pouzdrem je jen 0,7 mm místa a u dvou protilehlých nohou je šroub skoro přesně pod ním (7° od osy nohy). Dej tam místo šroubu s hlavou červík M4×8, zašroubovaný do roviny s povrchem. Stejný dej i pod držák lidaru, kde by na hlavu zbylo 0,2 mm. Dohromady 3 kusy.
- Ostatní mezery: patka od P2 2,0 mm, držák lidaru od trupu 2,5 mm, gumička od pouzdra 3,6 mm mimo háček, boční tyče od P1 1,2 mm v krajní poloze, sousední nohy 5,9 mm, motor s klapkami aspoň 8 mm.
- Žlábek v patce je v CADu jen o 0,7 až 0,9 mm širší než tyč. Po vytištění zkus, že v něm tyč volně klouže, a když ne, obrus ho.

Výpočet je v `tools/cad/kolize_nohou/`, držáky dělá `drzaky_v5.py` a jejich pevnost počítá `pevnost_drzaku.py` tamtéž.

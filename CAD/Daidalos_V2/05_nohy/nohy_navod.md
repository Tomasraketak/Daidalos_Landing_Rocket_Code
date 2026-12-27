# Nohy: tisk a zkouška pouzdra s pístem

[Zpět na díly](README.md). Všechno je to jen výpočet, vytištěné ani vyzkoušené to zatím není.

## Co je na v2 jinak
Pružina stlačená na 33 mm tlačí silou 254 N. U původního pouzdra by se západka pod touto silou bez tření odklonila asi o 4,5 mm, zub má ale jen 2 mm. Pouzdro v2 má proto silnější západku a zuby s podkosem 10°, které se silou vtahují do sebe. Nejslabší zůstává kořen zubu, vychází asi 33 MPa, tedy zhruba 1,5násobná rezerva.

Pouzdro v2 a píst v2 patří k sobě, s díly v1 je nemíchej.

![Původní a upravené pouzdro](pouzdro_a_pist_v2.png)

## Tisk
Soubory `*_poloha_tisku.stl` ve složce `k_vyrobe` už jsou otočené správně, stačí je položit na podložku.

| Díl | Kusů | Poloha | Perimetry / výplň | Podpěry |
|---|---|---|---|---|
| Pouzdro pružiny v2 | 4 | na boku, zub je vidět z profilu | 5 / 100 % | ano, i uvnitř otvoru a pod západkou |
| Píst v2 | 4 | na boku | 5 / 100 % | ano |
| Držák boční tyče A a B | 4 + 4 | na boku, díra na šroub nahoru | 4 / 100 % | ano |
| Patka v2 | 4 | nastojato, otvory na tyče dole | 4 / 40 % gyroid | jen od podložky, límec 5 mm |
| Drobné díly odjištění a podložka | po 1 | naplocho | 4 / 100 % | podle sliceru |
| Držák lidaru | 1 | nastojato, špičkou nahoru | 2 / 5 % | ne, límec 5 mm |

Nastojato by se západka pouzdra mohla utrhnout mezi vrstvami. Odhad pro MK4 s tryskou 0,6 mm a vrstvou 0,32 mm: pouzdra, písty a držáky 7 h 5 min a 241 g, čtyři patky 3 h 5 min a 91 g, držák lidaru 53 min a 14 g, dohromady asi 11 hodin a 346 g PETG i s podpěrami.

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

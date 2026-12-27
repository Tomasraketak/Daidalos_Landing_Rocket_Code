# Nohy: tisk a zkouška pouzdra s pístem

[Zpět na díly](README.md). Všechno je to jen výpočet, vytištěné ani vyzkoušené to zatím není.

## Co je na v2 jinak
Pružina stlačená na 33 mm tlačí silou 254 N. U původního pouzdra by se západka pod touto silou bez tření odklonila asi o 4,5 mm, zub má ale jen 2 mm. Pouzdro v2 má proto silnější západku a zuby s podkosem 10°, které se silou vtahují do sebe. Nejslabší zůstává kořen zubu, vychází asi 33 MPa, tedy zhruba 1,5násobná rezerva.

Pouzdro v2 a píst v2 patří k sobě, s díly v1 je nemíchej.

![Původní a upravené pouzdro](pouzdro_a_pist_v2.png)

## Tisk
- PETG, 100% výplň nebo aspoň 5 stěn.
- Pouzdro i píst polož na bok, aby byl zub vidět z profilu. Nastojato by se západka mohla utrhnout mezi vrstvami.
- Podpory dej do otvoru a pod západku pouzdra.
- Držáky vzpěr tiskni také na boku.
- Patku v2 tiskni nastojato ze souboru `patka_v2_poloha_tisku.stl`, 4 perimetry a výplň 40 %. Vyjde na 20 g a asi 2 g podpěr, přidej límec (brim). Při 500 N v hlavní tyči využije 42 % pevnosti mezi vrstvami. Na boku by byla ještě pevnější, ale podpěry mají 6 až 8 g a jsou na vnější ploše.

![Jak díly položit na podložku](../../../docs/img/vysledky/tisk-orientace.png)

Na obrázku je ještě tvar v1, poloha je stejná.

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

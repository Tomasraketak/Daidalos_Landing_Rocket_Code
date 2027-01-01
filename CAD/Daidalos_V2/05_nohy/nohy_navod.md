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
| `odjisteni_nohou.3mf` | jen pin a točítko odjištění, vrstva 0,2 mm (jinak jsou i na podložce 1) | asi 10 min | 2 g |
| `nohy_podlozka_2_patky.3mf` | 4 patky s podpěrou pod rohy | asi 3 h | 87 g |
| `nohy_podlozka_3_lidar.3mf` | držák lidaru | 56 min | 15 g |

Dohromady asi 9 h 30 min a 300 g, z toho podpěry 9 g (dřív asi 11 h, 346 g a 55 g podpěr). Projekty dělá `tools/cad/nohy_tisk_podlozky.py`.

### Mosty
Se 4 až 5 perimetry kreslil slicer ve vrstvě stropu nad dírou smyčky do vzduchu a mosty se neměly čeho chytit. U pouzdra pružiny kvůli tomu vedly podél díry přes 80 mm. Projekty proto mají v té jedné vrstvě modifikátor „most, 1 perimetr“: mosty jdou napříč od stěny ke stěně, u pouzdra asi 14 mm. Všechny ostatní vrstvy mají perimetry jako dřív.

| Díl | Vrstva s jedním perimetrem začíná ve výšce |
|---|---|
| Pouzdro pružiny v3 | 17,74 mm |
| Patka v2 | 6,4, 39 a 49 mm |

![Podpěra v patce](tisk_patka_sloupek.png)

![Strop díry předtím a teď](tisk_mosty.png)

Modifikátory jsou vysoké 0,32 mm a počítají s touhle výškou vrstvy. Dva rohy patky začínají ve výšce 39 mm ve vzduchu. Projekt má pod nimi vynucené podpěry ze sliceru, jinde na patce žádné nejsou. Uzavírací poloměr podpěr je 6 mm a mají obvodovou linku, aby se obě spojily do jednoho sloupku přes otvor na tyč. Sloupek stojí na límci a odlomí se s ním. Pokud tiskneš patku mimo projekt, dej tam podpěry sám. U držáků bočních tyčí zůstaly 4 perimetry, protože smyčky na konci díry na tyč mají ve vzduchu jen 3 až 9 mm a jeden perimetr tam mosty nezlepšil. Držák lidaru má novou podpěru pod přední stěnkou, která ve výšce 36 mm začínala ve vzduchu.

Kdo chce díly skládat sám, má je otočené v `*_poloha_tisku.stl`:

| Díl | Kusů | Poloha | Perimetry / výplň | Podpěry | Plocha na podložce |
|---|---|---|---|---|---|
| Pouzdro pružiny v3 | 4 | na boku, zub je vidět z profilu | 5 / 100 %, strop díry 1 perimetr | jen vně: pod okem, háčkem a západkou, uvnitř je zablokuj | 2018 mm² |
| Píst v5 | 4 | na boku | 5 / 100 % | jen pod kulatým čepem (0,2 g), v díře a v zubech je zablokuj | 1147 mm² |
| Držák boční tyče A a B v5 | 4 + 4 | na boku, díra na šroub nahoru | 4 / 100 % | ne, límec 2 mm | asi 265 mm² (dřív 50) |
| Patka v2 | 4 | nastojato, otvory na tyče dole | 4 / 40 % gyroid, stropy děr 1 perimetr | jen pod rohy ve výšce 39 mm, límec 5 mm | 152 mm² + límec |
| Drobné díly odjištění a podložka | po 1 | naplocho | 4 / 100 % | podle sliceru, límec 2 mm | |
| Držák lidaru | 1 | nastojato, špičkou nahoru | 2 / 5 % | jen pod přední stěnkou od výšky 36 mm, límec 5 mm | |

PrusaSlicer u patek může nabídnout zapnutí podpěr. U patky jde o krátké můstky 2 až 10 mm v otvorech na tyče, tam podpěry nejsou třeba. Nastojato by se západka pouzdra mohla utrhnout mezi vrstvami.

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

## Odjištění gumičky v P3
Gumička má oba konce zaháknuté na pinu a obtáčí všechny čtyři patky. Servo pin zatáhne pod povrch trupu a stěna z něj konce stáhne.

![Pin a točítko v1 a v2](odjisteni_v2.png)

U v1 se pin mohl ve vedení vzpříčit, i když se tahy obou konců vyrovnaly: servo ho tlačí mimo osu a čep navíc drhnul v drážce. V2 má na čepu ložisko a trup P3 zůstává stejný. Je to výpočet, ne zkouška:

| Největší tření pinu ve vedení, při kterém se zasune | v1 | v2 |
|---|---|---|
| gumička 5 N | 0,28 | přes 1 |
| gumička 10 N | 0,24 | 0,92 |
| gumička 16 N | 0,18 | 0,61 |

Tištěný PETG po PETG odhadujeme na 0,2 až 0,4. Počítá se s polovinou momentu serva při 7,4 V.

Potřebuješ ložisko 3×6×2,5 mm, šroub M3×8 s půlkulatou nebo válcovou hlavou a původní šroub serva. Jeho hlava smí mít nejvýš Ø5,2 × 1,8 mm.

![Pořadí montáže](odjisteni_montaz.png)

Všechno se vkládá od spoje s P2. V CADu jde tohle pořadí složit bez kolize, na skutečných dílech vyzkoušené není.

1. Servo přišroubuj do P3 a pulz nastav na 1500 µs.
2. Točítko nasaď tak, aby rameno mířilo kolmo na pin, na tu stranu od osy serva, kde leží vedení pinu (jako na obrázku), a přitáhni ho šroubem serva. Tenkou blánu uvnitř otvoru předtím propíchni. Vytiskni `odjisteni_tocitko_3_velikosti.3mf` a použij nejtěsnější kus, který jde na hřídel natlačit a neprotáčí se: 1 tečka má vůli 0,08 mm na stranu, 2 tečky 0,14 mm a 3 tečky 0,20 mm. Starší verze měly vůli jen asi 0,05 mm a po vytištění na servo nešly.
3. Pin vlož od spoje s P2 posunutý asi o 8 mm víc dovnitř, spusť ho okem na točítko a prostrč ho vedením ven. Ložisko ještě nenasazuj, oko pinu by přes něj neprošlo. Musí v něm klouzat vlastní vahou, jinak ho obrus.
4. Do oka pinu vlož ložisko, ať dosedne na čep točítka, a zajisti ho šroubem M3×8 do ramene točítka. Točítko (od v3) má nahoře 1 mm díry Ø3,3 a náběh, šroub se do něj postaví rovně a závit si vyřízne sám v Ø2,8. Závit si vyřízni předem bez ložiska a pinu, šroubem jednou dovnitř a ven. Šroub drží jen vnitřní kroužek, ložisko se musí volně točit.

   ![Díra pro šroub v točítku v2 a v3](tocitko_v3_dira.png)

5. Nastav `srv.legs_stow_us` 1100 a `srv.legs_deploy_us` 1900. Pin pak vyčnívá 5,5 mm a uvolněný je 3 mm pod povrchem. S 1200 a 1800 µs je to 4,5 a 2,1 mm.
6. Konce gumičky dej na pin jako utažené očko a svazek nech užší než 4 mm. Pin nemá na konci okraj a gumičky ho táhnou asi 14° ven, drží je jen tření.
7. Před letem zkus uvolnění 20×, z toho několikrát s vybitou baterkou a s mokrou gumičkou.

Díly dělá `tools/cad/odjisteni_nohou_v2.py`.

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

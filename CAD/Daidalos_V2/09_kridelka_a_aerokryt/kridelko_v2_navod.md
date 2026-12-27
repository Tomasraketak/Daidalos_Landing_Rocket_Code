# Křidélko v2 (rozpětí 110 mm): tisk a montáž

Jeden kus, soubory jsou v `k_vyrobe/`. Patří k němu trup `trup_kridelek_v11`. [Zpět na díly](README.md)

![Poloha při tisku a montáž](kridelko_v2_montaz.png)

## Tisk (PETG, MK4, tryska 0,6)
- `kridelko_v2.3mf` 4×: jedno křidélko a dvě rozpěrky. Tiskárnu, filament a vrstvu 0,2 mm vyber v PrusaSliceru, zbytek je uložený u dílů.
- Křidélko stojí koncem čepu na podložce, širokou plochou podél osy Y tiskárny, aby se při pohybu podložky co nejmíň kývalo.
- Podpory jen z podložky (sahají pod kořen, 16 mm vysoko), límec 8 mm. Bez obojího slicer hlásí špatnou přilnavost.
- 3 perimetry, výplň 15 % gyroid, u čepu a tyče plná výplň (modifikátor do výšky 50 mm).
- Kvůli spojení vrstev: tryska u horní meze pro daný filament a co nejmenší chlazení. Vršek listu je malý, tak nech zapnuté zpomalení krátkých vrstev.
- Podle sliceru 56 g i s podporami a necelé 3 hodiny na kus (obecný profil, ne přímo MK4).

## Na jedno křidélko
Závitová tyč M4 8.8 (nebo nerez A2-70) délky 51 mm, matice M4, velká podložka M4 (vnější Ø12), ložisko 10×22×6, epoxid.

## Montáž
1. Odstraň podpory a kořen zabruš do roviny. Zkus čep v ložisku a páku na hranolu.
2. Díru a tyč odmasti, do díry dej epoxid a tyč zvolna zašroubuj, ať má kudy odejít vzduch. Z čepu má koukat 6,4 mm. Nech vytvrdit.
3. Ložisko zatlač zevnitř trupu až ke stěně a vnější kroužek pojisti kapkou lepidla.
4. Na čep dej vnější rozpěrku 3,15 mm a křidélko zasuň zvenku. Zevnitř nasaď rozpěrku 2,6 mm, páku, podložku a matici. Dotáhni lehce, zajisti lepidlem na závity; to nesmí na plast.

## Co je spočítané
- Vnější tvar listu je shodný s modelem pro CFD. Pohyb ±19° je bez kolize, páka serva jde 0,17 mm od trupu.
- Ohyb při 35 N (odhad pro 80 m/s), tah mezi vrstvami v čepu: s tyčí nejvýš 18 MPa (na hraně ložiska výpočet dává místně 29 MPa), bez tyče 49 MPa.
- Pevnost PETG mezi vrstvami: 43 MPa v datovém listu PolyLite PETG (plná výplň, vypnuté chlazení), https://polymaker.com/wp-content/uploads/lana-downloads/PolyLite_PETG_TDS_EN_V5.4.pdf. Pro tvůj filament změřená není; pro běžný tisk s chlazením je rozumné počítat jen s 25 MPa (odhad).
- Tyč asi 300 MPa z 640 MPa meze kluzu pro 8.8. Špička listu se prohne asi 3,5 mm.
- Krut 0,7 N·m (odhad síly serva přes převod): smyk v hranolu pro páku do 5 MPa, v přechodu místně 14 MPa.
- Výpočet bere list jako plný a lepení jako dokonalé. Rázy a dopad na zem v něm nejsou.

## Ložisko v kulaté stěně
Čelo ložiska je 48,3 mm od osy rakety. Stěna je kulatá, takže výš se ložisko Ø22 nevejde: lůžko ve verzích v3 a v4 ji po stranách prořízlo. Rozpěrky 4,3 a 1,45 mm patřily k nim, k v5 a novějším nesedí.

![Řez napříč raketou](trup_kridelek_lozisko.png)

## Když už je vytištěný starší trup v2
Díru ve stěně zvětši z 10 na 13,2 mm. Lůžko ložiska má Ø 23,5 mm a ložisko 22 mm, takže ho vystřeď a zalij epoxidem.

## Středicí kroužky motoru
Trup má od v6 oba kroužky v jednom kusu se žebry, díra je Ø45,4 mm na trubku motoru Ø45. Zadní kroužek zasahuje do aerokrytu s vůlí 0,25 mm na stranu. Trup tiskni zadním koncem (k aerokrytu) dolů: zadní žebra a kroužek pak leží na podložce a podpory potřebují jen přední.

![Kroužky v trupu](trup_kridelek_krouzky.png)

## Žebra u ložisek
Křidélko tlačí na stěnu trupu přes jedno ložisko a snaží se ho vyklopit do strany. Síť žeber u spoje s P4 je na to moc daleko, výpočet s ní i bez ní vyšel skoro stejně. Od v7 je proto pod ložisky celé obvodové žebro a vedle každého ložiska oblouk, dohromady 8,8 g. Spodní strany jsou pod 45°, při tisku zadním koncem dolů nepotřebují podpory.

| Síla na jedno křidélko | Náklon ložiska v6 | Náklon ložiska v7 | Tah mezi vrstvami stěny v6 | v7 |
|---|---|---|---|---|
| 11 N (nejvíc v simulaci letu do 200 m) | 2,3° | 0,5° | 7 MPa | 2,5 MPa |
| 20 N (přetažené křidélko, 57 m/s) | 4,2° | 0,8° | 13 MPa | 4,5 MPa |
| 35 N (rezerva) | 7,3° | 1,5° | 22 MPa | 8 MPa |

Metoda konečných prvků, PETG 1700 MPa, trup vetknutý u spoje na P4, bez aerokrytu, serv a jejich držáků. Na rázy při dopadu to neplatí.

![Žebra u ložisek](trup_kridelek_zebra.png)

## Kalibrace nuly křidélek
Trup (od v8) má nad náběžnou hranou každého křidélka rysku (drážka 1,2 × 0,5 mm, dlouhá 20 mm). Křidélko je v nule, když je střed jeho zakulacené hrany přesně proti rysce. Výchylka 1° posune hranu o 0,7 mm. Rysku jde zvýraznit fixem.

![Rysky nad křidélky](trup_kridelek_rysky.png)

## Isogrid bez podpěr
Trup (od v9) má pod každým ze šesti spodních uzlů isogridu klín, který vyrůstá ze stěny do špičky. Při tisku zadním koncem dolů tak uzly nepotřebují podpěry.

![Začátek isogridu](trup_kridelek_isogrid.png)

## Vůle v celém rozsahu křidélek
Spočítáno na modelu trupu v11 po 1° pro ±19°, bez výrobních tolerancí a kabelů:

| Díl | Nejmenší mezera |
|---|---|
| Táhlo od trupu | 2,25 mm (stěna), 3,8 mm (obvodové žebro) |
| Páka křidélka od obvodového žebra | 1,8 mm |
| Páka křidélka od lůžka ložiska a stěny | 0,5 mm (stálá, drží ji rozpěrka) |
| Páka serva v2 od trupu | 0,57 mm (v1 jen 0,16 mm) |
| Křidélko od trupu | 0,65 mm (stálá) |

Kolize není ani při přejetí na −20° a +20° (v10) a na −25° a +21° (v9). Nad +24° už táhlo a páka serva nevycházejí geometricky a mechanismus se zasekne, proto křidélko nepouštět přes ±21°.

## Tisk trupu s málo podpěrami
Trup v11 se tiskne zadním koncem dolů a podpěry potřebuje jen pod horními držáky serv, ve stropu lůžek ložisek a drobně jinde.

![Podpěry v9 a v10](trup_kridelek_podpery.png)

- Přední kroužek motoru drží 8 šikmých vzpěr a je asi o 35 mm blíž ke špičce (y 713 až 730 místo 751 až 761). Vzpěry se do něj plynule rozšiřují. Verze v10 tam měla po stranách vzpěr schod 0,9 mm bez opory. Díra Ø45,4 mm zůstala.
- Pod spodními držáky serv a pod lůžky ložisek jsou klíny. Matky serv se do spodních držáků zasouvají zezadu kanálkem v klínu.
- Díry šroubů spoje a otvory na čepy křidélek mají strop do špičky.

| PrusaSlicer 2.7.2, tryska 0,6, vrstva 0,32, 3 perimetry, 20 % gyroid | v9 | v11 |
|---|---|---|
| Trup bez podpěr | 161,5 g | 166,5 g |
| Podpěry „přiléhavé“ (snug) | 120 g | 14 g |
| Podpěry organické | 96 g | 43 g (v10) |
| Čas s přiléhavými podpěrami | 10 h 41 min | 9 h 2 min |

Práh převisu pro podpěry nech na 40°. Při 47° slicer začne podpírat celý isogrid a podpěry vyjdou na 138 g.

![Vzpěry předního kroužku](trup_kridelek_vzpery.png)

Pevnost (FEM na zjednodušeném modelu, PETG 1700 MPa):
- Náklon ložiska při 35 N na křidélko 1,35° (počítáno na v10, v9 1,42°).
- Přední kroužek při 50 N do strany, když mu trubka motoru nedovolí se naklonit: posun 0,24 mm (v9 0,48 mm), podél osy 0,08 mm (v9 0,24 mm). Místní špička tahu 15 MPa, v9 10 MPa.
- Kdyby se kroužek mohl volně naklánět, vyjde posun 0,63 mm (v9 0,48 mm). V raketě trubka prochází oběma kroužky, takže to nenastane.
- Síla 50 N je zvolená pro porovnání, ne změřená.

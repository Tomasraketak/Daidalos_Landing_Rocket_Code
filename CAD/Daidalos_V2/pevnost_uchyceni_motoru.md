# Pevnost uchycení startovacího a přistávacího motoru

Platí pro `trup_P4_v8` i `trup_P4_v9`, který má navíc jen lůžko konektoru 10 cm od přepážky (kapitola P4 v8; ostatní tabulky P4 jsou pro starší verze), `tvc_ram_osy_Y_v3`, hotové čepy `cep_X` a `cep_Y`, `tvc_drzak_motoru_v2` (v3 vychází u ložisek stejně) a `trup_P1_v5`. Je to výpočet, nic z toho není vytištěné ani zatížené.

![Staré a nové díly](pevnost_uchyceni_motoru.png)

Na obrázku je ještě rám v2 s delším čepem. Čepy už jsou ale vyrobené v původní délce, proto platí rám v3.

## Zadání

- Síla 300 N. Naměřené maximum startovacího motoru je 269 N, model přistávacího dává 272 N.
- Pevnost mezi vrstvami 15 MPa: PETG tištěné nastojato a neupravené má podle [měření](https://pmc.ncbi.nlm.nih.gov/articles/PMC7918060) 15,3 MPa. Ve vrstvě počítám 30 MPa, smyk mezi vrstvami 12 MPa (odhad).
- Skořepina podle počtu perimetrů, uvnitř řídká výplň. Lineární výpočet, napětí je průměr v kouli 0,8 mm.
- Motor buď dosedne po celém lemu zátky, nebo jen na čtvrtině obvodu (křivé dosednutí, nejhorší případ).

## Startovací motor, přepážka P4

Číslo je využití pevnosti mezi vrstvami při 300 N. Rezerva je 100 děleno tímto číslem.

| Verze | Celý lem | Jen čtvrtina lemu | Posun |
|---|---|---|---|
| v3, rovná deska 8 mm (2 perimetry) | 17 % | 41 % | 0,12 mm |
| v4, jen kužel (2 perimetry) | 17 % | 52 % | 0,14 mm |
| v4, jen kužel (4 perimetry) | 16 % | 42 % | 0,11 mm |
| **v5, kužel a žebra (3 perimetry)** | **13 %** | **37 %** | **0,09 mm** |

U v4 tah motoru roztahoval kužel přesně napříč vrstvami. Kdyby se jedna vrstva odlepila dokola, nic dalšího by motor nedrželo. Ve v5 proto stojí na kuželu šest žeber, která motor opírají o stěnu na tlak. S celou vrstvou odříznutou ve výšce y = 651 nebo 656 mm unesou 300 N při využití 62 a 69 %. Při křivém dosednutí v tomhle stavu vychází 120 a 87 %, tam už záruka není.

Skutečně nanesená plocha v nejslabší vrstvě podle G-kódu je u v5 asi 800 mm², u v4 590 mm².

## P4 v8: trychtýř z horní strany lůžka

![Řez v7 a v8](trychtyr_P4_v8.png)

Na lůžku stojí prstenec r 17 až 25,8 mm přímo nad zátkou a z něj vychází trychtýř. Motor tak tlačí přímo do něj, trychtýř nevisí jen na boku lůžka. Do stran drží lůžko devět žeber 2 mm.

Využití pevnosti mezi vrstvami při 300 N, 3 perimetry (hrubá síť, stejná pro všechny):

| Varianta | Celý lem | Čtvrtina lemu u okna | Čtvrtina u žebra | Posun při čtvrtině |
|---|---|---|---|---|
| v7: trychtýř z boku, 6 žeber | 15 % | 37 % | 36 % | 0,26 mm |
| v7 s plným lůžkem | 15 % | 34 % | 25 % | 0,18 mm |
| shora, 6 žeber | 12 % | 32 % | 36 % | 0,20 mm |
| shora, 6 žeber, plné lůžko | 12 % | 30 % | 19 % | 0,15 mm |
| shora, 9 žeber | 12 % | 37 % | 37 % | 0,18 mm |
| shora, 9 žeber, stěna 2,0 / 3,0 mm | 13 / 11 % | 38 / 35 % | 34 / 33 % | 0,20 / 0,18 mm |
| **v8: shora, 9 žeber, stěna 2,4, plné lůžko** | **11 %** | **20 %** | **18 %** | **0,13 mm** |

Jemnější síť dává u v8 11, 18 a 17 %. Rezerva je tedy asi 5× i při křivém dosednutí. Tlustší stěna skoro nepomáhá, rozhoduje plná výplň lůžka a žebra.

Odlepená vrstva: zkoušeno ve 12 výškách od y 619 do 676 při křivém dosednutí, vrstva přenáší jen tlak a tření. Nejhorší využití zbytku dílu je 22 %.

Proražení (ruční odhad, smyk 12 MPa): vytrhnout lůžko z trychtýře i bez žeber by chtělo asi 7 kN, tj. přes 20× tah motoru. Totéž platilo i pro v7.

Výpočet je lineární, bez isogridu, rázu a ohřevu.

## Obrácený trychtýř (P4 v7)

![Řez v6 a v7](trychtyr_P4.png)

Ve v4 až v6 se trychtýř rozšiřoval k motoru a tah ho roztahoval napříč vrstvami. Ve v7 se rozšiřuje ke špičce, takže tah vrstvy trychtýře přitlačuje k sobě. Stejná síť a stejné zadání pro obě verze (3 perimetry):

| 300 N | v6 (počítáno jako v5) | v7 |
|---|---|---|
| Celý díl, dosednutí po celém lemu | 15 % | 16 % |
| Celý díl, dosednutí na čtvrtině | 38 % | 38 % |
| Průměrné napětí napříč vrstvami v trychtýři | tah 0,17 MPa | tlak 0,12 MPa |
| Odlepená vrstva v polovině trychtýře: kolik se jí rozevře | 94 % | 2 % |
| Totéž, využití zbytku při celém lemu / čtvrtině | 24 / 54 % | 15 / 40 % |
| Posun lůžka | 0,10 mm | 0,12 mm |

U nepoškozeného dílu jsou verze stejně pevné, rozdíl je až při špatně spojené vrstvě. Odlepená vrstva v modelu přenáší jen tlak (a tření), hrubší síť. Místní tah zůstává v lůžku při křivém dosednutí zátky a v žebrech pod trychtýřem. Oproti modelu má díl rovný spodek lemu lůžka. Hmotnost dílu je stejná (214,8 g plného materiálu proti 214,2 g).

## Přistávací motor a kardan

| Místo | Výsledek při 300 N | Rezerva |
|---|---|---|
| Čepy Ø5 z hliníku | ohyb asi 60 MPa | asi 4× u 6082-T6 (mez kluzu asi 250 MPa) |
| Držák motoru `tvc_drzak_motoru_v2`, u ložisek X | 51 % mezi vrstvami, při křivém dosednutí 104 % | 2×, při křivém dosednutí žádná |
| Rám v1, díra čepu X 5,5 mm | místně přes pevnost, čep se vyviklá | asi 1,8× do úplného vymáčknutí díry |
| **Rám v3, hotový čep, hlava v těsné kapse** | u okraje díry místně 180 % (v1 234 %), jinde 75 % | asi 3,3× do vymáčknutí díry |
| Rám v2, díra 9,6 mm (potřeboval by delší čep) | u okraje díry 95 %, jinde 50 % | asi 4× do vymáčknutí díry |
| Bloky čepu Y v P1 | místně u ústí díry 140 % (plast se tam otlačí) | asi 5× do vymáčknutí díry |

Vymáčknutí díry je ruční odhad s tlakem 50 MPa. Držák jsem počítal s pevností PETG, HT-PLA mívá mezi vrstvami spíš víc.

Rám v3 drží čep v díře Ø5,1 a jeho hlavu Ø10 v kapse Ø10,1 na obou stranách. Čep při montáži zalep do rámu epoxidem, ale jen v rámu, do ložiska se lepidlo dostat nesmí. Lepení ve výpočtu není.

Rám při TVC Y od −6 do +4,6° do ničeho nového nenarazí, počítáno na větším rámu v2 i s hlavou čepu.

## Co znamená křivé dosednutí zátky

Zátka se má o lůžko opřít celým obvodem. Když je plast nerovný nebo motor stojí nakřivo, dotkne se jen kouskem obvodu a celých 300 N jde do jednoho místa. Počítal jsem s čtvrtinou obvodu. Napětí je tam asi dvojnásobné a u držáku přistávacího motoru vyjde právě na mezi pevnosti (104 %). Neznamená to, že určitě praskne, ale že už nezbývá rezerva. Pomůže rovné lůžko bez zbytků podpěr a kroužek z korku 1 mm pod zátkou.

## Pojištění táhel os X a Y

Táhla dosud držela na čepech jen třením a táhlo Y nemělo u rámu žádnou pojistku. Na konec každého ze čtyř čepů teď patří `krytka_tahla_M3_v2` a zápustný šroub M3×10 (DIN 7991) do díry Ø2,6 mm.

![Krytky na táhlech](03_tvc_a_motor_pristani/tahla_pojistka.png)

Šroub si závit vyřízne sám, dotahuj ho jen lehce rukou. Krytka se opře o konec čepu a táhlo pod ní má 0,3 až 0,5 mm vůli, takže se otáčí volně. Táhlo Y nasaď na rám a na páku ještě před nasazením páky na servo. V celém rozsahu TVC krytky do ničeho nenarazí, nejblíž je krytka u páky X, 1,9 mm od trupu při TVC Y +4,6°.

## Teplo

Při hoření 3,5 s se zátka podle odhadu ohřeje asi na 50 až 150 °C (přestup tepla neznám). Plast pod ní změkne do konce tahu nejvýš do 0,5 mm, do 30 s až do 2 mm z 8. Kroužek z korku nebo lepenky 1 mm mezi zátkou a lůžkem tomu zabrání a zároveň vyrovná křivé dosednutí.

## Jak tisknout

- P4: aspoň 3 perimetry, lépe 4. Teplotu trysky spíš na horní mez filamentu a málo chlazení, ať vrstvy drží.
- Rám a držák motoru: 5 a 4 perimetry, výplň aspoň 60 %.

## Zkouška před letem

Postav P4 špičkovým koncem na stůl a zatlač na lůžko přes zátku silou 45 kg (1,5násobek tahu 300 N), třeba na osobní váze. Stejně zkus držák motoru v kardanu zasazený v P1. Bez téhle zkoušky je rezerva jen vypočítaná.

Výpočet nepočítá s roztržením motoru ani s vystřelením trysky.

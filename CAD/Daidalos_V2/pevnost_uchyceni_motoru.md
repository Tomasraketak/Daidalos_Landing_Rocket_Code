# Pevnost uchycení startovacího a přistávacího motoru

Platí pro `trup_P4_v5`, `tvc_ram_osy_Y_v2`, `cep_X_v2`, `cep_Y`, `tvc_drzak_motoru` a `trup_P1_v5`. Je to výpočet, nic z toho není vytištěné ani zatížené.

![Staré a nové díly](pevnost_uchyceni_motoru.png)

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

## Přistávací motor a kardan

| Místo | Výsledek při 300 N | Rezerva |
|---|---|---|
| Čepy Ø5 z hliníku | ohyb asi 60 MPa | asi 4× u 6082-T6 (mez kluzu asi 250 MPa) |
| Držák motoru `tvc_drzak_motoru`, u ložisek X | 51 % mezi vrstvami, při křivém dosednutí 104 % | 2×, při křivém dosednutí žádná |
| Rám v1, díra čepu X 5,5 mm | místně přes pevnost, čep se vyviklá | asi 1,8× do úplného vymáčknutí díry |
| **Rám v2, díra 9,6 mm** | u okraje díry 95 %, jinde 50 % | 2×, vymáčknutí díry asi 4× |
| Bloky čepu Y v P1 | místně u ústí díry 140 % (plast se tam otlačí) | asi 5× do vymáčknutí díry |

Vymáčknutí díry je ruční odhad s tlakem 50 MPa. Držák jsem počítal s pevností PETG, HT-PLA mívá mezi vrstvami spíš víc.

Rám v2 při TVC Y od −6 do +4,6° do ničeho nového nenarazí, počítáno i s hlavou čepu.

## Teplo

Při hoření 3,5 s se zátka podle odhadu ohřeje asi na 50 až 150 °C (přestup tepla neznám). Plast pod ní změkne do konce tahu nejvýš do 0,5 mm, do 30 s až do 2 mm z 8. Kroužek z korku nebo lepenky 1 mm mezi zátkou a lůžkem tomu zabrání a zároveň vyrovná křivé dosednutí.

## Jak tisknout

- P4: aspoň 3 perimetry, lépe 4. Teplotu trysky spíš na horní mez filamentu a málo chlazení, ať vrstvy drží.
- Rám a držák motoru: 5 a 4 perimetry, výplň aspoň 60 %.

## Zkouška před letem

Postav P4 špičkovým koncem na stůl a zatlač na lůžko přes zátku silou 45 kg (1,5násobek tahu 300 N), třeba na osobní váze. Stejně zkus držák motoru v kardanu zasazený v P1. Bez téhle zkoušky je rezerva jen vypočítaná.

Výpočet nepočítá s roztržením motoru ani s vystřelením trysky.

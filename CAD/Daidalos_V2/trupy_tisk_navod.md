# Tisk trupů P1 až P4 s málo podpěrami

Platí pro `trup_P1_v5`, `trup_P2_v5`, `trup_P3_v4` a `trup_P4_v4`. Skript, který je udělal ze starších verzí, je `tools/cad/trupy_podpery.py`.

![Před a po](trupy_podpery.png)

Nahoře jsou staré díly, dole nové, natočené tak, jak leží na podložce. Červené plochy visí ve vzduchu.

| Trup | Dolů na podložku | Podpěry před | Podpěry teď | Trup před | Trup teď | Tisk před | Tisk teď |
|---|---|---|---|---|---|---|---|
| P1 | konec ke špičce (s uchy nohou) | 85 g | 11 g | 239 g | 244 g | 14 h 3 min | 12 h 10 min |
| P2 | konec k P3 | 87 g | 65 g | 196 g | 201 g | 13 h 58 min | 13 h 29 min |
| P3 | konec k P2 (užší vložka) | 36 g | 11 g | 168 g | 173 g | 10 h 40 min | 10 h 3 min |
| P4 | konec ke křidélkům | 32 g | 5 g | 212 g | 186 g | 11 h 36 min | 10 h 1 min |
| Celkem | | 241 g | 92 g | 814 g | 803 g | 50 h 17 min | 45 h 43 min |

Čísla jsou z PrusaSliceru 2.7.2: tryska 0,6, vrstva 0,32, 3 perimetry, gyroid 20 %, podpěry Snug s prahem 40°. Zatím nic z toho není vytištěné.

## Co se změnilo

- **P1:** ucha horních vzpěr mají zespodu klín 45° ke stěně. Bloky ložisek kardanu a prstenec kolem nich taky, bloky mají navíc sraženou hranu 5 mm.
- **P2:** příčky a rohy držáku desky Ariadny mají oblouky a klíny. Dva zobáčky nad horní hranou desky jsou kratší o 2,8 mm, desku pořád překrývají. Čtvercová díra pod baterkou je zakrytá blánou 0,4 mm, **po tisku ji propíchni**.
- **P3:** pod policí jsou tři žebra 1,3 mm, takže se netiskne přes 95 mm do vzduchu. Prostřední má okno na stahovací pásku. Držáky mají klíny s volnou drážkou na matku. Dvě díry na pásku jsou zakryté blánou 0,4 mm, **po tisku je propíchni**.
- **P4:** rovná přepážka 8 mm s pěti žebry je nahrazená kuželem 2,4 mm. Tři okna na dráty zůstala ve stejných směrech.

## Kam dát podpěry, když je maluješ ručně

- P1: jen držáky dvou serv uvnitř dole.
- P2: horní hrana okna dvířek s bloky šroubů (sama asi 29 g), spodní rám u baterky a držák desky dole. Okno jinak nejde, klín by překážel dvířkům a matkám.
- P3: držák u spodního konce s dlouhou tenkou stěnou.
- P4: nic, jen kolem díry uprostřed lůžka motoru, aby se strop Ø 45 mm neprohnul.

## Kontroly

- Průnik se sousedními díly v sestavě: žádný nový.
- Přepážka P4 při tahu 300 N (naměřené maximum motoru je 269 N): posun 0,10 mm stejně jako dřív, nejvyšší místní tah 3,1 MPa místo 5,5 MPa. Při ohybu 2 N·m se lůžko nakloní o 0,06° místo 0,04°. Výpočet je pro plný materiál 1700 MPa a hladký trup bez žeber.
- P1 a P3 mají materiál jen přidaný (u P1 kromě sražení bloků), jejich pevnost jsem znovu nepočítal.

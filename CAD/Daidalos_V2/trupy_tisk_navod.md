# Tisk trupů P1 až P4 s málo podpěrami

Platí pro `trup_P1_v6`, `trup_P2_v6`, `trup_P3_v5` a `trup_P4_v9`. Skript, který je udělal ze starších verzí, je `tools/cad/trupy_podpery.py`. Zkosení nad vložkou pak u P2, P3 a P4 opravil `tools/cad/trupy_zkoseni.py`. P1 v6 se tiskne stejně jako v5, k němu ho upravil `tools/cad/trup_P1_tvc5.py`.

![Před a po](trupy_podpery.png)

Nahoře jsou staré díly, dole nové, natočené tak, jak leží na podložce. Červené plochy visí ve vzduchu.

| Trup | Dolů na podložku | Podpěry před | Podpěry teď | Trup před | Trup teď | Tisk před | Tisk teď |
|---|---|---|---|---|---|---|---|
| P1 | konec ke špičce (s uchy nohou) | 85 g | 11 g | 239 g | 244 g | 14 h 3 min | 12 h 10 min |
| P2 | konec k P3 | 87 g | 65 g | 196 g | 201 g | 13 h 58 min | 13 h 29 min |
| P3 | konec k P2 (užší vložka) | 36 g | 11 g | 168 g | 173 g | 10 h 40 min | 10 h 3 min |
| P4 | konec ke křidélkům | 32 g | 5 g | 212 g | 198 g | 11 h 36 min | 10 h 40 min |
| Celkem | | 241 g | 92 g | 814 g | 816 g | 50 h 17 min | 46 h 22 min |

## Hotové projekty 3MF

Ve složkách `k_vyrobe` leží projekty pro MK4 s tryskou 0,6 (0.32mm STRUCTURAL, PETG), dělá je `tools/cad/trupy_tisk.py`. Všechny potřebné podpěry jsou v nich namalované modře a volba podpěr je „Jen pro vynucené podpěry“: co není modré, podpěru nedostane.

| Projekt | Dolů na podložku | Čas | Filament | Z toho podpěry |
|---|---|---|---|---|
| `trup_P1_v6.3mf` | konec ke špičce | 8 h 12 min | 259 g | 8 g |
| `trup_P2_v6.3mf` | konec k P1 (větší plocha) | 9 h 32 min | 286 g | 80 g |
| `trup_P3_v5.3mf` | konec k P2 | 6 h 7 min | 184 g | 7 g |
| `trup_P4_v9.3mf` | konec ke křidélkům | 8 h 0 min | 254 g | 27 g |

P1 v6 patří k nové sadě TVC a do repa přichází s ní. Spojované konce mají v prvních vrstvách záporný objem, aby límec a sloní noha nepřekážely spoji. Řádek P2 v tabulce nahoře platí pro opačné otočení.

Čísla jsou z PrusaSliceru 2.7.2: tryska 0,6, vrstva 0,32, 3 perimetry, gyroid 20 %, podpěry Snug s prahem 40°. Zatím nic z toho není vytištěné.

## Co se změnilo

- **P1:** ucha horních vzpěr mají zespodu klín 45° ke stěně. Bloky ložisek kardanu a prstenec kolem nich taky, bloky mají navíc sraženou hranu 5 mm.
- **P2:** příčky a rohy držáku desky Ariadny mají oblouky a klíny. Dva zobáčky nad horní hranou desky jsou kratší o 2,8 mm, desku pořád překrývají. Čtvercová díra pod baterkou je zakrytá blánou 0,4 mm, **po tisku ji propíchni**.
- **P3:** pod policí jsou tři žebra 1,3 mm, takže se netiskne přes 95 mm do vzduchu. Prostřední má okno na stahovací pásku. Držáky mají klíny s volnou drážkou na matku. Dvě díry na pásku jsou zakryté blánou 0,4 mm, **po tisku je propíchni**.
- **P4 v9:** proti v8 přibyla díra a lůžko na magnetický pogo konektor pupeční šňůry (strana dvířek Ariadny, střed 25 mm pod spojem s P3, podélně s raketou). Podpěry nepotřebuje. Dvě dírky Ø1,2 projeď po tisku vrtákem 1,2 mm, patří do nich samořezné šroubky M1,4×5. Dělá ho `tools/cad/trup_P4_pupecni.py`.
  ![P4 v9 s konektorem](P4_v9_konektor.png)
- **P4 v8:** trychtýř pod motorem vychází z horní strany lůžka a rozšiřuje se ke špičce, takže ho motor stlačuje. Lůžko drží do stran devět žeber se spodní hranou 45°. Projekt má modifikátor „plne luzko motoru“ se 100% výplní, při vlastním nastavení ho nevynechej. Dělá ho `tools/cad/trup_P4_trychtyr.py`, výpočet je v `pevnost_uchyceni_motoru.md`. Tabulka nahoře a další odstavec popisují starší verze.
- **P4 v4 až v6:** rovná přepážka 8 mm s pěti žebry je nahrazená kuželem 2,4 mm. Tři okna na dráty zůstala ve stejných směrech. Na kuželu stojí šest žeber 2 mm (v5), tiskni ho aspoň se 3 perimetry.

## Kam dát podpěry, když je maluješ ručně

- P1: jen držáky dvou serv uvnitř dole.
- P2: horní hrana okna dvířek s bloky šroubů (sama asi 29 g), spodní rám u baterky a držák desky dole. Okno jinak nejde, klín by překážel dvířkům a matkám.
- P3: držák u spodního konce s dlouhou tenkou stěnou.
- P4: pod strop lůžka motoru Ø 45 mm a pod vnější hranu u podložky.

## Kontroly

- Průnik se sousedními díly v sestavě: žádný nový.
- Pevnost přepážky P4 a kardanu je v `pevnost_uchyceni_motoru.md`.
- P1 a P3 mají materiál jen přidaný (u P1 kromě sražení bloků), jejich pevnost jsem znovu nepočítal.

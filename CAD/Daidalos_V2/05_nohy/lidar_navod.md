# Lidar na noze: montáž a načasování nohou

[Zpět na díly](README.md). Všechno je to výpočet z CADu a simulace, vytištěné ani vyzkoušené to zatím není.

![Lidar na složené a vyklopené noze](lidar_na_noze.png)

## Držák
Lidar leží na držáku boční tyče `drzak_vzpery_A_lidar`, hned u závěsu nohy, vedle gumičky a těsně nad trupem. Nahrazuje jeden obyčejný držák A na noze u díry v P1. Vyčnívá 24 mm od trupu, takže míň než pouzdro pružiny (25 mm) a jeho háček na gumičku (33 mm). Proti proudu ho kryje šikmý náběh.

- Po vyklopení bočních tyčí o 116,5° míří přesně svisle dolů.
- Během celého vyklápění nenarazí do trupu, tyčí ani gumičky. Od gumičky zbývá 3 mm.
- Čočky jsou 17 cm nad zemí, když nohy stojí a pružina je volná. Slepá zóna lidaru je 20 cm, poslední 3 cm před dosednutím tedy neměří. V simulaci to nic nezměnilo.
- Lidar není za pružinou, ale je jen asi 6 cm od závěsu, takže se hýbe skoro jako trup. Náraz do patky jde k závěsu, ne přes lidar.

## Tisk a montáž
1. Vytiskni `drzak_vzpery_A_lidar_poloha_tisku.stl` tak, jak leží (na boku, s podpěrami). Vychází asi 16 g i s podpěrami.
2. Přišroubuj lidar za ouška dvěma šrouby M2 s maticí, konektorem k zádi rakety. Díry jsou protáhlé na rozteč 30,5 až 33,5 mm, protože ji máme jen z fotek.
3. Kabel veď z díry v P1 po trupu dolů až k závěsu nohy a tam ho přilep. Odtud nech k lidaru asi 8 cm volně, při vyklopení se pak skoro nenatahuje. Vyzkoušej to rukou.

## Kdy mají být nohy venku
Lidar uvidí zem 8 m pod sebou (nohy jsou 7,7 m nad zemí) při rychlosti 21 až 26 m/s, asi 0,9 až 1,05 s před dosednutím. V tu chvíli má být noha zaklapnutá.

| | Vyšší let, pád 40 m/s | Nižší let, pád 30 m/s |
|---|---|---|
| Povel nohám (`seq.legs_lead_s` 1,8 s) | 38 m, 39 m/s | 30 m, 29 m/s |
| Zážeh | 30 m | 22 m |
| Noha zaklapnutá, gumička 20 N | 9 m | 7 m |
| Noha zaklapnutá, gumička 12 N | 7,6 m | 6,2 m |
| Lidar na 8 m od země | 0,84 s po povelu | 0,76 s po povelu |

Výšky jsou medián ze simulovaných letů a měří se od nohou. Sloupce jsou dvě křivky startovacího motoru, silnější a slabší.

Dřívější povel nepomůže. Nad 30 m/s tlačí proud nohu zpátky a otevře se až ve chvíli, kdy motor začne brzdit. S povelem 1,9 až 2,4 s před dosednutím vyšla často zaklapnutá ještě níž.

### Doporučené parametry
| Parametr | Teď | Doporučení |
|---|---|---|
| `seq.legs_lead_s` | 1,7 | 1,8 |
| `pos.lidar_delay_ms` | 500 | 900 |
| `pos.lidar_max_m` | 7,5 | 7,5, po zkoušce na trávě upravit |
| `pos.lidar_offset_m` | 0 | asi −0,17, změřit podle CALIBRATION 4.1 |

S nimi vychází měkké dosednutí (do 2 m/s) v 92 a 99 % letů, dnes 90 a 99 %. Zpoždění 500 ms by pustilo do odhadu výšky měření z nohy, která se ještě otáčí. Bez lidaru klesne měkké dosednutí na 6 až 8 %.

### Co ověřit
- Gumička ve složeném stavu má mít aspoň 20 N. Odpor nohou je odhad; kdyby byl o polovinu větší, noha zaklapne až ve 4 až 6 m.
- Dosah 8 m platí pro světlý povrch. Na trávě odhadujeme 4,6 až 5,7 m, proto ho změř (CALIBRATION 4.4). S dosahem 5 m vychází měkké dosednutí v 83 a 97 % letů.
- Lidar je po vyklopení asi 9 cm od osy motoru a 5 cm nad koncem jeho spony. Jestli ho neruší kouř a prach a jestli se lidar nepřehřívá, ověř při statickém zážehu.

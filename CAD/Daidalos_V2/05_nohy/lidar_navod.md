# Lidar na noze: montáž a načasování nohou

[Zpět na díly](README.md). Všechno je to výpočet z CADu a simulace, vytištěné ani vyzkoušené to zatím není.

![Lidar na složené a vyklopené noze](lidar_na_noze.png)

## Držák
Lidar je v držáku `drzak_lidaru_na_tyc` na boční karbonové tyči jedné nohy, asi 18 cm od závěsu. Po vyklopení je vodorovně 20 cm od osy motoru. Všechny původní díly nohy zůstávají beze změny.

- Po vyklopení bočních tyčí o 116,5° míří přesně svisle dolů a nic mu nestíní.
- Ve složeném stavu leží v mezeře mezi dvěma nohama. Kolem lidaru je kryt v jednom kuse s držákem: vpředu hladká dutá špička, po stranách tenké stěny a vzadu mírné zúžení. Otevřené jsou jen čočky a okno pro konektor. Vyčnívá 38 mm od trupu, háček na pouzdru pružiny má 33 mm.
- Během celého vyklápění nenarazí do trupu, tyčí, gumičky ani do sousední nohy, i kdyby se vyklopila jindy. Složený má od trupu 1,4 mm.
- Čočky jsou 12 cm nad zemí, když nohy stojí a pružina je volná. Slepá zóna lidaru je 20 cm, posledních 8 cm před dosednutím tedy neměří. V simulaci to nic nezměnilo, ani když měření chybělo posledních 12 cm.
- Náraz: hrubým odhadem má tyč při 100 g na lidaru napětí asi 100 MPa, což karbon snese s velkou rezervou. Samotný držák počítaný není.

## Tisk a montáž
1. Vytiskni `drzak_lidaru_na_tyc_poloha_tisku.stl` tak, jak stojí: špičkou nahoru, s podpěrou jen pod přední stěnkou (začíná ve výšce 36 mm ve vzduchu, v `nohy_podlozka_3_lidar.3mf` je nastavená), s límcem (brim) 5 mm. Se dvěma perimetry, třemi plnými vrstvami a 5% výplní vychází asi 15 g bez límce a tisk trvá asi 55 minut.
2. Lidar přišroubuj za ouška dvěma šrouby M2 s maticí, konektorem k oknu v boční stěně. Díry jsou protáhlé na rozteč 30,5 až 33,5 mm, protože ji máme jen z fotek.
3. Patří na nohu, ke které je díra na kabel v P1 dál, na její tyč na straně té díry (viz obrázek vlevo).
4. Nacvakni držák na tyč ze strany od osy nohy, kulatou špičkou k závěsu. Spodní konec objímky má být 115 mm od osy závěsu, měřeno podél tyče.
5. Vyklop nohu, natoč lidar svisle dolů a zajisti ho dvěma zip tie 2,5 mm. Patří do dvou drážek na objímce, aby neklouzaly a nevyčuhovaly. Pak ho přilep epoxidem, aby se na tyči nepootočil.
6. Kabel veď z díry v P1 po trupu dolů k závěsu nohy a pak po tyči zpátky k lidaru. Venku ho bude asi 35 cm. U závěsu nech smyčku a vyzkoušej vyklopení rukou.

## Kdy mají být nohy venku
Lidar uvidí zem 8 m pod sebou (nohy jsou 7,9 m nad zemí) při rychlosti 21 až 26 m/s, asi 0,9 až 1,05 s před dosednutím. V tu chvíli má být noha zaklapnutá.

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
| `pos.lidar_offset_m` | 0 | asi −0,12, změřit podle CALIBRATION 4.1 |

S nimi vychází měkké dosednutí (do 2 m/s) v 92 a 99 % letů, dnes 90 a 99 %. Zpoždění 500 ms by pustilo do odhadu výšky měření z nohy, která se ještě otáčí. Bez lidaru klesne měkké dosednutí na 6 až 8 %.

### Co ověřit
- Gumička ve složeném stavu má mít aspoň 20 N. Odpor nohou je odhad; kdyby byl o polovinu větší, noha zaklapne až ve 4 až 6 m.
- Dosah 8 m platí pro světlý povrch. Na trávě odhadujeme 4,6 až 5,7 m, proto ho změř (CALIBRATION 4.4). S dosahem 5 m vychází měkké dosednutí v 83 a 97 % letů.
- Lidar je po vyklopení 20 cm od osy motoru. Jestli ho neruší kouř a prach rozfoukaný po zemi, ověř při statickém zážehu.

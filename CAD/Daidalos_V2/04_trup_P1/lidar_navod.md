# Lidar na boku P1: montáž a načasování nohou

[Zpět na díly](README.md). Všechno je to výpočet z CADu a simulace, vytištěné ani vyzkoušené to zatím není.

![Lidar na boku P1](lidar_na_trupu.png)

## Držák
Lidar je na boku trupu P1 mezi dvěma nohama (v CADu osa +X), ne na noze. Čočky jsou 24 cm nad koncem spony motoru a trup je od motoru odděluje. Vyčnívá 24 mm od trupu, tedy míň než pouzdro pružiny (25 mm) a jeho háček (33 mm).

- Paprsek je odkloněný o 6° od osy rakety ven, aby minul závěsy nohou. Ve výšce konce spony je 9 cm od osy motoru.
- Nohy paprsku nestíní složené, při vyklápění ani vyklopené. Lidar tedy na nohy nečeká.
- Složené boční tyče jsou od držáku 2,4 mm, při vyklápění se jen vzdalují.
- Čočky jsou 36 cm nad zemí, když nohy stojí a pružina je volná. Slepá zóna 20 cm se tak neprojeví.
- Náraz při dosednutí jde na lidar jen přes trup, noha se ho nedotkne.

## Tisk a montáž
1. Vytiskni `drzak_lidaru_poloha_tisku.stl` tak, jak leží. Vychází asi 12 g.
2. Lidar přišroubuj za ouška dvěma šrouby M2 s maticí, konektorem k trupu. Díry jsou protáhlé na rozteč 30,5 až 33,5 mm, protože ji máme jen z fotek.
3. Kabel protáhni dírou 13 × 6 mm v trupu a zapoj ho do lidaru.
4. Držák přišroubuj zevnitř dvěma šrouby M3 × 10 přímo do plastu, dokud je P1 prázdná. Hlava smí mít průměr nejvýš asi 6 mm.
5. Okraj díry a držáku můžeš utěsnit silikonem, ať dovnitř netáhne kouř.

## Kdy mají být nohy venku
Lidar uvidí zem 8 m pod sebou (nohy jsou 7,6 m nad zemí) při rychlosti 21 až 26 m/s, asi 0,9 až 1,05 s před dosednutím. V tu chvíli má být noha zaklapnutá. Lidar na ní už nezávisí, firmware ho ale začne používat až po povelu nohám.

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
| `pos.lidar_delay_ms` | 500 | 0, na vyklopení nohy se nečeká |
| `pos.lidar_max_m` | 7,5 | 7,5, po zkoušce na trávě upravit |
| `pos.lidar_offset_m` | 0 | asi −0,36, změřit podle CALIBRATION 4.1 |
| `pos.lidar_tilt_x_deg` nebo `pos.lidar_tilt_y_deg` | 0 | 6 nebo −6, osu a znaménko určit na zemi |

S nimi vychází měkké dosednutí (do 2 m/s) v 92 a 99 % letů, dnes 90 a 99 %. Bez lidaru klesne měkké dosednutí na 6 až 8 %.

### Co ověřit
- Gumička ve složeném stavu má mít aspoň 20 N. Odpor nohou je odhad; kdyby byl o polovinu větší, noha zaklapne až ve 4 až 6 m.
- Dosah 8 m platí pro světlý povrch. Na trávě odhadujeme 4,6 až 5,7 m, proto ho změř (CALIBRATION 4.4). S dosahem 5 m vychází měkké dosednutí v 83 a 97 % letů.
- Osa a znaménko náklonu: raketu podepři svisle a nakláněj ji o 10° směrem k lidaru a od něj. Vypočtená výška se nesmí měnit víc než o pár centimetrů.
- Paprsek jde poslední metry vedle plamene. Jestli ho neruší kouř a prach, ověř při statickém zážehu.

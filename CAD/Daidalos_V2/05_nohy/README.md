# Nohy

Nohy, pružiny a jejich odjištění. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **nohy_podlozka_1** | [3MF](k_vyrobe/nohy_podlozka_1.3mf) | 1 | podložka | Hotová podložka pro PrusaSlicer: pouzdra, písty, držáky bočních tyčí a drobné díly na jednu sadu, podpěry jsou zablokované tam, kde nejsou třeba. Pouzdra a písty v ní jsou staré (v3, v5): smaž je a vytiskni `zapadka_4_nohy`. | nový díl |
| **odjisteni_nohou** | [3MF](k_vyrobe/odjisteni_nohou.3mf) | 1 | podložka | Projekt pro PrusaSlicer jen s pinem v2 a točítkem v4, vrstva 0,2 mm. Je to totéž, co je i na podložce 1. | nový díl |
| **odjisteni_tocitko_3_velikosti** | [3MF](k_vyrobe/odjisteni_tocitko_3_velikosti.3mf) | ? | podložka | Projekt pro PrusaSlicer: točítko v4 ve třech vůlích na hřídel serva, 1 tečka těsné, 2 střed, 3 volné. | nový díl |
| **nohy_podlozka_2_patky** | [3MF](k_vyrobe/nohy_podlozka_2_patky.3mf) | 1 | podložka | Hotová podložka pro PrusaSlicer: čtyři patky s límcem 5 mm, bez podpěr. | nový díl |
| **nohy_podlozka_3_lidar** | [3MF](k_vyrobe/nohy_podlozka_3_lidar.3mf) | 1 | podložka | Hotová podložka pro PrusaSlicer: držák lidaru s límcem 5 mm, bez podpěr. | nový díl |
| **zapadka_4_nohy** | [3MF](k_vyrobe/zapadka_4_nohy.3mf) | 1 | podložka | Podložka pro PrusaSlicer: 4 pouzdra v6 a 4 písty v7. | nový díl |
| **zapadka_zkusebni_par** | [3MF](k_vyrobe/zapadka_zkusebni_par.3mf) | 1 | podložka | Podložka pro PrusaSlicer: jedno pouzdro v6 a jeden píst v7 na zkoušku. | nový díl |
| **pouzdro_pruziny_v6** | [STL](k_vyrobe/pouzdro_pruziny_v6.stl) · [STEP](k_vyrobe/pouzdro_pruziny_v6.step) | 4 | 33.9 × 142.0 × 33.9 | Pružina projde volně kolem zubu západky, rohy zubu jsou silnější než u v5, uvolňuje se šroubovákem pod háčkem. Pozor: tiskni na boku a jen společně s pístem v7, postup je v `zapadka_navod.md`. | nový díl |
| **pouzdro_pruziny_v6_poloha_tisku** | [STL](k_vyrobe/pouzdro_pruziny_v6_poloha_tisku.stl) | ? | 142.0 × 33.0 × 20.0 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **pist_v7** | [STL](k_vyrobe/pist_v7.stl) · [STEP](k_vyrobe/pist_v7.step) | 4 | 20.8 × 92.0 × 20.8 | Píst pod pružinou, drží hlavní tyč. Kapsy zubů přes celou šířku, k pouzdru v6 (pasuje i do v5). | nový díl |
| **pist_v7_poloha_tisku** | [STL](k_vyrobe/pist_v7_poloha_tisku.stl) | ? | 92.0 × 14.7 × 14.7 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **patka_v2** | [STL](k_vyrobe/patka_v2.stl) · [STEP](k_vyrobe/patka_v2.step) | 4 | 35.7 × 61.7 × 35.7 | Spodní konec nohy, hladký tvar. Otvory na tyče jsou stejné jako u v1. 4 perimetry, výplň 40 %. | nový díl |
| **patka_v2_poloha_tisku** | [STL](k_vyrobe/patka_v2_poloha_tisku.stl) | ? | 25.9 × 32.6 × 62.4 | Stejný díl otočený na podložku, stačí tisknout tenhle soubor (jen STL). | nový díl |
| **drzak_vzpery_A_v5** | [STL](k_vyrobe/drzak_vzpery_A_v5.stl) · [STEP](k_vyrobe/drzak_vzpery_A_v5.step) | 4 | 14.6 × 35.1 × 14.0 | Zrcadlově proti B, na každou nohu jeden od každého. Hladký tvar jako v1, trubka posunutá o 0,5 mm od hrany P1, takže noha dojde až k zaklapnutí. Pod trubkou má plochou patku na podložku. | nový díl |
| **drzak_vzpery_A_v5_poloha_tisku** | [STL](k_vyrobe/drzak_vzpery_A_v5_poloha_tisku.stl) | ? | 35.1 × 11.2 × 11.4 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **drzak_lidaru_na_tyc** | [STL](k_vyrobe/drzak_lidaru_na_tyc.stl) · [STEP](k_vyrobe/drzak_lidaru_na_tyc.step) | 1 | 39.4 × 84.0 × 40.9 | Držák s aerodynamickým krytem lidaru TF-Luna na boční tyč jedné nohy, 20 cm od osy motoru. Montáž a načasování nohou jsou v `lidar_navod.md`. | nový díl |
| **drzak_lidaru_na_tyc_poloha_tisku** | [STL](k_vyrobe/drzak_lidaru_na_tyc_poloha_tisku.stl) | ? | 39.4 × 40.9 × 84.0 | Totéž natočené do polohy pro tisk. | nový díl |
| **drzak_vzpery_B_v5** | [STL](k_vyrobe/drzak_vzpery_B_v5.stl) · [STEP](k_vyrobe/drzak_vzpery_B_v5.step) | 4 | 14.0 × 35.1 × 14.6 | Zrcadlově proti A, na každou nohu jeden od každého. Hladký tvar jako v1, trubka posunutá o 0,5 mm od hrany P1, takže noha dojde až k zaklapnutí. Pod trubkou má plochou patku na podložku. | nový díl |
| **drzak_vzpery_B_v5_poloha_tisku** | [STL](k_vyrobe/drzak_vzpery_B_v5_poloha_tisku.stl) | ? | 35.1 × 11.2 × 11.4 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **podlozka_bocnice** | [STL](k_vyrobe/podlozka_bocnice.stl) · [STEP](k_vyrobe/podlozka_bocnice.step) | 1 | 5.4 × 3.0 × 5.4 | V CADu je jen jeden kus, skutečný počet ověř. | `spacer_bocnice` |
| **podlozka_bocnice_poloha_tisku** | [STL](k_vyrobe/podlozka_bocnice_poloha_tisku.stl) | ? | 5.4 × 5.4 × 3.0 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **odjisteni_tocitko_v4** | [STL](k_vyrobe/odjisteni_tocitko_v4.stl) · [STEP](k_vyrobe/odjisteni_tocitko_v4.step) | 1 | 12.0 × 7.3 × 16.0 | Klika na servo odjištění nohou, na čepu má ložisko 3×6×2,5 mm se šroubem M3×8, díra má nahoře náběh. Na hřídel serva má vůli 0,14 mm na stranu a náběh (2 tečky). Jen společně s pinem v2, montáž je v `nohy_navod.md`. | nový díl |
| **odjisteni_tocitko_v4_poloha_tisku** | [STL](k_vyrobe/odjisteni_tocitko_v4_poloha_tisku.stl) | ? | 12.0 × 16.0 × 7.3 | Stejný díl otočený na podložku (jen STL). | nový díl |
| **odjisteni_tocitko_v4_tesnejsi_poloha_tisku** | [STL](k_vyrobe/odjisteni_tocitko_v4_tesnejsi_poloha_tisku.stl) | ? | 12.0 × 16.0 × 7.3 | Točítko v4 s vůlí jen 0,08 mm (1 tečka), když se 2 tečky na hřídeli viklají. | nový díl |
| **odjisteni_tocitko_v4_volnejsi_poloha_tisku** | [STL](k_vyrobe/odjisteni_tocitko_v4_volnejsi_poloha_tisku.stl) | ? | 12.0 × 16.0 × 7.3 | Točítko v4 s vůlí 0,20 mm (3 tečky), když 2 tečky na hřídel nejdou. | nový díl |
| **odjisteni_pin_v2** | [STL](k_vyrobe/odjisteni_pin_v2.stl) · [STEP](k_vyrobe/odjisteni_pin_v2.step) | 1 | 32.6 × 4.9 × 17.3 | Pin, na kterém jsou zaháknuté oba konce gumičky kolem nohou. Drážka je na ložisko točítka v4. | nový díl |
| **odjisteni_pin_v2_poloha_tisku** | [STL](k_vyrobe/odjisteni_pin_v2_poloha_tisku.stl) | ? | 32.6 × 17.3 × 4.9 | Stejný díl otočený na podložku (jen STL). | nový díl |

## Nakoupené

Složka `nakoupene/`: kupuje se, model je jen pro sestavu.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **tyc_hlavni_karbon** | [STL](nakoupene/tyc_hlavni_karbon.stl) · [STEP](nakoupene/tyc_hlavni_karbon.step) | 4 | 10.1 × 375.0 × 10.1 | Karbonová tyč Ø 10 × 375 mm. | `carbon_rod1` |
| **tyc_vzpera_A_karbon** | [STL](nakoupene/tyc_vzpera_A_karbon.stl) · [STEP](nakoupene/tyc_vzpera_A_karbon.step) | 4 | 45.0 × 403.7 × 11.0 | Boční tyč Ø6 × 405 mm, stejná jako B. | `uhlikova_tycka_secondary_1` |
| **tyc_vzpera_B_karbon** | [STL](nakoupene/tyc_vzpera_B_karbon.stl) · [STEP](nakoupene/tyc_vzpera_B_karbon.step) | 4 | 11.3 × 403.7 × 44.3 | Boční tyč Ø6 × 405 mm, stejná jako A. Původní CAD ji měl omylem 369 mm, do patky by šla jen 5 mm. | `uhlikova_tycka_secondary_2` |
| **pruzina_stlacena** | [STL](nakoupene/pruzina_stlacena.stl) · [STEP](nakoupene/pruzina_stlacena.step) | 4 | 14.5 × 35.0 × 14.5 | Pružina nohy ve stlačeném stavu, v CADu jen jednou. | `pruzina_stlacena` |
| **tlumic_pruziny** | [STL](nakoupene/tlumic_pruziny.stl) · [STEP](nakoupene/tlumic_pruziny.step) | 4 | 9.9 × 15.5 × 9.9 | Tlumič uvnitř pružiny, v CADu jen jednou. | `spring_damper` |
| **lidar_tf_luna** | [STL](nakoupene/lidar_tf_luna.stl) · [STEP](nakoupene/lidar_tf_luna.step) | 1 | 28.0 × 33.6 × 29.1 | Lidar TF-Luna, 35 × 21,25 × 13,5 mm přes ouška, konektor a čočky. Detaily jsou odečtené z fotek. | `lidar_tf_luna` |
| **odjisteni_servo** | [STL](nakoupene/odjisteni_servo.stl) · [STEP](nakoupene/odjisteni_servo.step) | 1 | 33.2 × 23.9 × 10.0 | Malé servo, které pouští nohy. Sedí v trupu P3. | `landig_legs_servo` |

## Nepoužívat

Složka `nepouzivat/`: stará verze nebo díl, který v raketě nebude.

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **pouzdro_pruziny_v2** | [STL](nepouzivat/pouzdro_pruziny_v2.stl) · [STEP](nepouzivat/pouzdro_pruziny_v2.step) | 33.9 × 118.0 × 33.9 | Kulatá díra na pružinu chtěla podpěry uvnitř, nahrazuje ho v6. | nový díl |
| **pouzdro_pruziny_v5** | [STL](nepouzivat/pouzdro_pruziny_v5.stl) · [STEP](nepouzivat/pouzdro_pruziny_v5.step) | 33.9 × 142.0 × 33.9 | Užší rohy zubu, při opření o jediný roh by asi praskl, nahrazuje ho v6. | nový díl |
| **pouzdro_pruziny_v4** | [STL](nepouzivat/pouzdro_pruziny_v4.stl) · [STEP](nepouzivat/pouzdro_pruziny_v4.step) | 33.9 × 142.0 × 33.9 | Zub západky stál pružině v cestě a skoro nešla zasunout, nahrazuje ho v6. | nový díl |
| **pouzdro_pruziny_v3** | [STL](nepouzivat/pouzdro_pruziny_v3.stl) · [STEP](nepouzivat/pouzdro_pruziny_v3.step) | 33.9 × 118.0 × 33.9 | Vytištěná západka se sama uvolňovala, nahrazuje ho v6. | nový díl |
| **pouzdro_pruziny_v1** | [STL](nepouzivat/pouzdro_pruziny_v1.stl) · [STEP](nepouzivat/pouzdro_pruziny_v1.step) | 33.9 × 118.0 × 33.9 | Západku drží jen tření. Nahrazuje ho v6. | `pouzdro_pruziny` |
| **pist_v2** | [STL](nepouzivat/pist_v2.stl) · [STEP](nepouzivat/pist_v2.step) | 20.8 × 92.0 × 20.8 | Kulatá díra na tyč, nahrazuje ho v7. | nový díl |
| **pist_v3** | [STL](nepouzivat/pist_v3.stl) · [STEP](nepouzivat/pist_v3.step) | 20.8 × 92.0 × 20.8 | Lemy zubů přerušovaly zářezy na hranách, nahrazuje ho v7. | nový díl |
| **pist_v4** | [STL](nepouzivat/pist_v4.stl) · [STEP](nepouzivat/pist_v4.step) | 20.8 × 92.0 × 20.8 | Zuby přes celou šířku bez postranních lemů, méně pevné, nahrazuje ho v7. | nový díl |
| **pist_v6** | [STL](nepouzivat/pist_v6.stl) · [STEP](nepouzivat/pist_v6.step) | 20.8 × 92.0 × 20.8 | Kapsy široké jen 11 mm, do pouzdra v5 a v6 nepasuje, nahrazuje ho v7. | nový díl |
| **pist_v5** | [STL](nepouzivat/pist_v5.stl) · [STEP](nepouzivat/pist_v5.step) | 20.8 × 92.0 × 20.8 | Sražené hrany zubů, po kterých západka sklouzla, nahrazuje ho v7. | nový díl |
| **pist_v1** | [STL](nepouzivat/pist_v1.stl) · [STEP](nepouzivat/pist_v1.step) | 20.8 × 92.0 × 20.8 | Rovné zuby, nahrazuje ho v7. | `pist` |
| **patka_v1** | [STL](nepouzivat/patka_v1.stl) · [STEP](nepouzivat/patka_v1.step) | 38.0 × 59.3 × 37.9 | Nahrazuje ji hladší v2. | `Noha_konec` |
| **drzak_vzpery_A_v1** | [STL](nepouzivat/drzak_vzpery_A_v1.stl) · [STEP](nepouzivat/drzak_vzpery_A_v1.step) | 14.1 × 35.3 × 14.8 | Na podložce držel jen asi 50 mm² a narazil do P1, nahrazuje ho v5. | `drzic_secondary_rod` |
| **drzak_vzpery_A_v2** | [STL](nepouzivat/drzak_vzpery_A_v2.stl) · [STEP](nepouzivat/drzak_vzpery_A_v2.step) | 14.2 × 35.3 × 14.8 | Těsně před zaklapnutím nohy narazí do trupu P1, nahrazuje ho v5. | nový díl |
| **drzak_vzpery_A_v3** | [STL](nepouzivat/drzak_vzpery_A_v3.stl) · [STEP](nepouzivat/drzak_vzpery_A_v3.step) | 13.7 × 34.8 × 14.5 | Krček asi dvakrát víc namáhaný než u původního držáku, nahrazuje ho v5. | nový díl |
| **drzak_vzpery_A_v4** | [STL](nepouzivat/drzak_vzpery_A_v4.stl) · [STEP](nepouzivat/drzak_vzpery_A_v4.step) | 13.8 × 34.8 × 14.5 | Pevný dost, ale vybrání bylo zubaté a tvar složitý, nahrazuje ho v5. | nový díl |
| **drzak_vzpery_B_v1** | [STL](nepouzivat/drzak_vzpery_B_v1.stl) · [STEP](nepouzivat/drzak_vzpery_B_v1.step) | 14.8 × 35.3 × 14.1 | Na podložce držel jen asi 50 mm² a narazil do P1, nahrazuje ho v5. | `drzic_secondary_rod_2` |
| **drzak_vzpery_B_v2** | [STL](nepouzivat/drzak_vzpery_B_v2.stl) · [STEP](nepouzivat/drzak_vzpery_B_v2.step) | 14.8 × 35.3 × 14.2 | Těsně před zaklapnutím nohy narazí do trupu P1, nahrazuje ho v5. | nový díl |
| **drzak_vzpery_B_v3** | [STL](nepouzivat/drzak_vzpery_B_v3.stl) · [STEP](nepouzivat/drzak_vzpery_B_v3.step) | 14.5 × 34.8 × 13.7 | Krček asi dvakrát víc namáhaný než u původního držáku, nahrazuje ho v5. | nový díl |
| **drzak_vzpery_B_v4** | [STL](nepouzivat/drzak_vzpery_B_v4.stl) · [STEP](nepouzivat/drzak_vzpery_B_v4.step) | 14.5 × 34.8 × 13.8 | Pevný dost, ale vybrání bylo zubaté a tvar složitý, nahrazuje ho v5. | nový díl |
| **odjisteni_tocitko_v1** | [STL](nepouzivat/odjisteni_tocitko_v1.stl) · [STEP](nepouzivat/odjisteni_tocitko_v1.step) | 12.0 × 8.7 × 14.0 | Hlava šroubu serva se vedle pinu nevešla, nahrazuje ho v4. | `tocidlo_landing_legs_deploy` |
| **odjisteni_tocitko_v2** | [STL](nepouzivat/odjisteni_tocitko_v2.stl) · [STEP](nepouzivat/odjisteni_tocitko_v2.step) | 12.0 × 7.3 × 16.0 | Šroub M3×8 se do díry Ø2,6 bez náběhu těžko chytal, nahrazuje ho v4. | nový díl |
| **odjisteni_tocitko_v3** | [STL](nepouzivat/odjisteni_tocitko_v3.stl) · [STEP](nepouzivat/odjisteni_tocitko_v3.step) | 12.0 × 7.3 × 16.0 | Díra byla na hřídel serva těsná, nešlo nasadit, nahrazuje ho v4. | nový díl |
| **odjisteni_pin_v1** | [STL](nepouzivat/odjisteni_pin_v1.stl) · [STEP](nepouzivat/odjisteni_pin_v1.step) | 30.4 × 5.0 × 14.4 | Mohl se ve vedení v P3 vzpříčit, nahrazuje ho v2. | `pin_labdung_legs_deploy` |

## Další kusy

Složka `dalsi_kusy/`: modely jen pro sestavu, znovu je netiskni.

<details><summary>Ukázat</summary>

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **pouzdro_pruziny_v6_kus2** | [STL](dalsi_kusy/pouzdro_pruziny_v6_kus2.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_v6_kus2.step) | 33.9 × 142.0 × 33.9 |  | `pouzdro_pruziny_1` |
| **pouzdro_pruziny_v6_kus3** | [STL](dalsi_kusy/pouzdro_pruziny_v6_kus3.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_v6_kus3.step) | 33.9 × 142.0 × 33.9 |  | `pouzdro_pruziny_2` |
| **pouzdro_pruziny_v6_kus4** | [STL](dalsi_kusy/pouzdro_pruziny_v6_kus4.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_v6_kus4.step) | 33.9 × 142.0 × 33.9 |  | `pouzdro_pruziny_3` |
| **pist_v7_kus2** | [STL](dalsi_kusy/pist_v7_kus2.stl) · [STEP](dalsi_kusy/pist_v7_kus2.step) | 20.8 × 92.0 × 20.8 |  | `pist_1` |
| **pist_v7_kus3** | [STL](dalsi_kusy/pist_v7_kus3.stl) · [STEP](dalsi_kusy/pist_v7_kus3.step) | 20.8 × 92.0 × 20.8 |  | `pist_2` |
| **pist_v7_kus4** | [STL](dalsi_kusy/pist_v7_kus4.stl) · [STEP](dalsi_kusy/pist_v7_kus4.step) | 20.8 × 92.0 × 20.8 |  | `pist_3` |
| **patka_v2_kus2** | [STL](dalsi_kusy/patka_v2_kus2.stl) · [STEP](dalsi_kusy/patka_v2_kus2.step) | 35.7 × 61.7 × 35.7 |  | nový díl |
| **patka_v2_kus3** | [STL](dalsi_kusy/patka_v2_kus3.stl) · [STEP](dalsi_kusy/patka_v2_kus3.step) | 35.7 × 61.7 × 35.7 |  | nový díl |
| **patka_v2_kus4** | [STL](dalsi_kusy/patka_v2_kus4.stl) · [STEP](dalsi_kusy/patka_v2_kus4.step) | 35.7 × 61.7 × 35.7 |  | nový díl |
| **drzak_vzpery_A_v5_kus2** | [STL](dalsi_kusy/drzak_vzpery_A_v5_kus2.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_v5_kus2.step) | 14.0 × 35.1 × 14.6 |  | `drzic_secondary_rod_1` |
| **drzak_vzpery_A_v5_kus3** | [STL](dalsi_kusy/drzak_vzpery_A_v5_kus3.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_v5_kus3.step) | 14.6 × 35.1 × 14.0 |  | `drzic_secondary_rod_2_2` |
| **drzak_vzpery_A_v5_kus4** | [STL](dalsi_kusy/drzak_vzpery_A_v5_kus4.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_v5_kus4.step) | 14.0 × 35.1 × 14.6 |  | `drzic_secondary_rod_3` |
| **drzak_vzpery_B_v5_kus2** | [STL](dalsi_kusy/drzak_vzpery_B_v5_kus2.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_v5_kus2.step) | 14.6 × 35.1 × 14.0 |  | `drzic_secondary_rod_2_1` |
| **drzak_vzpery_B_v5_kus3** | [STL](dalsi_kusy/drzak_vzpery_B_v5_kus3.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_v5_kus3.step) | 14.0 × 35.1 × 14.6 |  | `drzic_secondary_rod_2_2_2` |
| **drzak_vzpery_B_v5_kus4** | [STL](dalsi_kusy/drzak_vzpery_B_v5_kus4.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_v5_kus4.step) | 14.6 × 35.1 × 14.0 |  | `drzic_secondary_rod_2_3` |
| **tyc_hlavni_karbon_kus2** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus2.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_1` |
| **tyc_hlavni_karbon_kus3** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus3.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_2` |
| **tyc_hlavni_karbon_kus4** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus4.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_3` |
| **tyc_vzpera_A_karbon_kus2** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus2.step) | 11.0 × 403.7 × 45.0 |  | `uhlikova_tycka_secondary_1_1` |
| **tyc_vzpera_A_karbon_kus3** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus3.step) | 45.0 × 403.7 × 11.0 |  | `uhlikova_tycka_secondary_1_2` |
| **tyc_vzpera_A_karbon_kus4** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus4.step) | 11.0 × 403.7 × 45.0 |  | `uhlikova_tycka_secondary_1_3` |
| **tyc_vzpera_B_karbon_kus2** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus2.step) | 44.3 × 403.7 × 11.3 |  | `uhlikova_tycka_secondary_2_1` |
| **tyc_vzpera_B_karbon_kus3** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus3.step) | 11.3 × 403.7 × 44.3 |  | `uhlikova_tycka_secondary_2_2` |
| **tyc_vzpera_B_karbon_kus4** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus4.step) | 44.3 × 403.7 × 11.3 |  | `uhlikova_tycka_secondary_2_3` |

</details>

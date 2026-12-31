# Křidélka a aerokryt

Trup křidélek, křidélka, páky, zadní aerokryt. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **trup_kridelek_v11** | [STL](k_vyrobe/trup_kridelek_v11.stl) · [STEP](k_vyrobe/trup_kridelek_v11.step) | 1 | 101.6 × 205.0 × 101.6 | Ø 101,6 mm, s ryskami nulové polohy křidélek, u ložisek vyztužený obvodovými žebry, oba středicí kroužky motoru jsou jeho součástí (Ø 45,4 mm na trubku Ø 45), osa křidélek na y = 807. Lůžka pro ložisko 10 × 22 × 6 a díry na čep s vůlí, čelo ložiska 48,3 mm od osy rakety, aby za ním zůstala celá kulatá stěna. Sedí jen k větším křidélkům v2. Díry spoje na P4 Ø4,6 mm (M4×8), na aerokryt Ø3,6 mm (M3), vložka do P4 o 0,15 mm na stranu menší. | nový díl |
| **kridelko_v2** | [STL](k_vyrobe/kridelko_v2.stl) · [STEP](k_vyrobe/kridelko_v2.step) · [3MF](k_vyrobe/kridelko_v2.3mf) | 4 | 10.0 × 119.8 × 125.8 | Rozpětí 110 mm, jeden kus tištěný čepem na podložce. V 3MF je nastavení tisku i obě rozpěrky. Pozor: do každého patří závitová tyč M4 × 51 a epoxid, bez tyče je čep mezi vrstvami na hranici pevnosti. Postup je v souboru `kridelko_v2_navod.md`. | nový díl |
| **kridelko_v2_rozperka_vnitrni_2_6mm** | [STL](k_vyrobe/kridelko_v2_rozperka_vnitrni_2_6mm.stl) · [STEP](k_vyrobe/kridelko_v2_rozperka_vnitrni_2_6mm.step) | 4 | 13.0 × 13.0 × 2.6 | Mezi ložisko a páku křidélka. Je už i v 3MF křidélka. | nový díl |
| **kridelko_v2_rozperka_vnejsi_3_15mm** | [STL](k_vyrobe/kridelko_v2_rozperka_vnejsi_3_15mm.stl) · [STEP](k_vyrobe/kridelko_v2_rozperka_vnejsi_3_15mm.step) | 4 | 12.5 × 12.5 × 3.2 | Mezi list a ložisko. Je už i v 3MF křidélka. | nový díl |
| **aerokryt_v3** | [STL](k_vyrobe/aerokryt_v3.stl) · [STEP](k_vyrobe/aerokryt_v3.step) | 1 | 101.6 × 47.0 × 101.6 | Dutá skořepina 1,3 mm se zaobleným tvarem, o 16,5 mm delší než v2, asi 41 g. Sedí na trup křidélek v11 beze změny, šrouby M3 do zatavovacích vložek (díra Ø4) mezi křidélky. Tisk užším koncem dolů, s límcem (brim) 5 mm. | nový díl |
| **paka_na_kridelku** | [STL](k_vyrobe/paka_na_kridelku.stl) · [STEP](k_vyrobe/paka_na_kridelku.step) | 4 | 4.5 × 12.0 × 33.0 |  | `paka_u_kridelka_1` |
| **tahlo_kridelka** | [STL](k_vyrobe/tahlo_kridelka.stl) · [STEP](k_vyrobe/tahlo_kridelka.step) | 4 | 10.0 × 39.8 × 8.0 | Táhlo mezi pákou serva a pákou na křidélku. | `kridelka_1_spojovnik` |
| **servo_paka_v2** | [STL](k_vyrobe/servo_paka_v2.stl) · [STEP](k_vyrobe/servo_paka_v2.step) | 4 | 9.5 × 9.0 × 20.6 | Páka na servo křidélka, sražená hrana náboje u stěny a rameno zezadu o 0,4 mm tenčí. | nový díl |

## Nakoupené

Složka `nakoupene/`: kupuje se, model je jen pro sestavu.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **servo_kridelka** | [STL](nakoupene/servo_kridelka.stl) · [STEP](nakoupene/servo_kridelka.step) | 4 | 23.9 × 33.2 × 10.0 | V CADu jsou jen tři kusy, čtvrtý chybí. | `kridelko_1_servo` |
| **lozisko_kridelka** | [STL](nakoupene/lozisko_kridelka.stl) · [STEP](nakoupene/lozisko_kridelka.step) | 4 | 6.0 × 22.3 × 22.3 | V CADu jsou jen tři kusy, čtvrtý chybí. | `kulickove_lozisko_Kridelko1` |

## Nepoužívat

Složka `nepouzivat/`: stará verze nebo díl, který v raketě nebude.

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **trup_kridelek_v10** | [STL](nepouzivat/trup_kridelek_v10.stl) · [STEP](nepouzivat/trup_kridelek_v10.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: tady má spoj vzpěr s předním kroužkem schod bez opory. | nový díl |
| **trup_kridelek_v9** | [STL](nepouzivat/trup_kridelek_v9.stl) · [STEP](nepouzivat/trup_kridelek_v9.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: tahle verze potřebuje asi 120 g podpěr, v11 asi 14 g. | nový díl |
| **trup_kridelek_v8** | [STL](nepouzivat/trup_kridelek_v8.stl) · [STEP](nepouzivat/trup_kridelek_v8.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: uzly isogridu tady začínají rovnou ploškou, která chce podpěry. | nový díl |
| **trup_kridelek_v7** | [STL](nepouzivat/trup_kridelek_v7.stl) · [STEP](nepouzivat/trup_kridelek_v7.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11, liší se jen ryskami nad křidélky. | nový díl |
| **trup_kridelek_v6** | [STL](nepouzivat/trup_kridelek_v6.stl) · [STEP](nepouzivat/trup_kridelek_v6.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: stěna kolem ložisek byla pod silou křidélek moc měkká. | nový díl |
| **trup_kridelek_v5** | [STL](nepouzivat/trup_kridelek_v5.stl) · [STEP](nepouzivat/trup_kridelek_v5.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: žebra na motor tu končí volně, středicí kroužky byly zvlášť. | nový díl |
| **trup_kridelek_v4** | [STL](nepouzivat/trup_kridelek_v4.stl) · [STEP](nepouzivat/trup_kridelek_v4.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: rovné lůžko ložiska prořízlo po stranách kulatou stěnu trupu. | nový díl |
| **trup_kridelek_v3** | [STL](nepouzivat/trup_kridelek_v3.stl) · [STEP](nepouzivat/trup_kridelek_v3.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11, má stejnou chybu lůžka jako v4 a díry na šrouby byly těsné. | nový díl |
| **stredici_krouzek_predni_v2** | [STL](nepouzivat/stredici_krouzek_predni_v2.stl) · [STEP](nepouzivat/stredici_krouzek_predni_v2.step) | 49.4 × 10.0 × 49.4 | Je součástí trupu křidélek v11. | `kridelka_trup_2_posunuty` |
| **stredici_krouzek_zadni** | [STL](nepouzivat/stredici_krouzek_zadni.stl) · [STEP](nepouzivat/stredici_krouzek_zadni.step) | 49.4 × 10.0 × 49.4 | Je součástí trupu křidélek v11. | `kridelka_trup_3` |
| **aerokryt_v2** | [STL](nepouzivat/aerokryt_v2.stl) · [STEP](nepouzivat/aerokryt_v2.step) | 101.6 × 30.6 × 101.6 | Nahrazuje ho v3: ostrý kužel 48° neubíral odpor a plné těleso bylo těžší. | `motor_aerocover_101p6` |
| **servo_paka_v1** | [STL](nepouzivat/servo_paka_v1.stl) · [STEP](nepouzivat/servo_paka_v1.step) | 9.5 × 9.0 × 20.6 | Nahrazuje ji páka v2: tahle má od stěny trupu jen 0 | `kridelko_1_servo_paka` |
| **trup_kridelek_v2** | [STL](nepouzivat/trup_kridelek_v2.stl) · [STEP](nepouzivat/trup_kridelek_v2.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v11: v2 má lůžko Ø 23,5 mm na ložisko Ø 22 a díru bez vůle na čep. | `kridelka_trup_1p2mm_osa807` |
| **kridelko_v2_110mm_jen_tvar** | [STL](nepouzivat/kridelko_v2_110mm_jen_tvar.stl) · [STEP](nepouzivat/kridelko_v2_110mm_jen_tvar.step) | 126.0 × 119.8 × 10.0 | Zjednodušený tvar pro CFD a rendery, k tisku není. List je stejný jako u křidélka v2. | `kridelko_110` |
| **kridelko_v1** | [STL](nepouzivat/kridelko_v1.stl) · [STEP](nepouzivat/kridelko_v1.step) | 86.0 × 119.8 × 10.0 | Rozpětí 70 mm. Nahrazuje ho v2. | `kridelko` |
| **trup_kridelek_v1** | [STL](nepouzivat/trup_kridelek_v1.stl) · [STEP](nepouzivat/trup_kridelek_v1.step) | 102.4 × 205.0 × 102.4 | Nahrazuje ho v11. | `kridelka_trup` |
| **stredici_krouzek_predni_v1** | [STL](nepouzivat/stredici_krouzek_predni_v1.stl) · [STEP](nepouzivat/stredici_krouzek_predni_v1.step) | 49.4 × 10.0 × 49.4 | Je součástí trupu křidélek v11. | `kridelka_trup_2` |
| **aerokryt_v1** | [STL](nepouzivat/aerokryt_v1.stl) · [STEP](nepouzivat/aerokryt_v1.step) | 102.4 × 30.6 × 102.4 | Nahrazuje ho v2. | `motor_areocover` |
| **servo_T25_bez_nazvu** | [STL](nepouzivat/servo_T25_bez_nazvu.stl) · [STEP](nepouzivat/servo_T25_bez_nazvu.step) | 21.1 × 35.6 × 18.6 | V CADu bez názvu (Body175), k čemu patří není jisté. | `Body175` |
| **servo_T25_unasec** | [STL](nepouzivat/servo_T25_unasec.stl) · [STEP](nepouzivat/servo_T25_unasec.step) | 4.5 × 9.0 × 9.0 | Unášeč k servu bez názvu. | `T25_Horn` |

## Další kusy

Složka `dalsi_kusy/`: modely jen pro sestavu, znovu je netiskni.

<details><summary>Ukázat</summary>

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **paka_na_kridelku_kus2** | [STL](dalsi_kusy/paka_na_kridelku_kus2.stl) · [STEP](dalsi_kusy/paka_na_kridelku_kus2.step) | 33.0 × 12.0 × 4.5 |  | `paka_u_kridelka_1_1` |
| **paka_na_kridelku_kus3** | [STL](dalsi_kusy/paka_na_kridelku_kus3.stl) · [STEP](dalsi_kusy/paka_na_kridelku_kus3.step) | 4.5 × 12.0 × 33.0 |  | `paka_u_kridelka_1_2` |
| **paka_na_kridelku_kus4** | [STL](dalsi_kusy/paka_na_kridelku_kus4.stl) · [STEP](dalsi_kusy/paka_na_kridelku_kus4.step) | 33.0 × 12.0 × 4.5 |  | `paka_u_kridelka_1_3` |
| **tahlo_kridelka_kus2** | [STL](dalsi_kusy/tahlo_kridelka_kus2.stl) · [STEP](dalsi_kusy/tahlo_kridelka_kus2.step) | 8.0 × 39.8 × 10.0 |  | `kridelka_1_spojovnik_1` |
| **tahlo_kridelka_kus3** | [STL](dalsi_kusy/tahlo_kridelka_kus3.stl) · [STEP](dalsi_kusy/tahlo_kridelka_kus3.step) | 10.0 × 39.8 × 8.0 |  | `kridelka_1_spojovnik_2` |
| **tahlo_kridelka_kus4** | [STL](dalsi_kusy/tahlo_kridelka_kus4.stl) · [STEP](dalsi_kusy/tahlo_kridelka_kus4.step) | 8.0 × 39.8 × 10.0 |  | `kridelka_1_spojovnik_3` |
| **servo_paka_kus2** | [STL](dalsi_kusy/servo_paka_kus2.stl) · [STEP](dalsi_kusy/servo_paka_kus2.step) | 20.6 × 9.0 × 9.5 |  | `kridelko_1_servo_paka_1` |
| **servo_paka_kus3** | [STL](dalsi_kusy/servo_paka_kus3.stl) · [STEP](dalsi_kusy/servo_paka_kus3.step) | 9.5 × 9.0 × 20.6 |  | `kridelko_1_servo_paka_2` |
| **servo_paka_kus4** | [STL](dalsi_kusy/servo_paka_kus4.stl) · [STEP](dalsi_kusy/servo_paka_kus4.step) | 20.6 × 9.0 × 9.5 |  | `kridelko_1_servo_paka_3` |
| **servo_kridelka_kus2** | [STL](dalsi_kusy/servo_kridelka_kus2.stl) · [STEP](dalsi_kusy/servo_kridelka_kus2.step) | 10.0 × 33.2 × 23.9 |  | `kridelko_1_servo_1` |
| **servo_kridelka_kus3** | [STL](dalsi_kusy/servo_kridelka_kus3.stl) · [STEP](dalsi_kusy/servo_kridelka_kus3.step) | 23.9 × 33.2 × 10.0 |  | `kridelko_1_servo_2` |
| **lozisko_kridelka_kus2** | [STL](dalsi_kusy/lozisko_kridelka_kus2.stl) · [STEP](dalsi_kusy/lozisko_kridelka_kus2.step) | 22.3 × 22.3 × 6.0 |  | `kulickove_lozisko_Kridelko1_1` |
| **lozisko_kridelka_kus3** | [STL](dalsi_kusy/lozisko_kridelka_kus3.stl) · [STEP](dalsi_kusy/lozisko_kridelka_kus3.step) | 22.3 × 22.3 × 6.0 |  | `kulickove_lozisko_Kridelko1_3` |
| **kridelko_v1_kus2** | [STL](dalsi_kusy/kridelko_v1_kus2.stl) · [STEP](dalsi_kusy/kridelko_v1_kus2.step) | 10.0 × 119.8 × 86.0 |  | `kridelko_1` |
| **kridelko_v1_kus3** | [STL](dalsi_kusy/kridelko_v1_kus3.stl) · [STEP](dalsi_kusy/kridelko_v1_kus3.step) | 86.0 × 119.8 × 10.0 |  | `kridelko_2` |
| **kridelko_v1_kus4** | [STL](dalsi_kusy/kridelko_v1_kus4.stl) · [STEP](dalsi_kusy/kridelko_v1_kus4.step) | 10.0 × 119.8 × 86.0 |  | `kridelko_3` |

</details>

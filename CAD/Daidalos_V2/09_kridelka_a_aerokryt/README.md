# Křidélka a aerokryt

Trup křidélek, křidélka, páky, zadní aerokryt. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **trup_kridelek_v3** | [STL](k_vyrobe/trup_kridelek_v3.stl) · [STEP](k_vyrobe/trup_kridelek_v3.step) | 1 | 101.6 × 205.0 × 101.6 | Ø 101,6 mm, osa křidélek na y = 807. Lůžka pro ložisko 10 × 22 × 6 a díry na čep s vůlí. Sedí jen k větším křidélkům v2. | nový díl |
| **kridelko_v2_podlozka** | [3MF](k_vyrobe/kridelko_v2_podlozka.3mf) | 4 | podložka | Hotová podložka pro PrusaSlicer: obě půlky a rozpěrka, tedy jedno celé křidélko. Pozor: do každého křidélka patří závitová tyč M4 × 56, bez ní je plast u ložiska na hranici pevnosti. Postup je v souboru `kridelko_v2_navod.md`. | nový díl |
| **kridelko_v2_pulka_A** | [STL](k_vyrobe/kridelko_v2_pulka_A.stl) · [STEP](k_vyrobe/kridelko_v2_pulka_A.step) | v podložce | 125.8 × 119.8 × 6.3 | Rozpětí 110 mm, půlky se lepí k sobě. Samostatně jen když netiskneš z 3MF. | nový díl |
| **kridelko_v2_pulka_B** | [STL](k_vyrobe/kridelko_v2_pulka_B.stl) · [STEP](k_vyrobe/kridelko_v2_pulka_B.step) | v podložce | 125.8 × 119.8 × 6.2 | Druhá půlka. | nový díl |
| **kridelko_v2_rozperka_loziska** | [STL](k_vyrobe/kridelko_v2_rozperka_loziska.stl) · [STEP](k_vyrobe/kridelko_v2_rozperka_loziska.step) | v podložce | 13.0 × 13.0 × 4.3 | Mezi ložisko a páku křidélka. | nový díl |
| **stredici_krouzek_predni_v2** | [STL](k_vyrobe/stredici_krouzek_predni_v2.stl) · [STEP](k_vyrobe/stredici_krouzek_predni_v2.step) | 1 | 49.4 × 10.0 × 49.4 | Tvar jako v1, v sestavě o 36,5 mm výš. | `kridelka_trup_2_posunuty` |
| **stredici_krouzek_zadni** | [STL](k_vyrobe/stredici_krouzek_zadni.stl) · [STEP](k_vyrobe/stredici_krouzek_zadni.step) | 1 | 49.4 × 10.0 × 49.4 |  | `kridelka_trup_3` |
| **aerokryt_v2** | [STL](k_vyrobe/aerokryt_v2.stl) · [STEP](k_vyrobe/aerokryt_v2.step) | 1 | 101.6 × 30.6 × 101.6 | Ø 101,6 mm, šrouby pootočené o 45° mezi křidélka. | `motor_aerocover_101p6` |
| **paka_na_kridelku** | [STL](k_vyrobe/paka_na_kridelku.stl) · [STEP](k_vyrobe/paka_na_kridelku.step) | 4 | 4.5 × 12.0 × 33.0 |  | `paka_u_kridelka_1` |
| **tahlo_kridelka** | [STL](k_vyrobe/tahlo_kridelka.stl) · [STEP](k_vyrobe/tahlo_kridelka.step) | 4 | 10.0 × 39.8 × 8.0 | Táhlo mezi pákou serva a pákou na křidélku. | `kridelka_1_spojovnik` |
| **servo_paka** | [STL](k_vyrobe/servo_paka.stl) · [STEP](k_vyrobe/servo_paka.step) | 4 | 9.5 × 9.0 × 20.6 |  | `kridelko_1_servo_paka` |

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
| **trup_kridelek_v2** | [STL](nepouzivat/trup_kridelek_v2.stl) · [STEP](nepouzivat/trup_kridelek_v2.step) | 101.6 × 205.0 × 101.6 | Nahrazuje ho v3: v2 má lůžko Ø 23,5 mm na ložisko Ø 22 a díru bez vůle na čep. | `kridelka_trup_1p2mm_osa807` |
| **kridelko_v2_110mm_jen_tvar** | [STL](nepouzivat/kridelko_v2_110mm_jen_tvar.stl) · [STEP](nepouzivat/kridelko_v2_110mm_jen_tvar.step) | 126.0 × 119.8 × 10.0 | Zjednodušený tvar pro CFD a rendery, k tisku není. List je stejný jako u křidélka v2. | `kridelko_110` |
| **kridelko_v1** | [STL](nepouzivat/kridelko_v1.stl) · [STEP](nepouzivat/kridelko_v1.step) | 86.0 × 119.8 × 10.0 | Rozpětí 70 mm. Nahrazuje ho v2. | `kridelko` |
| **trup_kridelek_v1** | [STL](nepouzivat/trup_kridelek_v1.stl) · [STEP](nepouzivat/trup_kridelek_v1.step) | 102.4 × 205.0 × 102.4 | Nahrazuje ho v2. | `kridelka_trup` |
| **stredici_krouzek_predni_v1** | [STL](nepouzivat/stredici_krouzek_predni_v1.stl) · [STEP](nepouzivat/stredici_krouzek_predni_v1.step) | 49.4 × 10.0 × 49.4 | Nahrazuje ho v2. | `kridelka_trup_2` |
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
| **kridelko_v2_cele** | [STL](dalsi_kusy/kridelko_v2_cele.stl) · [STEP](dalsi_kusy/kridelko_v2_cele.step) | 125.8 × 119.8 × 12.5 | Celé křidélko pro sestavu ve Fusion, tisknou se půlky. | nový díl |

</details>

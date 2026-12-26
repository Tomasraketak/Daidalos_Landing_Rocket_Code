# Nohy

Nohy, pružiny a jejich odjištění. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **pouzdro_pruziny_v2** | [STL](k_vyrobe/pouzdro_pruziny_v2.stl) · [STEP](k_vyrobe/pouzdro_pruziny_v2.step) | 3 | 33.9 × 118.0 × 33.9 | Západka 7,1 mm místo 5,4 a zuby s podkosem 10°, takže drží i bez tření. Pozor: tiskni na boku a jen společně s pístem v2, postup je v `nohy_navod.md`. | nový díl |
| **pouzdro_pruziny_v3_lidar** | [STL](k_vyrobe/pouzdro_pruziny_v3_lidar.stl) · [STEP](k_vyrobe/pouzdro_pruziny_v3_lidar.step) | 1 | 65.2 × 118.0 × 62.3 | Pouzdro v2 s kapsou na lidar TF-Luna, jen na jednu nohu, u díry v trupu P1. Montáž a načasování nohou jsou v `lidar_navod.md`. | nový díl |
| **pouzdro_pruziny_v3_lidar_poloha_tisku** | [STL](k_vyrobe/pouzdro_pruziny_v3_lidar_poloha_tisku.stl) | ? | 118.0 × 68.0 × 24.2 | Totéž pouzdro natočené do polohy pro tisk. | nový díl |
| **pist_v2** | [STL](k_vyrobe/pist_v2.stl) · [STEP](k_vyrobe/pist_v2.step) | 4 | 20.8 × 92.0 × 20.8 | Píst pod pružinou, drží hlavní tyč. Zuby s podkosem k pouzdru v2. | nový díl |
| **patka** | [STL](k_vyrobe/patka.stl) · [STEP](k_vyrobe/patka.step) | 4 | 38.0 × 59.3 × 37.9 | Spodní konec nohy. | `Noha_konec` |
| **drzak_vzpery_A** | [STL](k_vyrobe/drzak_vzpery_A.stl) · [STEP](k_vyrobe/drzak_vzpery_A.step) | 4 | 14.1 × 35.3 × 14.8 | Zrcadlově proti B, na každou nohu jeden od každého. | `drzic_secondary_rod` |
| **drzak_vzpery_B** | [STL](k_vyrobe/drzak_vzpery_B.stl) · [STEP](k_vyrobe/drzak_vzpery_B.step) | 4 | 14.8 × 35.3 × 14.1 | Zrcadlově proti A. | `drzic_secondary_rod_2` |
| **podlozka_bocnice** | [STL](k_vyrobe/podlozka_bocnice.stl) · [STEP](k_vyrobe/podlozka_bocnice.step) | 1 | 5.4 × 3.0 × 5.4 | V CADu je jen jeden kus, skutečný počet ověř. | `spacer_bocnice` |
| **odjisteni_tocitko** | [STL](k_vyrobe/odjisteni_tocitko.stl) · [STEP](k_vyrobe/odjisteni_tocitko.step) | 1 | 12.0 × 8.7 × 14.0 | Kolečko na serva odjištění nohou. | `tocidlo_landing_legs_deploy` |
| **odjisteni_pin** | [STL](k_vyrobe/odjisteni_pin.stl) · [STEP](k_vyrobe/odjisteni_pin.step) | 1 | 30.4 × 5.0 × 14.4 | Pin, který drží složené nohy. | `pin_labdung_legs_deploy` |

## Nakoupené

Složka `nakoupene/`: kupuje se, model je jen pro sestavu.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **tyc_hlavni_karbon** | [STL](nakoupene/tyc_hlavni_karbon.stl) · [STEP](nakoupene/tyc_hlavni_karbon.step) | 4 | 10.1 × 375.0 × 10.1 | Karbonová tyč Ø 10 × 375 mm. | `carbon_rod1` |
| **tyc_vzpera_A_karbon** | [STL](nakoupene/tyc_vzpera_A_karbon.stl) · [STEP](nakoupene/tyc_vzpera_A_karbon.step) | 4 | 45.0 × 403.7 × 11.0 | Karbonová vzpěra, delší. | `uhlikova_tycka_secondary_1` |
| **tyc_vzpera_B_karbon** | [STL](nakoupene/tyc_vzpera_B_karbon.stl) · [STEP](nakoupene/tyc_vzpera_B_karbon.step) | 4 | 10.8 × 367.9 × 40.8 | Karbonová vzpěra, kratší. | `uhlikova_tycka_secondary_2` |
| **pruzina_stlacena** | [STL](nakoupene/pruzina_stlacena.stl) · [STEP](nakoupene/pruzina_stlacena.step) | 4 | 14.5 × 35.0 × 14.5 | Pružina nohy ve stlačeném stavu, v CADu jen jednou. | `pruzina_stlacena` |
| **tlumic_pruziny** | [STL](nakoupene/tlumic_pruziny.stl) · [STEP](nakoupene/tlumic_pruziny.step) | 4 | 9.9 × 15.5 × 9.9 | Tlumič uvnitř pružiny, v CADu jen jednou. | `spring_damper` |
| **lidar_tf_luna** | [STL](nakoupene/lidar_tf_luna.stl) · [STEP](nakoupene/lidar_tf_luna.step) | 1 | 38.9 × 33.4 × 38.9 | Lidar TF-Luna, zjednodušený tvar 35 × 21,25 × 12,5 mm s čočkami; jejich poloha je odhad, konektor a díry chybí. | `lidar_tf_luna` |
| **odjisteni_servo** | [STL](nakoupene/odjisteni_servo.stl) · [STEP](nakoupene/odjisteni_servo.step) | 1 | 33.2 × 23.9 × 10.0 | Malé servo, které pouští nohy. Sedí v trupu P3. | `landig_legs_servo` |

## Nepoužívat

Složka `nepouzivat/`: stará verze nebo díl, který v raketě nebude.

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **pouzdro_pruziny_v1** | [STL](nepouzivat/pouzdro_pruziny_v1.stl) · [STEP](nepouzivat/pouzdro_pruziny_v1.step) | 33.9 × 118.0 × 33.9 | Západku drží jen tření. Nahrazuje ho v2. | `pouzdro_pruziny` |
| **pist_v1** | [STL](nepouzivat/pist_v1.stl) · [STEP](nepouzivat/pist_v1.step) | 20.8 × 92.0 × 20.8 | Rovné zuby, nahrazuje ho v2. | `pist` |

## Další kusy

Složka `dalsi_kusy/`: modely jen pro sestavu, znovu je netiskni.

<details><summary>Ukázat</summary>

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **pouzdro_pruziny_kus2** | [STL](dalsi_kusy/pouzdro_pruziny_kus2.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_kus2.step) | 33.9 × 118.0 × 33.9 | Ještě tvar v1. | `pouzdro_pruziny_1` |
| **pouzdro_pruziny_kus3** | [STL](dalsi_kusy/pouzdro_pruziny_kus3.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_kus3.step) | 33.9 × 118.0 × 33.9 | Ještě tvar v1. | `pouzdro_pruziny_2` |
| **pouzdro_pruziny_kus4** | [STL](dalsi_kusy/pouzdro_pruziny_kus4.stl) · [STEP](dalsi_kusy/pouzdro_pruziny_kus4.step) | 33.9 × 118.0 × 33.9 | Ještě tvar v1. | `pouzdro_pruziny_3` |
| **pist_kus2** | [STL](dalsi_kusy/pist_kus2.stl) · [STEP](dalsi_kusy/pist_kus2.step) | 20.8 × 92.0 × 20.8 | Ještě tvar v1. | `pist_1` |
| **pist_kus3** | [STL](dalsi_kusy/pist_kus3.stl) · [STEP](dalsi_kusy/pist_kus3.step) | 20.8 × 92.0 × 20.8 | Ještě tvar v1. | `pist_2` |
| **pist_kus4** | [STL](dalsi_kusy/pist_kus4.stl) · [STEP](dalsi_kusy/pist_kus4.step) | 20.8 × 92.0 × 20.8 | Ještě tvar v1. | `pist_3` |
| **patka_kus2** | [STL](dalsi_kusy/patka_kus2.stl) · [STEP](dalsi_kusy/patka_kus2.step) | 37.9 × 59.3 × 38.0 |  | `Noha_konec_1` |
| **patka_kus3** | [STL](dalsi_kusy/patka_kus3.stl) · [STEP](dalsi_kusy/patka_kus3.step) | 38.0 × 59.3 × 37.9 |  | `Noha_konec_2` |
| **patka_kus4** | [STL](dalsi_kusy/patka_kus4.stl) · [STEP](dalsi_kusy/patka_kus4.step) | 37.9 × 59.3 × 38.0 |  | `Noha_konec_3` |
| **drzak_vzpery_A_kus2** | [STL](dalsi_kusy/drzak_vzpery_A_kus2.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_kus2.step) | 14.8 × 35.3 × 14.1 |  | `drzic_secondary_rod_1` |
| **drzak_vzpery_A_kus3** | [STL](dalsi_kusy/drzak_vzpery_A_kus3.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_kus3.step) | 14.1 × 35.3 × 14.8 |  | `drzic_secondary_rod_2_2` |
| **drzak_vzpery_A_kus4** | [STL](dalsi_kusy/drzak_vzpery_A_kus4.stl) · [STEP](dalsi_kusy/drzak_vzpery_A_kus4.step) | 14.8 × 35.3 × 14.1 |  | `drzic_secondary_rod_3` |
| **drzak_vzpery_B_kus2** | [STL](dalsi_kusy/drzak_vzpery_B_kus2.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_kus2.step) | 14.1 × 35.3 × 14.8 |  | `drzic_secondary_rod_2_1` |
| **drzak_vzpery_B_kus3** | [STL](dalsi_kusy/drzak_vzpery_B_kus3.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_kus3.step) | 14.8 × 35.3 × 14.1 |  | `drzic_secondary_rod_2_2_2` |
| **drzak_vzpery_B_kus4** | [STL](dalsi_kusy/drzak_vzpery_B_kus4.stl) · [STEP](dalsi_kusy/drzak_vzpery_B_kus4.step) | 14.1 × 35.3 × 14.8 |  | `drzic_secondary_rod_2_3` |
| **tyc_hlavni_karbon_kus2** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus2.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_1` |
| **tyc_hlavni_karbon_kus3** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus3.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_2` |
| **tyc_hlavni_karbon_kus4** | [STL](dalsi_kusy/tyc_hlavni_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_hlavni_karbon_kus4.step) | 10.1 × 375.0 × 10.1 |  | `carbon_rod1_3` |
| **tyc_vzpera_A_karbon_kus2** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus2.step) | 11.0 × 403.7 × 45.0 |  | `uhlikova_tycka_secondary_1_1` |
| **tyc_vzpera_A_karbon_kus3** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus3.step) | 45.0 × 403.7 × 11.0 |  | `uhlikova_tycka_secondary_1_2` |
| **tyc_vzpera_A_karbon_kus4** | [STL](dalsi_kusy/tyc_vzpera_A_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_vzpera_A_karbon_kus4.step) | 11.0 × 403.7 × 45.0 |  | `uhlikova_tycka_secondary_1_3` |
| **tyc_vzpera_B_karbon_kus2** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus2.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus2.step) | 40.8 × 367.9 × 10.8 |  | `uhlikova_tycka_secondary_2_1` |
| **tyc_vzpera_B_karbon_kus3** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus3.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus3.step) | 10.8 × 367.9 × 40.8 |  | `uhlikova_tycka_secondary_2_2` |
| **tyc_vzpera_B_karbon_kus4** | [STL](dalsi_kusy/tyc_vzpera_B_karbon_kus4.stl) · [STEP](dalsi_kusy/tyc_vzpera_B_karbon_kus4.step) | 40.8 × 367.9 × 10.8 |  | `uhlikova_tycka_secondary_2_3` |

</details>

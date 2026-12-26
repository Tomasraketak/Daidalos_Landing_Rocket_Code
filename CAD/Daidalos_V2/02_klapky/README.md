# Klapky

Klapky na ubírání tahu, jejich servo a připojení k motoru. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **klapka_A_v6_poloha_tisku** | [STL](k_vyrobe/klapka_A_v6_poloha_tisku.stl) · [STEP](k_vyrobe/klapka_A_v6_poloha_tisku.step) | 1 | 71.3 × 51.4 × 65.2 | Ocel 316L, 38 g, hladká ramena bez zbytků ozubení. Natočená pro tisk. Pozor: před objednáním přečti `klapky_v6_navod.md`, je v něm poznámka pro výrobce a úpravy po vytištění. | nový díl |
| **klapka_B_v6_poloha_tisku** | [STL](k_vyrobe/klapka_B_v6_poloha_tisku.stl) · [STEP](k_vyrobe/klapka_B_v6_poloha_tisku.step) | 1 | 71.3 × 51.4 × 69.2 | Ocel 316L, k ní patří klapka A v6. Natočená pro tisk. | nový díl |
| **klapka_A_v6_zkouska_z_plastu** | [STL](k_vyrobe/klapka_A_v6_zkouska_z_plastu.stl) | 1 | 61.5 × 46.0 × 21.1 | Jen na zkoušku z plastu bez motoru. Stejná klapka A položená na rovnou zadní plochu pro tisk na Pruse, potřebuje podpory pod rameny. Jen STL. | nový díl |
| **klapka_B_v6_zkouska_z_plastu** | [STL](k_vyrobe/klapka_B_v6_zkouska_z_plastu.stl) | 1 | 61.5 × 51.9 × 19.1 | Jen na zkoušku z plastu bez motoru. Stejná klapka B položená na rovnou zadní plochu pro tisk na Pruse, potřebuje podpory pod rameny. Jen STL. | nový díl |
| **tahlo_mezi_klapkami_15_1mm** | [STL](k_vyrobe/tahlo_mezi_klapkami_15_1mm.stl) · [STEP](k_vyrobe/tahlo_mezi_klapkami_15_1mm.step) | 1 | 2.5 × 9.4 × 24.5 | Z hliníku, třeba 6061. Překřížené táhlo mezi klapkou A a B, výchozí rozteč 15,1 mm. | `tahlo_spojovaci_15_1mm` |
| **tahlo_mezi_klapkami_zkusebni_sada_14_8_az_15_4mm** | [STL](k_vyrobe/tahlo_mezi_klapkami_zkusebni_sada_14_8_az_15_4mm.stl) | 1 | 9.4 × 102.8 × 2.5 | Sedm zkušebních táhel pro výběr rozteče, označených 1 až 7 zářezy. Jen STL. Z plastu, jen na zkoušky bez motoru. | `sada_7_tahel_14_8_az_15_4mm` |
| **servo_paka_v3_12mm** | [STL](k_vyrobe/servo_paka_v3_12mm.stl) · [STEP](k_vyrobe/servo_paka_v3_12mm.step) | 1 | 9.1 × 21.2 × 10.4 | Páka na servo klapek, rameno 12 mm. Dovolí klapky úplně zavřít. Šroub u táhla nejvýš M3 × 10. | nový díl |
| **servo_tahlo_v3_11_8mm** | [STL](k_vyrobe/servo_tahlo_v3_11_8mm.stl) · [STEP](k_vyrobe/servo_tahlo_v3_11_8mm.step) | 1 | 3.4 × 20.3 × 9.0 | Z hliníku, třeba 6061. Táhlo od páky serva ke klapce A v6, má větší otvor, aby se o čep nedřelo. | nový díl |
| **pripojeni_k_motoru_1** | [STL](k_vyrobe/pripojeni_k_motoru_1.stl) · [STEP](k_vyrobe/pripojeni_k_motoru_1.step) | 1 | 30.3 × 51.7 × 57.1 | Titanové připojení klapek na motor, větší část. Už je vytištěné, znovu neobjednávat. Pozor: čepy mají v CADu Ø 2,5 mm, ale ložisko má díru 3 mm. Nasaď na ně mosaznou trubku Ø 3 mm převrtanou na 2,5 mm a na ni rozpěrný kroužek, postup je v `klapky_v6_navod.md`. | `pripojeni_throttle` |
| **pripojeni_k_motoru_2** | [STL](k_vyrobe/pripojeni_k_motoru_2.stl) · [STEP](k_vyrobe/pripojeni_k_motoru_2.step) | 1 | 22.0 × 16.1 × 46.1 | Titanové připojení klapek na motor, menší část. Už je vytištěné, znovu neobjednávat. O čepech platí totéž co u části 1. | `pripojeni_throttle_2` |
| **servo_vlozka_na_sroub** | [STL](k_vyrobe/servo_vlozka_na_sroub.stl) · [STEP](k_vyrobe/servo_vlozka_na_sroub.step) | 1 | 3.4 × 4.9 × 4.9 | Vložka na šroub mezi pákou serva a táhlem. | `adon_na_sroub` |

## Nakoupené

Složka `nakoupene/`: kupuje se, model je jen pro sestavu.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **servo_klapek** | [STL](nakoupene/servo_klapek.stl) · [STEP](nakoupene/servo_klapek.step) | 1 | 33.0 × 40.4 × 13.2 | Servo klapek (v CADu SH17). | `Servo_SH17_Throtlle` |
| **lozisko_klapek_dlouhe** | [STL](nakoupene/lozisko_klapek_dlouhe.stl) · [STEP](nakoupene/lozisko_klapek_dlouhe.step) | 1 | 5.0 × 6.0 × 6.0 | Ložisko v ose klapek, v CADu 5 mm dlouhé. | `kuliskove_lozisko_thrust_model` |
| **lozisko_klapek_kratke** | [STL](nakoupene/lozisko_klapek_kratke.stl) · [STEP](nakoupene/lozisko_klapek_kratke.step) | 1 | 3.0 × 6.0 × 6.0 | Ložisko v ose klapek, v CADu 3 mm dlouhé. | `Male_kulickoeve_lozisko` |

## Nepoužívat

Složka `nepouzivat/`: stará verze nebo díl, který v raketě nebude.

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **klapky_v1_ozubene** | [STL](nepouzivat/klapky_v1_ozubene.stl) · [STEP](nepouzivat/klapky_v1_ozubene.step) | 61.0 × 47.4 × 39.8 | Původní klapky s ozubením, obě v jednom souboru. Nahrazují je klapky v6. | `Spur_Gear_12_teeth` |
| **klapka_A_v4** | [STL](nepouzivat/klapka_A_v4.stl) · [STEP](nepouzivat/klapka_A_v4.step) | 61.5 × 46.0 × 21.5 | Neobjednávat, ramena se zbytky ozubení. Nahrazuje ji v6. | nový díl |
| **klapka_B_v4** | [STL](nepouzivat/klapka_B_v4.stl) · [STEP](nepouzivat/klapka_B_v4.step) | 61.5 × 51.9 × 19.6 | Neobjednávat, ramena se zbytky ozubení. Nahrazuje ji v6. | nový díl |
| **servo_tahlo_v2_11_8mm** | [STL](nepouzivat/servo_tahlo_v2_11_8mm.stl) · [STEP](nepouzivat/servo_tahlo_v2_11_8mm.step) | 3.4 × 20.3 × 9.0 | Nahrazuje ho v3. | `tahlo_11_8mm` |
| **klapka_A_v3** | [STL](nepouzivat/klapka_A_v3.stl) · [STEP](nepouzivat/klapka_A_v3.step) | 61.5 × 46.0 × 21.5 | Neobjednávat: díra Ø 2,5 mm je na čep moc těsná. Nahrazuje ji v6. | nový díl |
| **klapka_B_v3** | [STL](nepouzivat/klapka_B_v3.stl) · [STEP](nepouzivat/klapka_B_v3.step) | 61.5 × 51.9 × 19.6 | Neobjednávat: díra Ø 2,5 mm je na čep moc těsná. Nahrazuje ji v6. | nový díl |
| **klapka_A_v2** | [STL](nepouzivat/klapka_A_v2.stl) · [STEP](nepouzivat/klapka_A_v2.step) | 61.5 × 46.0 × 21.5 | Plná, těžší verze. Nahrazuje ji v6. | `klapka_A_s_cepem` |
| **klapka_B_v2** | [STL](nepouzivat/klapka_B_v2.stl) · [STEP](nepouzivat/klapka_B_v2.step) | 61.5 × 51.9 × 19.6 | Plná, těžší verze. Nahrazuje ji v6. | `klapka_B` |
| **klapky_v2_spojene** | [STL](nepouzivat/klapky_v2_spojene.stl) · [STEP](nepouzivat/klapky_v2_spojene.step) | 61.5 × 51.9 × 46.7 | Obě klapky v2 v jednom dílu na rozříznutí. JLC3DP spojené kovové díly nepodporuje. | `klapky_A_B_spojene` |
| **servo_paka_v2_12mm** | [STL](nepouzivat/servo_paka_v2_12mm.stl) · [STEP](nepouzivat/servo_paka_v2_12mm.step) | 9.1 × 21.2 × 10.4 | Při úplném zavření klapek naráží do připojení. Nahrazuje ji páka v3. | `paka_serva_12mm` |
| **servo_paka_v1** | [STL](nepouzivat/servo_paka_v1.stl) · [STEP](nepouzivat/servo_paka_v1.step) | 9.1 × 21.2 × 10.4 | Nahrazuje ji páka v3. | `servo_throtle_paka` |
| **servo_tahlo_v1** | [STL](nepouzivat/servo_tahlo_v1.stl) · [STEP](nepouzivat/servo_tahlo_v1.step) | 3.4 × 14.0 × 23.2 | Nahrazuje ho táhlo v3. | `paka_throttle` |

## Další kusy

Složka `dalsi_kusy/`: modely jen pro sestavu, znovu je netiskni.

<details><summary>Ukázat</summary>

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **klapka_A_v6_v_sestave** | [STL](dalsi_kusy/klapka_A_v6_v_sestave.stl) · [STEP](dalsi_kusy/klapka_A_v6_v_sestave.step) | 61.5 × 46.0 × 21.1 | Stejná klapka v poloze pro sestavu ve Fusion. | nový díl |
| **klapka_B_v6_v_sestave** | [STL](dalsi_kusy/klapka_B_v6_v_sestave.stl) · [STEP](dalsi_kusy/klapka_B_v6_v_sestave.step) | 61.5 × 51.9 × 19.1 | Stejná klapka v poloze pro sestavu ve Fusion. | nový díl |

</details>

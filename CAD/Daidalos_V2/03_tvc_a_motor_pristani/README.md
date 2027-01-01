# TVC a přistávací motor

Kardan, serva X a Y, motor pro přistání. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **tvc_drzak_motoru_v3** | [STL](k_vyrobe/tvc_drzak_motoru_v3.stl) · [STEP](k_vyrobe/tvc_drzak_motoru_v3.step) | 1 | 49.2 × 138.0 × 60.9 | Vnitřní trubka, ve které drží přistávací motor (osa X). Čep táhla je 5 mm vedle osy, patří do něj krytka_tahla_M3_v2 a kratší šroub M3×8. Patří k servo_X_paka_v5 a servo_X_tahlo_v2. | nový díl |
| **tvc_osy_podlozka** | [3MF](k_vyrobe/tvc_osy_podlozka.3mf) | 1 | podložka | Hotová podložka pro PrusaSlicer (MK4, tryska 0,6 mm, PETG): rám kardanu, držák motoru, páky a táhla obou serv, 4 krytky a 4 držáky ložisek na jednu raketu. | nový díl |
| **tvc_ram_osy_Y_v3** | [STL](k_vyrobe/tvc_ram_osy_Y_v3.stl) · [STEP](k_vyrobe/tvc_ram_osy_Y_v3.step) | 1 | 71.0 × 187.2 × 77.9 | Rám kardanu na hotové čepy cep_X. Hlava čepu je zapuštěná v těsné kapse Ø10,1 na obou stranách. V čepu táhla je díra na šroub M3×10. | nový díl |
| **servo_X_paka_v5** | [STL](k_vyrobe/servo_X_paka_v5.stl) · [STEP](k_vyrobe/servo_X_paka_v5.step) | 1 | 16.7 × 62.7 × 10.2 | Páka serva X k trupu P1 v6. Na servo ji drží zápustný šroub M3 (DIN 7991), hlava musí sedět v rovině páky. Do čepu patří krytka_tahla_M3_v2 a šroub M3×8, delší by narazil do držáku motoru. Viz tvc_rozsah_5st.md. | nový díl |
| **servo_X_tahlo_v2** | [STL](k_vyrobe/servo_X_tahlo_v2.stl) · [STEP](k_vyrobe/servo_X_tahlo_v2.step) | 1 | 26.5 × 12.5 × 6.0 | Táhlo od serva X, o 1 mm nižší. Patří k servo_X_paka_v5 a tvc_drzak_motoru_v3. | nový díl |
| **servo_Y_paka_v2** | [STL](k_vyrobe/servo_Y_paka_v2.stl) · [STEP](k_vyrobe/servo_Y_paka_v2.step) | 1 | 11.0 × 27.1 × 12.0 | Místo zářezu na pojistku má v čepu díru na šroub M3×10. | nový díl |
| **servo_Y_tahlo_v2** | [STL](k_vyrobe/servo_Y_tahlo_v2.stl) · [STEP](k_vyrobe/servo_Y_tahlo_v2.step) | 1 | 19.5 × 12.0 × 46.8 | Táhlo od serva Y, u páky má ubraný kousek ohybu, aby se vešla krytka. | nový díl |
| **krytka_tahla_M3_v2** | [STL](k_vyrobe/krytka_tahla_M3_v2.stl) · [STEP](k_vyrobe/krytka_tahla_M3_v2.step) | 4 | 10.6 × 10.6 × 1.8 | Krytka Ø10,6 × 1,8 mm se sraženou hranou na konec každého čepu táhel X a Y, drží ji zápustný šroub M3 (DIN 7991): na dvou čepech táhla X délka 8 mm, na dvou čepech táhla Y 10 mm. Tisk plochou stranou dolů. | nový díl |
| **cep_X** | [STL](k_vyrobe/cep_X.stl) · [STEP](k_vyrobe/cep_X.step) | 2 | 10.0 × 10.0 × 14.0 | Hliník, hotové kusy. Dřík Ø5 × 12 mm, hlava Ø10 × 1,9 mm. V CADu je jen jeden kus. | `pin_X1` |
| **cep_Y** | [STL](k_vyrobe/cep_Y.stl) · [STEP](k_vyrobe/cep_Y.step) | 2 | 20.0 × 10.0 × 10.0 | Hliník, nejlépe 6082-T6. | `pin_Y1` |
| **drzak_loziska_X** | [STL](k_vyrobe/drzak_loziska_X.stl) · [STEP](k_vyrobe/drzak_loziska_X.step) | 2 | 24.4 × 10.0 × 6.3 |  | `drzic_loziska_X1` |
| **drzak_loziska_Y** | [STL](k_vyrobe/drzak_loziska_Y.stl) · [STEP](k_vyrobe/drzak_loziska_Y.step) | 2 | 4.1 × 9.8 × 26.0 |  | `drzic_loziska_Y1` |
| **motor_pristani_trubka** | [STL](k_vyrobe/motor_pristani_trubka.stl) · [STEP](k_vyrobe/motor_pristani_trubka.step) | 1 | 45.0 × 240.0 × 45.0 | Trubka Ø 45 mm. V CADu stejný tvar jako u startovacího motoru. | `trubka_45mm_landing` |
| **motor_pristani_zatka** | [STL](k_vyrobe/motor_pristani_zatka.stl) · [STEP](k_vyrobe/motor_pristani_zatka.step) | 1 | 45.0 × 21.7 × 45.0 |  | `zatka_45mm_landing` |
| **motor_pristani_tryska** | [STL](k_vyrobe/motor_pristani_tryska.stl) · [STEP](k_vyrobe/motor_pristani_tryska.step) | 1 | 40.9 × 28.9 × 40.9 |  | `tryska_45mm_landing` |

## Nakoupené

Složka `nakoupene/`: kupuje se, model je jen pro sestavu.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **servo_X** | [STL](nakoupene/servo_X.stl) · [STEP](nakoupene/servo_X.step) | 1 | 40.4 × 15.6 × 33.7 | V CADu je i s pákou omylem nakloněné o 5°. | `Servo_SH17_X` |
| **servo_Y** | [STL](nakoupene/servo_Y.stl) · [STEP](nakoupene/servo_Y.step) | 1 | 33.0 × 40.4 × 13.2 |  | `Servo_SH17_Y` |
| **lozisko_X** | [STL](nakoupene/lozisko_X.stl) · [STEP](nakoupene/lozisko_X.step) | 2 | 16.2 × 16.2 × 5.2 |  | `kulickove_lozisko_X_1` |
| **lozisko_Y1** | [STL](nakoupene/lozisko_Y1.stl) · [STEP](nakoupene/lozisko_Y1.step) | 1 | 5.2 × 16.2 × 16.2 |  | `kulickove_lozisky_Y1` |
| **lozisko_Y2** | [STL](nakoupene/lozisko_Y2.stl) · [STEP](nakoupene/lozisko_Y2.step) | 1 | 5.2 × 15.8 × 15.8 | V CADu má trochu menší průměr než Y1 (15,8 místo 16,2 mm). | `kulickove_lozisky_Y2` |

## Nepoužívat

Složka `nepouzivat/`: stará verze nebo díl, který v raketě nebude.

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **tvc_drzak_motoru_v1** | [STL](nepouzivat/tvc_drzak_motoru_v1.stl) · [STEP](nepouzivat/tvc_drzak_motoru_v1.step) | 49.2 × 138.0 × 61.6 | Nahrazuje ho v2 s dírou na šroub v čepu táhla. | `inner_tube` |
| **tvc_drzak_motoru_v2** | [STL](nepouzivat/tvc_drzak_motoru_v2.stl) · [STEP](nepouzivat/tvc_drzak_motoru_v2.step) | 49.2 × 138.0 × 61.9 | Nahrazuje ho v3 s čepem táhla posunutým o 5 mm. | nový díl |
| **tvc_ram_osy_Y_v1** | [STL](nepouzivat/tvc_ram_osy_Y_v1.stl) · [STEP](nepouzivat/tvc_ram_osy_Y_v1.step) | 70.7 × 187.2 × 74.9 | Nahrazuje ho v3, čep X v něm držel jen v 5 mm plastu. | `osa_Y` |
| **tvc_ram_osy_Y_v2** | [STL](nepouzivat/tvc_ram_osy_Y_v2.stl) · [STEP](nepouzivat/tvc_ram_osy_Y_v2.step) | 70.7 × 187.2 × 81.2 | Nahrazuje ho v3, k v2 by byl potřeba delší čep, než jaký je vyrobený. | nový díl |
| **servo_X_paka_v2** | [STL](nepouzivat/servo_X_paka_v2.stl) · [STEP](nepouzivat/servo_X_paka_v2.step) | 12.5 × 62.8 × 10.4 | Nahrazuje ji páka v3 s dírou na šroub v čepu. | `servo_paka_X_upravena` |
| **servo_X_paka_v3** | [STL](nepouzivat/servo_X_paka_v3.stl) · [STEP](nepouzivat/servo_X_paka_v3.step) | 12.5 × 62.8 × 10.4 | Nahrazuje ji v4. Nad drážkováním serva zbývalo jen 0,1 mm a s hlavou šroubu došla TVC Y jen na 3,8°. | nový díl |
| **servo_X_paka_v4** | [STL](nepouzivat/servo_X_paka_v4.stl) · [STEP](nepouzivat/servo_X_paka_v4.step) | 12.5 × 62.8 × 10.4 | Nahrazuje ji v5. Při TVC X −5° a Y +5° narazila do trupu P1. | nový díl |
| **servo_X_tahlo_v1** | [STL](nepouzivat/servo_X_tahlo_v1.stl) · [STEP](nepouzivat/servo_X_tahlo_v1.step) | 26.5 × 12.5 × 7.0 | Nahrazuje ho v2. | `AX_konektor` |
| **servo_Y_paka_v1** | [STL](nepouzivat/servo_Y_paka_v1.stl) · [STEP](nepouzivat/servo_Y_paka_v1.step) | 11.0 × 27.1 × 12.0 | Nahrazuje ji v2. | `Servo_paka_Y` |
| **servo_Y_tahlo_v1** | [STL](nepouzivat/servo_Y_tahlo_v1.stl) · [STEP](nepouzivat/servo_Y_tahlo_v1.step) | 19.5 × 12.0 × 46.8 | Nahrazuje ho v2. | `AY_konektor` |
| **krytka_tahla_M3_v1** | [STL](nepouzivat/krytka_tahla_M3_v1.stl) · [STEP](nepouzivat/krytka_tahla_M3_v1.step) | 10.6 × 10.6 × 1.8 | Nahrazuje ji v2 se sraženou hranou, při TVC Y −5° měla od trupu P1 jen 0,4 mm. | nový díl |
| **servo_Y_tahlo_pojistka** | [STL](nepouzivat/servo_Y_tahlo_pojistka.stl) · [STEP](nepouzivat/servo_Y_tahlo_pojistka.step) | 5.5 × 10.5 × 2.5 | Nahrazuje ji krytka_tahla_M3 se šroubem. | `pojistka_na_Ay` |
| **cep_X_v2** | [STL](nepouzivat/cep_X_v2.stl) · [STEP](nepouzivat/cep_X_v2.step) | 10.0 × 10.0 × 18.0 | Delší čep k rámu v2, nevyrábět. | nový díl |
| **servo_X_paka_v1** | [STL](nepouzivat/servo_X_paka_v1.stl) · [STEP](nepouzivat/servo_X_paka_v1.step) | 12.5 × 62.8 × 10.4 | Nahrazuje ji páka v2. | `servo_paka_X` |

## Další kusy

Složka `dalsi_kusy/`: modely jen pro sestavu, znovu je netiskni.

<details><summary>Ukázat</summary>

| Díl | Soubory | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---|---|---|
| **lozisko_X_kus2** | [STL](dalsi_kusy/lozisko_X_kus2.stl) · [STEP](dalsi_kusy/lozisko_X_kus2.step) | 16.2 × 16.2 × 5.2 |  | `kulickove_lozisko_X_2` |
| **cep_Y_kus2** | [STL](dalsi_kusy/cep_Y_kus2.stl) · [STEP](dalsi_kusy/cep_Y_kus2.step) | 20.0 × 10.0 × 10.0 |  | `pin_Y2` |
| **drzak_loziska_X_kus2** | [STL](dalsi_kusy/drzak_loziska_X_kus2.stl) · [STEP](dalsi_kusy/drzak_loziska_X_kus2.step) | 24.4 × 10.0 × 6.3 |  | `drzic_loziska_X2` |
| **drzak_loziska_Y_kus2** | [STL](dalsi_kusy/drzak_loziska_Y_kus2.stl) · [STEP](dalsi_kusy/drzak_loziska_Y_kus2.step) | 4.1 × 9.8 × 26.0 |  | `drzic_loziska_Y2` |

</details>

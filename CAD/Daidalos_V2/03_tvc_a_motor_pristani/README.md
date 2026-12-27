# TVC a přistávací motor

Kardan, serva X a Y, motor pro přistání. [Zpět na přehled dílů](../README.md)

## K výrobě

Složka `k_vyrobe/`: platná verze: vytisknout, objednat nebo vyrobit.

| Díl | Soubory | Kusů | Rozměry X×Y×Z [mm] | Popis | Dřív |
|---|---|---:|---|---|---|
| **tvc_drzak_motoru** | [STL](k_vyrobe/tvc_drzak_motoru.stl) · [STEP](k_vyrobe/tvc_drzak_motoru.step) | 1 | 49.2 × 138.0 × 61.6 | Vnitřní trubka, ve které drží přistávací motor (osa X). | `inner_tube` |
| **tvc_ram_osy_Y_v2** | [STL](k_vyrobe/tvc_ram_osy_Y_v2.stl) · [STEP](k_vyrobe/tvc_ram_osy_Y_v2.step) | 1 | 70.7 × 187.2 × 81.2 | Rám kardanu. Díra čepu X je 9,6 mm dlouhá (dřív 5,5), aby se čep pod tahem motoru nevyviklal. Patří k němu delší čep cep_X_v2. | nový díl |
| **servo_X_paka_v2** | [STL](k_vyrobe/servo_X_paka_v2.stl) · [STEP](k_vyrobe/servo_X_paka_v2.step) | 1 | 12.5 × 62.8 × 10.4 | Pozor: zkušební kus. Sražená vnější hrana, TVC Y tak dojde na 4,6° místo 3,8°, když z páky nevyčnívá hlava šroubu. Nad drážkováním serva zbývá jen asi 0,1 mm a pevnost není spočítaná. | `servo_paka_X_upravena` |
| **servo_X_tahlo** | [STL](k_vyrobe/servo_X_tahlo.stl) · [STEP](k_vyrobe/servo_X_tahlo.step) | 1 | 26.5 × 12.5 × 7.0 | Táhlo od serva X. | `AX_konektor` |
| **servo_Y_paka** | [STL](k_vyrobe/servo_Y_paka.stl) · [STEP](k_vyrobe/servo_Y_paka.step) | 1 | 11.0 × 27.1 × 12.0 |  | `Servo_paka_Y` |
| **servo_Y_tahlo** | [STL](k_vyrobe/servo_Y_tahlo.stl) · [STEP](k_vyrobe/servo_Y_tahlo.step) | 1 | 19.5 × 12.0 × 46.8 | Táhlo od serva Y. | `AY_konektor` |
| **servo_Y_tahlo_pojistka** | [STL](k_vyrobe/servo_Y_tahlo_pojistka.stl) · [STEP](k_vyrobe/servo_Y_tahlo_pojistka.step) | 1 | 5.5 × 10.5 × 2.5 | Pojistka na táhlo serva Y. | `pojistka_na_Ay` |
| **cep_X_v2** | [STL](k_vyrobe/cep_X_v2.stl) · [STEP](k_vyrobe/cep_X_v2.step) | 2 | 10.0 × 10.0 × 18.0 | Hliník, nejlépe 6082-T6. Dřík Ø5 × 16,1 mm, hlava Ø10 × 1,9 mm. K rámu v2, v CADu je jen jeden kus. | nový díl |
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
| **tvc_ram_osy_Y_v1** | [STL](nepouzivat/tvc_ram_osy_Y_v1.stl) · [STEP](nepouzivat/tvc_ram_osy_Y_v1.step) | 70.7 × 187.2 × 74.9 | Nahrazuje ho v2, díra čepu X byla jen 5,5 mm dlouhá. | `osa_Y` |
| **cep_X_v1** | [STL](nepouzivat/cep_X_v1.stl) · [STEP](nepouzivat/cep_X_v1.step) | 10.0 × 10.0 × 14.0 | Nahrazuje ho v2, k rámu v2 je krátký. | `pin_X1` |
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

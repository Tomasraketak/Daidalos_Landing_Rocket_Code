# Daidalos_V2 – jednotlivé díly (STEP + STL)

132 dílů z `Daidalos- Landing Rocket V2.step`, vytvořil `tools/cad/step_parts.py`.

- `step/` – přesná geometrie pro CAD, `stl/` – síť pro slicer (cílová odchylka 0.05 mm).
- Díly jsou v souřadnicích sestavy (mm): otevřené najednou se složí zpátky, ve sliceru je polož na podložku.
- Názvy jsou z CADu bez diakritiky. Nepojmenovaná tělesa mají písmeno podle tvaru, stejné kusy stejné písmeno.
- `parts.json` – objem, rozměry a výsledek kontroly každého STL.
- Vynechaná tělesa s téměř nulovým objemem: Ariadna Dveře.
- Kontrola STL (bez děr, objem sedí s CADem): všechny v pořádku.
- **Upravené díly**, které v CADu sestavy ještě nejsou, jsou v [`upravy/`](upravy/README.md).

## Samostatné komponenty

| Soubor | Název v CADu | Objem [cm³] | Rozměry X×Y×Z [mm] |
|---|---|---:|---|
| `Spur_Gear_12_teeth` | Spur Gear 12 teeth | 12.88 | 61.0 × 47.4 × 39.8 |
| `T25_Horn` | T25 Horn | 0.19 | 4.5 × 9.0 × 9.0 |
| `3D_Anchor_PCB_2026_11_12` | 3D_Anchor-PCB_2026-11-12 | 4.92 | 16.7 × 60.1 × 37.0 |

## Landing legs v25

| Soubor | Název v CADu | Objem [cm³] | Rozměry X×Y×Z [mm] |
|---|---|---:|---|
| `pruzina_stlacena` | pružina stlačená | 1.73 | 14.5 × 35.0 × 14.5 |
| `spring_damper` | spring damper | 1.17 | 9.9 × 15.5 × 9.9 |
| `pouzdro_pruziny` | pouzdro pružiny | 23.44 | 33.9 × 118.0 × 33.9 |
| `pist` | píst | 11.26 | 20.8 × 92.0 × 20.8 |
| `carbon_rod1` | carbon rod1 | 11.61 | 10.2 × 375.0 × 10.2 |
| `drzic_secondary_rod` | držič secondary rod | 1.94 | 14.1 × 35.3 × 14.8 |
| `drzic_secondary_rod_2` | držič secondary rod 2 | 1.94 | 14.8 × 35.3 × 14.1 |
| `uhlikova_tycka_secondary_1` | uhlikova tyčka secondary 1 | 11.45 | 45.0 × 403.7 × 11.0 |
| `Noha_konec` | Noha konec | 18.81 | 38.0 × 59.3 × 37.9 |
| `uhlikova_tycka_secondary_2` | uhlikova tyčka secondary 2 | 10.43 | 10.8 × 367.9 × 40.8 |
| `spacer_bocnice` | spacer bocnice | 0.07 | 5.4 × 3.0 × 5.4 |
| `pouzdro_pruziny_1` | pouzdro pružiny (1) | 23.44 | 33.9 × 118.0 × 33.9 |
| `pouzdro_pruziny_2` | pouzdro pružiny (2) | 23.44 | 33.9 × 118.0 × 33.9 |
| `pouzdro_pruziny_3` | pouzdro pružiny (3) | 23.44 | 33.9 × 118.0 × 33.9 |
| `carbon_rod1_1` | carbon rod1 (1) | 11.61 | 10.2 × 375.0 × 10.2 |
| `carbon_rod1_2` | carbon rod1 (2) | 11.61 | 10.2 × 375.0 × 10.2 |
| `carbon_rod1_3` | carbon rod1 (3) | 11.61 | 10.2 × 375.0 × 10.2 |
| `drzic_secondary_rod_1` | držič secondary rod (1) | 1.94 | 14.8 × 35.3 × 14.1 |
| `drzic_secondary_rod_2_2` | držič secondary rod (2) | 1.94 | 14.1 × 35.3 × 14.8 |
| `drzic_secondary_rod_3` | držič secondary rod (3) | 1.94 | 14.8 × 35.3 × 14.1 |
| `drzic_secondary_rod_2_1` | držič secondary rod 2 (1) | 1.94 | 14.1 × 35.3 × 14.8 |
| `drzic_secondary_rod_2_2_2` | držič secondary rod 2 (2) | 1.94 | 14.8 × 35.3 × 14.1 |
| `drzic_secondary_rod_2_3` | držič secondary rod 2 (3) | 1.94 | 14.1 × 35.3 × 14.8 |
| `uhlikova_tycka_secondary_1_1` | uhlikova tyčka secondary 1 (1) | 11.45 | 11.0 × 403.7 × 45.0 |
| `uhlikova_tycka_secondary_1_2` | uhlikova tyčka secondary 1 (2) | 11.45 | 45.0 × 403.7 × 11.0 |
| `uhlikova_tycka_secondary_1_3` | uhlikova tyčka secondary 1 (3) | 11.45 | 11.0 × 403.7 × 45.0 |
| `Noha_konec_1` | Noha konec (1) | 18.81 | 37.9 × 59.3 × 38.0 |
| `Noha_konec_2` | Noha konec (2) | 18.81 | 38.0 × 59.3 × 37.9 |
| `Noha_konec_3` | Noha konec (3) | 18.81 | 37.9 × 59.3 × 38.0 |
| `uhlikova_tycka_secondary_2_1` | uhlikova tyčka secondary 2 (1) | 10.43 | 40.8 × 367.9 × 10.8 |
| `uhlikova_tycka_secondary_2_2` | uhlikova tyčka secondary 2 (2) | 10.43 | 10.8 × 367.9 × 40.8 |
| `uhlikova_tycka_secondary_2_3` | uhlikova tyčka secondary 2 (3) | 10.43 | 40.8 × 367.9 × 10.8 |
| `pist_1` | píst (1) | 11.26 | 20.8 × 92.0 × 20.8 |
| `pist_2` | píst (2) | 11.26 | 20.8 × 92.0 × 20.8 |
| `pist_3` | píst (3) | 11.26 | 20.8 × 92.0 × 20.8 |

## Hlavní sestava

| Soubor | Název v CADu | Objem [cm³] | Rozměry X×Y×Z [mm] |
|---|---|---:|---|
| `trubka_45mm` | trubka 45mm | 64.54 | 45.0 × 240.0 × 45.0 |
| `zatka_45mm` | zatka 45mm | 18.95 | 45.0 × 21.7 × 45.0 |
| `tryska_45mm` | tryska 45mm | 16.02 | 40.9 × 28.9 × 40.9 |
| `inner_tube` | inner tube | 51.03 | 49.2 × 138.0 × 61.6 |
| `kulickove_lozisko_X_1` | kuličkové ložisko X 1 | 0.96 | 16.2 × 16.2 × 5.1 |
| `kulickove_lozisko_X_2` | kuličkové ložisko X 2 | 0.96 | 16.2 × 16.2 × 5.1 |
| `drzic_loziska_X1` | držič ložiska X1 | 0.26 | 24.4 × 10.0 × 6.3 |
| `drzic_loziska_X2` | držič ložiska X2 | 0.26 | 24.4 × 10.0 × 6.3 |
| `kulickove_lozisky_Y1` | kuličkove ložisky Y1 | 0.96 | 5.2 × 16.2 × 16.2 |
| `pin_Y1` | pin Y1 | 0.53 | 20.0 × 10.0 × 10.0 |
| `pin_X1` | pin X1 | 0.39 | 10.0 × 10.0 × 14.0 |
| `osa_Y` | osa Y | 64.76 | 70.7 × 187.3 × 74.9 |
| `drzic_loziska_Y1` | držič ložiska Y1 | 0.29 | 4.1 × 9.8 × 26.0 |
| `kulickove_lozisky_Y2` | kuličkove ložisky Y2 | 0.87 | 5.2 × 15.8 × 15.8 |
| `pin_Y2` | pin Y2 | 0.53 | 20.0 × 10.0 × 10.0 |
| `drzic_loziska_Y2` | držič ložiska Y2 | 0.29 | 4.1 × 9.8 × 26.0 |
| `Servo_SH17_Throtlle` | Servo SH17 Throtlle | 11.14 | 33.0 × 40.4 × 13.2 |
| `AX_konektor` | AX konektor | 0.98 | 26.5 × 12.5 × 7.0 |
| `servo_paka_X` | servo paka X | 3.19 | 12.5 × 62.8 × 10.4 |
| `Horni_trup_P1` | Horní trup P1 | 221.88 | 135.3 × 205.8 × 135.3 |
| `GD_servo` | GD servo | 34.05 | 44.4 × 56.3 × 20.2 |
| `Servo_SH17_X` | Servo SH17 X | 11.19 | 40.4 × 15.6 × 33.7 |
| `AY_konektor` | AY konektor | 2.28 | 19.5 × 12.0 × 46.9 |
| `Servo_paka_Y` | Servo paka Y | 1.51 | 11.0 × 27.1 × 12.0 |
| `baterka_2S_2200mAh` | baterka 2S 2200mAh | 63.72 | 17.1 × 108.0 × 34.5 |
| `tryska_45mm_landing` | tryska 45mm landing | 16.02 | 40.9 × 28.9 × 40.9 |
| `trubka_45mm_landing` | trubka 45mm landing | 64.54 | 45.0 × 240.0 × 45.0 |
| `zatka_45mm_landing` | zatka 45mm landing | 18.95 | 45.0 × 21.7 × 45.0 |
| `kulickove_lozisko_Kridelko1` | kulickove ložisko Kridelko1 | 1.88 | 6.0 × 22.4 × 22.4 |
| `kridelko` | kridelko | 33.72 | 86.0 × 119.8 × 10.0 |
| `kridelka_trup` | kridelka trup | 149.60 | 102.4 × 205.0 × 102.4 |
| `kridelka_trup_2` | kridelka trup | 2.98 | 49.4 × 10.0 × 49.4 |
| `kridelka_trup_3` | kridelka trup | 2.98 | 49.4 × 10.0 × 49.4 |
| `Servo_SH17_Y` | Servo SH17 Y | 11.14 | 33.0 × 40.4 × 13.2 |
| `pripojeni_throttle` | pripojeni throttle | 2.16 | 30.3 × 51.7 × 57.1 |
| `paka_throttle` | paka throttle | 0.36 | 3.4 × 14.0 × 23.2 |
| `servo_throtle_paka` | servo throtle paka | 0.79 | 9.1 × 21.2 × 10.4 |
| `pripojeni_throttle_2` | pripojeni throttle 2 | 1.04 | 22.0 × 16.1 × 46.1 |
| `horni_spicka` | horni spicka | 83.36 | 101.8 × 191.2 × 95.7 |
| `Areokryt_servo` | Areokryt servo | 5.21 | 24.2 × 33.2 × 22.0 |
| `horni_spicka_dvere` | horni spicka dveře | 11.60 | 66.0 × 74.0 × 17.9 |
| `areokryt_servo_packa` | areokryt servo pačka | 0.25 | 9.4 × 17.2 × 9.2 |
| `kridelko_1_servo` | kridelko 1 servo | 5.21 | 23.9 × 33.2 × 10.0 |
| `paka_u_kridelka_1` | paka u kridelka 1 | 1.17 | 4.5 × 12.0 × 33.0 |
| `kridelka_1_spojovnik` | kridelka 1 spojovnik | 1.52 | 10.0 × 39.8 × 8.0 |
| `kridelko_1_servo_paka` | kridelko 1 servo paka | 0.64 | 9.5 × 9.0 × 20.6 |
| `Body175` | Body175 | 5.49 | 21.1 × 35.6 × 18.6 |
| `kuliskove_lozisko_thrust_model` | kuliskove lozisko thrust model | 0.11 | 5.0 × 6.0 × 6.0 |
| `Male_kulickoeve_lozisko` | Male kulickoeve lozisko | 0.07 | 3.0 × 6.0 × 6.0 |
| `kulickove_lozisko_Kridelko1_1` | kulickove ložisko Kridelko1 (1) | 1.88 | 22.4 × 22.4 × 6.0 |
| `kulickove_lozisko_Kridelko1_3` | kulickove ložisko Kridelko1 (3) | 1.88 | 22.4 × 22.4 × 6.0 |
| `kridelko_1` | kridelko (1) | 33.72 | 10.0 × 119.8 × 86.0 |
| `kridelko_2` | kridelko (2) | 33.72 | 86.0 × 119.8 × 10.0 |
| `kridelko_3` | kridelko (3) | 33.72 | 10.0 × 119.8 × 86.0 |
| `kridelko_1_servo_1` | kridelko 1 servo (1) | 5.21 | 10.0 × 33.2 × 23.9 |
| `kridelko_1_servo_2` | kridelko 1 servo (2) | 5.21 | 23.9 × 33.2 × 10.0 |
| `landig_legs_servo` | landig legs servo | 5.21 | 33.2 × 23.9 × 10.0 |
| `paka_u_kridelka_1_1` | paka u kridelka 1 (1) | 1.17 | 33.0 × 12.0 × 4.5 |
| `paka_u_kridelka_1_2` | paka u kridelka 1 (2) | 1.17 | 4.5 × 12.0 × 33.0 |
| `paka_u_kridelka_1_3` | paka u kridelka 1 (3) | 1.17 | 33.0 × 12.0 × 4.5 |
| `kridelka_1_spojovnik_1` | kridelka 1 spojovnik (1) | 1.52 | 8.0 × 39.8 × 10.0 |
| `kridelka_1_spojovnik_2` | kridelka 1 spojovnik (2) | 1.52 | 10.0 × 39.8 × 8.0 |
| `kridelka_1_spojovnik_3` | kridelka 1 spojovnik (3) | 1.52 | 8.0 × 39.8 × 10.0 |
| `kridelko_1_servo_paka_1` | kridelko 1 servo paka (1) | 0.64 | 20.6 × 9.0 × 9.5 |
| `kridelko_1_servo_paka_2` | kridelko 1 servo paka (2) | 0.64 | 9.5 × 9.0 × 20.6 |
| `kridelko_1_servo_paka_3` | kridelko 1 servo paka (3) | 0.64 | 20.6 × 9.0 × 9.5 |
| `dolni_spicka` | dolni spicka | 42.34 | 102.0 × 35.0 × 102.0 |
| `pojistka_na_Ay` | pojistka na Ay | 0.06 | 5.5 × 10.5 × 2.5 |
| `Trup_P3_prazdny_s_UWB` | Trup P3- prazdný s UWB | 165.92 | 102.4 × 197.5 × 102.4 |
| `Body1` | Body1 | 29.07 | 22.2 × 129.7 × 65.4 |
| `Body13` | Body13 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body14` | Body14 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body15` | Body15 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body16` | Body16 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body17` | Body17 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body18` | Body18 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body19` | Body19 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body20` | Body20 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body21` | Body21 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Body22` | Body22 | 0.06 | 4.4 × 5.0 × 9.8 |
| `Mikro_USB_dvere` | Mikro USB dveře | 0.12 | 6.0 × 12.5 × 1.8 |
| `Trup_P2_el_bay_Ariadna_V2_4_1` | Trup P2- el bay Ariadna V2 (4) (1) | 168.82 | 102.4 × 197.5 × 102.4 |
| `USB_C_Dvere` | USB C Dveře | 0.14 | 7.0 × 12.5 × 5.1 |
| `USB_C_dvere_2` | USB C dveře 2 | 0.12 | 7.0 × 12.5 × 1.8 |
| `Ariadna_Dvere` | Ariadna Dveře | 19.49 | 20.0 × 140.1 × 67.7 |
| `Trup_P4_upevneni_motoru` | Trup P4- upevnění motoru | 229.06 | 102.4 × 197.5 × 102.4 |
| `motor_areocover` | motor areocover | 104.29 | 102.4 × 30.6 × 102.4 |
| `adon_na_sroub` | adon na šroub | 0.04 | 3.4 × 4.9 × 4.9 |
| `Trup_P3_prazdny_2` | Trup P3- prazdný 2) | 149.58 | 102.4 × 197.5 × 102.4 |
| `RBF_kryt` | RBF kryt | 0.43 | 12.0 × 7.5 × 14.0 |
| `RBF_pin` | RBF pin | 0.59 | 10.8 × 2.9 × 46.9 |
| `tocidlo_landing_legs_deploy` | tocidlo landing legs deploy | 0.38 | 12.0 × 8.7 × 14.0 |
| `pin_labdung_legs_deploy` | pin labdung legs deploy | 0.81 | 30.4 × 5.0 × 14.4 |
| `lever_odjistovac` | lever odjistovac | 4.83 | 35.0 × 16.3 × 73.5 |

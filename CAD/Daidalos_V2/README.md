# Daidalos V2: 3D díly

Díly jsou seřazené **od špičky dolů**, každá část rakety má svou složku. U každého dílu leží `.stl` pro slicer a `.step` pro CAD.

**Chceš tisknout nebo objednávat? Ber jen ze složek `k_vyrobe`.** Nic z verzí v2 a vyšších zatím není vyzkoušené, výpočty jsou ve [výsledcích](../../docs/VYSLEDKY_2026-12.md).

| Složka | Co v ní je |
|---|---|
| **[01_spicka](01_spicka/README.md)** | horní a dolní špička, její odjištění |
| **[02_klapky](02_klapky/README.md)** | klapky na ubírání tahu, jejich servo a připojení k motoru |
| **[03_tvc_a_motor_pristani](03_tvc_a_motor_pristani/README.md)** | kardan, serva X a Y, motor pro přistání |
| **[04_trup_P1](04_trup_P1/README.md)** | horní trup s uchy na nohy |
| **[05_nohy](05_nohy/README.md)** | nohy, pružiny a jejich odjištění |
| **[06_trup_P2_ariadna](06_trup_P2_ariadna/README.md)** | trup s elektronikou, dvířka, RBF, baterka |
| **[07_trup_P3_uwb](07_trup_P3_uwb/README.md)** | trup s deskou UWB |
| **[08_trup_P4_a_motor_start](08_trup_P4_a_motor_start/README.md)** | trup s upevněním motoru, motor pro start |
| **[09_kridelka_a_aerokryt](09_kridelka_a_aerokryt/README.md)** | trup křidélek, křidélka, páky, zadní aerokryt |

## Podsložky

| Podsložka | Význam |
|---|---|
| `k_vyrobe/` | platná verze: vytisknout, objednat nebo vyrobit |
| `rozpracovane/` | zatím nevyrábět |
| `nakoupene/` | kupuje se, model je jen pro sestavu |
| `nepouzivat/` | stará verze nebo díl, který v raketě nebude |
| `dalsi_kusy/` | modely jen pro sestavu, znovu je netiskni |

## Na co si dát pozor

- [`klapka_A_v6_poloha_tisku`](02_klapky/k_vyrobe/klapka_A_v6_poloha_tisku.stl): před objednáním přečti `klapky_v6_navod.md`, je v něm poznámka pro výrobce a úpravy po vytištění.
- [`pripojeni_k_motoru_1`](02_klapky/k_vyrobe/pripojeni_k_motoru_1.stl): čepy mají v CADu Ø 2,5 mm, ale ložisko má díru 3 mm. Nasaď na ně mosaznou trubku Ø 3 mm převrtanou na 2,5 mm a na ni rozpěrný kroužek, postup je v `klapky_v6_navod.md`.
- [`pouzdro_pruziny_v6`](05_nohy/k_vyrobe/pouzdro_pruziny_v6.stl): tiskni na boku a jen společně s pístem v7, postup je v `zapadka_navod.md`.
- [`kridelko_v2`](09_kridelka_a_aerokryt/k_vyrobe/kridelko_v2.stl): do každého patří závitová tyč M4 × 51 a epoxid, bez tyče je čep mezi vrstvami na hranici pevnosti. Postup je v souboru `kridelko_v2_navod.md`.

## Všechno k výrobě

| Část rakety | Díl | Kusů |
|---|---|---:|
| **Špička** | [odjisteni_paka_v2](01_spicka/k_vyrobe/odjisteni_paka_v2.stl) | 1 |
|  | [horni_spicka_v4](01_spicka/k_vyrobe/horni_spicka_v4.stl) | 1 |
|  | [dolni_spicka_v4](01_spicka/k_vyrobe/dolni_spicka_v4.stl) | 1 |
|  | [horni_spicka_dvirka_v4](01_spicka/k_vyrobe/horni_spicka_dvirka_v4.stl) | 1 |
|  | [odjisteni_servo_packa_v3](01_spicka/k_vyrobe/odjisteni_servo_packa_v3.stl) | 1 |
|  | [odjisteni_servo_packa_v3_1_tecka_poloha_tisku](01_spicka/k_vyrobe/odjisteni_servo_packa_v3_1_tecka_poloha_tisku.stl) | ? |
|  | [odjisteni_servo_packa_v3_2_tecky_poloha_tisku](01_spicka/k_vyrobe/odjisteni_servo_packa_v3_2_tecky_poloha_tisku.stl) | ? |
|  | [odjisteni_servo_packa_v3_3_tecky_poloha_tisku](01_spicka/k_vyrobe/odjisteni_servo_packa_v3_3_tecky_poloha_tisku.stl) | ? |
|  | [1_horni_spicka](01_spicka/k_vyrobe/1_horni_spicka.3mf) | ? |
|  | [2_dolni_spicka_paka_packy](01_spicka/k_vyrobe/2_dolni_spicka_paka_packy.3mf) | ? |
|  | [3_dvirka](01_spicka/k_vyrobe/3_dvirka.3mf) | ? |
| **Klapky** | [klapka_A_v6_poloha_tisku](02_klapky/k_vyrobe/klapka_A_v6_poloha_tisku.stl) | 1 |
|  | [klapka_B_v6_poloha_tisku](02_klapky/k_vyrobe/klapka_B_v6_poloha_tisku.stl) | 1 |
|  | [klapka_A_v6_zkouska_z_plastu](02_klapky/k_vyrobe/klapka_A_v6_zkouska_z_plastu.stl) | 1 |
|  | [klapka_B_v6_zkouska_z_plastu](02_klapky/k_vyrobe/klapka_B_v6_zkouska_z_plastu.stl) | 1 |
|  | [tahlo_mezi_klapkami_15_1mm](02_klapky/k_vyrobe/tahlo_mezi_klapkami_15_1mm.stl) | 1 |
|  | [tahlo_mezi_klapkami_zkusebni_sada_14_8_az_15_4mm](02_klapky/k_vyrobe/tahlo_mezi_klapkami_zkusebni_sada_14_8_az_15_4mm.stl) | 1 |
|  | [servo_paka_v3_12mm](02_klapky/k_vyrobe/servo_paka_v3_12mm.stl) | 1 |
|  | [servo_tahlo_v3_11_8mm](02_klapky/k_vyrobe/servo_tahlo_v3_11_8mm.stl) | 1 |
|  | [pripojeni_k_motoru_1](02_klapky/k_vyrobe/pripojeni_k_motoru_1.stl) | 1 |
|  | [pripojeni_k_motoru_2](02_klapky/k_vyrobe/pripojeni_k_motoru_2.stl) | 1 |
|  | [servo_vlozka_na_sroub](02_klapky/k_vyrobe/servo_vlozka_na_sroub.stl) | 1 |
| **TVC a přistávací motor** | [tvc_drzak_motoru_v3](03_tvc_a_motor_pristani/k_vyrobe/tvc_drzak_motoru_v3.stl) | 1 |
|  | [tvc_osy_podlozka](03_tvc_a_motor_pristani/k_vyrobe/tvc_osy_podlozka.3mf) | 1 |
|  | [tvc_ram_osy_Y_v3](03_tvc_a_motor_pristani/k_vyrobe/tvc_ram_osy_Y_v3.stl) | 1 |
|  | [servo_X_paka_v5](03_tvc_a_motor_pristani/k_vyrobe/servo_X_paka_v5.stl) | 1 |
|  | [servo_X_tahlo_v2](03_tvc_a_motor_pristani/k_vyrobe/servo_X_tahlo_v2.stl) | 1 |
|  | [servo_Y_paka_v2](03_tvc_a_motor_pristani/k_vyrobe/servo_Y_paka_v2.stl) | 1 |
|  | [servo_Y_tahlo_v2](03_tvc_a_motor_pristani/k_vyrobe/servo_Y_tahlo_v2.stl) | 1 |
|  | [krytka_tahla_M3_v2](03_tvc_a_motor_pristani/k_vyrobe/krytka_tahla_M3_v2.stl) | 4 |
|  | [cep_X](03_tvc_a_motor_pristani/k_vyrobe/cep_X.stl) | 2 |
|  | [cep_Y](03_tvc_a_motor_pristani/k_vyrobe/cep_Y.stl) | 2 |
|  | [drzak_loziska_X](03_tvc_a_motor_pristani/k_vyrobe/drzak_loziska_X.stl) | 2 |
|  | [drzak_loziska_Y](03_tvc_a_motor_pristani/k_vyrobe/drzak_loziska_Y.stl) | 2 |
|  | [motor_pristani_trubka](03_tvc_a_motor_pristani/k_vyrobe/motor_pristani_trubka.stl) | 1 |
|  | [motor_pristani_zatka](03_tvc_a_motor_pristani/k_vyrobe/motor_pristani_zatka.stl) | 1 |
|  | [motor_pristani_tryska](03_tvc_a_motor_pristani/k_vyrobe/motor_pristani_tryska.stl) | 1 |
| **Trup P1** | [trup_P1_v6](04_trup_P1/k_vyrobe/trup_P1_v6.stl) | 1 |
| **Nohy** | [nohy_podlozka_1](05_nohy/k_vyrobe/nohy_podlozka_1.3mf) | 1 |
|  | [odjisteni_nohou](05_nohy/k_vyrobe/odjisteni_nohou.3mf) | 1 |
|  | [odjisteni_tocitko_3_velikosti](05_nohy/k_vyrobe/odjisteni_tocitko_3_velikosti.3mf) | ? |
|  | [nohy_podlozka_2_patky](05_nohy/k_vyrobe/nohy_podlozka_2_patky.3mf) | 1 |
|  | [nohy_podlozka_3_lidar](05_nohy/k_vyrobe/nohy_podlozka_3_lidar.3mf) | 1 |
|  | [zapadka_4_nohy](05_nohy/k_vyrobe/zapadka_4_nohy.3mf) | 1 |
|  | [zapadka_zkusebni_par](05_nohy/k_vyrobe/zapadka_zkusebni_par.3mf) | 1 |
|  | [pouzdro_pruziny_v6](05_nohy/k_vyrobe/pouzdro_pruziny_v6.stl) | 4 |
|  | [pouzdro_pruziny_v6_poloha_tisku](05_nohy/k_vyrobe/pouzdro_pruziny_v6_poloha_tisku.stl) | ? |
|  | [pist_v7](05_nohy/k_vyrobe/pist_v7.stl) | 4 |
|  | [pist_v7_poloha_tisku](05_nohy/k_vyrobe/pist_v7_poloha_tisku.stl) | ? |
|  | [patka_v2](05_nohy/k_vyrobe/patka_v2.stl) | 4 |
|  | [patka_v2_poloha_tisku](05_nohy/k_vyrobe/patka_v2_poloha_tisku.stl) | ? |
|  | [drzak_vzpery_A_v5](05_nohy/k_vyrobe/drzak_vzpery_A_v5.stl) | 4 |
|  | [drzak_vzpery_A_v5_poloha_tisku](05_nohy/k_vyrobe/drzak_vzpery_A_v5_poloha_tisku.stl) | ? |
|  | [drzak_lidaru_na_tyc](05_nohy/k_vyrobe/drzak_lidaru_na_tyc.stl) | 1 |
|  | [drzak_lidaru_na_tyc_poloha_tisku](05_nohy/k_vyrobe/drzak_lidaru_na_tyc_poloha_tisku.stl) | ? |
|  | [drzak_vzpery_B_v5](05_nohy/k_vyrobe/drzak_vzpery_B_v5.stl) | 4 |
|  | [drzak_vzpery_B_v5_poloha_tisku](05_nohy/k_vyrobe/drzak_vzpery_B_v5_poloha_tisku.stl) | ? |
|  | [podlozka_bocnice](05_nohy/k_vyrobe/podlozka_bocnice.stl) | 1 |
|  | [podlozka_bocnice_poloha_tisku](05_nohy/k_vyrobe/podlozka_bocnice_poloha_tisku.stl) | ? |
|  | [odjisteni_tocitko_v4](05_nohy/k_vyrobe/odjisteni_tocitko_v4.stl) | 1 |
|  | [odjisteni_tocitko_v4_poloha_tisku](05_nohy/k_vyrobe/odjisteni_tocitko_v4_poloha_tisku.stl) | ? |
|  | [odjisteni_tocitko_v4_tesnejsi_poloha_tisku](05_nohy/k_vyrobe/odjisteni_tocitko_v4_tesnejsi_poloha_tisku.stl) | ? |
|  | [odjisteni_tocitko_v4_volnejsi_poloha_tisku](05_nohy/k_vyrobe/odjisteni_tocitko_v4_volnejsi_poloha_tisku.stl) | ? |
|  | [odjisteni_pin_v2](05_nohy/k_vyrobe/odjisteni_pin_v2.stl) | 1 |
|  | [odjisteni_pin_v2_poloha_tisku](05_nohy/k_vyrobe/odjisteni_pin_v2_poloha_tisku.stl) | ? |
| **Trup P2 s Ariadnou** | [trup_P2_v6](06_trup_P2_ariadna/k_vyrobe/trup_P2_v6.stl) | 1 |
|  | [dvirka_ariadna_v5](06_trup_P2_ariadna/k_vyrobe/dvirka_ariadna_v5.stl) | 1 |
|  | [dvirka_usb_c_1](06_trup_P2_ariadna/k_vyrobe/dvirka_usb_c_1.stl) | 1 |
|  | [dvirka_usb_c_2](06_trup_P2_ariadna/k_vyrobe/dvirka_usb_c_2.stl) | 1 |
|  | [dvirka_micro_usb](06_trup_P2_ariadna/k_vyrobe/dvirka_micro_usb.stl) | 1 |
|  | [rbf_kryt](06_trup_P2_ariadna/k_vyrobe/rbf_kryt.stl) | 1 |
|  | [rbf_pin](06_trup_P2_ariadna/k_vyrobe/rbf_pin.stl) | 1 |
| **Trup P3 s UWB** | [trup_P3_v5](07_trup_P3_uwb/k_vyrobe/trup_P3_v5.stl) | 1 |
| **Trup P4 a startovací motor** | [trup_P4_v9](08_trup_P4_a_motor_start/k_vyrobe/trup_P4_v9.stl) | 1 |
|  | [motor_start_trubka](08_trup_P4_a_motor_start/k_vyrobe/motor_start_trubka.stl) | 1 |
|  | [motor_start_zatka](08_trup_P4_a_motor_start/k_vyrobe/motor_start_zatka.stl) | 1 |
|  | [motor_start_tryska](08_trup_P4_a_motor_start/k_vyrobe/motor_start_tryska.stl) | 1 |
| **Křidélka a aerokryt** | [trup_kridelek_v11](09_kridelka_a_aerokryt/k_vyrobe/trup_kridelek_v11.stl) | 1 |
|  | [kridelko_v2](09_kridelka_a_aerokryt/k_vyrobe/kridelko_v2.stl) | 4 |
|  | [kridelko_v2_rozperka_vnitrni_2_6mm](09_kridelka_a_aerokryt/k_vyrobe/kridelko_v2_rozperka_vnitrni_2_6mm.stl) | 4 |
|  | [kridelko_v2_rozperka_vnejsi_3_15mm](09_kridelka_a_aerokryt/k_vyrobe/kridelko_v2_rozperka_vnejsi_3_15mm.stl) | 4 |
|  | [aerokryt_v3](09_kridelka_a_aerokryt/k_vyrobe/aerokryt_v3.stl) | 1 |
|  | [paka_na_kridelku](09_kridelka_a_aerokryt/k_vyrobe/paka_na_kridelku.stl) | 4 |
|  | [tahlo_kridelka](09_kridelka_a_aerokryt/k_vyrobe/tahlo_kridelka.stl) | 4 |
|  | [servo_paka_v2](09_kridelka_a_aerokryt/k_vyrobe/servo_paka_v2.stl) | 4 |

## Jak číst názvy

- `_v1`, `_v2`, `_v3` je verze dílu. Díl bez čísla má jen jednu.
- `_A` a `_B` jsou dva různé díly k sobě, `_1` a `_2` dva kusy jedné skupiny.
- `_kus2` až `_kus4` jsou stejné díly na jiném místě sestavy.
- `X` a `Y` jsou osy naklápění motoru.
- Názvy jsou bez diakritiky a mezer.

Díly jsou v souřadnicích sestavy (mm), otevřené najednou se složí zpátky. Mimo ně leží jen křidélko v2 s rozpěrkami, klapky `_poloha_tisku` a `_zkouska_z_plastu`, táhla a spojené klapky.

## Nová verze dílu

1. Soubory dej do `k_vyrobe` s vyšším číslem verze a starou verzi přesuň do `nepouzivat`.
2. Uprav cesty v [`nazvy_dilu.csv`](nazvy_dilu.csv). Je v něm i **starý název každého dílu**.
3. Spusť `python3 tools/cad/prehled_dilu.py CAD/Daidalos_V2`, zkontroluje soubory a přepíše tyhle přehledy.

Nový export celé sestavy (`tools/cad/step_parts.py`) dá díly podle CSV na stejná místa. Díl, který v CSV není, uloží do `00_nezarazene`. Když novou verzi překreslíš i do Fusion, přepiš v CSV cestu u jejího názvu z CADu, jinak by ji export uložil na místo staré verze. Údaje o objemu a kontrole jsou v [`parts.json`](parts.json).

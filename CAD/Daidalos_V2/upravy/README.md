# Upravené díly

Díly změněné mimo Fusion. Ve zdrojovém STEPu sestavy ještě nejsou, proto leží zvlášť a nový export je nepřepíše.
Každý má `.step` i `.stl` (sada zkušebních táhel jen `.stl`). Kromě táhel a spojených klapek jsou v souřadnicích sestavy.

**Nic z toho zatím není vyrobené ani vyzkoušené.** Výpočty a obrázky: [`docs/VYSLEDKY_2026-12.md`](../../../docs/VYSLEDKY_2026-12.md).

## `trupy/`: stěna 1,2 mm, vnější průměr 101,6 mm

| Soubor | Nahrazuje | Změna |
|---|---|---|
| `Horni_trup_P1_upraveny` | `Horni_trup_P1` | Tenčí stěna, silnější ucha nohou, výztuha 2 mm za uchy vzpěr. Spodních 18 mm zůstává Ø 102,4. |
| `Trup_P2_el_bay_Ariadna_V2_4_1_1p2mm` | `Trup_P2_el_bay_Ariadna_V2_4_1` | Tenčí stěna, dvě svislé výztuhy 8 × 15 mm vedle otvoru. |
| `Trup_P3_prazdny_s_UWB_1p2mm` | `Trup_P3_prazdny_s_UWB` | Tenčí stěna. |
| `Trup_P4_upevneni_motoru_1p2mm` | `Trup_P4_upevneni_motoru` | Tenčí stěna. |
| `Ariadna_Dvere_1p2mm` | `Ariadna_Dvere` | Tenčí stěna, k P2 výš. |

## `kridelka/`: křidélka s rozpětím 110 mm

| Soubor | Nahrazuje | Změna |
|---|---|---|
| `kridelka_trup_1p2mm_osa807` | `kridelka_trup` | Ø 101,6 po celé délce, ložiska a držáky serv o 35,5 mm výš na nové ose y = 807. Původní trup k větším křidélkům nesedí. |
| `kridelka_trup_2_posunuty` | `kridelka_trup_2` | Přední středicí kroužek o 36,5 mm výš. |
| `motor_aerocover_101p6` | `motor_areocover` | Ø 101,6, šrouby pootočené o 45° mezi křidélka. |
| `kridelko_110` | `kridelko` | Rozpětí 110 místo 70 mm. **Zjednodušený tvar z CFD:** čep je hladký válec Ø 10. Před tiskem do něj doplň spojení s pákou serva podle původního dílu. |

## `spicka/`

| Soubor | Nahrazuje | Změna |
|---|---|---|
| `horni_spicka_spicata` | `horni_spicka` | Ostrý hrot, tenčí stěna, dole vnitřní lem proti ohybu od pružin. |
| `horni_spicka_dvere_spicata` | `horni_spicka_dvere` | Dvířka k ní. |
| `dolni_spicka_drazky25` | `dolni_spicka` | Drážky pro pružiny 25 místo 23 mm. Jen když bude horní špička zamčená celé dny, jinak stačí původní díl. |

## `klapky/`: klapky bez ozubení (rozpracované)

> ⚠️ **Zatím neobjednávat.** Poloha čepu a délky ramen klapek se ještě prověřují, takže se klapky, páka i táhla můžou změnit.

| Soubor | Co to je |
|---|---|
| `klapka_A_s_cepem`, `klapka_B` | Ocelové klapky (316L), nahrazují `Spur_Gear_12_teeth`. Od každé jeden kus. |
| `klapky_A_B_spojene` | Obě v jednom dílu na rozříznutí. JLC3DP spojené kovové díly nepodporuje, může ji odmítnout. |
| `tahlo_spojovaci_15_1mm` | Překřížené táhlo mezi klapkami, výchozí rozteč 15,1 mm. |
| `sada_7_tahel_14_8_az_15_4mm` | Zkušební táhla pro výběr správné rozteče, 1 až 7 zářezů. |
| `paka_serva_12mm`, `tahlo_11_5mm` | Páka serva klapek a táhlo k ní, nahrazují `servo_throtle_paka` a `paka_throttle`. |

Před objednáním změř čepy na titanovém připojení: v CADu mají Ø 2,5 mm, ložisko 3 × 6 × 2,5 mm má díru 3 mm.

## Páka serva X

`servo_paka_X_upravena` nahrazuje `servo_paka_X`. Má sraženou vnější hranu u serva, na kraji z 5 mm na asi 2,5 mm. Délka i čep jsou beze změny (23. 12. 2026).

- Zvětší rozsah TVC Y v plusu z 3,8° na 4,6°, ale jen když z páky nevyčnívá hlava šroubu. S hlavou zůstává 3,8°.
- Zkušební kus: nad drážkováním serva zbývá v nejtenčím místě asi 0,1 mm a pevnost není spočítaná.
- Poloha odpovídá sestavě ve STEPu, kde jsou servo X i páka omylem nakloněné o 5°. Sedí tedy na místo původní páky.

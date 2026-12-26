# Klapky v5: objednání, úprava a montáž

[Zpět na díly](README.md). Ověřené je to jen výpočtem a v CADu, nic ještě není vyrobené.

## Objednání
- `klapka_A_v5_poloha_tisku` a `klapka_B_v5_poloha_tisku`, od každé jeden kus, ocel 316L (SLM), JLC3DP.
- Soubory už jsou natočené pro tisk: klapka stojí na rohu, náboje a hrana míří nahoru. Polohu nakonec volí výrobce.
- Do poznámky k objednávce napiš:

> Please print in the orientation of the supplied file. No supports on the concave inner surface or on its thin free edge. Please keep supports out of the bearing pockets.

![Poloha při tisku](klapky_v5_poloha_tisku.png)

## Úprava po vytištění
1. Čep pro táhlo od serva má schválně 3,3 mm. Opiluj ho na 3 mm.
2. Dvě díry pro táhlo mezi klapkami převrtej na 2,5 mm a vyřízni závit M3.
3. Změř čepy na titanovém připojení. V CADu mají 2,5 mm, ložisko má díru 3 mm: nasaď na ně mosaznou trubičku 3 × 0,25 mm. Když je tisk tlustší, čepy opiluj.

## Montáž
1. Do klapek vlep zevnitř čtyři ložiska.
2. `servo_tahlo_v3_11_8mm` nasuň zevnitř na čep klapky A. Po vložení motoru už se tam nedostaneš.
3. Obě části připojení vlož jednu po druhé mezi ramena klapek a posuň je ven do ložisek.
4. Zvenku přišroubuj `tahlo_mezi_klapkami_15_1mm` dvěma šrouby M3 × 8.
5. Shora zasuň motor a přišroubuj ho čtyřmi šrouby M4 × 8 přes připojení a trubku do trysky.
6. Zasuň servo, přišroubuj ho a teprve pak nasaď páku a táhlo.
7. Rukou projeď celý chod a celek zasuň od špičky do rakety. Musí být otočený o 180° proti STEPu, jinak servo narazí do dolní špičky.

# Klapky v6: objednání, úprava a montáž

[Zpět na díly](README.md). Ověřené je to jen výpočtem a v CADu, nic ještě není vyrobené.

## Objednání
- `klapka_A_v6_poloha_tisku` a `klapka_B_v6_poloha_tisku`, od každé jeden kus, ocel 316L (SLM), JLC3DP.
- Soubory už jsou natočené pro tisk: klapka stojí na rohu, náboje a hrana míří nahoru. Polohu nakonec volí výrobce.
- Do poznámky k objednávce napiš:

> Please print in the orientation of the supplied file. No supports on the concave inner surface or on its thin free edge. Please keep supports out of the bearing pockets.

![Poloha při tisku](klapky_v6_poloha_tisku.png)

## Úprava po vytištění
1. Čep pro táhlo od serva má schválně 3,3 mm. Opiluj ho na 3 mm.
2. Dvě díry pro táhlo mezi klapkami převrtej na 2,5 mm a vyřízni závit M3.
3. Změř čepy na titanovém připojení. V CADu mají 2,5 mm, ložisko má díru 3 mm: podle toho vyrob trubičky v dalším bodě. Když je tisk tlustší, čepy opiluj.
4. Na každý čep nasaď mosaznou trubku Ø 3,0 mm převrtanou na 2,5 mm. Přes ni navleč rozpěrný kroužek z trubky 4,0/3,1 mm, dlouhý asi 1,7 mm. Kroužek patří mezi připojení a ložisko a drží klapku, aby nedřela o titan.

## Zkouška z plastu
Na Prusu jsou `klapka_A_v6_zkouska_z_plastu` a `klapka_B_v6_zkouska_z_plastu`, položené na rovnou zadní plochu. Podpory budou hlavně pod rameny. Soubory `_poloha_tisku` jsou jen pro kov, z desky Prusy by nejspíš spadly. Plastové klapky nepatří k motoru.

## Montáž
1. Do klapek vlep zevnitř čtyři ložiska.
2. `servo_tahlo_v3_11_8mm` nasuň zevnitř na čep klapky A. Po vložení motoru už se tam nedostaneš.
3. Obě části připojení vlož jednu po druhé mezi ramena klapek a posuň je ven do ložisek.
4. Zvenku přišroubuj `tahlo_mezi_klapkami_15_1mm` dvěma šrouby M3 × 8.
5. Shora zasuň motor a přišroubuj ho čtyřmi šrouby M4 × 8 přes připojení a trubku do trysky.
6. Zasuň servo, přišroubuj ho a teprve pak nasaď `servo_paka_v3_12mm` a táhlo. Šroub v páce u táhla nesmí být delší než M3 × 10.
7. Rukou projeď celý chod a celek zasuň od špičky do rakety. Musí být otočený o 180° proti STEPu, jinak servo narazí do dolní špičky.

## Úplné zavření při kalibraci
Jen bez motoru. S pákou v3 jdou klapky zavřít až na dotyk, stará páka v2 by dřív narazila do připojení.
- Dotyk čekej asi 9,5° serva za polohou 3,5°. Dojížděj po malých krocích a po dotyku hned povol.
- Táhlo od serva nesmí být kratší než 11,7 mm, jinak klapky nedovřou.

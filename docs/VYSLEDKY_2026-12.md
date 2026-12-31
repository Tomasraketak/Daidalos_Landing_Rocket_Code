# Výsledky, limity a rozhodnutí (stav 25. 12. 2026)

Souhrn výpočtů a návrhů z prosince 2026. Daidalos ještě neletěl.

| Značka | Význam |
|---|---|
| 🟢 | **změřeno** na skutečném motoru nebo zváženo |
| 🔵 | **spočítáno**: CFD, simulace nebo výpočet z CADu, na raketě neověřeno |
| 🟣 | **rozhodnuto** |
| 🟡 | **návrh**, zatím neschválený ani nevyrobený |

- Díly ke stažení (STEP + STL): [`CAD/Daidalos_V2`](../CAD/Daidalos_V2/README.md), k tisku a objednání jen ze složek `k_vyrobe`
- Rendery rakety: [`CAD/rendery`](../CAD/rendery/README.md)

![Daidalos V2](../CAD/rendery/studio-tyrkys.jpg)

## Co teď rozhoduje

1. **Zapálit a změřit Mithos V2.** Přistávací motor se zatím nepodařilo zapálit, všechny jeho hodnoty jsou odhad.
2. **Upravit klapky.** S dnešními by raketa se silnějším motorem podle simulace skoro nikdy nepřistála.
3. **Dostat do letového kódu skutečnou raketu.** Viz [Letový kód proti skutečnosti](#letový-kód-proti-skutečnosti).

## Letový kód proti skutečnosti

**Opraveno ve fw 3.42:** kód počítá se správným sloupcem (u motoru zatím s odhadem V2, po Fire 4 přepsat podle
`CALIBRATION_MANUAL.md` 9.1a, pulzy klapek doladit podle kap. 6.5). Tabulka ukazuje, co nesedělo ve fw 3.41:

| Co | V kódu 3.41 | Správně |
|---|---|---|
| Hmotnost | 2,85 kg | 🔵 asi 3,88 kg při přistávacím zážehu |
| Rameno těžiště–kardan | 0,70 m | 🔵 asi 0,30 m |
| Motor v tabulkách | V1 | přistává se s V2, po změření tabulky vygenerovat znovu (`tools/gen_guidance_tables.py`) |
| Mez TVC Y (`DG_TVC_Y_MAX_DEG`) | 4,75° | 🔵 v CADu díly narazí už při +4,6°, s hlavou šroubu páky při +3,8° |
| Chod serva klapek | 1150–1900 µs, tedy asi 67° | 🔵 dnešní mechanismus má jen asi 29° |
| Nejmenší tah (`DG_CLAMP_MIN`) | 0,10 | 🔵 dnešní klapky 0,78 (247 N) až 0,55 (103 N), nové 0,22 |

## Hmotnost a těžiště 🔵

🟣 Platí lehčí verze: stěna trupu 1,2 mm, vnější průměr 101,6 mm, baterie 2S 900 mAh. Raketa není zvážená.
Vzdálenosti jsou od původního hrotu špičky, i když už je odhozená. Klapky jsou ocelové (76,6 g pár) a jejich
připojení titanové; starší tabulka 4,19 kg je počítala z plastu.

| Fáze | Hmotnost | Těžiště | Střed tlaku (CP) |
|---|---:|---:|---|
| Na rampě | 4,26 kg | 57,3 cm | asi 62 cm |
| Startovací motor dohořel | 3,98 kg | 54,2 cm | asi 62 cm |
| Špička odhozená | 3,88 kg | 55,3 cm | 64 cm (±4) |
| Brzdění, půlka paliva | 3,72 kg | 56,6 cm | asi 52 cm (odhad) |
| Nohy venku, půlka paliva | 3,72 kg | 52,2 cm | 43 až 72 cm, nejisté |
| Dosednutí | 3,56 kg | 53,4 cm | 43 až 72 cm, nejisté |

Bez tahu a se složenýma nohama je raketa stabilní. Při brzdění ji musí držet vychýlená tryska.

| Část | Hmotnost |
|---|---:|
| Trup a špička | 1 313 g |
| Přistávací motor | 744 g |
| Startovací motor | 677 g |
| Přistávací nohy | 636 g |
| Naklápění motoru a klapky | 292 g |
| Elektronika a baterie | 282 g |
| Křidélka | 244 g |

## Motory Mithos 45 mm

🟣 V1 je startovací, V2 přistávací.

| | V1, Fire 1 🟢 | V1, Fire 3 🟢 | V2 🔵 (odhad) |
|---|---:|---:|---:|
| Celkový impuls | 259,8 N·s | 223,9 N·s | 252–295 N·s |
| Největší tah | 269 N | 120 N | 103–247 N |
| Zpoždění zážehu | 1,71 s | 1,22 s | nezměřeno |

Dva motory stejné konstrukce se lišily ve špičkovém tahu 2,2×. Výpočty letu se proto dělají pro oba průběhy, „jako Fire 1“ a „jako Fire 3“. U Fire 2 se tah nezaznamenal.

![Tah V1 a odhad V2](img/vysledky/motor-v2-tah.png)

## Výška letu 🔵

| Hmotnost na rampě, motor V1 | jako Fire 1 | jako Fire 3 |
|---|---:|---:|
| **4,26 kg** (lehčí verze, ocelové klapky) | **asi 138 m** | **asi 80 m** |
| 4,19 kg (lehčí verze, plastové klapky) | 142 m | 83 m |
| 4,41 kg (původní) | 129 m | 73 m |
| 3,4 kg | 198 m | 130 m |

Cíl 200 m tedy s V1 ani s lehčí verzí nevychází.

![Výška podle hmotnosti](img/vysledky/vyska-podle-hmotnosti.png)

## Start 🔵

| Limit | Hodnota |
|---|---|
| Startovací tyč | 3 m |
| Vítr | do 3 m/s |
| Rychlost při opuštění tyče | aspoň 8 m/s, od ní kód řídí křidélka |
| Osa tahu vedle těžiště, dnešní řízení | do 0,25° (asi 2,4 mm) |

Největší riziko je motor, který netlačí přesně přes těžiště:

| Odchylka osy tahu | Náklon s dnešním řízením | S navrženou úpravou 🟡 |
|---|---:|---:|
| 0,5° | 30 až 56° | 10° |
| 0,75° | 67 až 87° | 22° |
| 1° | 82 až 112° | 36 až 41° |

🟡 Úprava: za tahu raketu pomalu roztočit (1 otáčka za sekundu), pustit křidélka na ±19°, zrychlit jejich reakci a po dohoření rotaci zastavit. V kódu není.

▶️ [Animace náklonu po startu](img/vysledky/animace-naklon-po-startu.mp4) (původní hmotnost 4,41 kg)

![Rychlost při opuštění tyče](img/vysledky/startovaci-tyc.png)

## Překlopení a přistání 🔵

Překlopení křidélky před vrcholem v kódu už je (od fw 3.40), začíná při stoupání 23 m/s. Raketa je pak špičkou dolů asi 15 až 23 m pod vrcholem.

▶️ [Animace překlopení](img/vysledky/animace-preklopeni.mp4)

**Kolik letů dosedne do 2 m/s.** Počítáno s motorem V2 a s přeladěným dosednutím, které v kódu zatím není:

| Klapky | V2 jako Fire 1 | V2 jako Fire 3 |
|---|---:|---:|
| Dnešní | 0 až 4 % | 52 až 78 % |
| Upravené, tah asi na 20 % (4,16 kg) | asi 80 % | 88 až 90 % |

- Dnešní kód bez přeladění by do 2 m/s dosedl jen v 0 až 16 % letů, i kdyby klapky ubíraly na 10 % tahu.
- Celý chod klapek musí trvat nejvýš asi 80 ms. Při dvojnásobku klesne 80 % na 65 %.
- Starší procenta (98,2 % z LandSimu, 97,5 % z testů firmwaru) neplatí: počítala s 2,85 kg, jiným motorem a dosednutím až do 4 m/s.

## Klapky na ubírání tahu 🔵

Klapky ještě nebyly v proudu spalin, všechno je z CFD při tahu 247 N. „Otevření“ je úhel jedné klapky.

**Problém dnešních klapek:** spaliny tlačí na 5 mm vysoká čela a roztahují klapky od sebe. Servo je zavře jen asi na 10°, takže zůstane 78 % tahu.

![Proč vzniká moment](img/vysledky/klapky-proc-moment.png)
![Spaliny a tlak ve 3,5°](img/vysledky/klapky-spaliny-porovnani.png)

Moment 1,7 kg·cm na obrázku je s táhlem 11,5 mm a bez tření, s dnes platným táhlem 11,8 mm a třením je to 2,3 kg·cm.

![Tlak na klapkách](img/vysledky/klapky-tlak-3d.png)

<details>
<summary>Teplota spalin u dnešních klapek podle otevření</summary>

![Spaliny u dnešních klapek](img/vysledky/klapky-spaliny-dnesni.png)

</details>

| Možnost | Nejmenší tah | Moment na servu |
|---|---:|---:|
| Dnešní stav | 78 % | 6,4 kg·cm |
| **Nové klapky, páka 12 mm, táhlo 11,8 mm** 🟡 | **22 %** (3,5°), 8 % (2°, od fw 3.43) | **2,3 kg·cm** ve 3,5°, 3,9 ve 2° (i se třením) |

![Tah a moment](img/vysledky/klapky-tah-a-moment.png)

Graf momentu je s dnešní pákou, tabulka u nových klapek s pákou 12 mm.

### Doporučený návrh: bez ozubení, s překříženým táhlem 🟡

Dnešní ozubení má v CADu vůli ±1,75°, takže by jedna klapka zůstala otevřenější. Nové klapky spojuje krátké překřížené táhlo na ložiskách a mezi 3,5 a 13° se liší nejvýš o 0,3°.

![Ozubení a překřížené táhlo](img/vysledky/klapky-bez-ozubeni.png)

▶️ [Animace mechanismu a tahu](img/vysledky/animace-klapky.mp4) (ještě s táhlem od serva 11,5 mm, úhly serva se proto o něco liší)

- **Objednat verzi v6** podle [návodu na objednání a montáž](../CAD/Daidalos_V2/02_klapky/klapky_v6_navod.md). Je odlehčená a má hladká ramena bez zbytků ozubení. Pár váží 77 g, plné klapky v2 91 g a původní 102 g. Strana ke spalinám je stejná, proto by pro ni měl platit tah i moment výš, nové CFD se nepočítalo.
- **Čepy na titanovém připojení** mají v CADu Ø 2,5 mm, ale ložisko má díru 3 mm. Připojení už je vytištěné, proto na čepy nasadit mosaznou trubku Ø 3 mm převrtanou na 2,5 mm a na ni rozpěrný kroužek, aby klapky nedřely o titan.
- **Obě táhla z hliníku**, třeba 6061. Táhlo mezi klapkami má na konci hoření až 107 °C a čep táhla od serva až 141 °C, plast je jen na zkoušky bez motoru.
- **Servo potřebuje 8,4 V.** Chod pak trvá asi 70 až 75 ms, při 6 V přes 110 ms (počítáno s táhlem 11,5 mm, s 11,8 mm je dráha serva o 1° kratší).
- **S motorem nezavírat pod 2°** (od fw 3.43, 8 % tahu, 3,9 kg·cm na servu při 247 N i se třením). Mezera je tam 2,7 mm a mohla by se ucpat struskou. Bez motoru jdou klapky kvůli kalibraci zavřít až na dotyk, ale jen s pákou `servo_paka_v3_12mm`, starší naráží do připojení. Páka s táhlem by se srovnaly až 16° serva za touto polohou.
- **Po složení** nastavit krajní polohy podle změřeného úhlu klapek. Rozdíl 0,3 mm na táhle posune servo o několik stupňů.
- **Teplota hrany** odlehčené klapky ve 3,5° vychází (počítáno na v3) 810 °C, nepříznivě 985 °C (plná 800 a 970 °C). Ocel 316 se taví od 1 390 °C. Klapka v6 využije nejvýš 50 % pevnosti horké oceli. Po zážehu ji očistit a změřit.
- **Kabely nevést vedle klapek**, část spalin jde otevřenými boky do stran.
- Jedno spojovací táhlo stačí. Druhé by při rozdílu délek 0,1 mm vnutilo klapce až 0,9° navíc.

### Řízení s novými klapkami 🔵

**T = T₀ · (1,017 − 0,044 · ψ)**, nejvýš 0,99 · T₀, kde T₀ je tah bez klapek a ψ je pootočení serva ve stupních od otevřené polohy (17°) k zavřené (2°), 0 až 21°, tedy asi 236 µs. Platí pro táhlo 11,8 mm. V kódu tomu odpovídají krajní pulzy serva a `DG_CLAMP_MIN` 0,08 (fw 3.43).

![Úhly páky a táhla](img/vysledky/klapky-uhly-paky.png)

## Rozsahy TVC a křidélek

| Osa | Na dotyk v CADu 🔵 | Volná kombinace 🔵 |
|---|---|---|
| TVC X | ±8,2° | ±5° |
| TVC Y | −5,9° až +4,6° | ±4,2° |
| Křidélka | −25,7° až +21,9° | 🟣 bezpečně ±19° |

🟣 Platí pro upravenou páku serva X bez hlavy šroubu. Meze jsou bez rezervy na vůle a průhyb, pro provoz se doporučuje TVC Y do ±3,7°.

![Mapa TVC](img/vysledky/tvc-mapa.png)

## Aerodynamika 🔵

| Proud zepředu | Cd (plocha 0,00866 m²) |
|---|---|
| Bez špičky, nohy složené | asi 0,9 |
| Nohy vyklopené | asi 3 až 4 |

- Dřívější Cd 7,5 s nohama venku neplatí, způsobila ho hrubá síť.
- Kontrolní případ křidélka z [CFD_DOPORUCENI](CFD_DOPORUCENI.md) nevyšel do 5 %, takže čísla jsou odhad.
- Při brzdění mají křidélka asi 35 až 65 % síly, protože motor fouká proti letu a plyn raketu obalí. Prvních asi 0,08 s po zážehu ještě drží plnou sílu. Proud se u nich neobrátí. Výpočet nezná vyklopené nohy ani blízkost země.
- Roll při přistávacím zážehu (1000 letů, 26. 12. 2026, vyklopené nohy mají v rollu 0,0365 kg·m²): největší rychlost v 95 % letů do 35 °/s, bez úpravy řízení 101 °/s. Počítá s kolísáním proudu u křidélek o 10 %, což je předpoklad. Při 20 % je to 86 místo 225 °/s. Úspěšnost přistání se tím skoro nemění.

![Paprsek proti proudu](img/vysledky/cfd-paprsek-kridelka.png)
![Otáčení při pádu](img/vysledky/cfd-otaceni.png)

🟣 Křidélka mají rozpětí 110 mm místo 70 mm, kořen a sklony hran zůstávají, osa otáčení se posouvá z y = 842,5 na 807 mm.

🟡 Verze k tisku je `kridelko_v2` s trupem `trup_kridelek_v11`: jeden kus tištěný čepem na podložce, uvnitř závitová tyč M4 × 51. [Návod na tisk a montáž](../CAD/Daidalos_V2/09_kridelka_a_aerokryt/kridelko_v2_navod.md). Všechna čtyři křidélka i s tyčemi budou asi o 50 g těžší, než počítá tabulka hmotností, a těžiště se posune zhruba o 6 mm dozadu.

![Křidélko 110](img/vysledky/kridelko-110.png)

## Nohy a dosednutí 🔵

| | Doporučený limit |
|---|---|
| Svislá rychlost | do 2 m/s, nejvýš 2,5 m/s |
| Boční rychlost | do 0,4 m/s |
| Náklon | do 5° |
| Motor narazí do země | od 3,5 m/s |

Kolikrát z 30 dosednutí něco praskne (3,70 kg, náklon do 5°, do strany až 0,8 m/s):

| | 2 m/s | 2,5 m/s | 3 m/s | 3,5 m/s |
|---|---:|---:|---:|---:|
| Původní díly | 1 | 1 | 9 | 22 |
| Upravený P1, pouzdro a píst tištěné na boku 🟡 | 0 | 0 | 1 | 8 |

Pevnost PETG i tvrdost louky jsou odhady, přesnost asi ±30 %. Mapy a animace níž jsou pro **původní díly a 3,40 kg**.

🟡 K tisku jsou `pouzdro_pruziny_v5` a `pist_v7` se samosvornou západkou. U pouzdra v3 s pístem v5 se vytištěná sama uvolňovala, do v4 skoro nešla zasunout pružina. Tabulka počítá ještě s původním tvarem. [Návod na tisk a zkoušku](../CAD/Daidalos_V2/05_nohy/zapadka_navod.md)

▶️ [Animace dosednutí na louku](img/vysledky/animace-dosednuti.mp4)

![Dosednutí při náklonu 0 až 5°](img/vysledky/dosednuti-0-5st.png)

<details>
<summary>Větší náklony, 0 až 20°</summary>

![Dosednutí při náklonu 0 až 20°](img/vysledky/dosednuti-0-20st.png)

</details>

![Jak díly položit na podložku](img/vysledky/tisk-orientace.png)

## Trup a špička

🟣 Stěna 1,2 mm a všude stejný průměr, materiál se ubírá jen zvenku. Ariadna musí jít vyndat dvířky. Spodek trupu křidélek i aerokryt mají průměr zbytku rakety. Horní špička je nahoře ostrá a dole silnější.

🔵 Pevnost je jen spočítaná a nic z toho ještě není vytištěné.

![Upravený P1](img/vysledky/p1-upraveny.png)
![P2, P3 a P4](img/vysledky/trupy-p2-p3-p4.png)
![Výztuhy v P2 a cesta Ariadny ven](img/vysledky/p2-vyztuhy.png)
![Trup křidélek a aerokryt](img/vysledky/trup-kridelek-aerokryt.png)
![Špičatá horní špička](img/vysledky/spicka-spicata.png)

### Dolní špička: drážky pro pružiny

🟣 K výrobě platí verze s drážkou 25 mm.

| | Původní, drážka 23 mm | Platná, drážka 25 mm |
|---|---|---|
| Síla jedné pružiny | 51 N | 42 N |
| Stlačení | 1,6 mm za limitem výrobce (24,6 mm) | v limitu |
| Odhoz při tření 0,3 / 0,4 / 0,5 🔵 | 2,4 / 2,2 / 2,0 m/s | 1,8 / 1,6 m/s / zasekne se |

Kolejničky namazat a odhoz vyzkoušet na zemi.

![Drážka pro pružinu](img/vysledky/dolni-spicka-drazka.png)

## Co ověřit před letem

- [ ] Znaménka TVC a křidélek
- [ ] Mez TVC Y a převod serva klapek v kódu
- [ ] Hmotnost a těžiště skutečné rakety
- [ ] Zážeh V2: tah a zpoždění, potom klapky v proudu
- [ ] Odhoz horní špičky na zemi

Další body jsou v [TODO](../TODO.md) a v [auditu](AUDIT_2026-12.md). Procenta v auditu ještě počítají se starou hmotností.

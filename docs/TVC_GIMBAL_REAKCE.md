# Houpající se motor na gimbalu („tail wags dog“)

Fyzika jevu, jak je simulovaný, jak ho řeší řídicí kód a **jak na zemi změřit čísla**, která
ho popisují. Od fw 3.38 (guidance 2.30).

> **Krátce:** osa gimbalu neleží v těžišti toho, co otáčí. Rychlý pohyb trysky proto
> odstrčí raketu opačným směrem. Při nízkém tahu (klapka přivřená, dohořívání) a s rychlým
> servem to umí uzavřít kladnou zpětnou vazbu: tryska kmitá 100–200× za sekundu
> a raketa se rozkmitá. Řídicí kód má proti tomu **předfiltr povelu trysky**
> (`gim.wf_ratio`), jehož šířka pásma se v každém taktu přepočítává podle tahu a podle
> změřených hmotnostních vlastností motoru (`gim.s_*`, `gim.j_*`). **Ty změř podle kapitoly 5**
> a zapiš je do rakety.

---

## Obsah

1. [Co se děje](#1-co-se-děje)
2. [Kdy je to nebezpečné: čísla pro Daidalos](#2-kdy-je-to-nebezpečné-čísla-pro-daidalos)
3. [Jak je to simulované](#3-jak-je-to-simulované)
4. [Jak to řeší řídicí kód](#4-jak-to-řeší-řídicí-kód)
5. [Měření na zemi: postup](#5-měření-na-zemi-postup)
6. [Zadání do rakety a do simulace, kontrola](#6-zadání-do-rakety-a-do-simulace-kontrola)
7. [Výsledky simulací](#7-výsledky-simulací)

---

## 1. Co se děje

```
          křidélka (nahoře při přistání)
             │
             │   L = 0,70 m (těžiště rakety → osa gimbalu)
             │
     ════════╪════════  osa gimbalu (pivot)
          ┌──┴──┐  ▲ 100 mm  (horní část motoru, ke křidélkům)
          │motor│  ┼ ← pivot
          │     │  │
          │  ●  │  ▼ 140 mm  (dolní část, k trysce / špičce)   ● těžiště kývající se sestavy
          └─────┘
            ╲╱  tryska
```

Motor (240 mm) je v ose gimbalu uložený nesymetricky, takže těžiště kývající se sestavy (motor
+ kroužek(y) gimbalu + držák + půlka táhla) je o **l ≈ 2 cm** pod osou, na straně trysky.
Když servo motorem otočí o úhel δ, platí pro naklopení rakety θ (jedna osa, malé úhly):

```
I · θ'' = −T · L' · δ  −  K · δ''

    K  = J_p + S · L        [kg·m²]   „reakční“ setrvačnost
    S  = m · l              [kg·m]    statický moment kývající se sestavy k ose gimbalu
                                      (+ = těžiště na straně trysky)
    J_p                     [kg·m²]   moment setrvačnosti kývající se sestavy k ose gimbalu
    L' = L + S / M          [m]       rameno tahu (vychýlením motoru se posune těžiště rakety)
    I                       [kg·m²]   příčný moment setrvačnosti celé rakety
    T                       [N]       tah po klapce
```

* **První člen** je to, co chceme: tah vychýlený o δ točí raketou.
* **Druhý člen** je reakce: aby servo motor roztočilo, musí se opřít o raketu. Akce a reakce –
  raketa dostane opačný moment úměrný **úhlovému zrychlení** trysky. `J_p` je setrvačnost
  samotného motoru kolem osy, `S·L` je to, že jeho těžiště je mimo osu a s ním se pohybuje
  hmota na rameni `L` od těžiště rakety.

Přenos δ → θ má proto dvojici nul na imaginární ose:

```
θ(s)/δ(s) = −(T·L' + K·s²) / (I·s²)       ω_twd = √(T·L' / K)
```

* **Pod ω_twd** vyhrává tah: tryska točí raketou správně.
* **Na ω_twd** se oba momenty vyruší: tryska nemá žádnou účinnost.
* **Nad ω_twd** vyhrává reakce: tryska točí raketou **opačně**. Pokud tam řídicí smyčka ještě
  má zisk, mění se jí znaménko zpětné vazby. To je ta kladná zpětná vazba, které ses obával.

Proč smyčka zisk na vysokých frekvencích má: rychlostní (D) část `k_rate·(… − ω)` roste
s frekvencí. Dynamická inverze `s = (b × τ)/(T·L)` navíc při **malém tahu** zisk zvětší
(dělí se T), a zároveň je při malém tahu nejnižší ω_twd. Nejhorší je proto **přivřená klapka
(10 % tahu) a dohořívání**, ne plný tah.

Proti tomu stojí servo (zpoždění, omezená rychlost a zrychlení) a zpoždění měření (~10 ms).
Ty zisk na vysokých frekvencích „uříznou“. Pomalé servo tedy problém maskuje, **rychlé
digitální servo ho odhalí**.

Vedlejší účinky:

* **Posun těžiště** (`L' = L + S/M`): +3,5 mm k 700 mm, zanedbatelné, ale simulace ho počítá.
* **Zátěž serva**: závěs trysky musí držet `J_p·δ'' + S·a_osové·sin δ`. Simulace hlásí špičku
  (řádek *nozzle hinge torque*); servo vidí tento moment děleno převodem 2:1.
* **Kroutivý moment kolem podélné osy reakce nevytváří** (`b × s''` je kolmé na `b`).

---

## 2. Kdy je to nebezpečné: čísla pro Daidalos

Spočítané z CADu a tabulky hmotností (26. 12. 2026) s **ocelovými klapkami v6** (76,6 g), servem klapek
a titanovým připojením. Není to měření, kabely chybí. `K = J_p + S·L`, L od těžiště s vyklopenýma nohama
(25,5 cm nabitý, 27,8 cm prázdný):

| osa | motor | co se kývá | S [g·m] | J_p [kg·cm²] | K [kg·cm²] | K / I |
|---|---|---|---|---|---|---|
| **X** (motor v rámu, kolem CAD Z) | nabitý | 0,93 kg, těžiště 24 mm k trysce | **22,5** | **73** | 130 | 2,6 % |
| | prázdný | 0,61 kg, 35 mm | **21,2** | **61** | 120 | 2,5 % |
| **Y** (vnější rám i s motorem, kolem CAD X) | nabitý | 1,06 kg, 13 mm | 14,2 | 84 | 121 | 2,4 % |
| | prázdný | 0,74 kg, 17 mm | 12,9 | 73 | 109 | 2,3 % |

Vnější rám má větší `J_p`, ale servo X a rám nad osou jeho těžiště vyvažují, takže je K obou os skoro
stejné. Raketa má jednu sadu čísel, proto jsou výchozí hodnoty **osa X (větší K)**. Do fw s tímto
výpočtem byl výchozí odhad zhruba poloviční (S 10 / 5,8 g·m, J_p 28 / 14 kg·cm²), klapky z oceli v něm nebyly.

| tah | 8 N | 12 N | 20 N (klapky 8 %) | 40 N | 120 N |
|---|---|---|---|---|---|
| ω_twd nabitý [rad/s] | 16 | 19 | 25 | 35 | 61 |
| ω_twd nabitý [Hz] | 2,5 | 3,0 | 4,0 | 5,6 | 9,7 |

S těmito čísly vychází `twd_analysis.py` takto: se servem 60 rad/s je smyčka stabilní i bez ochrany (zisková
rezerva od 5 dB), se servem 200 rad/s je bez ochrany **nestabilní do 20 N** a s předfiltrem stabilní všude
(fáze aspoň 29°, zisk 6 dB). Předfiltr proto nevypínejte.

Momenty celé rakety ze stejného výpočtu (kolem těžiště, příčně jsou osy X a Z stejné):

| stav | hmotnost | příčný [kg·m²] | roll [kg·m²] |
|---|---|---|---|
| na rampě | 4,26 kg | 0,496 | 0,0078 |
| po startovacím motoru | 3,98 kg | 0,435 | 0,0077 |
| bez špičky, nohy složené | 3,88 kg | 0,416 | 0,0075 |
| zážeh, **nohy venku** | 3,88 kg | 0,500 | **0,0365** |
| dosednutí, prázdný motor | 3,56 kg | 0,476 | 0,0363 |

Zbytek kapitoly je starší rozbor s původním odhadem (motor bez klapek), nechaný pro srovnání.

Rozbor stability (`twd_analysis.py`, kap. 3), firmwarová zesílení, **bez ochrany**:

* servo ~60 rad/s (10 Hz), zpoždění 12,5 ms: **stabilní** při každém tahu (zisková rezerva
  ≥ 8 dB),
* servo ~200 rad/s (32 Hz): **nestabilní při 8 a 12 N** (kladná zpětná vazba),
* 2,5× těžší sestava, rychlé servo, zpoždění 4 ms: **nestabilní od 8 do 40 N**.

Čili s odhadnutými čísly a dnešním servem je to na hraně. Rozhodne skutečné servo
a skutečné `S`, `J_p`. Proto je ochrana zapnutá vždy a čísla je potřeba změřit.

---

## 3. Jak je to simulované

Tři nezávislé modely, které se navzájem kontrolují.

### 3.1 LandSim_Light – plná 3D simulace (`tvc_sim.py`)

V modelu rakety (1 kHz) se z **skutečného** pohybu serva (model s omezenou rychlostí
a zrychlením, převod 2:1) počítá zrychlení trysky a přidává se reakční moment

```
τ_twd = −K · (b × s''),   s'' = cos(n)·n'' − sin(n)·n'²   (po osách gimbalu)
```

a rameno tahu `L + S/M`. `S` a `J_p` se mezi nabitým a prázdným stavem interpolují podle
spáleného paliva. Simulace hlásí špičkový moment v závěsu trysky a reakci na trup.

```bash
python tvc_sim.py --runs 40                                   # výchozí: reakce + předfiltr
python tvc_sim.py --runs 40 --twd-wf-ratio 0                  # bez ochrany
python tvc_sim.py --runs 40 --no-twd                          # stará bezhmotná tryska
python tvc_sim.py --runs 40 --servo-accel 30000               # rychlé servo (realističtější)
python tvc_sim.py --gim-s-full 0.0123 --gim-j-full 0.0031 \
                  --gim-s-empty 0.0071 --gim-j-empty 0.0016   # tvoje změřená čísla
python tvc_sim.py --twd-k-model 0.5                           # řídicí kód věří K poloviční
```

Všechny `gim_*` a `twd_*` jsou i v GUI LandSimu (pole v kartě s prostředím a hardwarem).

> Pozor na model serva v LandSimu: výchozí zrychlení serva je jen 2000 °/s². To je velmi
> pomalé servo a jev skoro nezobrazí. Reálné digitální servo má desítky tisíc °/s². Zkoušej
> `--servo-accel 20000`–`50000`, nebo ještě lépe změř servo (kap. 5.5).

### 3.2 Lineární rozbor stability (`twd_analysis.py`)

Smyčka náklonu přesně tak, jak ji počítá firmware (P úhel → P rychlost → integrátor,
dynamická inverze, plánování zisku podle tahu), plus servo jako systém 2. řádu, zpoždění,
předfiltr a reakce motoru. Pro každý tah, nabitý i prázdný motor vypíše **rezervu fáze
a zisku** a podle pólů uzavřené smyčky (zpoždění přes Padé) rozhodne, zda je **stabilní**:

```bash
python twd_analysis.py                                   # tabulka: nic / zpětná vazba / filtr / obojí
python twd_analysis.py --servo-wn 200 --lag 0.004        # rychlé servo, malé zpoždění
python twd_analysis.py --s-full 0.0123 --j-full 0.0031   # tvoje čísla
python twd_analysis.py plot --thrust 12                  # Bodeho graf do figures/
```

### 3.3 Hostitelský test firmwaru (`test/guid_test.cpp`, `make guid`)

Skutečný `guidance.cpp` letí v modelu rakety, kde servo jezdí 500 °/s bez omezení zrychlení
(rychlé servo) a motor raketu odstrkuje. Test **vyžaduje**, aby se 3× těžší motor bez
předfiltru rozkmital (jinak by test nic nedokazoval) a s předfiltrem přistál klidně:

```
massless nozzle               burn: rate rms 1.6 deg/s, reversals  20 /s
3x heavy, NO pre-filter       burn: rate rms 19.3 deg/s, reversals 403 /s   ← kladná zpětná vazba
3x heavy, pre-filter          burn: rate rms 1.8 deg/s, reversals  11 /s
```

---

## 4. Jak to řeší řídicí kód

`Ariadna_V2/common/guidance.cpp`, `dg_step_control()`, za dynamickou inverzí.

### 4.1 Předfiltr povelu trysky (zapnutý, `gim.wf_ratio = 2`)

Povel trysky (v radiánech trysky, pro obě osy) prochází filtrem 2. řádu:

```
s_f'' = ω_f² · (s_cmd − s_f) − 2 · 0,7 · ω_f · s_f'

ω_f = min( gim.wf_ratio · ω_twd ,  gim.wf_max_rads )
ω_twd = √( T_odhad · L / K(t) )
K(t)  = J_p(t) + S(t)·L,   J_p, S lineárně mezi nabitým a prázdným podle spáleného paliva
```

* Šířka pásma se **přepočítává každý takt (200 Hz)** podle odhadu skutečného tahu (tabulka ×
  odhad z akcelerometru × poloha klapky). Při 12 N je ω_f ≈ 58 rad/s, při plném tahu narazí
  na strop 150 rad/s a smyčku skoro nezpožďuje.
* Filtr nemá energii tam, kde reakce přetlačí tah, takže se tam smyčka nemůže uzavřít se
  špatným znaménkem. Zároveň omezuje zrychlení trysky, takže **zmenšuje i samotné
  odstrčení** a zátěž serva.
* Integrace: 2 půlkroky semi-implicitního Eulera (stabilní do ω·Δt < 2; 300 rad/s · 2,5 ms
  = 0,75). Po zhasnutí motoru se stav nuluje a tryska parkuje na nule.
* Křidélka dostávají jako „co tryska skutečně dá“ už vyfiltrovaný povel, takže alokace
  zůstává konzistentní.

**Proč 2 × ω_twd a strop 150 rad/s:** v lineárním rozboru přes 288 kombinací (servo 60 / 120
/ 250 rad/s, zpoždění 4 / 12,5 ms, K ×1 / ×2,5, dvě sady zesílení, 6 tahů, nabitý/prázdný)
je tato volba stabilní **ve všech**, s nejhorší rezervou fáze 26° a zisku 4,1 dB (bezhmotná
tryska: 36° / 5,6 dB). Bez ochrany je nestabilních 42 kombinací. Nižší poměr (1×, strop 60)
je také stabilní, ale zbytečně zpožďuje při plném tahu.

Proč ne „přesná inverze“ (`s = …` tak, aby τ_tah + τ_reakce = τ_chtěné): ta by do smyčky dala
póly přesně na ω_twd na imaginární ose, tedy netlumené kmity. Filtr je správná odpověď.

### 4.2 Zpětná vazba momentem hybnosti (`gim.comp`, VYPNUTÁ)

Moment hybnosti rakety `H = I·ω + K·(b × s')` mění jen tah. Smyčka by mohla dostávat

```
ω_H = ω + (K/I)·(b × s'),     e_H = e − (K/I)·(b × s)
```

a pak by viděla čistý dvojitý integrátor `T·L/(I·s²)`, jako by se motor nekýval. Je to
naprogramované (i v simulaci), ale **vypnuté**, protože:

1. `s` musí být **skutečná** poloha trysky. Kdyby se vzal povel, kompenzace sama vytvoří
   smyčku povel → kompenzace → povel, jejíž zisk roste s frekvencí. Rozbor ji ukázal
   nestabilní při každém tahu. Proto kód pouští povel přes **model serva**
   (`gim.servo_wn_rads`) a zpoždění (`gim.lag_s`).
2. I tak k předfiltru **robustnost nepřidá**. Když je K přeceněné (×2), rezerva fáze klesne
   z 26° na 10°.

Nech ji vypnutou, pokud ji nezměříš a neověříš (kap. 6).

---

## 5. Měření na zemi: postup

Potřebuješ: kuchyňskou váhu (1 g), pravítko/posuvku, stopky nebo mobil se zpomaleným videem,
pásku, ~100 g závaží (např. matice na šroubu), provázek nebo tenký drát, laserové ukazovátko.

### 5.0 Bezpečnost a co se počítá do „kývající se sestavy“

* **Nikdy s vloženou roznětkou.** Na „nabitý“ stav nejlépe **maketa**: prázdné pouzdro motoru
  doplněné pískem / sádrou na hmotnost paliva (277 g) v místě zrna. Na „prázdný“ stav
  vyhořelé pouzdro (po statickém zážehu) s tryskou.
* Do sestavy patří **vše, co se s motorem kývá kolem měřené osy**: motor, držák, kroužek
  gimbalu (u vnější osy **oba** kroužky, u vnitřní jen vnitřní), šrouby, polovina táhla od
  serva, kabely k roznětce (jejich volný konec).
* Měř **obě osy gimbalu**. Do rakety zadej **větší** K (je to bezpečnější strana: přeceněné K
  znamená o něco pomalejší filtr, podceněné K znamená filtr příliš rychlý).
* Táhlo serva měřené osy **odpoj** (nebo sundej páku serva), druhou osu nech zapojenou a
  napájenou ve středu, ať se nehýbe.

### 5.1 Krok 1 – statický moment S (kuchyňská váha)

```
      raketa leží vodorovně, zajištěná proti převalení
      osa gimbalu (měřená) VODOROVNĚ, kolmo k trupu

      ════════════ pivot ═══════════
                    │◄──── r ────►│
     [horní konec]──┼─────motor───┤[tryska]
                    ●             ▼
                                ┌───┐
                                │ g │  kuchyňská váha + podložka
                                └───┘
```

1. Raketu polož vodorovně (nebo motor s gimbalem upni samostatně), měřená osa gimbalu musí
   být **vodorovná**, aby se motor kýval ve svislé rovině.
2. Pod konec trysky dej váhu s podložkou tak, aby osa motoru byla **přesně rovnoběžná s osou
   rakety** (neutrál, vodováha na motoru). Bod dotyku je ve vzdálenosti `r` od osy gimbalu
   (měř vodorovně, od osy čepu k bodu dotyku).
3. Přečti `F` [g]. Pak motor nadzvedni a přečti `F₀` (jen podložka). Rozdíl `F − F₀`.
4. **Tření v čepech**: ťukni do rakety, přečti znovu. Měř 3×, jednou s motorem položeným
   shora, jednou zatlačeným zespodu a vrácením. Vezmi průměr.
5. Pokud motor chce padat **horním koncem dolů** (těžiště nad osou, na straně křidélek), dej
   váhu pod horní konec. Pak je `S` **záporné** (`--side fin`).

```
S = (F − F₀)[kg] · r        např. 71 g na 140 mm  →  S = 0,071 · 0,140 = 0,0099 kg·m
```

Kontrola: `l = S / m_sestavy` by mělo vyjít ~1–3 cm.

### 5.2 Krok 2 – moment setrvačnosti J_p (fyzikální kyvadlo)

Stejné uložení jako v kroku 1, ale **bez váhy**: motor visí volně tryskou dolů (pokud je
S > 0), raketa je pevně uchycená.

1. Vychyl motor o **malý** úhel (≤ 5°) a pusť.
2. Změř dobu 10 kmitů (tam i zpět = 1 kmit), 3×, `T = průměr / 10`. Zpomalené video je
   přesnější než stopky.
3. ```
   J_p = S · g · T² / (4π²)          g = 9,81 m/s²
   ```
   Očekávej T ≈ 1,1 s (S = 0,0225 kg·m, J_p = 0,0073 kg·m²).
4. **Když je S malé** (< 3 g·m, kyvadlo se kývá líně a tření ho zastaví): přilep na konec
   trysky **zkušební závaží** `m_t` ve vzdálenosti `r_t` od osy a pak
   ```
   J_p = (S + m_t · r_t) · g · T² / (4π²)  −  m_t · r_t²
   ```

### 5.3 Krok 3 – kontrola v raketě: skok trysky na zavěšené raketě (doporučeno)

Tím se změří **přímo K**, včetně všeho, co kroky 1+2 nezachytily (kabely, vůle, táhla).

1. Raketu (letová konfigurace, servo zapojené) zavěs **vodorovně na jeden dlouhý tenký drát**
   v těžišti (torzní kyvadlo, velmi měkké). Měřená osa gimbalu musí být **svislá**, tryska
   se pak kývá ve vodorovné rovině a raketa se kolem svislé osy může volně stočit.
2. Na trup přilep **laserové ukazovátko** svítící na zeď ve vzdálenosti `D` (5 m). Označ bod.
3. Počkej, až se raketa uklidní. V diagnostickém GUI (TEST režim, záložka *Aktuátory*) přepni
   TVC servo skokem o **známý úhel trysky Δδ** (např. servo −10° → +10° = tryska 10°).
4. Raketa se trhnutím stočí opačně a bod na zdi poskočí o `x`. Změř `x` (nebo natoč video).
   ```
   Δψ = x / D  [rad]
   K  = I · Δψ / Δδ         (Δψ i Δδ v radiánech; I = příčný moment rakety, kap. 5.4)
   ```
   Očekávej: K = 98 kg·cm², I = 0,47 kg·m², Δδ = 10° → Δψ = 0,21° → **x ≈ 18 mm na 5 m**.
5. Skoč zpět a zopakuj 5×, vezmi průměr. Rozdíl od K z kroků 1+2 o víc než ~25 % znamená, že
   se kýve něco, co jsi do sestavy nezapočítal, nebo je v gimbalu vůle.

> Torzní drát vrací raketu pomalu (perioda desítky sekund). Proto se odečítá **okamžitý skok**.
> Gyro v GUI (surová data, ~25 Hz) to zachytí taky, ale laser je přesnější.

### 5.4 Krok 4 – moment setrvačnosti celé rakety I

Bifilární kyvadlo, [CALIBRATION_MANUAL.md, kap. 8.4](../CALIBRATION_MANUAL.md#84-momenty-setrvačnosti-inertiatransverse-inertiaroll-bifilární-kyvadlo).
Potřebuje ho krok 3 i simulace (`--mmoi`). Simulace jinak počítá s odhadem tenké tyče
(m·l²/12), který může být o desítky procent vedle.

### 5.5 Krok 5 – rychlost serva TVC (pro rozbor stability)

Na zpomaleném videu (240 fps) trysky změř skok **malý** (1° trysky) a **velký** (5°):

* `t₉₀` = čas od povelu do 90 % cesty. Servo jako systém 2. řádu: `ω_s ≈ 2,4 / t₉₀`.
* Velký skok: rychlost v °/s a zrychlení (jak dlouho trvá rozjezd).

Zadej do `twd_analysis.py --servo-wn …` (a do LandSimu `--servo-speed`, `--servo-accel`).
Rychlé servo je přesně ten případ, kdy na předfiltru záleží.

### Výpočet za tebe

```bash
python twd_analysis.py measure --state full  --scale-g 82 --tare-g 11 --scale-r 0.140 \
                               --period 1.06 --mass-swing 0.50
python twd_analysis.py measure --state empty --scale-g 52 --tare-g 11 --scale-r 0.140 \
                               --period 0.98
python twd_analysis.py measure --s 0.0099 --j 0.0028 \
                               --step-ddelta 10 --step-dpsi 0.21 --mmoi-veh 0.47
python twd_analysis.py measure --bifilar-period 2.31 --bifilar-d 0.40 \
                               --bifilar-len 1.50 --veh-mass 2.85
```

Vypíše `S`, `J_p`, `K`, porovnání s krokem 3 a **přesné řádky** pro LandSim i pro parametry
rakety.

---

## 6. Zadání do rakety a do simulace, kontrola

1. **Diagnostické GUI** → *Parametry* → skupina **Houpající se motor (TVC)**:
   `gim.s_full_kgm`, `gim.s_empty_kgm`, `gim.j_full_kgm2`, `gim.j_empty_kgm2` → *Zapsat* →
   *Uložit do flash*. Ostatní `gim.*` nech výchozí.
2. **LandSim**: stejná čísla (`--gim-s-full` …), k tomu změřené `--mmoi` a servo. Pusť
   ```bash
   python twd_analysis.py --s-full … --j-full … --s-empty … --j-empty … --servo-wn …
   python tvc_sim.py --runs 40 --gim-s-full … --servo-accel …
   ```
   Ve sloupci **filter** nesmí být `UNSTABLE` a rezerva zisku by měla být ≥ 4 dB. Kampaň nesmí
   ztratit úspěšnost proti `--no-twd`.
3. **Co hlídat po statickém zážehu / letu** (letový záznam): kmitání trysky o desítkách Hz
   s malou amplitudou a stejný tón v příčné úhlové rychlosti (vibrační analýza, USER_MANUAL
   kap. 17: *lateral rate*, tón 5–30 Hz při hoření). To je podpis tohoto jevu. Pak zvyš K
   (nebo sniž `gim.wf_ratio` na 1,0).

| parametr | výchozí | význam |
|---|---|---|
| `gim.s_full_kgm` | 0,0225 | S nabitý, kg·m, + = strana trysky |
| `gim.s_empty_kgm` | 0,0212 | S prázdný |
| `gim.j_full_kgm2` | 0,0073 | J_p nabitý, kg·m² |
| `gim.j_empty_kgm2` | 0,0061 | J_p prázdný |
| `gim.wf_ratio` | 2,0 | předfiltr = poměr × ω_twd (0 = vypnuto, nedoporučeno) |
| `gim.wf_max_rads` | 150 | strop šířky pásma předfiltru |
| `gim.comp` | 0 | zpětná vazba momentem hybnosti (pokus) |
| `gim.servo_wn_rads` | 60 | jen pro `gim.comp`: model serva |
| `gim.lag_s` | 0,010 | jen pro `gim.comp`: zpoždění měření |

Parametry přidal fw 3.38 (layout 9, 248 id). Obraz parametrů ze starší verze se načte,
`gim.*` začnou na výchozích hodnotách. **Přeflashuj všechny desky** (mění se tabulka
parametrů, GUI porovnává verze).

---

## 7. Výsledky simulací

LandSim_Light, 3D Monte Carlo, 135 vstupních stavů × 20 letů = 2700 letů na řádek, celý
nedokonalý svět (vítr, chyby senzorů, rozptyl tahu, zpoždění 10 ms). Zesílení z
`tvc_gains.json`. (Spočteno před druhým auditem LandSimu; po něm vychází 810 letů: bezhmotná tryska 99,8 %, motor + předfiltr 99,8 %, stejný obrázek.) „Rychlé servo“ = `--servo-accel 30000`, „těžký“ = S a J_p 2,5× větší.

| běh | servo | motor | ochrana | úspěšnost | p95 úhl. rychlosti při dosednutí | špička momentu v závěsu | reakce na trup (p95 špičky) |
|---|---|---|---|---|---|---|---|
| S0 | pomalé (2000 °/s²) | bezhmotná tryska | – | 96,0 % | 12,1 °/s | – | – |
| S1 | pomalé | odhad | nic | 96,0 % | 12,0 °/s | 5,9 N·cm | 24 N·cm |
| S2 | pomalé | odhad | předfiltr | 96,0 % | 12,3 °/s | 5,8 N·cm | 24 N·cm |
| F0 | rychlé (30 000 °/s²) | bezhmotná tryska | – | 95,4 % | 11,7 °/s | – | – |
| F1 | rychlé | odhad | nic | 95,5 % | 11,7 °/s | 74 N·cm | 363 N·cm |
| F2 | rychlé | odhad | předfiltr | 95,6 % | 11,9 °/s | 74 N·cm | 363 N·cm |
| F3 | rychlé | odhad | zpětná vazba | 95,9 % | 11,8 °/s | 74 N·cm | 363 N·cm |
| F4 | rychlé | odhad | obojí | 95,3 % | 11,9 °/s | 74 N·cm | 363 N·cm |
| H1 | rychlé | 2,5× těžší | nic | 95,7 % | 12,9 °/s | 185 N·cm | 908 N·cm |
| H2 | rychlé | 2,5× těžší | předfiltr | 95,5 % | 12,2 °/s | 185 N·cm | 907 N·cm |
| H3 | rychlé | 2,5× těžší | předfiltr, K podceněné 2× | 95,9 % | 12,0 °/s | 186 N·cm | – |

Co z toho plyne (poctivě):

* **Úspěšnost se nemění** – všechny řádky leží v intervalu ±0,7 bodu, tj. v šumu 2700 letů.
  S LandSim zesíleními (`tvc_gains.json`: ω_n 5,9, ζ 0,72, plánování 0,33, měkčí než ve
  firmwaru) se smyčka v 3D simulaci nerozkmitá ani s těžkým motorem a rychlým servem.
  Jediný náznak je u těžkého motoru bez ochrany: úhlová rychlost p95 12,9 °/s proti 12,2
  s filtrem.
* Nestabilitu **ukazuje** lineární rozbor (kap. 2) a hostitelský test firmwaru (kap. 3.3) –
  tam se počítá s firmwarovými zesíleními (ω_n 8,2, ζ 1,04, plánování 0,6), servem bez omezení
  zrychlení a menším zpožděním. Jev je tedy reálný, ale **záleží na servu a na zesílení**;
  proto je předfiltr zapnutý vždy (v simulaci nic nestojí) a proto je potřeba změřit
  skutečné servo a `S`, `J_p`.
* **Špičku momentu v závěsu a reakce neurčuje filtr, ale zrychlení serva**: každý větší pohyb
  servo na chvíli rozjede maximálním zrychlením, `J_p · ε_max` (těžký motor: 0,007 kg·m² ×
  262 rad/s² = 1,83 N·m). Pro dimenzování serva počítej s **J_p × max. zrychlení trysky / převod**
  (servo vidí polovinu: ~37 N·cm u odhadnutého motoru s rychlým servem, ~93 N·cm u těžkého).
* Zpětná vazba momentem hybnosti (F3, F4) nic nepřinesla, proto zůstává vypnutá.
